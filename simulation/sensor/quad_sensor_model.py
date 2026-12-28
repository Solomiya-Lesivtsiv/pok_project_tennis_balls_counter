"""
System #2 model: XL-M30-8017-TO5 quadrant photodiode + OPA4350 TIA + ADC.
Runs without hardware. Parameters are taken from the photodiode datasheet and from the board review
"QPD front-end XL-M30-8017: review conclusions, rev. 0.1" (05.11.2026): TIA in the HS mode
(Rf = 10 MOhm, Cf = 0.5 pF), reference 2.5 V (ADR4525), cathode biased at +6 V (reverse 3.5 V),
1550 nm laser, laser energetics of a diffuse target.

Photodiode geometry (datasheet drawing): four sectors split along the diagonals:
         C (top)
   D (left)     B (right)          X = (B - D) / sum   (+ = target to the right)
         A (bottom)                Y = (C - A) / sum   (+ = target up)
Dead gap of 28 um between sectors. Active area: a 2 mm diameter circle (datasheet table);
light outside it produces no current, so the sum drops when the spot leaves the detector.

Signal chain:
              photocurrent -> TIA (Vout = VREF - I*Rf, the OPA4350 output goes down to ~0.2 V)
              -> THS4551 (Vdiff = 0.866 * (VREF - Vout), one pole 102 kHz)
              -> AD7380-4 (+-2.5 V differential, 16 bit, 4 channels simultaneously, 1 MSPS)
              -> averaging of 200 samples -> X, Y at 5 kHz.
The diode is reverse biased by ~3.5 V (cathode +6.04 V, anodes at VB = 2.5 V): Cd 120 typ / 160 max pF.

What it computes:
  1. S-curve (target offset -> X) and the sum (photodiode field of view) for several spot sizes.
  2. Linear zone and slope for lenses f = 10 / 16 / 25 mm.
  3. Angular resolution vs distance (day / night) with the chain noise,
     and the distance below which a TIA channel saturates (whole spot in one sector).
  4. Example trk_link.h packet (FINE flag, 0.001 deg) with an angle from the calibration S-curve.

ASSUMPTIONS not covered by the documents (marked "ASSUMPTION", change below):
  - target: diffuse reflector with reflectance 0.2 lit by a 500 mW laser (as in the board review),
    receiving lens D = 25 mm, optics + filter transmission 0.7; real values are unknown;
  - daylight background with a 3 nm filter around 1550 nm (formula of the board review, our optics);
  - Cd = 160 pF per sector (datasheet max at -5 V);
  - AD7380-4 own noise ~56 uV rms and 1 MSPS (its datasheet was not available); OPA4350 supply 5 V;
  - Gaussian spot, diameter about 4 sigma = 0.3 mm (from the document).

Run (from the project folder):
    python simulation/sensor/quad_sensor_model.py
Output: simulation/out/sensor/scurve.png, simulation/out/sensor/resolution.png and text in the console.
"""
import math
import os
import struct

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import lfilter

# ===================== Parameters (change here) =====================
# --- optics ---
F_MM = 16.0                 # lens focal length, mm (document: f ~ 16 mm, D25)
F_OPTIONS = (10.0, 16.0, 25.0)
SPOT_SIGMA_MM = 0.075       # spot sigma, mm (diameter ~4 sigma = 0.3 mm: intentional defocus)
GAP_MM = 0.028              # dead gap between sectors, mm (datasheet: 28 um)
ACTIVE_R_MM = 1.0           # active area radius, mm (datasheet: Active Diameter 2 mm)

# --- photodiode ---
RESP_A_W = 1.0              # responsivity at 1550 nm, A/W (board review: ~1 A/W)
I_DARK_A = 2e-9             # dark current, A (datasheet: 2 nA typ, 10 max at -5 V)
C_DIODE_F = 160e-12         # capacitance per sector at -3.5 V, F (datasheet: 120 typ, 160 max at -5 V)

# --- TIA (OPA4350) ---
RF_OHM = 10e6               # HS mode of the board (default); MID: 1 MOhm / 1.5 pF; FAST: 27 kOhm / 6.8 pF
CF_F = 0.5e-12
EN_V_RT_HZ = 7e-9           # op-amp voltage noise, V/sqrt(Hz) (TI datasheet)
IN_A_RT_HZ = 4e-15          # op-amp current noise, A/sqrt(Hz) (board review)
VREF_V = 2.5                # VB: non-inverting inputs at the ADR4525 reference; Vout = VREF - I*Rf
VOUT_MIN_V = 0.2            # lower output limit of the OPA4350 used by the board review: the channel saturates here
T_K = 300.0

# --- THS4551 ADC driver (schematic: RG 10k, RF 8.66k || 180 pF) ---
DRV_GAIN = 8.66e3 / 10e3    # Vdiff = 0.866 * (VREF - Vtia) = 0.866 * I * Rf
DRV_FC_HZ = 1 / (2 * math.pi * 8.66e3 * 180e-12)   # 102 kHz, also the anti-aliasing filter

# --- AD7380-4 ADC and processing ---
ADC_BITS = 16               # AD7380-4: 16 bit, two's complement
ADC_RANGE_V = 2.5           # fully differential input +-VREF, VREF = 2.5 V (ADR4525)
ADC_FS_HZ_MAX = 4e6         # AD7380-4: up to 4 MSPS on all 4 channels simultaneously
ADC_NOISE_V = 56e-6         # ASSUMPTION: AD7380-4 own noise, ~56 uV rms (SNR ~90 dB)
OPA_GBW_HZ = 38e6           # OPA4350
OPA_CCM_F = 11e-12          # OPA4350 input capacitance 2.5 + 6.5 pF + ~2 pF of layout (board review: 171 pF total)
RSH_OHM = 20e6              # photodiode shunt resistance (datasheet: 20 MOhm min)
FS_HZ = 1e6                 # sample rate per channel (mentor: "up to about 1 MHz")
N_AVG = 200                 # averaging -> 5 kHz output

# --- signal: laser reflected by a diffuse target (formula of the board review) ---
LASER_W = 0.5               # laser power, W (board review: 500 mW)
RHO = 0.2                   # ASSUMPTION: target reflectance (grey surface)
ETA = 0.7                   # optics + filter transmission
LENS_D_M = 0.025            # ASSUMPTION: receiving lens diameter, m (f = 16 mm, D 25 mm)
ATM_DB_KM = 0.2             # atmosphere, dB/km one way (clear air, 1550 nm)
# total photocurrent of the 4 sectors at 1 m without the atmosphere: S * Pt * rho * eta * D^2 / 4
I_SUM_1M_A = RESP_A_W * LASER_W * RHO * ETA * LENS_D_M ** 2 / 4      # ~10.9 uA (scales as 1/d^2)
# daylight background per sector: (rho_bg * E * dlambda / pi) * A_lens * Omega * eta / 4
SUN_E_W_M2_NM = 0.26        # solar spectral irradiance at 1550 nm
FILTER_NM = 3.0             # ASSUMPTION: narrow-band filter around the laser line
_A_LENS = math.pi * LENS_D_M ** 2 / 4
_OMEGA = math.pi * (2.0e-3 / (2 * 16e-3)) ** 2                       # field of view of the 2 mm detector at f = 16 mm
I_BG_DAY_A = RESP_A_W * (0.3 * SUN_E_W_M2_NM * FILTER_NM / math.pi) * _A_LENS * _OMEGA * ETA / 4
I_BG_NIGHT_A = 0.0

N_MC = 4000
SEED = 1
CAMERA_PIXEL_DEG = 0.025    # one camera pixel, for comparison (document)

OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "out", "sensor")
Q_E = 1.602e-19
K_B = 1.381e-23
SQ2 = math.sqrt(2.0)
LSB_V = 2 * ADC_RANGE_V / (2 ** ADC_BITS)          # +-2.5 V / 16 bit = 76.3 uV
I_FS_A = (VREF_V - VOUT_MIN_V) / RF_OHM           # channel current at which the TIA output hits 0 V
assert FS_HZ <= ADC_FS_HZ_MAX

# ===================== Detector geometry =====================
_H = 0.01                                         # integration grid step, mm
_G = np.arange(-1.8, 1.8 + _H / 2, _H)
_XX, _YY = np.meshgrid(_G, _G)
_ALIVE = ((np.abs(_XX - _YY) / SQ2 > GAP_MM / 2) & (np.abs(_XX + _YY) / SQ2 > GAP_MM / 2)
          & (_XX ** 2 + _YY ** 2 <= ACTIVE_R_MM ** 2))
MASK = {
    "C": _ALIVE & (_YY > np.abs(_XX)),            # top
    "B": _ALIVE & (_XX > np.abs(_YY)),            # right
    "A": _ALIVE & (-_YY > np.abs(_XX)),           # bottom
    "D": _ALIVE & (-_XX > np.abs(_YY)),           # left
}


def fractions(x0_mm, y0_mm, sigma_mm):
    """Fractions of light in sectors A, B, C, D for a Gaussian spot centred at (x0, y0)."""
    w = np.exp(-((_XX - x0_mm) ** 2 + (_YY - y0_mm) ** 2) / (2 * sigma_mm ** 2))
    w *= _H * _H / (2 * math.pi * sigma_mm ** 2)
    return {k: float(w[m].sum()) for k, m in MASK.items()}


def xy_ideal(x0_mm, y0_mm, sigma_mm):
    """Noise-free X = (B - D) / sum and Y = (C - A) / sum for a spot centred at (x0, y0), mm.
    Returns (nan, nan) if the spot is completely off the detector."""
    f = fractions(x0_mm, y0_mm, sigma_mm)
    s = f["A"] + f["B"] + f["C"] + f["D"]
    if s < 1e-9:                                  # spot is completely off the detector
        return float("nan"), float("nan")
    return (f["B"] - f["D"]) / s, (f["C"] - f["A"]) / s


def sum_fraction(x0_mm, y0_mm, sigma_mm):
    """Fraction of the spot light that falls on the active area (sum / full sum)."""
    return sum(fractions(x0_mm, y0_mm, sigma_mm).values())


def slope_per_mm(sigma_mm):
    """S-curve slope at the centre, dX/dx in 1/mm (central difference over +-0.02 mm)."""
    d = 0.02
    return (xy_ideal(d, 0.0, sigma_mm)[0] - xy_ideal(-d, 0.0, sigma_mm)[0]) / (2 * d)


def mm_to_deg(x_mm, f_mm=F_MM):
    """Spot offset on the detector, mm -> target angle, deg, for a lens with focal length f_mm."""
    return np.degrees(np.arctan(np.asarray(x_mm) / f_mm))


# ===================== Chain noise =====================
def tia_bandwidth_hz():
    """TIA -3 dB bandwidth set by the feedback network, Hz: 1 / (2 pi Rf Cf)."""
    return 1.0 / (2 * math.pi * RF_OHM * CF_F)


_NF = np.logspace(1, 7.3, 3000)


def tia_noise_at_adc_v(i_tot_a=0.0):
    """RMS TIA noise at the ADC input, V: op-amp (through the noise gain 1 + Zf/Zin, which extends to ~2 MHz),
    thermal noise of Rf and Rsh, shot noise of the current; all through the THS4551 (gain 0.866, pole 102 kHz).
    TIA noise and bandwidth model (closed-form)."""
    s = 2j * math.pi * _NF
    A = OPA_GBW_HZ / (s / (2 * math.pi) + OPA_GBW_HZ / 1e6)       # Aol = 1e6, GBW
    zf = RF_OHM / (1 + s * RF_OHM * CF_F)
    zin = RSH_OHM / (1 + s * RSH_OHM * (C_DIODE_F + OPA_CCM_F))
    beta = zin / (zin + zf)
    T = A * beta
    Z = zf * T / (1 + T)
    ng = np.abs(T / (1 + T) / beta)
    in2 = 4 * K_B * T_K / RF_OHM + 4 * K_B * T_K / RSH_OHM + 2 * Q_E * max(i_tot_a, 0.0) + IN_A_RT_HZ ** 2
    drv = DRV_GAIN ** 2 / (1 + (_NF / DRV_FC_HZ) ** 2)
    d2 = ((EN_V_RT_HZ * ng) ** 2 + in2 * np.abs(Z) ** 2) * drv
    return math.sqrt(float(np.trapezoid(d2, _NF)))


def _tia_psd_at_adc(i_tot_a):
    """Spectral density of the TIA noise at the ADC input, V^2/Hz, on the grid _NF (same model as above)."""
    s = 2j * math.pi * _NF
    A = OPA_GBW_HZ / (s / (2 * math.pi) + OPA_GBW_HZ / 1e6)
    zf = RF_OHM / (1 + s * RF_OHM * CF_F)
    zin = RSH_OHM / (1 + s * RSH_OHM * (C_DIODE_F + OPA_CCM_F))
    beta = zin / (zin + zf)
    T = A * beta
    Z = zf * T / (1 + T)
    ng = np.abs(T / (1 + T) / beta)
    in2 = 4 * K_B * T_K / RF_OHM + 4 * K_B * T_K / RSH_OHM + 2 * Q_E * max(i_tot_a, 0.0) + IN_A_RT_HZ ** 2
    drv = DRV_GAIN ** 2 / (1 + (_NF / DRV_FC_HZ) ** 2)
    return ((EN_V_RT_HZ * ng) ** 2 + in2 * np.abs(Z) ** 2) * drv


def tia_noise_window_v(i_tot_a=0.0, n=N_AVG, fs=FS_HZ):
    """RMS of the TIA noise in the AVERAGE of n consecutive samples at fs, V (the PSD weighted by the
    response of an n-sample average, aliasing included)."""
    x = math.pi * _NF / fs
    h = np.where(np.abs(np.sin(x)) < 1e-12, 1.0, np.sin(n * x) / (n * np.sin(x) + 1e-300))
    return math.sqrt(float(np.trapezoid(_tia_psd_at_adc(i_tot_a) * h ** 2, _NF)))


_AR1_CACHE = {}


def tia_noise_ar1(i_tot_a=0.0, n=N_AVG):
    """(sigma, a) of a first-order process x[k] = a x[k-1] + w[k] that reproduces BOTH the rms of one
    sample and the rms of the n-sample average of the TIA noise. Consecutive samples at 1 MSPS carry
    partly the same noise, so averaging 200 samples helps less than 1/sqrt(200); this keeps it honest."""
    key = (round(i_tot_a * 1e12), n)
    if key not in _AR1_CACHE:
        sig = tia_noise_at_adc_v(i_tot_a)
        target = (tia_noise_window_v(i_tot_a, n) / sig) ** 2
        k = np.arange(1, n)
        def ratio(a):
            return (n + 2 * np.sum((n - k) * a ** k)) / n ** 2
        lo, hi = -0.95, 0.999999         # a < 0: high-frequency noise, neighbouring samples partly cancel
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if ratio(mid) < target else (lo, mid)
        a = lo
        _AR1_CACHE[key] = (sig, a)
    return _AR1_CACHE[key]


def input_noise_a_rt_hz(f_hz, i_bg_a=0.0):
    """Input-referred current noise density of one TIA channel at frequency f, A/sqrt(Hz)
    (formula of the board review: Rf, Rsh, shot noise of dark + background, op-amp i_n and e_n * 2 pi f Cin)."""
    c_in = C_DIODE_F + OPA_CCM_F
    i2 = (4 * K_B * T_K / RF_OHM + 4 * K_B * T_K / RSH_OHM + 2 * Q_E * (I_DARK_A + i_bg_a) + IN_A_RT_HZ ** 2
          + EN_V_RT_HZ ** 2 * ((1 / RF_OHM) ** 2 + (2 * math.pi * f_hz * c_in) ** 2))
    return math.sqrt(i2)


def i_sum_a(d_m, lens_d_m=LENS_D_M, rho=RHO):
    """Total photocurrent of the 4 sectors from the target at distance d_m, A (incl. the atmosphere)."""
    t2 = 10 ** (-2 * ATM_DB_KM * d_m / 1000 / 10)
    return RESP_A_W * LASER_W * rho * ETA * lens_d_m ** 2 / (4 * d_m ** 2) * t2


def modulated_range_m(lens_d_m, rho, b_hz, f_mod=5e3, snr=10.0, i_bg_a=0.0):
    """Range at which a square-modulated laser gives SNR = snr per quadrant after synchronous detection
    with bandwidth b_hz (first harmonic: 0.45 * S * P_quadrant), as in the board review."""
    n = input_noise_a_rt_hz(f_mod, i_bg_a) * math.sqrt(b_hz)
    lo, hi = 1.0, 1e5
    for _ in range(100):
        mid = math.sqrt(lo * hi)
        sig = (math.sqrt(2) / math.pi) * i_sum_a(mid, lens_d_m, rho) / 4
        lo, hi = (mid, hi) if sig / n > snr else (lo, mid)
    return lo


def sample_noise_v(i_tot_a=0.0):
    """RMS noise of one ADC sample (before averaging): TIA noise after the THS4551 + AD7380 own noise.
    Comparing it with 1 LSB shows whether averaging removes quantisation (dithering)."""
    return math.sqrt(tia_noise_at_adc_v(i_tot_a) ** 2 + ADC_NOISE_V ** 2)


def measure(x0_mm, y0_mm, i_sum_a, i_bg_a, rng, sigma_mm=SPOT_SIGMA_MM, n=N_MC):
    """n measurements of X, Y and the sum (A) for a spot centred at (x0, y0), with chain noise.
    The TIA output is clipped at VOUT_MIN_V (saturation), the ADC at +-ADC_RANGE_V.
    The TIA noise is generated as a first-order process that matches both the rms of one sample and of
    the 200-sample average (tia_noise_ar1); the AD7380 own noise is white.
    Returns X, Y, sum, saturated (whether any channel hit a limit)."""
    fr = fractions(x0_mm, y0_mm, sigma_mm)
    meas, sat = {}, False
    for k, frac in fr.items():
        i = i_sum_a * frac
        i_tot = i + i_bg_a + I_DARK_A
        v = VREF_V - RF_OHM * i_tot
        sat |= bool(v <= VOUT_MIN_V)
        v_d = DRV_GAIN * (VREF_V - max(v, VOUT_MIN_V))                 # AD7380 input, V
        # each of the N_AVG samples separately: correlated TIA noise + white ADC noise, quantisation,
        # then averaging.
        sig_t, a = tia_noise_ar1(i_tot)
        w = rng.normal(0.0, sig_t * math.sqrt(1 - a * a), (n, N_AVG))
        w[:, 0] = rng.normal(0.0, sig_t, n)                           # stationary start
        tia = lfilter([1.0], [1.0, -a], w, axis=1)
        v_s = v_d + tia + rng.normal(0.0, ADC_NOISE_V, (n, N_AVG))
        v_s = np.clip(v_s, -ADC_RANGE_V, ADC_RANGE_V - LSB_V)
        v_n = (np.round(v_s / LSB_V) * LSB_V).mean(axis=1)
        meas[k] = v_n / (DRV_GAIN * RF_OHM) - i_bg_a - I_DARK_A        # back to current, background subtracted
    s = meas["A"] + meas["B"] + meas["C"] + meas["D"]
    s_safe = np.where(np.abs(s) < 1e-15, 1e-15, s)
    return (meas["B"] - meas["D"]) / s_safe, (meas["C"] - meas["A"]) / s_safe, s, sat


def measure_center(i_sum_a, i_bg_a, rng, sigma_mm=SPOT_SIGMA_MM):
    """N_MC measurements of X, Y with the spot at the centre, with chain noise."""
    X, Y, _, _ = measure(0.0, 0.0, i_sum_a, i_bg_a, rng, sigma_mm)
    return X, Y


def resolution_deg(d_m, i_bg_a, rng):
    """RMS angle error on one axis, degrees, at the centre of the S-curve."""
    X, _ = measure_center(i_sum_a(d_m), i_bg_a, rng)
    err_mm = np.std(X) / slope_per_mm(SPOT_SIGMA_MM)
    return math.degrees(math.atan(err_mm / F_MM))


def d_saturation_m(i_bg_a):
    """Distance below which a TIA channel saturates when the whole spot is in one sector
    (this happens during acquisition and at the edge of the S-curve)."""
    i_room = I_FS_A - i_bg_a - I_DARK_A
    return math.sqrt(I_SUM_1M_A / i_room) if i_room > 0 else float("inf")


def saturation_check(d_m, i_bg_a, rng, sigma_mm=SPOT_SIGMA_MM):
    """What the chain sees at distance d with the spot offset by 0.05 mm (inside the linear zone):
    returns (X without saturation, measured X, saturated?)."""
    x0 = 0.05
    X_true, _ = xy_ideal(x0, 0.0, sigma_mm)
    X, _, _, sat = measure(x0, 0.0, i_sum_a(d_m), i_bg_a, rng, sigma_mm, n=200)
    return X_true, float(np.mean(X)), sat


# ===================== trk_link.h packet =====================
def crc16_ccitt_false(data):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), same as in trk_link.h."""
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


assert crc16_ccitt_false(b"123456789") == 0x29B1   # standard test vector


def trk_packet(seq, dx_deg, dy_deg, conf=255, age_us=0, size_px=0, ntgt=1):
    """18-byte packet as in trk_link.h. FINE: units of 0.001 deg.
    Note: in the packet dx + is right, dy + is DOWN in the image (up is negative)."""
    dx = int(round(dx_deg * 1000.0))
    dy = int(round(dy_deg * 1000.0))
    if not (-32768 <= dx <= 32767 and -32768 <= dy <= 32767):
        raise ValueError("angle does not fit in int16 at 0.001 deg (more than +-32.7 deg)")
    body = struct.pack("<HBBIhhBB", seq & 0xFFFF, 0x01 | 0x02, conf, age_us, dx, dy, size_px, ntgt)
    return b"\xAA\x55" + body + struct.pack("<H", crc16_ccitt_false(body))


# ===================== Plots =====================
def scurve_table(sigma_mm, span_mm=1.0, n=101):
    """Noise-free S-curve along the X axis: offsets x in [-span, span], mm, and X(x)."""
    x = np.linspace(-span_mm, span_mm, n)
    X = np.array([xy_ideal(v, 0.0, sigma_mm)[0] for v in x])
    return x, X


def sum_table(sigma_mm, span_mm=1.5, n=151):
    """Fraction of light on the detector vs offset along X: x, mm, and sum / full sum."""
    x = np.linspace(-span_mm, span_mm, n)
    return x, np.array([sum_fraction(v, 0.0, sigma_mm) for v in x])


def linear_zone_mm(x, X, slope):
    """Largest |x| up to which the deviation from a straight line is < 5 %."""
    lin = np.abs(X - slope * x) <= 0.05 * np.maximum(np.abs(slope * x), 1e-12)
    pos = (x > 1e-9)                              # skip x = 0 (X is ~1e-13 there, not exactly 0)
    bad = pos & ~lin
    lim = x[bad].min() if np.any(bad) else x.max()
    return float(x[pos & (x < lim)].max()) if np.any(pos & (x < lim)) else 0.0


def fov_mm(sigma_mm, level=0.5):
    """Half field of view of the photodiode: offset at which only `level` of the light hits the detector."""
    x, S = sum_table(sigma_mm, span_mm=1.5, n=301)
    pos = x >= 0
    return float(np.interp(level, S[pos][::-1], x[pos][::-1]))


def plot_scurve():
    """Plot S-curves and light sums for three spot sizes into out/sensor/scurve.png.
    Returns a list of (sigma, slope, linear zone) for the console table."""
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(7, 6.5), sharex=True,
                                  gridspec_kw={"height_ratios": [2, 1]})
    rows = []
    for sig in (0.05, SPOT_SIGMA_MM, 0.15):
        x, X = scurve_table(sig, span_mm=1.4, n=141)
        sl = slope_per_mm(sig)
        lz = linear_zone_mm(x, X, sl)
        ax.plot(mm_to_deg(x), X, label=f"sigma = {sig:.3f} mm, linear zone +-{mm_to_deg(lz):.2f} deg")
        xs, S = sum_table(sig)
        ax2.plot(mm_to_deg(xs), S)
        rows.append((sig, sl, lz))
    fv = mm_to_deg(fov_mm(SPOT_SIGMA_MM))
    for a in (ax, ax2):
        a.axvspan(-90, -fv, color="gray", alpha=0.15); a.axvspan(fv, 90, color="gray", alpha=0.15)
        a.axvline(0, color="gray", lw=0.5); a.grid(alpha=0.3)
    ax.axhline(0, color="gray", lw=0.5)
    ax.set_xlim(mm_to_deg(-1.5), mm_to_deg(1.5))
    ax.set_ylabel("X = (B-D)/sum")
    ax.set_title(f"S-curve of the XL-M30-8017-TO5 quadrant (active area D{2 * ACTIVE_R_MM:g} mm)")
    ax.legend(fontsize=8)
    ax2.set_ylabel("sum / full sum")
    ax2.set_xlabel(f"target offset from centre, deg (f = {F_MM:g} mm); grey: spot off the detector (sum < 50 %)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT_DIR, "scurve.png"), dpi=150); plt.close(fig)
    return rows


def plot_resolution():
    """Plot angular resolution (noise rms) vs distance, day and night, into out/sensor/resolution.png.
    Returns (distances, day errors, night errors)."""
    rng = np.random.default_rng(SEED)
    d = np.logspace(math.log10(3), math.log10(3000), 25)
    day = np.array([resolution_deg(x, I_BG_DAY_A, rng) for x in d])
    night = np.array([resolution_deg(x, I_BG_NIGHT_A, rng) for x in d])
    d_sat = d_saturation_m(I_BG_DAY_A)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    ax.axvspan(d[0], d_sat, color="tab:red", alpha=0.12,
               label=f"closer than {d_sat:.1f} m: TIA channel saturates when the spot is in one sector")
    ax.loglog(d, day, "o-", label="day")
    ax.loglog(d, night, "s-", label="night")
    ax.axhline(CAMERA_PIXEL_DEG, color="r", ls="--", lw=0.8, label="1 camera pixel (0.025 deg)")
    ax.axhline(0.001, color="gray", ls=":", lw=0.8, label="1 packet unit (0.001 deg)")
    ax.set_xlabel("distance to target, m (500 mW laser, diffuse target rho = 0.2, lens D 25 mm: ASSUMED)")
    ax.set_ylabel("angle error rms (noise), deg")
    ax.set_title(f"Resolution without laser modulation (5 kHz output), TIA HS {RF_OHM / 1e6:g} MOhm")
    ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(OUT_DIR, "resolution.png"), dpi=150); plt.close(fig)
    return d, day, night


def dist_where_below(d, res, limit):
    """Last distance at which the error is still below limit."""
    ok = np.where(res <= limit)[0]
    return float(d[ok.max()]) if len(ok) else 0.0


def main():
    """Run the whole model: print the chain summary, S-curve, resolution, saturation and an
    example packet; save the plots."""
    os.makedirs(OUT_DIR, exist_ok=True)
    sn, st = sample_noise_v(), tia_noise_at_adc_v()
    used = DRV_GAIN * (VREF_V - VOUT_MIN_V)         # ADC input swing actually used, V
    if sn >= 0.5 * LSB_V:
        dither = "noise >= 0.5 LSB: it dithers the quantisation, averaging reduces both"
    else:
        dither = "noise < 0.5 LSB: averaging does NOT remove the quantisation"

    print("=" * 72)
    print(" SIGNAL CHAIN:  photodiode XL-M30-8017-TO5 -> OPA4350 TIA -> THS4551 -> AD7380-4")
    print("=" * 72)
    print(" TIA")
    print(f"   Rf / Cf / Cd          {RF_OHM / 1e3:.0f} kOhm / {CF_F * 1e12:.1f} pF / {C_DIODE_F * 1e12:.0f} pF")
    print(f"   bandwidth (-3 dB)     {tia_bandwidth_hz() / 1e3:.1f} kHz")
    print(f"   output swing          {VREF_V:.1f} V (dark) -> {VOUT_MIN_V:.1f} V (saturation)")
    print(f"   channel full scale    {I_FS_A * 1e9:.0f} nA")
    print(" SIGNAL (ASSUMED: 500 mW laser, diffuse target, lens D 25 mm)")
    print(f"   total photocurrent    {I_SUM_1M_A * 1e6:.1f} uA at 1 m, falls as 1/d^2")
    print(f"   daylight background   {I_BG_DAY_A * 1e9:.0f} nA per sector ({FILTER_NM:g} nm filter)")
    print(" ADC DRIVER (THS4551)")
    print(f"   gain / pole           {DRV_GAIN:.3f} / {DRV_FC_HZ / 1e3:.0f} kHz   (Vdiff = {DRV_GAIN:.3f} * I * Rf)")
    print(" ADC (AD7380-4)")
    print(f"   range / resolution    +-{ADC_RANGE_V:g} V differential / {ADC_BITS} bit")
    print(f"   1 LSB                 {LSB_V * 1e6:.1f} uV")
    print(f"   signal uses           {used / (2 * ADC_RANGE_V) * 100:.0f} % of the range ({used / LSB_V:.0f} codes)")
    print(f"   sampling              {FS_HZ / 1e3:.0f} kHz per channel (max {ADC_FS_HZ_MAX / 1e6:.0f} MHz)")
    print(f"   averaging             {N_AVG} samples -> output {FS_HZ / N_AVG / 1e3:.1f} kHz")
    print(" NOISE PER SAMPLE (before averaging)")
    print(f"   AD7380 own noise      {ADC_NOISE_V * 1e6:6.1f} uV rms   (ASSUMED)")
    print(f"   TIA after THS4551     {st * 1e6:6.1f} uV rms")
    print(f"   total                 {sn * 1e6:6.1f} uV rms = {sn / LSB_V:.2f} LSB")
    print(f"   after 200-sample avg  {tia_noise_window_v() / LSB_V:6.2f} LSB (TIA)")
    print(f"   -> {dither}")
    print("   -> the TIA noise dominates (op-amp voltage noise times Cd / Cf at high frequency)")
    print("=" * 72)

    line = "=" * 72

    print("\n" + line)
    print(f" S-CURVE (noise-free), lens f = {F_MM:g} mm")
    print(line)
    print(f"   {'spot sigma':>10s}  {'slope':>9s}  {'linear zone':>20s}  {'field of view':>14s}")
    print(f"   {'mm':>10s}  {'1/mm':>9s}  {'mm / deg':>20s}  {'(sum>50%), deg':>14s}")
    for sig, sl, lz in plot_scurve():
        print(f"   {sig:10.3f}  {sl:9.2f}  {'+-%.2f / +-%.2f' % (lz, mm_to_deg(lz)):>20s}"
              f"  {'+-%.2f' % mm_to_deg(fov_mm(sig)):>14s}")

    print("\n" + line)
    print(f" LENS CHOICE (spot sigma = {SPOT_SIGMA_MM:.3f} mm)")
    print(line)
    x, X = scurve_table(SPOT_SIGMA_MM)
    lz = linear_zone_mm(x, X, slope_per_mm(SPOT_SIGMA_MM))
    fv = fov_mm(SPOT_SIGMA_MM)
    print(f"   {'f, mm':>6s}  {'linear zone, deg':>17s}  {'field of view, deg':>19s}  {'1 mm on detector':>17s}")
    for f in F_OPTIONS:
        print(f"   {f:6.0f}  {'+-%.2f' % mm_to_deg(lz, f):>17s}  {'+-%.2f' % mm_to_deg(fv, f):>19s}"
              f"  {'%.2f deg' % mm_to_deg(1.0, f):>17s}")

    d, day, night = plot_resolution()
    print("\n" + line)
    print(" RESOLUTION (noise rms, one axis, spot at the centre)")
    print(line)
    print(f"   {'distance, m':>11s}  {'day, deg':>10s}  {'night, deg':>10s}")
    for i in (0, 6, 12, 18, 24):
        print(f"   {d[i]:11.1f}  {day[i]:10.5f}  {night[i]:10.5f}")
    print(f"   -> better than 1 camera pixel ({CAMERA_PIXEL_DEG} deg) up to "
          f"{dist_where_below(d, day, CAMERA_PIXEL_DEG):.0f} m (day), "
          f"{dist_where_below(d, night, CAMERA_PIXEL_DEG):.0f} m (night)")
    print("      (target power is ASSUMED; without laser modulation, 5 kHz output)")

    print("\n" + line)
    print(" WITH LASER MODULATION (5 kHz square wave, synchronous detection, SNR = 10 per sector)")
    print(line)
    print(f"   input noise at 5 kHz  {input_noise_a_rt_hz(5e3) * 1e15:.0f} fA/sqrt(Hz) night, "
          f"{input_noise_a_rt_hz(5e3, 8e-9) * 1e15:.0f} fA/sqrt(Hz) day (8 nA background)")
    print(f"   {'lens':>8s}  {'rho':>16s}  {'B = 1 Hz':>16s}  {'B = 10 Hz':>16s}  {'B = 100 Hz':>16s}   km, night")
    for dl in (0.025, 0.05, 0.1):
        cells = ["/".join(f"{modulated_range_m(dl, r, b) / 1000:.1f}" for r in (0.05, 0.2, 0.5)) for b in (1, 10, 100)]
        print(f"   {'D%.0f mm' % (dl * 1e3):>8s}  {'0.05 / 0.2 / 0.5':>16s}  {cells[0]:>16s}  {cells[1]:>16s}  {cells[2]:>16s}")
    print("   (D50 and D100 rows are the same case as the table of the board review)")

    print("\n" + line)
    print(f" TIA SATURATION (channel full scale {I_FS_A * 1e9:.0f} nA)")
    print(line)
    d_one = d_saturation_m(I_BG_DAY_A)
    d_ctr = math.sqrt(I_SUM_1M_A * fractions(0, 0, SPOT_SIGMA_MM)['B'] / (I_FS_A - I_BG_DAY_A - I_DARK_A))
    print(f"   whole spot in one sector        saturates closer than {d_one:.2f} m (day)")
    print(f"   spot at centre (1/4 per sector) saturates closer than {d_ctr:.2f} m")
    print(f"\n   check with spot offset 0.05 mm:")
    print(f"   {'distance, m':>11s}  {'X expected':>10s}  {'X measured':>10s}")
    rng = np.random.default_rng(SEED)
    for dd in (3.0, 6.0, 10.0, 20.0):
        Xt, Xm, sat = saturation_check(dd, I_BG_DAY_A, rng)
        print(f"   {dd:11.1f}  {Xt:10.3f}  {Xm:10.3f}{'   <- SATURATION' if sat else ''}")

    # example: X -> angle via the calibration S-curve
    xc = np.linspace(-0.3, 0.3, 61)
    Xc = np.array([xy_ideal(v, 0.0, SPOT_SIGMA_MM)[0] for v in xc])
    ang = float(np.interp(0.5, Xc, mm_to_deg(xc)))
    pkt = trk_packet(seq=1, dx_deg=ang, dy_deg=-0.045)
    print("\n" + line)
    print(" EXAMPLE trk_link.h PACKET (FINE, 0.001 deg units)")
    print(line)
    print(f"   X = 0.5  ->  angle {ang:.3f} deg")
    print(f"   packet: {pkt.hex(' ')}")

    print("\n" + line)
    print(" PLOTS")
    print(line)
    print("   simulation/out/sensor/scurve.png")
    print("   simulation/out/sensor/resolution.png")


if __name__ == "__main__":
    main()
