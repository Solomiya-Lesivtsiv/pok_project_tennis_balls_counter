"""
Closed loop (stage 5) with the photodiode measured through the whole chain of stages 1-4:
spot -> TIA (OPA4350) -> THS4551 -> AD7380-4 (1 MSPS) -> FPGA processing of fpga_ad7380 (200 samples per window).

closed_loop_sim.py models the photodiode with a simple formula; here it is replaced by:
  - codes come from fpga_ad7380/adc7380.py: Vdiff = 0.866 * I * Rf, LSB 76.3 uV, TIA noise through the
    THS4551 pole (102 kHz, correlated between samples), AD7380 own noise (ASSUMED 56 uV rms);
  - the angle comes from fpga_ad7380/golden.py, the bit-exact copy of fpga_ad7380/rtl/quad_proc.v
    (POL = +1: I = sum(codes) - base), with N_AVG = 200;
  - latency 0.192 ms (fpga_ad7380 test: middle of the window -> end of the UART packet).
The controller, camera, motor and scenarios are those of closed_loop_sim.py.

Run:  python simulation/closed_loop/closed_loop_ad7380.py
Output: table in the console, simulation/out/closed_loop/closed_loop_ad7380.png
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import lfilter

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # simulation/
sys.path.insert(0, os.path.join(SIM, "sensor"))
sys.path.insert(0, os.path.join(SIM, "fpga_ad7380"))
import adc7380 as ad                # noqa: E402  (THS4551 + AD7380-4 noise model)
import closed_loop_sim as cl        # noqa: E402
import gen_vectors as gv            # noqa: E402  (LUT and FPGA parameters of stage 4)
import golden as golden7380         # noqa: E402  (bit-exact model of fpga_ad7380/rtl/quad_proc.v)
import quad_sensor_model as qs      # noqa: E402

LAT_AD7380_S = 192e-6
S_MIN_STAGE4 = gv.S_MIN       # fpga_ad7380 test threshold, chosen for a target at 15 m


def full_sum_codes_ad7380(d_m):
    """Expected FPGA sum S (AD7380 codes x 200) with the whole spot on the detector at distance d_m."""
    return ad.N_AVG * ad.ideal_code(qs.i_sum_a(d_m))


class Ad7380Photodiode:
    """Photodiode measured through TIA + THS4551 + AD7380-4 + FPGA (interface of cl.Photodiode).

    Every measure() call is one FPGA window of 200 conversions of 4 channels at 1 MSPS.
    The TIA noise after the THS4551 is an AR(1) process whose state is carried between windows,
    the IIR filter state of the FPGA is kept between calls, as in the hardware.
    """

    s_min = S_MIN_STAGE4
    _tables = {}             # (sigma, i_sum, i_bg) -> (x grid, fractions A..D, TIA noise per channel)

    @classmethod
    def tables(cls, sigma, i_sum, i_bg):
        """Fractions of light and TIA noise at the ADC (in LSB) of each channel vs spot offset x (y = 0).
        qs.fractions takes ~7 ms per call, so it is tabulated once (step 2 um) and interpolated."""
        key = (sigma, i_sum, i_bg)
        if key not in cls._tables:
            x = np.arange(-1.6, 1.6 + 1e-9, 0.002)
            fr = np.array([[qs.fractions(v, 0.0, sigma)[k] for k in "ABCD"] for v in x])
            sig = np.vectorize(ad.tia_noise_at_adc_v)(i_sum * fr + i_bg) / ad.LSB_V
            cls._tables[key] = (x, fr, sig)
        return cls._tables[key]

    def __init__(self, d_m, rng, sigma_true_mm=cl.SIGMA_CAL_MM, sigma_cal_mm=cl.SIGMA_CAL_MM):
        assert sigma_cal_mm == qs.SPOT_SIGMA_MM, "the FPGA LUT is built for SPOT_SIGMA_MM"
        self.rng, self.sigma = rng, sigma_true_mm
        self.i_sum = qs.i_sum_a(d_m)
        self.i_bg = qs.I_BG_DAY_A + qs.I_DARK_A
        lut, _ = gv.make_lut()
        self.base = [int(round(ad.N_AVG * ad.ideal_code(self.i_bg)))] * 4   # dark sum of 200 samples
        self.x_tab, self.fr_tab, self.sig_tab = self.tables(sigma_true_mm, self.i_sum, self.i_bg)
        self.proc = golden7380.QuadProc(lut, ad.N_AVG, self.s_min, gv.XSAT_Q15, gv.IIR_SHIFT, pol=1)
        self.a = qs.tia_noise_ar1(self.i_sum / 4 + self.i_bg)[1]   # same correlation as adc7380.codes
        self.state = np.zeros(4)
        self.n_target = self.n_calls = 0

    def measure(self, e_deg):
        """One FPGA window for pointing error e_deg (deg, along X): angle in deg, or None (no target)."""
        self.n_calls += 1
        x_mm = qs.F_MM * math.tan(math.radians(e_deg))
        n, a = ad.N_AVG, self.a
        cols = []
        for c in range(4):
            if abs(x_mm) < self.x_tab[-1]:
                fr = float(np.interp(x_mm, self.x_tab, self.fr_tab[:, c]))
                sig = float(np.interp(x_mm, self.x_tab, self.sig_tab[:, c]))
            else:                                       # spot outside the detector
                fr, sig = 0.0, ad.tia_noise_at_adc_v(self.i_bg) / ad.LSB_V
            w = self.rng.normal(0.0, sig * math.sqrt(1 - a * a), n)
            tia, zf = lfilter([1.0], [1.0, -a], w, zi=[a * self.state[c]])   # x[k] = a x[k-1] + w[k]
            self.state[c] = tia[-1]
            code = ad.ideal_code(self.i_sum * fr + self.i_bg) + tia + self.rng.normal(0.0, ad.ADC_NOISE_V / ad.LSB_V, n)
            cols.append(np.clip(np.round(code), -32768, 32767).astype(int))
        # golden.QuadProc only needs the per-channel sums: give it one "sample" per channel holding the
        # window sum and the base of a 1-sample window -> identical I = sum(codes) - base
        acc = tuple(int(col.sum()) for col in cols)
        r = self.proc.window([acc], self.base)
        if not r["target"]:
            return None
        self.n_target += 1
        return r["dx"] / 1000.0


def run_variant(vm, am, model, s_min, sigma_true, seed):
    """Stage 2 (camera + photodiode) with the photodiode as 'formula' (closed_loop_sim.py) or 'ad7380'."""
    rng = np.random.default_rng(seed)
    orig_pd, orig_lat = cl.Photodiode, cl.PD_LAT_S
    try:
        if model == "ad7380":
            Ad7380Photodiode.s_min = s_min
            cl.Photodiode, cl.PD_LAT_S = Ad7380Photodiode, LAT_AD7380_S
        t, err, used_pd, _ = cl.run(vm, am, True, rng, kp1=cl.KP1_TUNED, lead1=cl.LEAD_TUNED, sigma_true=sigma_true)
    finally:
        cl.Photodiode, cl.PD_LAT_S = orig_pd, orig_lat
    return t, err, used_pd


def main():
    line = "=" * 78
    full = full_sum_codes_ad7380(cl.D_M)
    s_min_50 = int(round(0.5 * full))
    print(line)
    print(" CLOSED LOOP WITH TIA + THS4551 + AD7380-4 + FPGA (fpga_ad7380)")
    print(line)
    print(f"   chain                 spot -> TIA -> THS4551 -> AD7380 (1 MSPS) -> golden.py (= quad_proc.v)")
    print(f"   window / latency      {ad.N_AVG} samples / {LAT_AD7380_S * 1e3:.3f} ms")
    print(f"   target distance       {cl.D_M:g} m")
    print(f"   FPGA sum, full spot   ~{full:.0f} (AD7380 codes x {ad.N_AVG})")
    print(f"   FPGA threshold S_MIN  {S_MIN_STAGE4} (stage 4, chosen for 15 m)  /  {s_min_50} (50 % of full at {cl.D_M:g} m)")

    scenarios = [("WORST CASE: target 180 deg/s, 300 deg/s^2", 180.0, 300.0),
                 ("MODERATE: target 30 deg/s, 50 deg/s^2", 30.0, 50.0)]
    variants = [  # table label, model, S_MIN, real spot, colour, plot label
        ("formula (closed_loop_sim.py)", "formula", None, cl.SIGMA_CAL_MM, "tab:blue",
         "photodiode as a formula (closed_loop_sim.py)"),
        (f"AD7380 + FPGA, S_MIN={S_MIN_STAGE4}", "ad7380", S_MIN_STAGE4, cl.SIGMA_CAL_MM, "tab:gray",
         f"AD7380 + FPGA, S_MIN = {S_MIN_STAGE4} (stage 4)"),
        (f"AD7380 + FPGA, S_MIN={s_min_50}", "ad7380", s_min_50, cl.SIGMA_CAL_MM, "tab:red",
         f"AD7380 + FPGA, S_MIN = {s_min_50} (set for {cl.D_M:g} m)"),
        ("formula, spot 30 % larger", "formula", None, cl.SIGMA_OFF_MM, "tab:purple", None),
        (f"AD7380 S_MIN={s_min_50}, spot+30%", "ad7380", s_min_50, cl.SIGMA_OFF_MM, "tab:olive", None),
    ]

    fig, axes = plt.subplots(len(scenarios), 1, figsize=(8.5, 7.0), sharex=True)
    for ax, (name, vm, am) in zip(axes, scenarios):
        print("\n" + line)
        print(f" {name}")
        print(line)
        print(f"   {'photodiode model':38s} {'rms, deg':>9s} {'max, deg':>9s} {'PD ctrl':>8s}")
        for label, model, s_min, sig, color, plot_label in variants:
            t, err, used_pd = run_variant(vm, am, model, s_min, sig, cl.SEED)
            rms, mx = cl.stats(err, t)
            pd_ctrl = 100.0 * np.mean(used_pd[t >= 0.3])
            ok = "   ok" if mx < cl.TARGET_TOL_DEG else ""
            print(f"   {label:38s} {rms:9.3f} {mx:9.3f} {pd_ctrl:6.0f} %{ok}", flush=True)
            if plot_label:
                ax.semilogy(t[::20], np.maximum(np.abs(err[::20]), 1e-5), color=color, lw=0.9, label=plot_label)
        ax.axhline(cl.TARGET_TOL_DEG, color="k", ls="--", lw=0.8, label=f"target size {cl.TARGET_TOL_DEG} deg")
        ax.set_ylabel("|pointing error|, deg")
        ax.set_title(name.lower())
        ax.grid(alpha=0.3, which="both")
        ax.legend(fontsize=8, loc="lower right")
    print("   (PD ctrl = time the photodiode is in control; ok = max error below the target size)")

    axes[-1].set_xlabel("time, s")
    fig.tight_layout()
    out = os.path.join(cl.OUT_DIR, "closed_loop_ad7380.png")
    os.makedirs(cl.OUT_DIR, exist_ok=True)
    fig.savefig(out, dpi=150)
    print("\n" + line)
    print(" PLOT")
    print(line)
    print("   simulation/out/closed_loop/closed_loop_ad7380.png")


if __name__ == "__main__":
    main()
