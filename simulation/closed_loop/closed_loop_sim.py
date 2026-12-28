"""
Closed-loop pointing simulation (one axis): stage 1 (camera) vs stage 2 (quadrant photodiode).

What is modelled (all in degrees and seconds):
-------------------------------------------------------------------------------------------------
  TARGET      moves as  th = A (1 - cos(w t)):  starts at rest, reaches peak velocity v_max
              and peak acceleration a_max (A = v^2/a, w = a/v).
              "Worst-case" trajectory: 180 deg/s and 300 deg/s^2 (project requirements).
-------------------------------------------------------------------------------------------------
  AXIS        motor in velocity mode: first-order lag T_MOTOR, velocity and acceleration limits.
-------------------------------------------------------------------------------------------------
  CAMERA      30 fps, 55 ms latency until the packet arrives, pixel 0.025 deg, noise 0.3 px,
              field of view +-8 deg (target outside the FOV = no measurement).
-------------------------------------------------------------------------------------------------
  PHOTODIODE  a measurement every 0.2 ms (5 kHz), 0.1 ms latency, noise and S-curve taken from
              simulation/sensor/quad_sensor_model.py. Valid only while the target is inside the S-curve range
              (|X| < 0.97) and the spot is on the detector (sum > 50 % of full); otherwise the \
              camera is in control.
              X is converted to an angle with the CALIBRATION S-curve (spot sigma = 0.075 mm); the
              real spot can differ (focus, distance): the "spot +30 %" variant shows the effect.
-------------------------------------------------------------------------------------------------
  CONTROLLER  alpha-beta filter, velocity = ff + KP * (target - angle), 1 kHz; gains tuned here.
              The "firmware" variant follows firmware/stellar (track.c) instead: position-velocity
              mode of the big motor and release of a too fast target.
-------------------------------------------------------------------------------------------------

This is a ONE-axis model: it shows how much the camera latency degrades accuracy and what the
photodiode adds. Motor parameters and target power are ASSUMED (marked below).

Run:     python simulation/closed_loop/closed_loop_sim.py
Output:  simulation/out/closed_loop/closed_loop.png and a table in the console.
"""
import math
import os
import sys
from collections import deque

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # simulation/
sys.path.insert(0, os.path.join(SIM, "sensor"))
import quad_sensor_model as qs   # noqa: E402

# PARAMETERS
DT = 1e-4                    # simulation step, s
T_END = 8.0                  # duration, s (two periods of the worst-case trajectory)

# AXIS (ASSUMPTION: refine from motor measurements)
T_MOTOR = 0.030 #EDIT        # motor time constant, s (track.c: TRK_LEAD_S = 0.030)
CMD_DELAY_S = 0.002 #EDIT    # command delay (CAN 1 Mbit/s + processing in the driver), s
V_MAX = 300.0                # motor velocity limit, deg/s
A_MAX = 1500.0               # motor acceleration limit, deg/s^2
V_CMD_MAX = 250.0            # velocity command limit of the tuned variants, deg/s

# CONTROLLER (as in track.c)
CTRL_HZ = 1000.0
ALPHA1, BETA1 = 0.7, 0.3     # alpha-beta for the 30 fps camera in the tuned variants
KP2 = 40.0                   # 1/s, photodiode loop (ASSUMPTION: tuned in simulation)
KP1_TUNED = 20.0             # 1/s, tuned camera gain (firmware uses FW_KP)
LEAD_TUNED = 0.0             # in velocity mode position integrates velocity: at constant velocity
                        # there is no lag, so a 30 ms look-ahead just adds an offset of v * 0.03 s
THETA2 = 0.98                # alpha-beta smoothing for 5 kHz:
                             # alpha = 1 - theta^2, beta = (1 - theta)^2

# FINAL FIRMWARE (firmware/stellar: track.h, track.c, main.c), variant "firmware"
FW_KP = 2.2                  # TRK_ROLL_KP, 1/s
FW_VMAX = math.degrees(1.5)  # TRK_ROLL_VMAX, rad/s -> deg/s (limit of the velocity setpoint)
FW_ALPHA, FW_BETA = 0.6, 0.15            # TRK_ALPHA / TRK_BETA
FW_LEAD_S = 0.030            # TRK_LEAD_S
FW_GATE_DEG = 6.0            # outlier gate of the camera filter
FW_LOST_S = 0.3              # TRK_LOST_MS: no target longer -> hold the last point
FW_FAST_DEG_S = math.degrees(2.5)        # TRK_FAST_RAD_S: faster target ...
FW_FAST_S = 0.3                          # ... for TRK_FAST_MS -> the firmware releases it
FW_POS_KP = 20.0             # ASSUMPTION: gain of the GL60 internal position loop, 1/s (ROLL_MODE 1)

# CAMERA
CAM_HZ = 30.0
CAM_LAT_S = 0.055 + 18 * 10 / 115200.0   # 55 ms + packet transfer over UART at 115200
CAM_PIXEL_DEG = 0.025
CAM_NOISE_PX = 0.3
CAM_HALF_FOV_DEG = 8.0       # 640 pixels x 0.025 deg = 16 deg

# PHOTODIODE
PD_HZ = 5000.0
PD_LAT_S = 1e-4
PD_RANGE_X = 0.97       # above this |X| the S-curve is saturated (no measurement)
PD_SUM_MIN = 0.5        # sum threshold (fraction of full): below it the spot is off the detector
SIGMA_CAL_MM = qs.SPOT_SIGMA_MM          # spot size used for the calibration S-curve
SIGMA_OFF_MM = 1.3 * qs.SPOT_SIGMA_MM    # real spot in the "defocus" variant: 30 % larger
D_M = 50.0                   # target distance, m (target power is ASSUMED, 
                             # see quad_sensor_model.py)

TARGET_TOL_DEG = 0.25        # smallest target from the requirements: 0.25 deg in size
SEED = 3
OUT_DIR = os.path.join(SIM, "out", "closed_loop")


# ALPHA-BETA FILTER (mirror of ab_filter.h)
class AB:
    """Alpha-beta tracking filter: estimates target angle and angular velocity from noisy,
    infrequent measurements (mirror of ab_filter.h in the Stellar firmware).

    Each measurement is applied at its CAPTURE time, not its arrival time; predict() then
    extrapolates the state to "now", which partly compensates the sensor latency.

    State:
        th    estimated angle at time t, deg
        om    estimated angular velocity, deg/s
        t     time of the last accepted measurement, s
        init  False until the first measurement
        outl  number of consecutive rejected outliers
    """

    def __init__(self, alpha, beta, gate_deg, min_dt, max_vel=250.0, lost_s=0.8):
        """
        Args:
            alpha:    position gain (0..1): share of the prediction error applied to the angle.
            beta:     velocity gain (0..1): how strongly the error corrects the velocity.
            gate_deg: outlier gate, deg: larger prediction errors are treated as outliers.
            min_dt:   minimum time step, s: a measurement not newer than this updates position only.
            max_vel:  velocity estimate limit, deg/s.
            lost_s:   if no measurement for longer than this, s, the filter restarts.
        """
        self.alpha, self.beta, self.gate = alpha, beta, gate_deg
        self.min_dt, self.max_vel, self.lost = min_dt, max_vel, lost_s
        self.th = self.om = self.t = 0.0
        self.init = False
        self.outl = 0

    def update(self, t, z):
        """Apply measurement z (deg) captured at time t (s).

        Predict where the target should be, take the error r = z - pred, then correct:
            th = pred + alpha * r,   om = om + beta * r / dt.
        Restarts on the first measurement or after lost_s without data. Errors larger than the
        gate are ignored; after 3 outliers in a row the filter restarts at z (the target jumped).
        """
        if not self.init or (t - self.t) > self.lost:
            self.th, self.om, self.t, self.init, self.outl = z, 0.0, t, True, 0
            return
        dt = t - self.t
        pred = self.th + self.om * dt
        r = z - pred
        if dt <= self.min_dt:   # measurement not newer than the state: update position only
            if -self.gate < r < self.gate:
                self.th += self.alpha * r
            return
        if abs(r) > self.gate:
            self.outl += 1
            if self.outl < 3:
                return
            self.th, self.om, self.t, self.outl = z, 0.0, t, 0
            return
        self.outl = 0
        self.th = pred + self.alpha * r
        self.om = max(-self.max_vel, min(self.max_vel, self.om + self.beta * r / dt))
        self.t = t

    def valid(self, now, max_age):
        """True if the filter is initialised and its last measurement is younger than max_age, s."""
        return self.init and (now - self.t) < max_age

    def predict(self, t):
        """Extrapolated target angle at time t, deg: th + om * (t - time of last measurement)."""
        return self.th + self.om * (t - self.t)


# PHOTODIODE SENSOR: S-curve and noise
class Photodiode:
    """Fast model of the quadrant photodiode channel (one axis) for the closed-loop simulation.

    Instead of simulating the whole sensor chain at every step (too slow), it uses tables
    pre-computed with quad_sensor_model.py:
      - the REAL S-curve X(x) and the light sum S(x) for the actual spot size;
      - the CALIBRATION S-curve (inverted: X -> angle), i.e. what the FPGA / Stellar knows;
      - the noise of X at the given distance (std of X from the full noise model).
    If the real and calibration spot sizes differ, the measured angle is biased: that is how
    the "defocus" variant is modelled.
    """

    def __init__(self, d_m, rng, sigma_true_mm=SIGMA_CAL_MM, sigma_cal_mm=SIGMA_CAL_MM):
        """
        Args:
            d_m:           target distance, m (sets the signal level and therefore the noise).
            rng:           numpy random generator.
            sigma_true_mm: real spot sigma on the detector, mm.
            sigma_cal_mm:  spot sigma used for the calibration S-curve, mm.
        """
        # real spot: S-curve and sum (including the edge of the 2 mm active area)
        x, X = qs.scurve_table(sigma_true_mm, span_mm=1.5, n=301)
        _, S = qs.sum_table(sigma_true_mm, span_mm=1.5, n=301)
        self.x_tab, self.X_tab, self.S_tab = x, np.nan_to_num(X), S / S.max()
        # calibration S-curve (what the FPGA / Stellar knows): X -> angle
        xc, Xc = qs.scurve_table(sigma_cal_mm, span_mm=1.5, n=301)
        ok = np.abs(np.nan_to_num(Xc, nan=9.0)) < PD_RANGE_X
        self.X_ok = Xc[ok]
        self.ang_ok = qs.mm_to_deg(xc[ok])
        Xm, _ = qs.measure_center(qs.i_sum_a(d_m), qs.I_BG_DAY_A, rng, sigma_true_mm)
        self.sigma_x = float(np.std(Xm))
        self.rng = rng

    def measure(self, e_deg):
        """Measure the pointing error e_deg (deg) as the photodiode would see it.

        1. Angle -> spot offset on the detector: x = f * tan(e).
        2. Light sum S at that offset; if S < PD_SUM_MIN the spot is off the detector -> None.
        3. X from the real S-curve plus noise; noise grows as 1/S (less light, noisier X).
        4. If |X| >= PD_RANGE_X the S-curve is flat (saturated) -> None.
        5. X -> angle through the calibration S-curve.

        Returns the measured error in deg, or None (no valid measurement: the camera takes over).
        """
        x_mm = qs.F_MM * math.tan(math.radians(e_deg))
        S = float(np.interp(x_mm, self.x_tab, self.S_tab, left=0.0, right=0.0))
        if S < PD_SUM_MIN:
            return None
        X = float(np.interp(x_mm, self.x_tab, self.X_tab)) + self.rng.normal(0.0, self.sigma_x / S)
        if abs(X) >= PD_RANGE_X:
            return None
        return float(np.interp(X, self.X_ok, self.ang_ok))


# SIMULATION
def target_profile(v_max, a_max, n):
    """Target angle th(t) = A (1 - cos(w t)) on the simulation grid (n + 1 points, step DT).

    The target starts at rest; its peak velocity is v_max and peak acceleration a_max
    (A = v_max^2 / a_max, w = a_max / v_max).

    Args:
        v_max: peak target velocity, deg/s.
        a_max: peak target acceleration, deg/s^2.
        n:     number of simulation steps.
    Returns:
        numpy array of target angles, deg.
    """
    w = a_max / v_max
    amp = v_max ** 2 / a_max
    t = np.arange(n + 1) * DT
    return amp * (1.0 - np.cos(w * t))


def run(v_max, a_max, use_pd, rng, kp1=KP1_TUNED, lead1=LEAD_TUNED, kp2=KP2, lead2=0.0, sigma_true=SIGMA_CAL_MM,
        fw=None):
    """Simulate one axis tracking the target for T_END seconds with step DT.

    Every step: the camera (30 fps) and the photodiode (5 kHz) take measurements that reach their
    alpha-beta filters after their latency; the 1 kHz controller picks the photodiode filter if it
    has fresh data (< 20 ms), otherwise the camera filter, and computes the velocity command
    v = om + kp * (predicted target - axis angle); the command reaches the motor after
    CMD_DELAY_S; the motor follows it with a first-order lag and velocity/acceleration limits.

    Args:
        v_max, a_max: target trajectory (see target_profile), deg/s and deg/s^2.
        use_pd:       True = stage 2 (camera + photodiode), False = stage 1 (camera only).
        rng:          numpy random generator (sensor noise).
        kp1, lead1:   camera loop gain, 1/s, and look-ahead, s.
        kp2, lead2:   photodiode loop gain, 1/s, and look-ahead, s.
        sigma_true:   real spot sigma on the photodiode, mm (calibration uses SIGMA_CAL_MM).
        fw:           None, or a dict for the final firmware (camera only): its filter, KP, limits and the
                      position-velocity mode of the big motor. Key "pos_kp" is read, "released" (s) is
                      written if the firmware drops the target; the simulation stops there.
    Returns:
        (t, err, used_pd, th_t): time, s; pointing error target - axis, deg;
        bool array "photodiode in control"; target angle, deg.
    """
    n = int(T_END / DT)
    th_t = target_profile(v_max, a_max, n)
    th_a = np.zeros(n + 1)
    v = 0.0

    def axis_at(t):
        """Axis angle at an arbitrary time t (linear interpolation), deg: the encoder history
        used to convert a relative measurement into an absolute target angle."""
        f = t / DT
        i = min(int(f), n - 1)
        w = f - i
        return th_a[i] + w * (th_a[i + 1] - th_a[i])

    if fw is None:
        f1 = AB(ALPHA1, BETA1, gate_deg=3.0, min_dt=0.0005)
    else:
        f1 = AB(FW_ALPHA, FW_BETA, gate_deg=FW_GATE_DEG, min_dt=0.0005, lost_s=3.0)   # TRK_GIVEUP_MS
    cmd_pos, fast_since = 0.0, None
    a2, b2 = 1 - THETA2 ** 2, (1 - THETA2) ** 2
    f2 = AB(a2, b2, gate_deg=0.5, min_dt=1e-6)
    pd = Photodiode(D_M, rng, sigma_true) if use_pd else None

    cam_q, pd_q = deque(), deque()
    next_cam = 0.0
    cam_period, pd_period, ctrl_period = 1 / CAM_HZ, 1 / PD_HZ, 1 / CTRL_HZ
    next_pd, next_ctrl = 0.0, 0.0
    v_cmd = v_applied = 0.0
    cmd_q = deque()
    used_pd = np.zeros(n + 1, dtype=bool)
    state_pd = False

    for k in range(n + 1):
        t = k * DT
        e_true = th_t[k] - th_a[k]

        if t >= next_cam:                                      # camera frame
            next_cam += cam_period
            if abs(e_true) < CAM_HALF_FOV_DEG:
                px = e_true / CAM_PIXEL_DEG + rng.normal(0.0, CAM_NOISE_PX)
                cam_q.append((t + CAM_LAT_S, t, round(px) * CAM_PIXEL_DEG))
        while cam_q and cam_q[0][0] <= t:
            _, tc, e_m = cam_q.popleft()
            f1.update(tc, axis_at(tc) + e_m)

        if pd is not None and t >= next_pd:                    # photodiode sample
            next_pd += pd_period
            e_m = pd.measure(e_true)
            if e_m is not None:
                pd_q.append((t + PD_LAT_S, t, e_m))
        while pd_q and pd_q[0][0] <= t:
            _, tc, e_m = pd_q.popleft()
            z2 = axis_at(tc) + e_m
            if not f2.valid(tc, 0.02): # photodiode acquisition: take velocity from the camera filter
                f2.th, f2.om, f2.t, f2.init, f2.outl = z2, (f1.om if f1.init else 0.0), tc, True, 0
            else:
                f2.update(tc, z2)

        if t >= next_ctrl:                                     # 1 kHz control loop
            next_ctrl += ctrl_period
            if pd is not None and f2.valid(t, 0.02):
                f, kp, lead, state_pd = f2, kp2, lead2, True
            else:
                f, kp, lead, state_pd = f1, kp1, lead1, False
            if fw is None:
                v_cmd = 0.0
                if f.init:
                    pr = f.predict(t + lead)
                    v_cmd = max(-V_CMD_MAX, min(V_CMD_MAX, f.om + kp * (pr - th_a[k])))
                cmd_q.append((t + CMD_DELAY_S, v_cmd))
            elif f1.init:                                      # track.c + main.c, ROLL_MODE 1
                if t - f1.t > FW_LOST_S:                       # TRK_LOST: hold the last point
                    out_vel = max(-FW_VMAX, min(FW_VMAX, FW_KP * (cmd_pos - th_a[k])))
                else:
                    if abs(f1.om) > FW_FAST_DEG_S:
                        fast_since = t if fast_since is None else fast_since
                        if t - fast_since > FW_FAST_S:
                            fw["released"] = t
                            return np.arange(k) * DT, (th_t - th_a)[:k], used_pd[:k], th_t[:k]
                    else:
                        fast_since = None
                    cmd_pos = f1.predict(t + FW_LEAD_S)
                    out_vel = max(-FW_VMAX, min(FW_VMAX, f1.om + FW_KP * (cmd_pos - th_a[k])))
                # roll_send_posvel(position, speed limit = |vel| * 1.5 + 0.3 rad/s)
                cmd_q.append((t + CMD_DELAY_S, (cmd_pos, abs(out_vel) * 1.5 + math.degrees(0.3))))
        used_pd[k] = state_pd
        while cmd_q and cmd_q[0][0] <= t:                      # command reaches the motor after a delay
            v_applied = cmd_q.popleft()[1]
        if fw is not None and isinstance(v_applied, tuple):    # internal position loop of the motor
            pos, vlim = v_applied
            v_set = max(-vlim, min(vlim, fw["pos_kp"] * (pos - th_a[k])))
        else:
            v_set = v_applied

        a = max(-A_MAX, min(A_MAX, (v_set - v) / T_MOTOR))  # motor: first-order lag + limits
        v = max(-V_MAX, min(V_MAX, v + a * DT))
        if k < n:
            th_a[k + 1] = th_a[k] + v * DT

    err = th_t - th_a
    return np.arange(n + 1) * DT, err, used_pd, th_t


def stats(err, t, skip=0.3):
    """RMS and maximum absolute error, deg, ignoring the first `skip` seconds (start-up)."""
    e = err[t >= skip]
    return float(np.sqrt(np.mean(e ** 2))), float(np.max(np.abs(e)))


def main():
    """Run all scenarios and variants, print the results table and save simulation/out/closed_loop/closed_loop.png."""
    os.makedirs(OUT_DIR, exist_ok=True)
    rng = np.random.default_rng(SEED)

    line = "=" * 72
    print(line)
    print(" CLOSED-LOOP SIMULATION (one axis)")
    print(line)
    print(" CAMERA")
    print(f"   latency / rate        {CAM_LAT_S * 1e3:.1f} ms / {CAM_HZ:.0f} fps")
    print(f"   pixel / field of view {CAM_PIXEL_DEG} deg / +-{CAM_HALF_FOV_DEG:g} deg")
    print(" PHOTODIODE")
    print(f"   latency / rate        {PD_LAT_S * 1e3:.1f} ms / {PD_HZ / 1e3:.0f} kHz")
    print(f"   target distance       {D_M:g} m (target power ASSUMED)")
    print(" MOTOR (ASSUMED)")
    print(f"   time constant         {T_MOTOR * 1e3:.0f} ms, command delay {CMD_DELAY_S * 1e3:.0f} ms")
    print(f"   limits                {V_MAX:g} deg/s, {A_MAX:g} deg/s^2 (command <= {V_CMD_MAX:g} deg/s)")
    print(" FIRMWARE (firmware/stellar, camera only)")
    print(f"   KP / alpha / beta     {FW_KP:g} / {FW_ALPHA:g} / {FW_BETA:g}, TRK_ROLL_VMAX {FW_VMAX:.0f} deg/s")
    print(f"   big motor             position-velocity mode, position loop {FW_POS_KP:g} 1/s (ASSUMED)")
    print(f"   releases the target   faster than {FW_FAST_DEG_S:.0f} deg/s for {FW_FAST_S * 1e3:.0f} ms")

    scenarios = [("WORST CASE: target 180 deg/s, 300 deg/s^2", 180.0, 300.0),
                 ("MODERATE: target 30 deg/s, 50 deg/s^2", 30.0, 50.0)]

    variants = [  # plot label, table label, photodiode?, firmware?, real spot size, colour
        ("stage 1: camera, final firmware", "1  camera, final firmware",
         False, True, SIGMA_CAL_MM, "tab:red"),
        ("stage 1: camera, tuned (KP=20, no look-ahead)", "1  camera, tuned (KP=20)",
         False, False, SIGMA_CAL_MM, "tab:orange"),
        ("stage 2: camera (tuned) + photodiode", "2  camera + photodiode",
         True, False, SIGMA_CAL_MM, "tab:blue"),
        ("stage 2, spot 30 % larger than calibrated", "2  + spot 30 % larger",
         True, False, SIGMA_OFF_MM, "tab:purple"),
    ]

    fig, axes = plt.subplots(len(scenarios), 1, figsize=(8.5, 7.5), sharex=True)

    for ax, (name, vm, am) in zip(axes, scenarios):
        print("\n" + line)
        print(f" {name}")
        print(line)
        print(f"   {'stage / variant':28s} {'rms, deg':>9s} {'max, deg':>9s} {'lost':>6s} {'PD ctrl':>8s}")
        for label, short, use_pd, is_fw, sig_true, color in variants:
            fw = {"pos_kp": FW_POS_KP} if is_fw else None
            t, err, used_pd, _ = run(vm, am, use_pd, rng, sigma_true=sig_true, fw=fw)
            rms, mx = stats(err, t)
            lost = 100.0 * np.mean(np.abs(err[t >= 0.3]) > CAM_HALF_FOV_DEG)
            pd_ctrl = f"{100.0 * np.mean(used_pd[t >= 0.3]):.0f} %" if use_pd else "-"
            ok = "   ok" if mx < TARGET_TOL_DEG else ""
            if fw and "released" in fw:
                ok = f"   releases the target at t = {fw['released']:.2f} s (numbers up to then)"
            print(f"   {short:28s} {rms:9.3f} {mx:9.3f} {lost:4.0f} % {pd_ctrl:>8s}{ok}")
            ax.semilogy(t[::20], np.maximum(np.abs(err[::20]), 1e-5), color=color, lw=0.9, label=label)
        ax.axhline(TARGET_TOL_DEG, color="k", ls="--", lw=0.8, label=f"target size {TARGET_TOL_DEG} deg")

        ax.set_ylabel("|pointing error|, deg")
        ax.set_title(name.lower())
        ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=8, loc="lower right")
    print("\n" + line)
    print(" FIRMWARE: SENSITIVITY TO THE ASSUMED POSITION LOOP OF THE MOTOR")
    print(line)
    for name, vm, am in scenarios:
        for pos_kp in (10.0, 20.0, 40.0):
            fw = {"pos_kp": pos_kp}
            t, err, _, _ = run(vm, am, False, np.random.default_rng(SEED), fw=fw)
            rms, mx = stats(err, t)
            note = f"released at {fw['released']:.2f} s" if "released" in fw else "tracked"
            print(f"   {vm:3.0f} deg/s, position loop {pos_kp:2.0f} 1/s   rms {rms:7.3f}  max {mx:7.3f}  {note}")
    print(f"   (lost = error beyond the camera FOV; PD ctrl = time the photodiode is in control;"
          f"\n    ok = max error below the {TARGET_TOL_DEG} deg target size)")

    axes[-1].set_xlabel("time, s")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "closed_loop.png"), dpi=150)

    a_w = scenarios[0][2]
    lag_v = a_w * (T_MOTOR + CMD_DELAY_S)
    print("\n" + line)
    print(" WHAT LIMITS STAGE 2")
    print(line)
    print(f"   motor velocity lag    a * (T + delay) = {lag_v:.1f} deg/s")
    print(f"   -> position error     lag / KP2 = {lag_v / KP2:.2f} deg  (KP2 = {KP2:g})")
    print("   -> with the photodiode the error is set by the motor and controller, not the sensor")
    print(f"   photodiode linear zone is +-{float(qs.mm_to_deg(0.04)):.2f} deg: a larger error means")
    print("   working on the bend of the S-curve")

    print("\n" + line)
    print(" PLOT")
    print(line)
    print("   simulation/out/closed_loop/closed_loop.png")


if __name__ == "__main__":
    main()
