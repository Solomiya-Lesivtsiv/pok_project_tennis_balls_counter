"""Animated video of the FPGA + AD7380 Icarus simulation (from build/tb.vcd).
Part 1: one ADC conversion, slowed down. Part 2: the whole 10 ms run.

First run the simulation with the VCD dump:
    powershell -File simulation/fpga_ad7380/run_sim.ps1 -Vcd
Then:
    python simulation/fpga_ad7380/make_video.py           # both parts with titles -> out/fpga_ad7380/fpga_ad7380.mp4
    python simulation/fpga_ad7380/make_video.py --part 1  # one conversion only    -> out/fpga_ad7380/fpga_ad7380_one_conversion.mp4
    python simulation/fpga_ad7380/make_video.py --part 2  # whole run only         -> out/fpga_ad7380/fpga_ad7380_whole_run.mp4
Needs ffmpeg in PATH. Takes a few minutes."""
import sys, os, math, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Polygon, Circle

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SIM, "sensor")); sys.path.insert(0, os.path.join(SIM, "fpga_ad7380"))
import quad_sensor_model as qs
import gen_vectors as gv

VCD = os.path.join(SIM, "fpga_ad7380", "build", "tb.vcd")
PART = sys.argv[sys.argv.index("--part") + 1] if "--part" in sys.argv else "all"
OUT = os.path.join(SIM, "out", "fpga_ad7380", {"all": "fpga_ad7380.mp4", "1": "fpga_ad7380_one_conversion.mp4",
                                               "2": "fpga_ad7380_whole_run.mp4"}[PART])
os.makedirs(os.path.dirname(OUT), exist_ok=True)
FPS = 30

# ---------------- VCD ----------------
ids = {'%': 'cs_n', '$': 'sclk', '#': 'sdo', 'L': 'smp_valid', 'M': 'smp', 'N': 'res_valid',
       'J': 'target', 'S': 'dx', 'R': 'dy', 'K': 'sum', '"': 'tx'}
signed = {'dx': 16, 'dy': 16, 'sum': 26}
ch = {v: [] for v in ids.values()}
t = 0
with open(VCD) as f:
    for line in f:
        if line.startswith('$enddefinitions'):
            break
    for line in f:
        c = line[0]
        if c == '#':
            t = int(line[1:]); continue
        if c in '01xz':
            k = line[1:].strip()
            if k in ids:
                ch[ids[k]].append((t, 1 if c == '1' else 0))
        elif c == 'b':
            v, k = line[1:].split()
            if k in ids:
                n = ids[k]
                x = int(v.replace('x', '0').replace('z', '0'), 2)
                if n in signed and x >= 1 << (signed[n] - 1):
                    x -= 1 << signed[n]
                ch[n].append((t, x))
sig = {}
for n, l in ch.items():
    a = np.array(l, dtype=object)
    sig[n] = (np.array([p[0] for p in l], dtype=np.int64) / 1e3,   # ps -> ns
              np.array([p[1] for p in l], dtype=object))
print("parsed", {n: len(v[0]) for n, v in sig.items()})


def val_at(name, tn):
    tt, vv = sig[name]
    i = np.searchsorted(tt, tn, side='right') - 1
    return vv[max(i, 0)]


def wave(name, t0, t1, bit=None):
    tt, vv = sig[name]
    i0 = max(np.searchsorted(tt, t0, side='right') - 1, 0)
    i1 = np.searchsorted(tt, t1, side='right')
    x = np.concatenate([[t0], tt[i0 + 1:i1], [t1]])
    y = list(vv[i0:i1]) + [vv[i1 - 1]]
    y = np.array([(int(v) >> bit) & 1 if bit is not None else int(v) for v in y], dtype=float)
    return x, y


# samples: smp = {D,C,B,A}; base per sample
BASE = 0x001be471 / gv.N_AVG
st, sv = sig['smp']
vt, vv = sig['smp_valid']
rise = vt[1:][(vv[1:] == 1) & (vv[:-1] == 0)]
smp_t = rise
smp_v = np.array([[(int(val_at('smp', tr + 1)) >> (16 * k)) & 0xffff for k in range(4)] for tr in rise], dtype=float)
smp_v[smp_v >= 32768] -= 65536
light = smp_v - BASE                      # codes above dark level (A, B, C, D)
print("samples", len(smp_t))

# results
rt, rv = sig['res_valid']
res_t = rt[1:][(rv[1:] == 1) & (rv[:-1] == 0)]
res = []
for tr in res_t:
    res.append(dict(t=tr, dx=int(val_at('dx', tr + 25)), dy=int(val_at('dy', tr + 25)),
                    s=int(val_at('sum', tr + 25)), tg=int(val_at('target', tr + 25))))
# UART bytes
ub = []
with open(os.path.join(SIM, "fpga_ad7380", "build", "uart_bytes.txt")) as f:
    for line in f:
        p = line.split()
        if len(p) >= 2:
            ub.append((float(p[1]), p[0]))
T_END = 10.0e6   # ns

DEG_PER_MM = qs.mm_to_deg(1.0)
R_DET = 1.0      # mm, detector radius (2 mm detector)


def truth(tn):
    j = min(int(tn // 1000), gv.N_AVG * gv.NWIN - 1)
    return gv.scene(j)


def phase(tn):
    w = tn / (1000 * gv.N_AVG)
    if w < 4:
        return "No target: FPGA measures only background (dark + daylight)", "#888888"
    if w < 32:
        return "Target at 15 m moves along a spiral: FPGA tracks it", "#2a9d3a"
    if w < 38:
        return "Weak target at 300 m: sum below S_MIN, FPGA reports 'no target'", "#d08000"
    return "Target at 15 m jumps to a fixed point: FPGA follows", "#2a9d3a"


plt.rcParams.update({'font.size': 13, 'axes.titlesize': 14})
fig = plt.figure(figsize=(16, 9), dpi=120)
writer = FFMpegWriter(fps=FPS, bitrate=6000, codec='libx264', extra_args=['-pix_fmt', 'yuv420p'])


def title_card(text, sub, frames):
    if PART != "all":
        return
    fig.clf()
    fig.patch.set_facecolor('#11161c')
    fig.text(0.5, 0.58, text, ha='center', va='center', color='white', fontsize=34, weight='bold')
    fig.text(0.5, 0.42, sub, ha='center', va='center', color='#b8c4d0', fontsize=18, linespacing=1.6)
    for _ in range(frames):
        writer.grab_frame(facecolor=fig.get_facecolor())
    fig.patch.set_facecolor('white')


with writer.saving(fig, OUT, dpi=120):
    title_card("FPGA + AD7380-4: simulation",
               "Quadrant photodiode -> TIA (10 MOhm) -> THS4551 -> AD7380-4 (1 MSPS) -> FPGA -> UART to Stellar\n"
               "Icarus Verilog, 10 ms of real time, target at 15 m, daylight background",
               int(3.5 * FPS))

    # ---------------- Part 1: one conversion ----------------
    title_card("1. One ADC conversion", "1 microsecond of signals, slowed down ~1 000 000 times", int(2 * FPS))
    ct, cv = sig['cs_n']
    falls = ct[1:][(cv[1:] == 0) & (cv[:-1] == 1)]
    tf = falls[np.searchsorted(falls, 2.0e6)]          # a conversion at 2 ms (target present)
    t0, t1 = tf - 150, tf + 1050
    k = np.searchsorted(smp_t, tf)
    codes = smp_v[k]
    rows = [('cs_n', None, 'CS (start)'), ('sclk', None, 'SCLK 50 MHz')] + \
           [('sdo', b, f'SDO{b}: ch {"ABCD"[b]}') for b in range(4)] + [('smp_valid', None, 'sample ready')]
    N1 = int(7 * FPS)
    for fi in range(N1 if PART in ("all", "1") else 0):
        tc = t0 + (t1 - t0) * min(1.0, fi / (N1 * 0.85))
        fig.clf()
        fig.suptitle("Part 1. FPGA reads one AD7380 conversion: 4 channels at once, 16 bits each over 4 SDO lines",
                     fontsize=16, weight='bold')
        gs = fig.add_gridspec(len(rows), 2, width_ratios=[3, 1], left=0.12, right=0.97, top=0.9, bottom=0.08,
                              hspace=0.25, wspace=0.12)
        for r, (n, b, lab) in enumerate(rows):
            ax = fig.add_subplot(gs[r, 0])
            x, y = wave(n, t0, t1, b)
            ax.step(x - tf, y, where='post', color='#c8c8c8', lw=1.3)
            m = x <= tc
            xm, ym = x[m], y[m]
            if len(xm):
                ax.step(np.append(xm, tc) - tf, np.append(ym, ym[-1]), where='post',
                        color='tab:blue' if r < 2 else ('tab:red' if n == 'smp_valid' else 'tab:green'), lw=2)
            ax.axvline(tc - tf, color='k', lw=1, alpha=.6)
            ax.set_xlim(t0 - tf, t1 - tf); ax.set_ylim(-0.25, 1.25); ax.set_yticks([])
            ax.set_ylabel(lab, rotation=0, ha='right', va='center', fontsize=12)
            for s in ('top', 'right'):
                ax.spines[s].set_visible(False)
            if r < len(rows) - 1:
                ax.set_xticklabels([])
            else:
                ax.set_xlabel('time from CS fall, ns  (one conversion takes 1000 ns -> 1 MSPS)')
        axt = fig.add_subplot(gs[:, 1]); axt.axis('off')
        axt.text(0.0, 0.97, "Received codes", fontsize=16, weight='bold', va='top')
        done = tc >= smp_t[k]
        for i, nm in enumerate("ABCD"):
            txt = f"{nm}: {int(codes[i]):6d}" if done else f"{nm}:   ..."
            axt.text(0.0, 0.85 - i * 0.09, txt, fontsize=20, family='monospace', va='top',
                     color='tab:green' if done else '#999999')
        axt.text(0.0, 0.42, "dark level ~ %d\n(VREF minus dark\ncurrent + daylight)" % BASE, fontsize=13, va='top')
        axt.text(0.0, 0.18, f"sim time: {tc/1e6:.6f} ms", fontsize=13, family='monospace', va='top')
        writer.grab_frame()
    print("part 1 done")

    # ---------------- Part 2: whole run ----------------
    title_card("2. The whole 10 ms run",
               "200 samples are averaged -> 5000 results per second -> angle -> UART packet\n"
               "10 ms of simulation shown in 30 s", int(2.5 * FPS))
    N2 = int(30 * FPS)
    res_tt = np.array([r['t'] for r in res])
    tru_t = np.arange(0, T_END, 5e3)
    tru = np.array([truth(x) for x in tru_t])
    tru_dx = tru[:, 0] * DEG_PER_MM * 1000
    tru_dy = -tru[:, 1] * DEG_PER_MM * 1000
    tru_on = tru[:, 2] > 0
    trail = []
    for fi in range(N2 + int(2 * FPS) if PART in ("all", "2") else 0):
        tn = min(T_END, T_END * fi / N2)
        tprev = T_END * max(fi - 1, 0) / N2
        fig.clf()
        ph, pc = phase(tn)
        fig.text(0.02, 0.962, "Part 2. Whole simulation", fontsize=18, weight='bold')
        fig.text(0.5, 0.925, ph, fontsize=16, color=pc, weight='bold', ha='center')
        fig.text(0.98, 0.962, f"t = {tn/1e6:5.2f} ms", fontsize=16, family='monospace', ha='right')
        gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.55], left=0.08, right=0.98, top=0.86, bottom=0.07,
                              hspace=0.42, wspace=0.18)
        # --- detector ---
        ax = fig.add_subplot(gs[:2, 0]); ax.set_aspect('equal')
        m = (smp_t > tn - 3e4) & (smp_t <= tn)
        lv = light[m].mean(axis=0) if m.any() else np.zeros(4)
        full = 0.5 * 26107
        wedges = {'B': [(0, 0), (1, -1), (1, 1)], 'C': [(0, 0), (1, 1), (-1, 1)],
                  'D': [(0, 0), (-1, 1), (-1, -1)], 'A': [(0, 0), (-1, -1), (1, -1)]}
        cen = {'B': (0.62, 0), 'C': (0, 0.62), 'D': (-0.62, 0), 'A': (0, -0.62)}
        for i, nm in enumerate("ABCD"):
            lvl = float(np.clip(lv[i] / full, 0, 1))
            col = plt.cm.inferno(0.12 + 0.85 * lvl)
            p = Polygon(np.array(wedges[nm]) * 1.5, closed=True, fc=col, ec='white', lw=2)
            ax.add_patch(p); p.set_clip_path(Circle((0, 0), R_DET, transform=ax.transData))
            ax.text(*cen[nm], f"{nm}\n{lv[i]:.0f}", ha='center', va='center', fontsize=13,
                    color='white' if lvl < 0.6 else 'black', weight='bold')
        ax.add_patch(Circle((0, 0), R_DET, fill=False, ec='k', lw=2))
        x0, y0, isum = truth(tn)
        if isum > 0:
            ax.add_patch(Circle((x0, y0), 2 * qs.SPOT_SIGMA_MM, fc=(0.4, 0.8, 1.0, 0.35), ec='deepskyblue', lw=2))
        # measured marker
        k = np.searchsorted(res_tt, tn, side='right') - 1
        if k >= 0 and res[k]['tg']:
            mx = res[k]['dx'] / 1000 / DEG_PER_MM
            my = -res[k]['dy'] / 1000 / DEG_PER_MM
            trail.append((mx, my))
        else:
            trail.append(None)
        tr = [p for p in trail[-20:] if p]
        if tr:
            a = np.array(tr); ax.plot(a[:, 0], a[:, 1], color='lime', lw=1.5, alpha=0.7)
        if trail[-1]:
            ax.plot(*trail[-1], marker='+', color='lime', ms=22, mew=3)
        ax.set_xlim(-1.15, 1.15); ax.set_ylim(-1.15, 1.15)
        ax.set_title("Quadrant photodiode (2 mm)\nblue = real spot, green + = FPGA result", fontsize=13)
        ax.set_xlabel("mm"); ax.tick_params(labelsize=10)
        # --- angles ---
        a1 = fig.add_subplot(gs[0, 1])
        mt = tru_t <= tn
        a1.plot(tru_t[mt & tru_on] / 1e6, tru_dx[mt & tru_on], '.', color='tab:red', ms=2, alpha=.35)
        a1.plot(tru_t[mt & tru_on] / 1e6, tru_dy[mt & tru_on], '.', color='tab:green', ms=2, alpha=.35)
        rr = [r for r in res if r['t'] <= tn]
        if rr:
            T = np.array([r['t'] for r in rr]) / 1e6
            on = np.array([r['tg'] for r in rr], bool)
            a1.plot(T[on], [r['dx'] for r, o in zip(rr, on) if o], 'o', color='tab:red', ms=5, label='dx (FPGA)')
            a1.plot(T[on], [r['dy'] for r, o in zip(rr, on) if o], 's', color='tab:green', ms=5, label='dy (FPGA)')
        a1.set_xlim(0, 10); a1.set_ylim(-1100, 1100); a1.grid(alpha=.3)
        a1.set_title("Angle sent to Stellar, 0.001 deg (dots = true angle)", fontsize=13)
        a1.legend(loc='upper right', fontsize=10, ncol=2)
        # --- sum ---
        a2 = fig.add_subplot(gs[1, 1])
        if rr:
            S = np.array([r['s'] for r in rr])
            a2.bar(T, S / 1e3, width=0.15, color=['tab:blue' if o else '#bbbbbb' for o in on])
        a2.axhline(gv.S_MIN / 1e3, color='tab:orange', ls='--', lw=2)
        a2.text(9.95, gv.S_MIN / 1e3 + 30, "S_MIN threshold", ha='right', color='tab:orange', fontsize=11)
        a2.set_xlim(0, 10); a2.set_ylim(-50, 1250); a2.grid(alpha=.3)
        a2.set_title("Sum of 4 sectors S (x1000 codes): blue = target, grey = no target", fontsize=13)
        a2.set_xlabel("time, ms", fontsize=11)
        # --- logic analyser window ---
        w0, w1 = tn - 300e3, tn
        la = fig.add_subplot(gs[2, :])
        if tn > 0:
            for r, (n, lab, col) in enumerate([('cs_n', 'ADC CS', 'tab:blue'), ('smp_valid', 'sample', 'tab:purple'),
                                              ('res_valid', 'result', 'tab:red'), ('tx', 'UART TX', 'k')]):
                x, y = wave(n, max(w0, 0), w1)
                la.step((x - w1) / 1e3, y * 0.7 + (3 - r) * 1.1, where='post', color=col, lw=0.4 if r < 2 else 1.2)
                la.text(-304, (3 - r) * 1.1 + 0.35, lab, ha='right', va='center', fontsize=11, color=col)
        la.set_xlim(-300, 0); la.set_ylim(-0.2, 4.3); la.set_yticks([])
        la.set_xlabel("last 300 microseconds of signals, us (now = 0): CS = 1 MSPS, result every 200 us, then an 18-byte UART packet", fontsize=11)
        # last packet bytes
        pk = [b for (tb, b) in ub if tb <= tn]
        nres = len(rr)
        last = []
        for i in range(len(pk) - 1, 0, -1):
            if pk[i - 1].lower() == 'aa' and pk[i].lower() == '55':
                last = pk[i - 1:]; break
        la.set_title(f"Logic analyser   |   results: {nres}   packets: {len(pk)//18}   "
                     f"last packet: {' '.join(last[:18]).upper()}", fontsize=12, family='monospace', loc='left')
        writer.grab_frame()
        if fi % 150 == 0:
            print("frame", fi)

    title_card("Result", "50 of 50 results bit-exact with the Python model   |   51 packets, 0 CRC errors\n"
               "latency from the last sample to the result: 1.0 - 1.6 us   |   weak 300 m target correctly rejected\n"
               "(simulation only, not measured on hardware)", int(4.5 * FPS))
print("saved", OUT)
