"""
Перевірка тестбенча FPGA: порівнює вихід Verilog з біт-точним Python-еталоном і з "правдою" моделі.

Читає з simulation/fpga_ad7380/build/: golden.json (gen_vectors.py), fpga_results.txt і uart_bytes.txt (тестбенч).
Перевіряє:
  1. кожен результат quad_proc (ціль, X, Y, dx, dy, S) збігається з golden.py біт у біт;
  2. пакети з UART: синхронізація, CRC, seq, прапорці, dx, dy збігаються з очікуваними;
  3. затримку: від захоплення останнього відліку вікна до результату і до кінця пакета;
  4. похибку: FPGA (ціле, LUT) проти тих самих кодів у плаваючій комі, і проти справжнього кута.
Результат: текст у консолі, simulation/out/fpga_ad7380/fpga_check_ad7380.png. Код виходу 1, якщо є розбіжності.
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import golden   # noqa: E402

BUILD = os.path.join(HERE, "build")
OUT = os.path.join(os.path.dirname(HERE), "out", "fpga_ad7380")   # simulation/out/fpga_ad7380, графік fpga_check_ad7380.png
CLK_NS = 20.0


def load():
    with open(os.path.join(BUILD, "golden.json"), encoding="utf-8") as f:
        g = json.load(f)
    fpga = []
    with open(os.path.join(BUILD, "fpga_results.txt")) as f:
        for line in f:
            p = line.split()
            fpga.append(dict(n=int(p[0]), target=int(p[1]), xq=int(p[2]), yq=int(p[3]), dx=int(p[4]),
                             dy=int(p[5]), sum=int(p[6]), lat_ns=float(p[7])))
    ub = []
    with open(os.path.join(BUILD, "uart_bytes.txt")) as f:
        for line in f:
            h, t = line.split()
            ub.append((int(h, 16), float(t)))
    return g, fpga, ub


def parse_packets(ub):
    pk, i = [], 0
    while i + 18 <= len(ub):
        if ub[i][0] == 0xAA and ub[i + 1][0] == 0x55:
            b = bytes(x[0] for x in ub[i:i + 18])
            pk.append((b, ub[i][1], ub[i + 17][1]))
            i += 18
        else:
            i += 1
    return pk


def main():
    g, fpga, ub = load()
    meta, gold = g["meta"], g["results"]
    nwin = meta["nwin"]
    bad = 0

    # ---- 1. результати ----
    if len(fpga) < nwin:
        print(f"ПОМИЛКА: від FPGA {len(fpga)} результатів, очікувалось {nwin}")
        bad += 1
    fields = ("target", "xq", "yq", "dx", "dy", "sum")
    mism = []
    for w in range(min(nwin, len(fpga))):
        d = [k for k in fields if fpga[w][k] != gold[w][k]]
        if d:
            mism.append(w)
            if len(mism) <= 5:
                print(f"  вікно {w}: " + ", ".join(f"{k}: FPGA {fpga[w][k]} / Python {gold[w][k]}" for k in d))
    print(f"1. Результати quad_proc: {min(nwin, len(fpga)) - len(mism)} з {nwin} збігаються з Python біт у біт"
          + ("" if not mism else f"  <- РОЗБІЖНОСТІ у {len(mism)} вікнах"))
    bad += len(mism)

    # ---- 2. пакети ----
    pk = parse_packets(ub)
    crc_bad = pk_bad = 0
    ages = []
    for seq, (b, _, _) in enumerate(pk[:nwin]):
        if golden.crc16(b[2:16]) != (b[16] | b[17] << 8):
            crc_bad += 1
        age = int.from_bytes(b[6:10], "little")
        ages.append(age)
        r = gold[seq]
        exp = golden.packet(seq, r["target"], r["dx"], r["dy"], age)
        if b != exp:
            pk_bad += 1
            if pk_bad <= 3:
                print(f"  пакет {seq}: FPGA {b.hex(' ')}\n           очікувано {exp.hex(' ')}")
    print(f"2. Пакети trk_link: прийнято {len(pk)}, перевірено {min(nwin, len(pk))}; CRC неправильних {crc_bad}, "
          f"не збігаються {pk_bad}; age_us {min(ages) if ages else '-'}..{max(ages) if ages else '-'} мкс")
    bad += crc_bad + pk_bad + (len(pk) < nwin)

    # ---- 3. затримка ----
    lat = np.array([f["lat_ns"] for f in fpga[:nwin]])
    bit_ns = round(50e6 / meta["baud"]) * CLK_NS
    # кінець пакета: початок останнього байта + 10 біт; порівнюємо з моментом результату
    pk_end = np.array([t_last + 10 * bit_ns for (_, _, t_last) in pk[:nwin]])
    print(f"3. Затримка від захоплення останнього відліку вікна (спад CS) до результату: "
          f"{lat.min() / 1000:.2f}..{lat.max() / 1000:.2f} мкс "
          f"(з них перетворення AD7380 + читання 16 біт по SPI {meta['adc_ns'] / 1000:.2f} мкс, решта - обчислення)")
    calc_clk = (lat.mean() - meta["adc_ns"]) / CLK_NS
    print(f"   обчислення після останнього відліку: ≈{calc_clk:.0f} тактів = {calc_clk * CLK_NS / 1000:.2f} мкс")
    if len(pk_end):
        pkt_ns = 18 * 10 * bit_ns
        print(f"   пакет 18 байт при {meta['baud']} бод: {pkt_ns / 1000:.0f} мкс; при 115200: "
              f"{18 * 10 / 115200 * 1e6:.0f} мкс")
        win_ns = meta["n_avg"] / meta["fs"] * 1e9
        print(f"   від середини вікна усереднення до кінця пакета: ≈{(win_ns / 2 + lat.mean() + pkt_ns) / 1e3:.0f} мкс "
              f"(камера: ≈55 000 мкс)")

    # ---- 4. похибка ----
    tg = [w for w in range(nwin) if gold[w]["target"] and w < len(fpga)]
    print("4. Похибка цілочисельної обробки (ділення Q0.15 + LUT; без фільтра, з тих самих кодів АЦП),")
    e_fix = np.array([[gold[w]["dx_raw"] - gold[w]["dx_float"], gold[w]["dy_raw"] - gold[w]["dy_float"]] for w in tg])
    print(f"   проти плаваючої коми: rms {np.sqrt(np.mean(e_fix ** 2)):.2f}, макс {np.abs(e_fix).max():.2f} одиниці "
          f"(0,001°) у {len(tg)} вікнах з ціллю")
    steady = [w for w in tg if 38 <= w <= 42 or w >= 48]
    e_true = np.array([[gold[w]["dx_float"] - gold[w]["dx_true"], gold[w]["dy_float"] - gold[w]["dy_true"]]
                       for w in steady])
    print(f"   модель проти справжнього кута у стоячих вікнах: до {np.abs(e_true).max():.1f} одиниць (0,001°) - "
          f"це не FPGA, а 1-вимірна калібрувальна S-крива: X залежить і від зсуву по Y")

    # ---- графік ----
    os.makedirs(OUT, exist_ok=True)
    w = np.arange(nwin)
    fig, axes = plt.subplots(2, 1, figsize=(8.5, 6.5), sharex=True)
    for ax, k in zip(axes, ("dx", "dy")):
        tru = np.array([gold[i][f"{k}_true"] for i in w]) / 1000
        flo = np.array([np.nan if gold[i][f"{k}_float"] is None else gold[i][f"{k}_float"] for i in w]) / 1000
        fp = np.array([fpga[i][k] if i < len(fpga) and fpga[i]["target"] else np.nan for i in w]) / 1000
        ax.plot(w, tru, "k-", lw=1, label="справжній кут (середнє за вікно)")
        ax.plot(w, flo, "c--", lw=1, label="ті самі коди АЦП, плаваюча кома")
        ax.plot(w, fp, "o", ms=4, color="tab:blue", label=f"FPGA (Verilog), IIR_SHIFT={meta['iir_shift']}")
        ax.set_ylabel(f"{k}, град")
        ax.grid(alpha=0.3)
        for a, b_, txt in ((0, 4, "темно"), (32, 38, "слабкий\nсигнал")):
            ax.axvspan(a - 0.5, b_ - 0.5, color="gray", alpha=0.15)
            ax.text((a + b_) / 2 - 0.5, ax.get_ylim()[1] * 0.8 if k == "dx" else 0, txt, ha="center", fontsize=7)
    axes[0].legend(fontsize=7, loc="lower left")
    axes[0].set_title("FPGA у симуляції: AD7380-4 (SPI) -> X, Y -> кут -> пакет trk_link")
    axes[1].set_xlabel("номер вікна (0,2 мс); точок FPGA нема, де цілі нема (мало світла або |X| ≥ 0,97)")
    fig.tight_layout()
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, "fpga_check_ad7380.png"), dpi=150)
    plt.close(fig)
    print(f"\nГрафік: {os.path.join(OUT, 'fpga_check_ad7380.png')}")
    print("ПЕРЕВІРКА ПРОЙДЕНА" if bad == 0 else f"Є РОЗБІЖНОСТІ: {bad}")
    sys.exit(0 if bad == 0 else 1)


if __name__ == "__main__":
    main()
