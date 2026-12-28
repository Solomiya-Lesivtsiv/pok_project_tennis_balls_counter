"""
Біт-точний Python-еталон FPGA (simulation/fpga_ad7380/rtl/quad_proc.v і trk_tx.v): ті самі цілі числа, ті самі округлення.
Якщо Verilog і цей файл дають різне, помилка в одному з них.
"""
import struct


def udiv15(a, d):
    """udiv15.v: floor(a * 2^15 / d), якщо a < d, інакше 32767."""
    return 32767 if a >= d else (a << 15) // d


def lut_interp(lut, q):
    """quad_proc.v, lut_interp: таблиця 257 точок по |X| у Q0.15 + лінійна інтерполяція."""
    i, f = q >> 7, q & 127
    return lut[i] + (((lut[i + 1] - lut[i]) * f) >> 7)    # >> у Python = арифметичний зсув (floor)


def wrap16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


class QuadProc:
    def __init__(self, lut, n_avg, s_min, xsat_q15, iir_shift, sign_x=1, sign_y=-1, pol=1):
        self.lut, self.n, self.s_min, self.xsat = lut, n_avg, s_min, xsat_q15
        self.sh, self.sx, self.sy = iir_shift, sign_x, sign_y
        self.have, self.fx, self.fy = False, 0, 0
        self.pol = pol          # +1: I = acc - base (THS4551 + AD7380), -1: I = base - acc (код падає зі світлом)

    def window(self, codes, base):
        """codes: список N_AVG четвірок (A, B, C, D) у доповняльному коді;
        base: (A, B, C, D) - СУМА N_AVG відліків кожного каналу без цілі (як вхід base у quad_proc.v)."""
        acc = [sum(c[k] for c in codes) for k in range(4)]
        iA, iB, iC, iD = ((acc[k] - base[k]) if self.pol > 0 else (base[k] - acc[k]) for k in range(4))
        S = iA + iB + iC + iD
        nx, ny = iB - iD, iC - iA
        if S <= 0:
            qx = qy = 32767
        else:
            qx, qy = udiv15(abs(nx), S), udiv15(abs(ny), S)
        ax = lut_interp(self.lut, qx) * (-1 if nx < 0 else 1)
        ay = lut_interp(self.lut, qy) * (-1 if ny < 0 else 1)
        ok = S >= self.s_min and qx < self.xsat and qy < self.xsat
        if ok:
            if not self.have or self.sh == 0:
                fx, fy = ax, ay
            else:
                fx = wrap16(self.fx + ((ax - self.fx) >> self.sh))
                fy = wrap16(self.fy + ((ay - self.fy) >> self.sh))
            self.fx, self.fy, self.have = fx, fy, True
            dx, dy = wrap16(self.sx * fx), wrap16(self.sy * fy)
        else:
            self.have, dx, dy = False, 0, 0
        xq = -qx if nx < 0 else qx
        yq = -qy if ny < 0 else qy
        return dict(target=int(ok), xq=xq, yq=yq, dx=dx, dy=dy, sum=S)


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def packet(seq, target, dx, dy, age_us):
    """trk_tx.v / trk_link.h, 18 байт."""
    body = struct.pack("<HBBIhhBB", seq & 0xFFFF, 0x03 if target else 0x02, 0xFF if target else 0,
                       age_us & 0xFFFFFFFF, dx, dy, 0, 1 if target else 0)
    return b"\xAA\x55" + body + struct.pack("<H", crc16(body))
