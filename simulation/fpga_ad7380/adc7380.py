"""
Signal chain of the mentor's "slow version": TIA (OPA4350) -> THS4551 -> AD7380-4.

  TIA:      Vtia = VREF - I * Rf, HS mode 10 MOhm / 0.5 pF (same as quad_sensor_model, stage 2)
  THS4551:  Vdiff = RF/RG * (VREF - Vtia) = 0.866 * I * Rf, one pole RF || C = 8.66k || 180p = 102 kHz
            (schematic: RG 10k, RF 8.66k, 180 pF, VOCM 1.25 V)
  AD7380-4: fully differential input +-VREF_ADC = +-2.5 V (ADR4525), 16 bit, two's complement,
            1 LSB = 5 V / 65536 = 76.3 uV; converts all 4 channels on the CS falling edge.

ASSUMPTIONS (the AD7380-4 datasheet could not be downloaded here; check before the hardware):
  ADC_NOISE_V   own noise of the AD7380-4, ~56 uV rms (SNR ~90 dB with a 2.5 V reference)
  FS_HZ         1 MSPS per channel (the mentor: "up to about 1 MHz"; the chip allows up to 4 MSPS)
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sensor"))
import quad_sensor_model as qs   # noqa: E402

DRV_GAIN = qs.DRV_GAIN                      # THS4551 RF / RG = 0.866
DRV_FC_HZ = qs.DRV_FC_HZ                    # 102 kHz
VREF_ADC_V = qs.ADC_RANGE_V                 # ADR4525, 2.5 V
ADC_BITS = qs.ADC_BITS
LSB_V = qs.LSB_V                            # 76.3 uV
ADC_NOISE_V = qs.ADC_NOISE_V                # ASSUMPTION, see above
FS_HZ = qs.FS_HZ                            # ASSUMPTION, see above
N_AVG = qs.N_AVG                            # 1 MSPS / 200 = 5 kHz


def tia_noise_at_adc_v(i_tot_a=0.0):
    """RMS TIA noise at the AD7380 input, V (quad_sensor_model: TIA in the HS mode through the THS4551)."""
    return qs.tia_noise_at_adc_v(i_tot_a)


def ideal_code(i_tot_a):
    """Noise-free AD7380 code (float) for a channel current (incl. background and dark current)."""
    v_tia = max(qs.VREF_V - qs.RF_OHM * i_tot_a, qs.VOUT_MIN_V)    # TIA saturates at 0 V
    return DRV_GAIN * (qs.VREF_V - v_tia) / LSB_V


def codes(i_tot_a, n, rng, tia_state=None):
    """n consecutive AD7380 codes of one channel at FS_HZ.

    The TIA noise is generated as a first-order process that matches the rms of one sample and of the
    200-sample average (quad_sensor_model.tia_noise_ar1), so that averaging is neither over- nor
    under-estimated. The ADC's own noise is white (independent per sample).
    Returns (int codes, last TIA-noise state for the next call)."""
    sig, a = qs.tia_noise_ar1(i_tot_a)
    sig /= LSB_V
    x = rng.normal(0.0, sig) if tia_state is None else tia_state
    tia = np.empty(n)
    w = rng.normal(0.0, sig * math.sqrt(1 - a * a), n)
    for k in range(n):
        x = a * x + w[k]
        tia[k] = x
    c = ideal_code(i_tot_a) + tia + rng.normal(0.0, ADC_NOISE_V / LSB_V, n)
    return np.clip(np.round(c), -32768, 32767).astype(int), x


if __name__ == "__main__":
    print(f"LSB {LSB_V * 1e6:.2f} uV, THS4551 pole {DRV_FC_HZ / 1e3:.0f} kHz, FS {FS_HZ / 1e6:g} MSPS, N_AVG {N_AVG}")
    for i in (0.0, 20e-9, 100e-9):
        print(f"I = {i * 1e9:.0f} nA: TIA noise at ADC {tia_noise_at_adc_v(i) * 1e6:.1f} uV, "
              f"ADC {ADC_NOISE_V * 1e6:.0f} uV, code {ideal_code(i):.1f}")
