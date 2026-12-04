/*
 * track.c — прийом цілі з VISION і стеження. Опис і налаштування: track.h
 * Залежить від trk_link.h і ab_filter.h (лежать поруч у Core/Inc).
 */
#include "track.h"
#include "trk_link.h"
#include "ab_filter.h"
#include <stdio.h>
#include <string.h>

#define D2R 0.01745329252f
#define ROLL_SPAN 25.0f                 /* шкала кута GL60: від -12,5 до +12,5 рад */

static UART_HandleTypeDef *uh;
static uint8_t  rx_byte;
static trk_rx_t rx;

/* ---- черга пакетів з переривання ---- */
typedef struct { trk_pkt_t p; uint32_t t_rx; } qitem_t;
static volatile qitem_t q[4];
static volatile uint8_t q_head, q_tail;

/* ---- час у мікросекундах (лічильник тактів ядра DWT) ---- */
static uint32_t cyc_last;
static uint64_t cyc_acc;
static uint32_t cyc_per_us;

static void micros_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55;                  /* розблокувати DWT на Cortex-M7 */
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cyc_per_us = SystemCoreClock / 1000000U;
  cyc_last = 0; cyc_acc = 0;
}
static uint32_t micros(void)              /* можна з переривання і з main */
{
  uint32_t pm = __get_PRIMASK(); __disable_irq();
  uint32_t c = DWT->CYCCNT;
  cyc_acc += (uint32_t)(c - cyc_last);
  cyc_last = c;
  uint64_t a = cyc_acc;
  if (!pm) __enable_irq();
  return (uint32_t)(a / cyc_per_us);
}

/* ---- стан ---- */
static trk_state_t st = TRK_SCAN;
static ab_t f_r, f_p;                     /* фільтри: кут цілі у світі, рад */
static axhist_t h_r, h_p;                 /* історія кутів осей, рад */
static int   acq_n;
static float acq_r, acq_p;
static uint32_t last_meas_ms;
static float cmd_r, cmd_p, out_vel;
static float roll_unw, roll_off;          /* розгорнутий кут великої осі і зсув до шкали мотора */
static int   roll_init;
static float now_roll, now_pitch;
static uint32_t prev_us;

/* для телеметрії */
static trk_pkt_t last_pkt;
static float tel_rcmd, tel_pcmd;
static uint32_t tel_ms;
static char tel_buf[160];

void track_init(UART_HandleTypeDef *hu)
{
  uh = hu;
  micros_init();
  trk_rx_init(&rx);
  axhist_init(&h_r); axhist_init(&h_p);
  st = TRK_SCAN; acq_n = 0; roll_init = 0;
  prev_us = micros();
  HAL_UART_Receive_IT(uh, &rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *hu)
{
  if (hu != uh) return;
  trk_pkt_t p;
  if (trk_rx_byte(&rx, rx_byte, &p)) {
    uint8_t n = (uint8_t)((q_head + 1) & 3);
    if (n != q_tail) {                    /* черга не повна */
      q[q_head].p = p;
      q[q_head].t_rx = micros();
      q_head = n;
    }
  }
  HAL_UART_Receive_IT(uh, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *hu)   /* шум або переповнення: просто приймаємо далі */
{
  if (hu == uh) HAL_UART_Receive_IT(uh, &rx_byte, 1);
}

static void filters_start(uint32_t t_cap, float zr, float zp)
{
  ab_init(&f_r); ab_init(&f_p);
  f_r.alpha = f_p.alpha = TRK_ALPHA;
  f_r.beta  = f_p.beta  = TRK_BETA;
  f_r.gate_deg = f_p.gate_deg = 3.0f * D2R;           /* у цьому модулі всі кути в радіанах */
  f_r.max_vel  = f_p.max_vel  = 250.0f * D2R;
  f_r.lost_us  = f_p.lost_us  = TRK_GIVEUP_MS * 1000U;
  ab_update(&f_r, t_cap, zr);
  ab_update(&f_p, t_cap, zp);
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void telemetry(uint32_t ms)
{
  if (ms - tel_ms < TRK_TELEM_MS) return;
  tel_ms = ms;
  if (uh->gState != HAL_UART_STATE_READY) return;     /* попередній рядок ще йде */
  int dx = (int)(trk_dx_deg(&last_pkt) * 100.0f), dy = (int)(trk_dy_deg(&last_pkt) * 100.0f);
  /* T,мс,стан,пакетів,CRC,втрачено,ціль,dx(0.01°),dy(0.01°),conf,вік_мс,roll,pitch,roll_cmd,pitch_cmd (мрад) */
  int n = snprintf(tel_buf, sizeof tel_buf, "T,%lu,%d,%lu,%lu,%lu,%d,%d,%d,%u,%lu,%d,%d,%d,%d\r\n",
                   (unsigned long)ms, (int)st, (unsigned long)rx.ok, (unsigned long)rx.bad_crc,
                   (unsigned long)rx.lost, last_pkt.flags & 1, dx, dy, last_pkt.conf,
                   (unsigned long)(last_pkt.age_us / 1000U),
                   (int)(now_roll * 1000.0f), (int)(now_pitch * 1000.0f),
                   (int)(tel_rcmd * 1000.0f), (int)(tel_pcmd * 1000.0f));
  if (n > 0) HAL_UART_Transmit_IT(uh, (uint8_t *)tel_buf, (uint16_t)n);
}

int track_step(float roll_pos, int roll_ok, float pitch_pos, int pitch_ok)
{
  uint32_t now = micros();
  uint32_t ms = HAL_GetTick();
  float dt = (int32_t)(now - prev_us) * 1e-6f;
  prev_us = now;
  if (dt > 0.1f) dt = 0.1f;

  /* розгорнути кут великої осі (у режимі швидкості вона може перейти через край шкали ±12,5 рад) */
  if (roll_ok) {
    if (!roll_init) { roll_unw = roll_pos; roll_init = 1; }
    float d = roll_pos - (roll_unw - roll_off);
    if (d >  ROLL_SPAN / 2) roll_off -= ROLL_SPAN;      /* стрибок -12,5 -> +12,5: насправді рух назад */
    if (d < -ROLL_SPAN / 2) roll_off += ROLL_SPAN;      /* стрибок +12,5 -> -12,5: рух уперед */
    roll_unw = roll_pos + roll_off;
    axhist_push(&h_r, now, roll_unw);
  }
  if (pitch_ok) axhist_push(&h_p, now, pitch_pos);
  now_roll = roll_unw; now_pitch = pitch_pos;
  int axes_ok = roll_ok && pitch_ok;

  /* ---- нові пакети від VISION ---- */
  while (q_tail != q_head) {
    qitem_t it;
    __disable_irq(); it.p = q[q_tail].p; it.t_rx = q[q_tail].t_rx; q_tail = (uint8_t)((q_tail + 1) & 3); __enable_irq();
    last_pkt = it.p;
    int has = (it.p.flags & TRK_FLAG_TARGET) && it.p.conf >= TRK_CONF_MIN && axes_ok;
    if (!has) { if (st == TRK_SCAN) acq_n = 0; continue; }

    uint32_t t_cap = it.t_rx - it.p.age_us - TRK_TX_US(TRK_BAUD);
    float ex = trk_dx_deg(&it.p) * D2R, ey = trk_dy_deg(&it.p) * D2R;
    if (TRK_SWAP_XY) { float t = ex; ex = ey; ey = t; }
    float zr = axhist_at(&h_r, t_cap) + TRK_SIGN_ROLL * ex;      /* кут цілі у світі */
    float zp = axhist_at(&h_p, t_cap) + TRK_SIGN_PITCH * ey;
    last_meas_ms = ms;

    if (st == TRK_SCAN) {
      float sp = TRK_ACQ_SPREAD_DEG * D2R;
      if (acq_n > 0 && (zr - acq_r > sp || acq_r - zr > sp || zp - acq_p > sp || acq_p - zp > sp)) acq_n = 0;
      acq_r = zr; acq_p = zp; acq_n++;
      if (acq_n >= TRK_ACQ_FRAMES) {
        filters_start(t_cap, zr, zp);
        cmd_r = roll_unw; cmd_p = pitch_pos;                      /* наводимось від поточного положення */
        st = TRK_ACQUIRE;
      }
    } else {
      ab_update(&f_r, t_cap, zr);
      ab_update(&f_p, t_cap, zp);
      if (st == TRK_LOST) st = TRK_TRACK;
    }
  }

  /* ---- стани ---- */
  if (st != TRK_SCAN) {
    uint32_t gap = ms - last_meas_ms;
    if (gap > TRK_GIVEUP_MS || !axes_ok) { st = TRK_SCAN; acq_n = 0; }
    else if (gap > TRK_LOST_MS && st != TRK_LOST) st = TRK_LOST;
  }
  if (st != TRK_SCAN) {
    uint32_t t_lead = now + (uint32_t)(TRK_LEAD_S * 1e6f);
    float pr = ab_predict(&f_r, t_lead), pp = ab_predict(&f_p, t_lead);
    float vff = f_r.om;
    if (st == TRK_ACQUIRE) {                                       /* плавно, з обмеженою швидкістю */
      float step = TRK_ACQ_RATE * dt;
      cmd_r += clampf(pr - cmd_r, -step, step);
      cmd_p += clampf(pp - cmd_p, -step, step);
      vff = 0.0f;                                                  /* швидкість дає лише KP*(ціль - кут) */
      float lim = TRK_ACQ_DONE_DEG * D2R;
      if (pr - roll_unw < lim && roll_unw - pr < lim && pp - pitch_pos < lim && pitch_pos - pp < lim) st = TRK_TRACK;
    } else {
      cmd_r = pr; cmd_p = pp;
    }
    out_vel = clampf(vff + TRK_ROLL_KP * (cmd_r - roll_unw), -TRK_ROLL_VMAX, TRK_ROLL_VMAX);
  }

  telemetry(ms);
  return st != TRK_SCAN;
}

void track_roll(float *pos, float *vel)
{
  *pos = cmd_r - roll_off;                /* назад у шкалу мотора (для режиму позиція-швидкість) */
  *vel = out_vel;                         /* для режиму швидкості */
}
float track_pitch(void) { return cmd_p; }
void track_note_cmd(float roll_cmd, float pitch_cmd) { tel_rcmd = roll_cmd; tel_pcmd = pitch_cmd; }
trk_state_t track_state(void) { return st; }
