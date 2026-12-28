/*
 * trk_link — пакет "ціль" від плати VISION (RV1126 / RV1126B) до Stellar по UART.
 * Один і той самий файл для обох сторін (C99, без залежностей).
 *
 * Пакет 18 байт, little-endian, ~30 разів на секунду (кожен кадр, навіть без цілі):
 *   0  0xAA            початок
 *   1  0x55
 *   2  seq   u16       номер пакета (по ньому видно втрати)
 *   4  flags u8        біт0 = ціль є
 *   5  conf  u8        впевненість 0..255 (= conf*255)
 *   6  age_us u32      мкс від зйомки кадру до відправки пакета (без часу передачі по UART)
 *  10  dx    i16       кут цілі від центру кадру по горизонталі, 0.01°  (+ = праворуч на картинці)
 *  12  dy    i16       кут цілі від центру кадру по вертикалі,   0.01°  (+ = вниз на картинці)
 *  14  size  u8        розмір цілі, пікселі (більша сторона рамки, до 255)
 *  15  ntgt  u8        скільки цілей знайдено в кадрі
 *  16  crc   u16       CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) по байтах 2..15
 *
 * Момент зйомки за годинником приймача:
 *   t_capture = t_останнього_байта - age_us - TRK_TX_US(baud)
 */
#ifndef TRK_LINK_H
#define TRK_LINK_H
#include <stdint.h>
#include <string.h>

#define TRK_SYNC0 0xAA
#define TRK_SYNC1 0x55
#define TRK_PKT_LEN 18
#define TRK_FLAG_TARGET 0x01
#define TRK_FLAG_FINE   0x02   /* dx/dy у 0,001° (квадрантний фотодіод, етап 2), інакше 0,01° (камера) */
/* час передачі пакета по UART, мкс (10 біт на байт) */
#define TRK_TX_US(baud) ((uint32_t)(TRK_PKT_LEN * 10ull * 1000000ull / (baud)))

typedef struct {
    uint16_t seq;
    uint8_t flags;
    uint8_t conf;
    uint32_t age_us;
    int16_t dx_cdeg, dy_cdeg;
    uint8_t size_px;
    uint8_t ntgt;
} trk_pkt_t;

static inline uint16_t trk_crc16(const uint8_t *p, int n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

/* Скласти пакет у буфер out[TRK_PKT_LEN]. */
static inline void trk_encode(const trk_pkt_t *k, uint8_t *o) {
    o[0] = TRK_SYNC0; o[1] = TRK_SYNC1;
    o[2] = (uint8_t)k->seq; o[3] = (uint8_t)(k->seq >> 8);
    o[4] = k->flags; o[5] = k->conf;
    o[6] = (uint8_t)k->age_us; o[7] = (uint8_t)(k->age_us >> 8);
    o[8] = (uint8_t)(k->age_us >> 16); o[9] = (uint8_t)(k->age_us >> 24);
    o[10] = (uint8_t)k->dx_cdeg; o[11] = (uint8_t)((uint16_t)k->dx_cdeg >> 8);
    o[12] = (uint8_t)k->dy_cdeg; o[13] = (uint8_t)((uint16_t)k->dy_cdeg >> 8);
    o[14] = k->size_px; o[15] = k->ntgt;
    uint16_t c = trk_crc16(o + 2, 14);
    o[16] = (uint8_t)c; o[17] = (uint8_t)(c >> 8);
}

/* кут у градусах з урахуванням одиниць (камера 0,01°, квадрант 0,001°) */
static inline float trk_dx_deg(const trk_pkt_t *p) { return p->dx_cdeg * ((p->flags & TRK_FLAG_FINE) ? 0.001f : 0.01f); }
static inline float trk_dy_deg(const trk_pkt_t *p) { return p->dy_cdeg * ((p->flags & TRK_FLAG_FINE) ? 0.001f : 0.01f); }

/* ---------- Приймач: по одному байту (напр. з переривання UART) ---------- */
typedef struct {
    uint8_t buf[TRK_PKT_LEN];
    uint8_t n;
    uint32_t ok, bad_crc, lost;   /* статистика: прийнято, зіпсовано, пропущено за seq */
    uint16_t last_seq;
    uint8_t have_seq;
} trk_rx_t;

static inline void trk_rx_init(trk_rx_t *r) { memset(r, 0, sizeof *r); }

/* Повертає 1, коли щойно прийнято цілий правильний пакет (тоді заповнено *out). */
static inline int trk_rx_byte(trk_rx_t *r, uint8_t b, trk_pkt_t *out) {
    if (r->n == 0) { if (b == TRK_SYNC0) r->buf[r->n++] = b; return 0; }
    if (r->n == 1) {
        if (b == TRK_SYNC1) r->buf[r->n++] = b;
        else r->n = (b == TRK_SYNC0) ? 1 : 0;
        return 0;
    }
    r->buf[r->n++] = b;
    if (r->n < TRK_PKT_LEN) return 0;
    r->n = 0;
    const uint8_t *p = r->buf;
    uint16_t c = (uint16_t)(p[16] | (p[17] << 8));
    if (c != trk_crc16(p + 2, 14)) { r->bad_crc++; return 0; }
    out->seq = (uint16_t)(p[2] | (p[3] << 8));
    out->flags = p[4]; out->conf = p[5];
    out->age_us = (uint32_t)p[6] | ((uint32_t)p[7] << 8) | ((uint32_t)p[8] << 16) | ((uint32_t)p[9] << 24);
    out->dx_cdeg = (int16_t)(uint16_t)(p[10] | (p[11] << 8));
    out->dy_cdeg = (int16_t)(uint16_t)(p[12] | (p[13] << 8));
    out->size_px = p[14]; out->ntgt = p[15];
    if (r->have_seq) r->lost += (uint16_t)(out->seq - r->last_seq - 1);
    r->last_seq = out->seq; r->have_seq = 1;
    r->ok++;
    return 1;
}
#endif
