/*
 * ab_filter — α-β-фільтр положення цілі з прогнозом уперед + історія кута осі.
 * Для Stellar (або будь-якого MCU), C99, лише float. Одна копія на кожну вісь.
 *
 * Як користуватись (на кожну вісь):
 *   1) у циклі керування (~1 кГц):   axhist_push(&h, now_us, кут_осі_град);
 *   2) коли прийшов пакет з ціллю:
 *        t_cap = t_rx_us - pkt.age_us - TRK_TX_US(baud);
 *        z = axhist_at(&h, t_cap) + знак * pkt.dx_cdeg / 100.0f;    // кут цілі у світі
 *        ab_update(&f, t_cap, z);
 *      пакет без цілі:  нічого (фільтр сам "погасне" через lost_us)
 *   3) у циклі керування:
 *        if (ab_valid(&f, now_us)) cmd = ab_predict(&f, now_us + T_мотора_us);
 *
 * Час — мікросекунди u32 (переповнення раз на 71 хв обробляється різницею).
 */
#ifndef AB_FILTER_H
#define AB_FILTER_H
#include <stdint.h>

typedef struct {
    /* налаштування */
    float alpha, beta;      /* 0.6 / 0.25 для старту */
    float gate_deg;         /* похибка більша за це — підозра на хибну ціль (3°) */
    int   gate_n;           /* стільки підозрілих підряд — ціль перескочила, перезапуск (3) */
    float max_vel;          /* обмеження швидкості, град/с (250) */
    uint32_t lost_us;       /* без вимірів довше — ціль втрачено (300000) */
    /* стан */
    float th, om;           /* кут цілі у світі (град) і швидкість (град/с) */
    uint32_t t_us;          /* момент, до якого відноситься th */
    int init, outl;
    uint32_t n_upd, n_rej;
} ab_t;

static inline void ab_init(ab_t *f) {
    f->alpha = 0.7f; f->beta = 0.3f;  f->gate_deg = 3.0f; f->gate_n = 3;
    f->max_vel = 250.0f; f->lost_us = 300000u;
    f->th = f->om = 0; f->t_us = 0; f->init = 0; f->outl = 0; f->n_upd = f->n_rej = 0;
}

/* Вимір z (град, у світі), знятий у момент t_us. */
static inline void ab_update(ab_t *f, uint32_t t_us, float z) {
    if (!f->init || (int32_t)(t_us - f->t_us) > (int32_t)f->lost_us) {
        f->th = z; f->om = 0; f->t_us = t_us; f->init = 1; f->outl = 0; f->n_upd++;
        return;
    }
    float dt = (int32_t)(t_us - f->t_us) * 1e-6f;
    float pred = f->th + f->om * dt;              /* dt < 0: прогноз назад, до моменту виміру */
    float r = z - pred;
    if (dt <= 0.0005f) {                          /* вимір не новіший за стан: лише положення, */
        if (r > -f->gate_deg && r < f->gate_deg) { f->th += f->alpha * r; f->n_upd++; }
        return;                                   /* бо r/dt роздуло б швидкість */
    }
    if (r > f->gate_deg || r < -f->gate_deg) {
        if (++f->outl < f->gate_n) { f->n_rej++; return; }
        f->th = z; f->om = 0; f->t_us = t_us; f->outl = 0; f->n_upd++;   /* ціль справді перемістилась */
        return;
    }
    f->outl = 0;
    f->th = pred + f->alpha * r;
    f->om += f->beta * r / dt;
    if (f->om > f->max_vel) f->om = f->max_vel;
    if (f->om < -f->max_vel) f->om = -f->max_vel;
    f->t_us = t_us;
    f->n_upd++;
}

static inline int ab_valid(const ab_t *f, uint32_t now_us) {
    return f->init && (int32_t)(now_us - f->t_us) < (int32_t)f->lost_us;
}

/* Де буде ціль у момент t_us (зазвичай now + затримка мотора). */
static inline float ab_predict(const ab_t *f, uint32_t t_us) {
    return f->th + f->om * ((int32_t)(t_us - f->t_us) * 1e-6f);
}

/* ---------- Історія кута осі: де була камера в момент зйомки кадру ---------- */
#define AXHIST_N 256            /* при 1 кГц = 256 мс історії; при 500 Гц = 512 мс */
typedef struct {
    uint32_t t[AXHIST_N];
    float a[AXHIST_N];
    int head, count;
} axhist_t;

static inline void axhist_init(axhist_t *h) { h->head = 0; h->count = 0; }

static inline void axhist_push(axhist_t *h, uint32_t t_us, float ang) {
    h->t[h->head] = t_us; h->a[h->head] = ang;
    h->head = (h->head + 1) % AXHIST_N;
    if (h->count < AXHIST_N) h->count++;
}

/* Кут осі в момент t_us (лінійна інтерполяція; поза історією — найближчий край). */
static inline float axhist_at(const axhist_t *h, uint32_t t_us) {
    if (h->count == 0) return 0;
    int i = (h->head - 1 + AXHIST_N) % AXHIST_N;          /* найновіший */
    if ((int32_t)(t_us - h->t[i]) >= 0) return h->a[i];
    for (int k = 1; k < h->count; k++) {
        int j = (i - 1 + AXHIST_N) % AXHIST_N;            /* старіший */
        if ((int32_t)(t_us - h->t[j]) >= 0) {
            float span = (float)(int32_t)(h->t[i] - h->t[j]);
            float w = span > 0 ? (float)(int32_t)(t_us - h->t[j]) / span : 0;
            return h->a[j] + w * (h->a[i] - h->a[j]);
        }
        i = j;
    }
    return h->a[i];                                       /* старіше за всю історію */
}
#endif
