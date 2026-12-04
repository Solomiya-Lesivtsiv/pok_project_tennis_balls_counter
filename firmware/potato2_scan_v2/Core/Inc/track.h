/*
 * track — прийом цілі з VISION (USART6) і стеження за нею на Stellar.
 * Сканування спіраллю лишається як було (main.c); цей модуль лише вирішує,
 * коли ціль знайдена, і дає кути для обох осей, поки йде стеження.
 *
 * Стани: СКАН -> ЗАХОПЛЕННЯ -> СТЕЖЕННЯ -> ВТРАТА -> (СТЕЖЕННЯ або СКАН)
 */
#ifndef TRACK_H
#define TRACK_H
#include "main.h"
#include <stdint.h>

/* ===== Налаштування (міняти тут) ===== */
#define TRK_BAUD          115200   /* має збігатися з tracker_cam -b і з USART6 у CubeMX */
#define TRK_SWAP_XY       0        /* 1 = dx керує малою віссю, dy великою (якщо камера повернута на 90°) */
#define TRK_SIGN_ROLL     (+1.0f)  /* -1, якщо при цілі праворуч велика вісь їде вліво (від цілі) */
#define TRK_SIGN_PITCH    (+1.0f)  /* -1, якщо при цілі вгорі мала вісь їде вниз (від цілі) */
#define TRK_CONF_MIN      128      /* впевненість 0..255 (128 = 0,5) */
#define TRK_ACQ_FRAMES    3        /* стільки кадрів поспіль з ціллю -> захоплення */
#define TRK_ACQ_SPREAD_DEG 3.0f    /* ці кадри мають бути поруч (у світових кутах) */
#define TRK_ACQ_RATE      1.0f     /* рад/с: з якою швидкістю наводимось під час захоплення */
#define TRK_ACQ_DONE_DEG  2.0f     /* похибка менша -> СТЕЖЕННЯ */
#define TRK_LOST_MS       300U     /* немає цілі довше -> ВТРАТА */
#define TRK_GIVEUP_MS     800U     /* немає цілі довше -> СКАН */
#define TRK_LEAD_S        0.030f   /* прогноз уперед на затримку мотора, с */
#define TRK_ALPHA         0.7f     /* α-β-фільтр (камера 30 к/с), з симуляції */
#define TRK_BETA          0.3f
#define TRK_ROLL_KP       3.0f     /* режим швидкості GL60: швидкість = ff + KP*(ціль - кут), 1/с */
#define TRK_ROLL_VMAX     3.0f     /* обмеження швидкості великої осі під час стеження, рад/с */
#define TRK_TELEM_MS      100U     /* телеметрія в TX6 (видно на VISION: cat /dev/ttyS3) */

typedef enum { TRK_SCAN = 0, TRK_ACQUIRE, TRK_TRACK, TRK_LOST } trk_state_t;

/* Викликати один раз після scan_init(), передати &huart6 */
void track_init(UART_HandleTypeDef *hu);

/* Викликати кожен цикл main (до розрахунку scan_run).
   roll_pos/pitch_pos — поточні кути осей, рад; *_ok — є свіжий зворотний зв'язок осі.
   Повертає 1, якщо зараз стежимо (тоді main бере команди з track_roll()/track_pitch()). */
int  track_step(float roll_pos, int roll_ok, float pitch_pos, int pitch_ok);

/* Команди осям, коли track_step() повернув 1:
   roll: pos — ціль, рад (для режиму позиція-швидкість), vel — швидкість, рад/с (для режиму швидкості);
   pitch: кут для esc_send(), рад */
void track_roll(float *pos, float *vel);
float track_pitch(void);

/* Для телеметрії: що зараз надсилає main */
void track_note_cmd(float roll_cmd, float pitch_cmd);

trk_state_t track_state(void);
#endif
