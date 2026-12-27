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
#define TRK_GEOMETRY_POLAR 1       /* 1 = при pitch=0 камера дивиться ВЗДОВЖ осі великого мотора (так у нас, 2026-12-11).
                                      0 = штатив: велика вісь = вліво-вправо, мала = вгору-вниз (стара формула Анни) */
#define TRK_PITCH_AXIS_RAD 0.0f     /* показ малої осі, коли камера дивиться точно вздовж осі великого мотора.
                                      0 = вмикати живлення, коли камера саме так і стоїть (нуль = положення при ввімкненні) */
#define TRK_SWAP_XY       0        /* 1 = dx керує малою віссю, dy великою (якщо камера повернута на 90°) */
#define TRK_SIGN_ROLL     (-1.0f)  /* КАЛІБРОВАНО 2026-12-11 з tel.txt (5 проходів пляшки, похибка 0,26°) */
#define TRK_SIGN_PITCH    (-1.0f)  /* КАЛІБРОВАНО 2026-12-11 з tel.txt */
#define TRK_CONF_MIN      64       /* впевненість 0..255 (64 = 0,25). 2026-12-11: було 128, нові моделі дають нижчі оцінки */
#define TRK_ACQ_FRAMES    2        /* стільки детекцій в одному місці -> захоплення (не обов'язково кадри поспіль) */
#define TRK_ACQ_GAP_MS    300U     /* пропуски між ними до стількох мс дозволені */
#define TRK_ACQ_SPREAD_DEG 3.0f    /* ці кадри мають бути поруч (у світових кутах) */
#define TRK_ACQ_RATE      0.8f     /* рад/с: з якою швидкістю наводимось під час захоплення (2026-12-11: 0.3 -> 0.8) */
#define TRK_ACQ_DONE_DEG  2.0f     /* похибка менша -> СТЕЖЕННЯ */
#define TRK_LOST_MS       300U     /* немає цілі довше -> ВТРАТА */
#define TRK_GIVEUP_MS     3000U    /* немає цілі довше -> СКАН. 2026-12-11: було 800, камера в центрі губить детекцію на ~1 с */
#define TRK_LEAD_S        0.030f   /* прогноз уперед на затримку мотора, с */
#define TRK_ALPHA         0.6f     /* α-β-фільтр. 0.7/0.3 гойдало, 0.4/0.05 відставало від рухомої цілі */
#define TRK_BETA          0.15f
#define TRK_ROLL_KP       2.2f     /* швидкість = ff + KP*(ціль - кут), 1/с. 3.0 гойдало, 1.5 відставало */
#define TRK_ROLL_VMAX     1.5f     /* обмеження швидкості великої осі під час стеження, рад/с (2026-12-11: 0.5 -> 1.5) */
#define TRK_TELEM_MS      100U     /* телеметрія в TX6 (видно на VISION: cat /dev/ttyS3) */

/* ===== Автоматичне відпускання цілі -> СКАН (без участі людини) =====
   Відстань камера не міряє, тому "далеко" = маленька рамка. М'яч 6,7 см при 0,0755°/пікс:
   відстань ≈ 51 / розмір_пікс метрів (10 пікс ≈ 5 м, 6 пікс ≈ 8,5 м). Тепловізор розмиває м'яч,
   тому реальна рамка більша — пороги ПІДІБРАТИ на досліді (телеметрія показує розмір). */
#define TRK_FAR_SIZE_PX    6       /* рамка менша за це TRK_FAR_FRAMES кадрів поспіль -> "задалеко", відпустити. 0 = вимкнено */
#define TRK_FAR_FRAMES     5
#define TRK_NEAR_SIZE_PX   8       /* нову ціль захоплюємо лише якщо рамка >= цього (гістерезис, щоб не хапати ту саму знову) */
#define TRK_FAST_RAD_S     2.5f    /* ціль рухається швидше, ніж осі встигають (рад/с) TRK_FAST_MS поспіль -> відпустити. 0 = вимкнено */
#define TRK_FAST_MS        300U
#define TRK_PITCH_MIN     (-1.8f)  /* хід малої осі (= PITCH_LO_RAD/PITCH_HI_RAD у main.c): ціль за межами ходу -> відпустити */
#define TRK_PITCH_MAX     ( 1.2f)
#define TRK_OUT_MS         300U    /* стільки часу поспіль за межами ходу -> відпустити */

/* Причина останнього відпускання (видно в телеметрії, останнє поле) */
typedef enum { TRK_REL_NONE = 0, TRK_REL_LOST, TRK_REL_FAR, TRK_REL_FAST, TRK_REL_RANGE, TRK_REL_AXES } trk_release_t;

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
trk_release_t track_last_release(void);
#endif
