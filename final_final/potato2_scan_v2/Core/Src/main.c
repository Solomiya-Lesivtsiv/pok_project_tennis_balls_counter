/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
#include "track.h"     /* прийом цілі з VISION (USART6) і стеження */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ===================== РЕЖИМ СКАНУВАННЯ ПОШУКУ ЦІЛІ =====================
   Велика вісь (roll, CubeMars GL60-II) крутиться безперервно, мала вісь (pitch, ESC1) безперервно хитається.
   Разом виходить спіраль/растр. Швидкості рахуються у scan_init() з параметрів нижче так, щоб між проходами не було дірок.
   Основа: прошивка, яка в нас працює (CAN 1 Мбіт/с, ESC1 0x300/0x380, CubeMars ID 1, ENTER/EXIT). */

/* ---- Параметри сканування. TODO = підставити реальні значення ---- */
#define FOV_H_DEG         20.0f   /* TODO: горизонтальне поле зору сенсора, град */
#define FOV_V_DEG         15.0f   /* TODO: вертикальне поле зору сенсора, град */
#define SCAN_OVERLAP      0.25f   /* перекриття сусідніх проходів (0.25 = 25%) */
#define PITCH_LO_RAD     -1.8f
#define PITCH_HI_RAD      1.2f  /* верхня межа ходу малої осі, рад. Якщо вісь "зупиняється на секунду" біля одного краю -- там упор:
                                     зменшіть хід з цього боку на 0.05..0.1 (LO менш від'ємне або HI менше) */
/* межі, обрізані до PITCH_LIMIT_RAD ЗАЗДАЛЕГІДЬ: цілі за лімітом не буває, тому "мертвої зони" з зупинкою на краю немає */
#define PITCH_LO_EFF      ((PITCH_LO_RAD) < -(PITCH_LIMIT_RAD) ? -(PITCH_LIMIT_RAD) : (PITCH_LO_RAD))
#define PITCH_HI_EFF      ((PITCH_HI_RAD) >  (PITCH_LIMIT_RAD) ?  (PITCH_LIMIT_RAD) : (PITCH_HI_RAD))
#define PITCH_AMP_RAD     ((PITCH_HI_EFF - PITCH_LO_EFF) * 0.5f)
#define PITCH_CENTER_RAD  ((PITCH_HI_EFF + PITCH_LO_EFF) * 0.5f)
#define PITCH_ACCEL       8.0f    /* прискорення малої осі на розвороті, рад/с^2 (менше = плавніше, менше шуму) */
#define SENSOR_EXPOSURE_S 0.010f  /* TODO: час експозиції/кадру сенсора, с */
#define BLUR_FRAC         0.25f   /* за час кадру ціль не має зміщуватись більше ніж на цю частку поля зору */
#define PITCH_MAX_SPEED   0.45f
#define BIG_SPEED_MANUAL  1.2f  /* рад/с: задати швидкість великої осі вручну (0 = авто з покриття). Більше за авто = між проходами малої осі
                                     з'являються дірки, мала вісь при цьому йде на макс. швидкості */
#define BIG_MAX_SPEED     2.0f    /* макс швидкість великої осі, рад/с (для першого тесту краще 1.0) */
#define BIG_ACCEL         1.0f    /* розгін/гальмування великої осі, рад/с^2 */
#define ROLL_RANGE_RAD    3.3f   /* ТІЛЬКИ режим 1 (позиція-швидкість): ПОШУК їздить туди-сюди в межах +-цього від НУЛЯ шкали мотора
                                     (~1 оберт = усі напрямки). Стеженню лишається вся шкала +-12 рад.
                                     У режимі 2 (швидкість) крутиться безперервно по колу */
#define ROLL_DIR          1.0f    /* -1.0f щоб крутити велику вісь у інший бік */
#define PITCH_DIR         1.0f    /* -1.0f щоб інвертувати малу вісь */

/* ---- Мотор roll: CubeMars GL60-II ---- */
#define ROLL_NODE_ID     1        /* CAN ID мотора */
#define ROLL_MODE        2        /* бажаний режим: 2 = швидкість (безперервне обертання), 1 = позиція-швидкість.
                                     Прошивка сама перевіряє, на якому режимі мотор відповідає, і працює в ньому */
#define CTRL_PERIOD_MS   1U       /* період циклу керування, мс: 1 = 1 кГц, 10 = старі ~100 Гц */
#define ROLL_TRY_OTHER_MODE 1    /* 1 = якщо мотор не відповів у ROLL_MODE, пробувати інший режим (2<->1). 0 = тільки ROLL_MODE */
#define ROLL_LINK_MS     200U     /* немає відповіді мотора довше -> зв'язок втрачено */
#define ROLL_BLIND_FALLBACK 1     /* 1 = мотор не відповів за ~6 с: працювати "наосліп" (ENTER + рух, як програма CubeMars).
                                     0 = не крутити велику вісь, поки мотор не відповість */
/* ---- Мала вісь: ESC1 ---- */
#define ESC1_STATE_ID    0x380U   /* ESC1 -> Stellar: [float кут][стан][seq][faults u16], кожні 10 мс */
#define ESC1_CMD_ID      0x300U   /* Stellar -> ESC1: [float кут][cmd 0 стоп/1 рух/2 скинути fault][seq] */
#define PITCH_LIMIT_RAD  2.5f     /* жорстка межа цілі малої осі (= CAN_ANGLE_LIMIT_RAD в ESC1, обидва 2.5) */
#define PITCH_LINK_MS    500U     /* немає кадрів ESC1 довше -> стоп */
#define PITCH_AUTO_ACK   1        /* 1 = якщо ESC1 повідомляє fault, раз на 1 с слати "скинути fault" (cmd 2) */
#define LED_G            GPIO_PIN_3   /* PE3 зелений */
#define LED_B            GPIO_PIN_4   /* PE4 синій */
/* діапазони зворотного зв'язку мотора: PMAX 12.5, VMAX 30, TMAX 10 (мануал розд. 5.4) */
#define P_MIN  (-12.5f)
#define P_MAX  ( 12.5f)
#define V_MIN  (-200.0f)
#define V_MAX  ( 200.0f)
#define T_MIN  (-10.0f)
#define T_MAX  ( 10.0f)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan1;

UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
FDCAN_TxHeaderTypeDef tx_hdr;
static const uint8_t CMD_ENTER[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
static const uint8_t CMD_EXIT[8]  = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
static const uint8_t CMD_CLEAR[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
/* 0xFE (set zero) свідомо НЕ використовуємо */
uint8_t  roll_node   = ROLL_NODE_ID;     /* CAN ID, на який шлемо */
uint32_t roll_prefix = ROLL_MODE;        /* префікс режиму в ID кадру: 1 = позиція-швидкість, 2 = швидкість */
float    roll_pos = 0.0f, roll_vel = 0.0f, roll_torque = 0.0f;   /* зворотний зв'язок мотора */
uint8_t  roll_err = 0, roll_temp_drv = 0, roll_temp_mot = 0;
uint32_t roll_rx_count = 0, roll_last_rx_ms = 0, roll_rx_id = 0;
uint32_t can_tx_ok = 0, can_tx_fail = 0; /* кадри з ACK / без ACK */
uint32_t tx_last_buf = 0;
uint8_t  roll_blind = 0;                 /* 1 = мотор не відповів, працюємо наосліп */

/* pitch (ESC1) */
float    esc_angle = 0.0f;
uint8_t  esc_state = 0, esc_seq = 0;
uint16_t esc_faults = 0;
uint32_t esc_rx_count = 0, esc_last_rx_ms = 0;

/* ---- Керування скануванням (можна міняти в Live Expressions) ---- */
volatile uint8_t scan_enable  = 1;   /* 0 = стоп обох осей */
volatile uint8_t target_found = 0;   /* 1 = ціль знайдена: скан зупиняється, осі тримають позицію (виставляє інший код) */
volatile uint8_t pitch_enable = 1;   /* 0 = мала вісь вільна (cmd 0) */

/* ---- Розраховані параметри (дивитись у Live Expressions) ---- */
float scan_big_w = 0.0f;         /* швидкість великої осі, рад/с */
float scan_pitch_v = 0.0f;       /* швидкість малої осі, рад/с */
float scan_pitch_amp = 0.0f;     /* фактична амплітуда малої осі, рад */
float scan_full_turn_s = 0.0f;   /* час одного оберту великої осі, с */
float scan_pitch_period_s = 0.0f;/* період хитання малої осі, с */
float scan_row_step_deg = 0.0f;  /* крок по азимуту між проходами, град (має бути <= FOV_H*(1-перекриття)) */

float big_w_cur = 0.0f;          /* поточна (з розгоном) швидкість великої осі */
float big_dir   = 1.0f;          /* напрям великої осі (змінюється лише в режимі 1 на межах) */
float big_pos   = 0.0f;          /* режим 1: інтегрована ціль-позиція, рад (абсолютна, шкала мотора) */
float pitch_cmd = 0.0f;          /* поточна ціль малої осі, рад */
float pitch_dir = 1.0f;
float pitch_v_cur = 0.0f;        /* поточна швидкість малої осі (з розгоном), рад/с */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void led(uint16_t pin, int on)
{
  HAL_GPIO_WritePin(GPIOE, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* n коротких спалахів, потім пауза 1.2 с. Повертає 1 = світити зараз */
static int blink_code(uint32_t n, uint32_t now)
{
  uint32_t period = n * 400U + 1200U;
  uint32_t t = now % period;
  return (t < n * 400U) && ((t % 400U) < 200U);
}

static float minf3(float a, float b, float c) { float m = a < b ? a : b; return m < c ? m : c; }

static float uint_to_float(uint32_t x, float x_min, float x_max, int bits)
{
  return ((float)x) * (x_max - x_min) / (float)((1U << bits) - 1U) + x_min;
}

/* Розрахунок швидкостей: покриття без дірок + обмеження двигунів + розмиття за час кадру */
static void scan_init(void)
{
  const float d2r = 0.01745329252f;
  float fov_h = FOV_H_DEG * d2r, fov_v = FOV_V_DEG * d2r;
  float A = PITCH_AMP_RAD;
  if (A > PITCH_LIMIT_RAD) A = PITCH_LIMIT_RAD;
  if (A < 0.01f) A = 0.01f;
  float step = fov_h * (1.0f - SCAN_OVERLAP);                 /* макс. зсув по азимуту між проходами */

  float vp_max = minf3(PITCH_MAX_SPEED, 1.9f, BLUR_FRAC * fov_v / SENSOR_EXPOSURE_S);  /* найшвидша мала вісь */
  float a  = PITCH_ACCEL;
  float vp = vp_max;
  float Th = 2.0f * A / vp + vp / a;                          /* час одного проходу -A -> +A з розгоном/гальмуванням */
  float w_cov  = step / Th;                                   /* велика вісь, яку дозволяє покриття */
  float w_blur = BLUR_FRAC * fov_h / SENSOR_EXPOSURE_S;       /* ... і розмиття по горизонталі */
  float w = minf3(w_cov, BIG_MAX_SPEED, w_blur);
  if (w < w_cov) {                                            /* велика вісь обмежена: мала вісь повільніша, щоб не було зайвого перекриття */
    Th = step / w;
    float disc = Th * Th * a * a - 8.0f * A * a;
    if (disc >= 0.0f) vp = (Th * a - sqrtf(disc)) * 0.5f;
  }

  if (BIG_SPEED_MANUAL > 0.0f) {                              /* ручна швидкість великої осі: мала вісь на максимумі */
    w  = minf3(BIG_SPEED_MANUAL, BIG_MAX_SPEED, w_blur);
    vp = vp_max;
    Th = 2.0f * A / vp + vp / a;
  }

  scan_big_w = w; scan_pitch_v = vp; scan_pitch_amp = A;
  scan_full_turn_s = 6.2831853f / w;
  scan_pitch_period_s = 2.0f * Th;
  scan_row_step_deg = (w * Th) / d2r;
}

/* Відправити кадр і запам'ятати, в який TX-буфер він ліг (для перевірки ACK) */
static void roll_send_raw(const uint8_t *d)
{
  tx_hdr.Identifier = (roll_prefix << 8) | roll_node;         /* ID = (режим<<8) | CAN ID, мануал розд. 5 */
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, (uint8_t *)d) == HAL_OK)
    tx_last_buf = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}

static void can_check_last_tx(void)
{
  if (tx_last_buf == 0) return;
  if (hfdcan1.Instance->TXBTO & tx_last_buf) can_tx_ok++;
  else                                        can_tx_fail++;
  tx_last_buf = 0;
}

/* режим 1, мануал 5.2: float позиція (рад) + float швидкість (рад/с), little-endian */
static void roll_send_posvel(float pos, float vel)
{
  uint8_t b[8];
  memcpy(b, &pos, 4);
  memcpy(b + 4, &vel, 4);
  roll_send_raw(b);
}

/* режим 2, мануал 5.3: тільки float швидкість (рад/с), 4 байти */
static void roll_send_vel(float vel)
{
  uint8_t b[8] = {0};
  memcpy(b, &vel, 4);
  tx_hdr.DataLength = FDCAN_DLC_BYTES_4;
  roll_send_raw(b);
  tx_hdr.DataLength = FDCAN_DLC_BYTES_8;
}

/* Прочитати всі кадри з RX FIFO. Відповідь GL60 = 8 байт, мануал 5.4 */
static void roll_poll(void)
{
  FDCAN_RxHeaderTypeDef h;
  uint8_t d[8];
  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, d) != HAL_OK) break;
    if (h.Identifier == ESC1_STATE_ID) {                      /* це ESC1 (pitch), не GL60 */
      memcpy(&esc_angle, d, 4);
      esc_state  = d[4];
      esc_faults = (uint16_t)(d[6] | (d[7] << 8));
      esc_rx_count++;
      esc_last_rx_ms = HAL_GetTick();
      continue;
    }
    if (h.DataLength != FDCAN_DLC_BYTES_8) continue;
    if (roll_rx_count == 0) roll_node = d[0] & 0x0F;          /* перший кадр: беремо ID мотора з відповіді */
    else if ((d[0] & 0x0F) != (roll_node & 0x0F)) continue;   /* чужий кадр */
    roll_rx_id    = h.Identifier;                             /* очікуємо 0x000 = Master ID */
    roll_err      = d[0] >> 4;
    roll_pos      = uint_to_float(((uint32_t)d[1] << 8) | d[2], P_MIN, P_MAX, 16);
    roll_vel      = uint_to_float(((uint32_t)d[3] << 4) | (d[4] >> 4), V_MIN, V_MAX, 12);
    roll_torque   = uint_to_float((((uint32_t)d[4] & 0xF) << 8) | d[5], T_MIN, T_MAX, 12);
    roll_temp_drv = d[6];
    roll_temp_mot = d[7];
    roll_rx_count++;
    roll_last_rx_ms = HAL_GetTick();
  }
}

/* Команда ESC1 (pitch): кут, рад + cmd */
static void esc_send(float angle, uint8_t cmd)
{
  uint8_t d[8] = {0};
  memcpy(d, &angle, 4);
  d[4] = cmd;
  d[5] = esc_seq++;
  uint32_t id = tx_hdr.Identifier;
  tx_hdr.Identifier = ESC1_CMD_ID;
  HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, d);
  tx_hdr.Identifier = id;
}

/* Шле EXIT (безпечно: мотор відпускає вал, руху немає) на ID (prefix<<8)|node протягом ms.
   Повертає 1, якщо мотор відповів (тоді roll_prefix/roll_node лишаються ті, що спрацювали). */
static int roll_probe(uint32_t prefix, uint8_t node, uint32_t ms)
{
  uint32_t rx0 = roll_rx_count;
  uint32_t old_prefix = roll_prefix;
  uint8_t  old_node = roll_node;
  roll_prefix = prefix;
  roll_node = node;
  for (uint32_t t = 0; t < ms; t += 20U) {
    roll_send_raw(CMD_EXIT);
    HAL_Delay(20);
    can_check_last_tx();
    roll_poll();
    led(LED_B, ((HAL_GetTick() / 100U) & 1U));            /* синій мерехтить = іде пошук мотора */
    if (roll_rx_count != rx0) { led(LED_B, 0); return 1; }
  }
  roll_prefix = old_prefix;
  roll_node = old_node;
  led(LED_B, 0);
  return 0;
}

/* Відправити "тримати/їхати" на великій осі залежно від режиму (позиція big_pos для режиму 1, швидкість w) */
static void roll_send_motion(float w)
{
  if (roll_prefix == 2U) {
    roll_send_vel(w);
  } else {
    float vlim = (w < 0.0f ? -w : w) * 1.5f + 0.2f;       /* ліміт швидкості руху до цілі: трохи вище за швидкість сканування */
    roll_send_posvel(big_pos, vlim);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  FDCAN_FilterTypeDef f = {0};
  f.IdType       = FDCAN_STANDARD_ID;
  f.FilterIndex  = 0;
  f.FilterType   = FDCAN_FILTER_MASK;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1 = 0x000;
  f.FilterID2 = 0x000;                                     /* маска 0 = приймаємо всі ID */
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK) Error_Handler();
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                  FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) Error_Handler();
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) Error_Handler();

  tx_hdr.Identifier          = 0;
  tx_hdr.IdType              = FDCAN_STANDARD_ID;
  tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
  tx_hdr.DataLength          = FDCAN_DLC_BYTES_8;
  tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx_hdr.MessageMarker       = 0;

  scan_init();
  track_init(&huart6);                                     /* приймати пакети цілі від VISION */

  /* ===== Таблиця LED (PE3 = G, PE4 = B) =====
     Старт:           G -> B -> G+B разом (по 0.15 с)  = прошивка запустилась
     Пошук мотора:    B мерехтить (шлемо безпечний EXIT на режими 2 і 1, до ~6 с)
     Мотор знайдено:  G горить 1 с, далі скан
     Не знайдено:     B 3 швидких спалахи і далі "наосліп" (якщо ROLL_BLIND_FALLBACK 1)
     Скан:            G перемикається кожні 25 кадрів від ESC1 = зв'язок з малою віссю живий
                      B горить = fault у ESC1 або помилка мотора roll
     G горить постійно БЕЗ мерехтіння B = Error_Handler (збій ініціалізації HAL) */
  led(LED_G, 1); HAL_Delay(150); led(LED_G, 0);
  led(LED_B, 1); HAL_Delay(150); led(LED_B, 0);
  led(LED_G, 1); led(LED_B, 1); HAL_Delay(150);
  led(LED_G, 0); led(LED_B, 0); HAL_Delay(100);

  /* ===== 1. Пошук мотора: який режим (2 або 1) він слухає =====
     EXIT безпечний: вал вільний, руху немає. Мотор відповів на режимі N -> працюємо в режимі N. */
  {
    uint32_t pref = ROLL_MODE;
    uint32_t alt  = (pref == 2U) ? 1U : 2U;
    for (int pass = 0; pass < 4 && roll_rx_count == 0; pass++) {
      if (roll_probe(pref, ROLL_NODE_ID, 300U)) break;
      if (ROLL_TRY_OTHER_MODE && roll_probe(alt,  ROLL_NODE_ID, 300U)) break;
    }
    if (roll_rx_count == 0) {
      roll_prefix = ROLL_MODE;
      if (ROLL_BLIND_FALLBACK) {
        roll_blind = 1;                                    /* як у прошивці, що працює: ENTER + рух, без відповіді мотора */
        for (int i = 0; i < 3; i++) { led(LED_B, 1); HAL_Delay(100); led(LED_B, 0); HAL_Delay(100); }
      } else {
        while (roll_rx_count == 0) {                       /* чекаємо мотор, мала вісь теж стоїть */
          if (roll_probe(ROLL_MODE, ROLL_NODE_ID, 1000U)) break;
          if (ROLL_TRY_OTHER_MODE && roll_probe(alt,       ROLL_NODE_ID, 1000U)) break;
        }
      }
    }
  }

  /* ===== 2. Підготовка великої осі: скинути помилки, ціль = поточне положення, ENTER ===== */
  float origin = 0.0f;                                     /* режим 1: центр (поточне положення; наосліп = абсолютний 0 мотора!) */
  if (!roll_blind) {
    led(LED_G, 1);
    roll_send_raw(CMD_CLEAR);
    HAL_Delay(20);
    roll_poll();
    origin = roll_pos;
  }
  big_pos = origin;
  roll_send_motion(0.0f);                                  /* швидкість 0 / позиція = origin, щоб після ENTER не було ривка */
  HAL_Delay(10);
  for (int i = 0; i < 3; i++) { roll_send_raw(CMD_ENTER); HAL_Delay(10); }   /* ENTER кілька разів: кадр міг загубитись */
  for (int i = 0; i < 30; i++) {                           /* 0.3 с тримаємо стартове положення */
    roll_send_motion(0.0f);
    HAL_Delay(10);
    roll_poll();
  }
  led(LED_G, 0);
  uint32_t last_ms = HAL_GetTick();
  uint32_t exit_ms = 0, ack_ms = 0;
  uint32_t blink_mark = esc_rx_count;
  uint8_t  in_mode = 1;
  roll_last_rx_ms = last_ms;                               /* пауза вище не рахується як втрата зв'язку */
  float big_lo = -ROLL_RANGE_RAD, big_hi = ROLL_RANGE_RAD;   /* пошук: ~1 оберт навколо нуля шкали мотора */
  float trk_lo = P_MIN + 0.5f, trk_hi = P_MAX - 0.5f;        /* стеження: вся шкала мотора (-12..+12 рад) */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    roll_poll();
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - last_ms) * 0.001f;
    last_ms = now;
    if (dt > 0.1f) dt = 0.1f;

    uint8_t esc_ok  = (esc_rx_count > 0) && (now - esc_last_rx_ms < PITCH_LINK_MS) && (esc_faults == 0);
    uint8_t roll_ok = roll_blind || (((now - roll_last_rx_ms) < ROLL_LINK_MS) && (roll_err < 8U));
    /* --- ціль з камери: track вирішує, чи стежимо (тоді скан зупиняється) --- */
    uint8_t tracking = (uint8_t)track_step(roll_pos, !roll_blind && roll_ok, esc_angle, esc_ok);
    target_found = tracking;
    uint8_t scan_run = scan_enable && !target_found && esc_ok && roll_ok;   /* зв'язку з будь-якою віссю нема -> обидві стоять */

    /* --- велика вісь: плавний розгін до scan_big_w, безперервне обертання --- */
    if (roll_ok) {
      if (!in_mode) {                                      /* повернення після EXIT: стартуємо з поточного положення */
        if (!roll_blind) big_pos = roll_pos;
        big_w_cur = 0.0f;
        roll_send_motion(0.0f);
        roll_send_raw(CMD_ENTER);
        in_mode = 1;
      }
      if (roll_prefix == 1U) {                             /* режим 1: пошук їздить туди-сюди в межах [big_lo, big_hi] */
        if (big_pos >= big_hi) big_dir = -1.0f;
        if (big_pos <= big_lo) big_dir =  1.0f;
      }
      float w_want = scan_run ? (ROLL_DIR * big_dir * scan_big_w) : 0.0f;
      float dw = BIG_ACCEL * dt;
      if (big_w_cur < w_want - dw)      big_w_cur += dw;
      else if (big_w_cur > w_want + dw) big_w_cur -= dw;
      else                              big_w_cur = w_want;
      if (roll_prefix == 1U) big_pos += big_w_cur * dt;
      if (tracking) {                                      /* стеження: ціль і швидкість дає track */
        float tp, tv;
        track_roll(&tp, &tv);
        if (roll_prefix == 1U) {
          /* край шкали мотора (+-12 рад): НЕ обрізати (було "стіна" на 12.0), а взяти той самий напрям на оберт назад */
          while (tp > trk_hi) tp -= 6.2831853f;
          while (tp < trk_lo) tp += 6.2831853f;
          roll_send_posvel(tp, fabsf(tv) * 1.5f + 0.3f);
        } else {
          roll_send_vel(tv);
        }
        big_pos = roll_pos;                                /* скан потім продовжиться звідси */
        big_w_cur = 0.0f;
      } else {
        roll_send_motion(big_w_cur);
      }
    } else {
      /* Помилка/втрата зв'язку з мотором: EXIT кожні 100 мс (мотор відпускає вал). УВАГА: CAN Timeout = 0,
         тобто якщо кадри фізично не доходять, мотор триматиме останню команду. */
      big_w_cur = 0.0f;
      if (now - exit_ms >= 100U) { exit_ms = now; roll_send_raw(CMD_EXIT); }
      in_mode = 0;
    }

    /* --- мала вісь: хитання між -A і +A з плавним розгоном/гальмуванням на розвороті (менше шуму і ривків) --- */
    {
      float A = scan_pitch_amp;
      if (scan_run) {
        float remain = (pitch_dir > 0.0f) ? (A - pitch_cmd) : (pitch_cmd + A);       /* скільки лишилось до краю */
        float stop   = pitch_v_cur * pitch_v_cur / (2.0f * PITCH_ACCEL);             /* гальмівний шлях */
        if (remain <= stop + 0.002f && pitch_v_cur * pitch_dir > 0.0f) pitch_dir = -pitch_dir;
      }
      float v_des = scan_run ? (pitch_dir * scan_pitch_v) : 0.0f;
      float dv = PITCH_ACCEL * dt;
      if (pitch_v_cur < v_des - dv)      pitch_v_cur += dv;
      else if (pitch_v_cur > v_des + dv) pitch_v_cur -= dv;
      else                               pitch_v_cur = v_des;
      pitch_cmd += pitch_v_cur * dt;
      if (pitch_cmd >  A) { pitch_cmd =  A; }
      if (pitch_cmd < -A) { pitch_cmd = -A; }
    }
    if (pitch_enable && esc_ok) {
      float t = pitch_cmd * PITCH_DIR + PITCH_CENTER_RAD;
      if (tracking) {                                      /* стеження: кут малої осі дає track */
        t = track_pitch();
        if (t > TRK_PITCH_MAX) t = TRK_PITCH_MAX;   /* стеження: повний хід, не смуга скану */
        if (t < TRK_PITCH_MIN) t = TRK_PITCH_MIN;
        pitch_cmd = (t - PITCH_CENTER_RAD) * PITCH_DIR;    /* скан потім продовжиться звідси */
        pitch_v_cur = 0.0f;
      }
      track_note_cmd(roll_prefix == 1U ? big_pos : roll_pos, t);
      if (t >  PITCH_LIMIT_RAD) { t =  PITCH_LIMIT_RAD; }
      if (t < -PITCH_LIMIT_RAD) { t = -PITCH_LIMIT_RAD; }
      esc_send(t, 1);
    } else if (PITCH_AUTO_ACK && esc_faults != 0 && now - ack_ms >= 1000U) {
      ack_ms = now;
      esc_send(0.0f, 2);                                   /* скинути fault ESC1 */
    } else {
      esc_send(0.0f, 0);                                   /* стоп, мала вісь вільна */
    }

    /* --- світлодіоди --- */
    if (esc_rx_count - blink_mark >= 25U) {                /* G перемикається кожні 25 кадрів ESC1 */
      blink_mark = esc_rx_count;
      HAL_GPIO_TogglePin(GPIOE, LED_G);
    }
    led(LED_B, (esc_faults != 0) || (!roll_blind && roll_err >= 8U));

    while (HAL_GetTick() - now < CTRL_PERIOD_MS) { }       /* 1 кГц (було HAL_Delay(10) = ~91 Гц) */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 10;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 1;
  hfdcan1.Init.NominalSyncJumpWidth = 16;
  hfdcan1.Init.NominalTimeSeg1 = 63;
  hfdcan1.Init.NominalTimeSeg2 = 16;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 8;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 8;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart6, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart6, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CAN_SILENT_GPIO_Port, CAN_SILENT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE3 PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : CAN_SILENT_Pin */
  GPIO_InitStruct.Pin = CAN_SILENT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CAN_SILENT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
