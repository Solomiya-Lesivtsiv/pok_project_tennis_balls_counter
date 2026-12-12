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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ===== Мотор roll: CubeMars GL60-II, версія прошивки v2 (28.11.2026) =====
   ПЕРЕВІРЕНО 28.11 по UART (програма CubeMars): CAN ID 0x01, Master ID 0x00, режим 2 у програмі
   = позиція-швидкість (у CAN-протоколі це префікс 1, кадр на ID 0x101), CAN Timeout 0,
   PMAX 12.5, VMAX 30, TMAX 10.
   ПЕРЕВІРЕНО по мануалу (розд. 5): CAN 1 Мбіт/с ФІКСОВАНО, стандартний кадр, ID = (режим<<8) | CAN ID,
   відповідь мотора приходить на Master ID, байт 0 = ERR<<4 | CAN ID.
   ВАЖЛИВО: CAN Timeout = 0, тобто мотор САМ не зупиняється, якщо Stellar замовк. */
#define ROLL_NODE_ID     1        /* CAN ID мотора */
#define ROLL_MODE        1        /* 0 = MIT, 1 = позиція-швидкість (зараз у моторі), 2 = швидкість */
#define ROLL_VMAX        1.0f     /* режим 1: обмеження швидкості руху, рад/с (мануал 5.2: v_des = макс. швидкість) */
#define ROLL_VKP         2.0f     /* режим 2: швидкість = VKP*(ціль - позиція), 1/с */
#define ROLL_KP          2.0f     /* режим 0 (MIT): Н*м/рад */
#define ROLL_KD          0.1f     /* режим 0 (MIT): Н*с/рад. НІКОЛИ 0 при керуванні позицією */
#define ROLL_DEMO        1        /* 1 = тест: ціль 0 / +A / 0 / -A кожні ROLL_DEMO_MS (відносно положення при старті) */
#define ROLL_DEMO_AMP    0.3f     /* A, рад (~17 градусів) */
#define ROLL_DEMO_MS     4000U
#define ROLL_DIR         1.0f     /* -1.0f щоб інвертувати напрям */
#define ROLL_LIMIT_RAD   0.5f     /* ціль ніколи не далі за це від стартового положення, рад */
#define ROLL_SLEW_RAD_S  0.5f     /* ціль змінюється не швидше за це, рад/с */
#define ROLL_LINK_MS     200U     /* немає відповіді мотора довше -> зв'язок втрачено */
#define ROLL_BLIND       1        /* 1 = ПРОСТИЙ РЕЖИМ: шлемо ENTER + рух одразу, НЕ чекаючи відповіді мотора (як програма CubeMars) */
#define ROLL_BLIND_AMP   1.0f     /* простий режим: гойдання +A / -A рад (1 рад ~ 57 градусів), кожні ROLL_DEMO_MS */
#define ROLL_BLIND_V     1.0f     /* простий режим: швидкість, рад/с */
#define ROLL_ID_SCAN     1        /* 1 = якщо кадри підтверджуються (ACK), а мотор мовчить: перебрати ID командою EXIT */
#define ESC1_STATE_ID    0x380U   /* ESC1 -> Stellar: [float кут][стан][seq][faults u16], кожні 10 мс */
#define ESC1_CMD_ID      0x300U   /* Stellar -> ESC1: [float кут][cmd 0 стоп/1 рух/2 скинути fault][seq] */
#define PITCH_ENABLE     1        /* 1 = у простому режимі крутити й pitch (GM2804 через ESC1) */
#define PITCH_AMP        0.5f     /* pitch: гойдання +A / -A рад відносно положення при ввімкненні ESC1 (ESC1 обмежує ±1) */
#define PITCH_DIR        1.0f     /* -1.0f щоб інвертувати */
#define PITCH_LINK_MS    500U     /* немає кадрів ESC1 довше -> стоп */
#define PITCH_LED_DIAG   1        /* 1 = світлодіоди показують стан ESC1 (а не roll): G блимає = кадри 0x380 приходять, B горить = у ESC1 є fault */
#define PITCH_AUTO_ACK   1        /* 1 = якщо ESC1 повідомляє fault, раз на 1 с слати "скинути fault" (cmd 2) */
#define LED_G            GPIO_PIN_3   /* PE3 зелений (перевірено 30.10: на цій платі кольори в hwdef переплутані) */
#define LED_B            GPIO_PIN_4   /* PE4 синій */
/* діапазони MIT і зворотного зв'язку: збігаються з PMAX 12.5 / TMAX 10 з програми; V ±200 з мануалу 5.4 */
#define P_MIN  (-12.5f)
#define P_MAX  ( 12.5f)
#define V_MIN  (-200.0f)
#define V_MAX  ( 200.0f)
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN  (-10.0f)
#define T_MAX  ( 10.0f)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan1;

/* USER CODE BEGIN PV */
FDCAN_TxHeaderTypeDef tx_hdr;
FDCAN_ProtocolStatusTypeDef ps;
static const uint8_t CMD_ENTER[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
static const uint8_t CMD_EXIT[8]  = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
static const uint8_t CMD_CLEAR[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
/* 0xFE (set zero) свідомо НЕ використовуємо */
uint8_t  roll_node   = ROLL_NODE_ID;     /* CAN ID, на який шлемо */
uint32_t roll_prefix = ROLL_MODE;        /* префікс режиму в ID кадру */
float    roll_pos = 0.0f, roll_vel = 0.0f, roll_torque = 0.0f;   /* зворотний зв'язок мотора */
uint8_t  roll_err = 0, roll_temp_drv = 0, roll_temp_mot = 0;
uint32_t roll_rx_count = 0, roll_last_rx_ms = 0, roll_rx_id = 0;
/* діагностика шини */
uint32_t can_tx_ok = 0, can_tx_fail = 0; /* кадри з ACK / без ACK */
uint32_t tx_last_buf = 0;                /* маска TX-буфера останнього кадру */
uint8_t  roll_diag = 0;                  /* 0 ок, 1 немає ACK, 2 ACK є але мотор мовчить, 3 bus-off, 4 мотор в іншому режимі */
/* ---- ІНТЕРФЕЙС ДО НАВЕДЕННЯ: сюди пише Rockchip/FPGA-код (рад, відносно положення при старті) ---- */
volatile float   roll_target_rad = 0.0f;
volatile uint8_t roll_enable = 1;
/* pitch (ESC1), як у stellar-pitch/main.c */
float    esc_angle = 0.0f;
uint8_t  esc_state = 0, esc_seq = 0;
uint16_t esc_faults = 0;
uint32_t esc_rx_count = 0, esc_last_rx_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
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

#if ROLL_MODE == 0                                   /* потрібна лише для MIT */
static uint32_t float_to_uint(float x, float x_min, float x_max, int bits)
{
  float span = x_max - x_min;
  if (x < x_min) x = x_min;
  if (x > x_max) x = x_max;
  uint32_t v = (uint32_t)((x - x_min) * ((float)(1U << bits) / span));
  uint32_t vmax = (1U << bits) - 1U;               /* x == x_max дало б 2^bits -> переповнення */
  return (v > vmax) ? vmax : v;
}
#endif

static float uint_to_float(uint32_t x, float x_min, float x_max, int bits)
{
  return ((float)x) * (x_max - x_min) / (float)((1U << bits) - 1U) + x_min;
}

/* Відправити кадр і запам'ятати, в який TX-буфер він ліг (для перевірки ACK) */
static void roll_send_raw(const uint8_t *d)
{
  tx_hdr.Identifier = (roll_prefix << 8) | roll_node;   /* ID = (режим<<8) | CAN ID, мануал розд. 5 */
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, (uint8_t *)d) == HAL_OK)
    tx_last_buf = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}

/* Чи отримав останній кадр ACK? AutoRetransmission = DISABLE, тому FDCAN робить одну спробу:
   TXBTO = передано успішно (хтось на шині підтвердив), TXBCF без TXBTO = помилка / немає ACK. */
static void can_check_last_tx(void)
{
  if (tx_last_buf == 0) return;
  if (hfdcan1.Instance->TXBTO & tx_last_buf) can_tx_ok++;
  else                                        can_tx_fail++;
  tx_last_buf = 0;
}

#if ROLL_MODE == 0
static void roll_send_mit(float pos, float vel, float kp, float kd, float tff)
{
  uint32_t p = float_to_uint(pos, P_MIN, P_MAX, 16);
  uint32_t v = float_to_uint(vel, V_MIN, V_MAX, 12);
  uint32_t k = float_to_uint(kp, KP_MIN, KP_MAX, 12);
  uint32_t d = float_to_uint(kd, KD_MIN, KD_MAX, 12);
  uint32_t t = float_to_uint(tff, T_MIN, T_MAX, 12);
  uint8_t b[8];
  b[0] = (uint8_t)(p >> 8);
  b[1] = (uint8_t)p;
  b[2] = (uint8_t)(v >> 4);
  b[3] = (uint8_t)(((v & 0xF) << 4) | (k >> 8));
  b[4] = (uint8_t)k;
  b[5] = (uint8_t)(d >> 4);
  b[6] = (uint8_t)(((d & 0xF) << 4) | (t >> 8));
  b[7] = (uint8_t)t;
  roll_send_raw(b);
}
#elif ROLL_MODE == 1
static void roll_send_posvel(float pos, float vel)   /* мануал 5.2: float позиція (рад) + float швидкість (рад/с), little-endian */
{
  uint8_t b[8];
  memcpy(b, &pos, 4);
  memcpy(b + 4, &vel, 4);
  roll_send_raw(b);
}
#else
static void roll_send_vel(float vel)                 /* мануал 5.3: тільки float швидкість, 4 байти */
{
  uint8_t b[8] = {0};
  memcpy(b, &vel, 4);
  tx_hdr.DataLength = FDCAN_DLC_BYTES_4;
  roll_send_raw(b);
  tx_hdr.DataLength = FDCAN_DLC_BYTES_8;
}
#endif

/* Відправити ціль-позицію (абсолютну, рад, у шкалі мотора) в обраному режимі */
static void roll_send_target(float pos)
{
#if ROLL_MODE == 0
  roll_send_mit(pos, 0.0f, ROLL_KP, ROLL_KD, 0.0f);
#elif ROLL_MODE == 1
  roll_send_posvel(pos, ROLL_VMAX);
#else
  float v = ROLL_VKP * (pos - roll_pos);
  if (v >  ROLL_VMAX) v =  ROLL_VMAX;
  if (v < -ROLL_VMAX) v = -ROLL_VMAX;
  roll_send_vel(v);
#endif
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
    led(LED_B, ((HAL_GetTick() / 100U) & 1U));            /* синій мерехтить = іде спроба зв'язку */
    if (roll_rx_count != rx0) { led(LED_B, 0); return 1; }
  }
  roll_prefix = old_prefix;
  roll_node = old_node;
  led(LED_B, 0);
  return 0;
}

/* Показати результат невдалої спроби 3 с (див. таблицю LED у main) */
static void show_diag(uint8_t code)
{
  for (uint32_t t0 = HAL_GetTick(); HAL_GetTick() - t0 < 3000U; ) {
    uint32_t now = HAL_GetTick();
    uint8_t ph = (uint8_t)((now / 250U) & 1U);
    switch (code) {
      case 1:  led(LED_G, 1);  led(LED_B, 0);  break;      /* немає ACK */
      case 2:  led(LED_G, ph); led(LED_B, !ph); break;     /* ACK є, GL60 мовчить */
      default: led(LED_G, 0);  led(LED_B, 1);  break;      /* 3: bus-off */
    }
    HAL_Delay(10);
  }
  led(LED_G, 0);
  led(LED_B, 0);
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

  /* ===== Таблиця LED (PE3 зелений = G, PE4 синій = B) =====
     Старт:             G 0.5 с -> B 0.5 с -> G+B разом 0.5 с  = прошивка v2 запустилась
     Пошук мотора:      B мерехтить 2 с (шлемо EXIT на 0x101)
     Після невдачі 3 с: G горить, B ні             = немає ACK: ніхто на шині не чує Stellar
                        G і B блимають по черзі   = ACK є (хтось на шині, напр. ESC1), але GL60 мовчить
                        B горить, G ні             = bus-off: помилки на шині (CANH/CANL переплутані/закорочені?)
                        ... і знову пошук, по колу (Error_Handler більше не викликається)
     Мотор в іншому режимі: G горить + B N спалахів (1 = MIT, 3 = velocity) -> змінити ROLL_MODE
     Рух:               G перемикається кожні 50 відповідей мотора = зв'язок живий
                        B горить = мотор САМ повідомляє зсув від старту > 0.03 рад (тобто реально поїхав)
     Помилка мотора:    G ні, B N спалахів: 1 OV, 2 UV, 3 OC, 4 MOS OT, 5 обмотка OT, 6 втрата зв'язку, 7 перевантаження
     Втрата зв'язку:    G ні, B повільно блимає 1 Гц
     G горить постійно БЕЗ мерехтіння B взагалі = Error_Handler (збій ініціалізації HAL) */
  led(LED_G, 1); HAL_Delay(500); led(LED_G, 0);
  led(LED_B, 1); HAL_Delay(500); led(LED_B, 0);
  led(LED_G, 1); led(LED_B, 1); HAL_Delay(500);
  led(LED_G, 0); led(LED_B, 0); HAL_Delay(500);

#if ROLL_BLIND && ROLL_MODE == 1
  /* ===== ПРОСТИЙ РЕЖИМ: крутимо мотор, не залежачи від відповіді =====
     1 с слухаємо: якщо мотор відповів, гойдаємо відносно ПОТОЧНОГО положення.
     Якщо мовчить, центр = абсолютний 0 мотора (мотор спершу поїде туди!).
     LED: G перемикається кожні 50 відповідей; B горить = мотор сам повідомив зсув; G+B не горять = відповідей немає. */
  {
    for (int i = 0; i < 50; i++) { roll_send_raw(CMD_EXIT); HAL_Delay(20); roll_poll(); }   /* EXIT = безпечно, лише питаємо позицію */
    float center = (roll_rx_count > 0) ? roll_pos : 0.0f;
    roll_send_posvel(center, ROLL_BLIND_V);
    HAL_Delay(10);
    for (int i = 0; i < 3; i++) { roll_send_raw(CMD_ENTER); HAL_Delay(10); }   /* ENTER кілька разів: кадр без відповіді міг загубитись */
    uint32_t blink_b = roll_rx_count;
    while (1) {
      uint32_t now = HAL_GetTick();
      float tgt = center + ((((now / ROLL_DEMO_MS) & 1U) == 0U) ? ROLL_BLIND_AMP : -ROLL_BLIND_AMP) * ROLL_DIR;
      if (tgt > P_MAX - 0.1f) tgt = P_MAX - 0.1f;
      if (tgt < P_MIN + 0.1f) tgt = P_MIN + 0.1f;
      roll_send_posvel(tgt, ROLL_BLIND_V);              /* кадр 0x101: float позиція + float швидкість, мануал 5.2/5.5 */
      roll_poll();
#if !(PITCH_ENABLE && PITCH_LED_DIAG)
      if (roll_rx_count - blink_b >= 50U) { blink_b = roll_rx_count; HAL_GPIO_TogglePin(GPIOE, LED_G); }
      if (roll_rx_count > 0) { float dp = roll_pos - center; led(LED_B, dp > 0.03f || dp < -0.03f); }
#else
      if (esc_rx_count - blink_b >= 25U) { blink_b = esc_rx_count; HAL_GPIO_TogglePin(GPIOE, LED_G); }   /* ~2 Гц, якщо ESC1 шле кожні 10 мс */
      led(LED_B, esc_faults != 0);
#endif
#if PITCH_ENABLE
      {                                                 /* pitch: рух, лише коли ESC1 на зв'язку і без помилок */
        uint8_t esc_ok = (esc_rx_count > 0) && (now - esc_last_rx_ms < PITCH_LINK_MS) && (esc_faults == 0);
        float pt = ((((now / ROLL_DEMO_MS) & 1U) == 0U) ? PITCH_AMP : -PITCH_AMP) * PITCH_DIR;
        static uint32_t ack_ms = 0;
        if (esc_ok) esc_send(pt, 1);
        else if (PITCH_AUTO_ACK && esc_faults != 0 && now - ack_ms >= 1000U) { ack_ms = now; esc_send(0.0f, 2); }
        else        esc_send(0.0f, 0);                  /* стоп; перші кадри також "стоп", поки ESC1 не відповів */
      }
#endif
      HAL_Delay(20);                                    /* 50 Гц */
    }
  }
#endif

  /* ===== Рукостискання: повторюємо, поки мотор не відповість ===== */
  while (roll_rx_count == 0) {
    can_tx_ok = 0;
    can_tx_fail = 0;
    if (roll_probe(ROLL_MODE, ROLL_NODE_ID, 2000U)) break;
    HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
    if (ps.BusOff) {
      roll_diag = 3;
      HAL_FDCAN_Stop(&hfdcan1);                            /* вихід з bus-off: перезапуск FDCAN */
      HAL_FDCAN_Start(&hfdcan1);
    } else if (can_tx_ok == 0) {
      roll_diag = 1;
    } else {
      roll_diag = 2;
#if ROLL_ID_SCAN
      /* Хтось підтверджує кадри: шукаємо мотор на інших ID (режим 0..2, CAN ID 1..15), тільки EXIT */
      for (uint32_t p = 0; p < 3U && roll_rx_count == 0; p++)
        for (uint8_t n = 1; n <= 15U && roll_rx_count == 0; n++)
          roll_probe(p, n, 60U);
      if (roll_rx_count != 0) break;
#endif
    }
    show_diag(roll_diag);
  }

  /* Мотор відповів, але слухає інший режим: руху не буде, показуємо код */
  if (roll_prefix != ROLL_MODE) {
    roll_diag = 4;
    while (1) {
      uint32_t now = HAL_GetTick();
      led(LED_G, 1);
      led(LED_B, blink_code(roll_prefix + 1U, now));
      HAL_Delay(10);
    }
  }
  roll_diag = 0;

  /* Мотор відповів на EXIT: вал вільний, позиція відома. Скидаємо старі помилки один раз
     (reset Stellar = повторити), задаємо ціль = поточне положення, і лише потім ENTER. */
  led(LED_G, 1);
  roll_send_raw(CMD_CLEAR);
  HAL_Delay(20);
  roll_poll();
  float origin = roll_pos;                                 /* 0 нашого відліку = положення при старті */
  roll_send_target(origin);                                /* щоб після ENTER не було ривка до старої цілі */
  HAL_Delay(10);
  roll_send_raw(CMD_ENTER);
  HAL_Delay(10);
  for (int i = 0; i < 100; i++) {                          /* 1 с тримаємо стартове положення */
    roll_send_target(origin);
    HAL_Delay(10);
    roll_poll();
  }
  led(LED_G, 0);
  float cmd_pos = origin;
  uint8_t in_mode = 1;
  uint32_t last_ms = HAL_GetTick();
  uint32_t exit_ms = 0;
  uint32_t blink_mark = roll_rx_count;
  roll_last_rx_ms = last_ms;                               /* пауза вище не рахується як втрата зв'язку */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    roll_poll();
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - last_ms) * 0.001f;
    last_ms = now;
    uint8_t link_ok = (now - roll_last_rx_ms) < ROLL_LINK_MS;
    uint8_t fault   = (roll_err >= 8U);                    /* 0 вимкн., 1 увімкн.; 8..E = помилки */

#if ROLL_DEMO
    {
      const float demo[4] = {0.0f, ROLL_DEMO_AMP, 0.0f, -ROLL_DEMO_AMP};
      roll_target_rad = demo[(now / ROLL_DEMO_MS) % 4U];
    }
#endif
    if (roll_enable && link_ok && !fault) {
      if (!in_mode) {                                      /* повернення після EXIT: стартуємо з поточного положення */
        cmd_pos = roll_pos;
        roll_send_target(cmd_pos);
        roll_send_raw(CMD_ENTER);
        in_mode = 1;
      }
      float t = roll_target_rad;
      if (t != t) { t = 0.0f; }                            /* NaN захист */
      t *= ROLL_DIR;
      if (t >  ROLL_LIMIT_RAD) { t =  ROLL_LIMIT_RAD; }
      if (t < -ROLL_LIMIT_RAD) { t = -ROLL_LIMIT_RAD; }
      float goal = origin + t;
      if (goal > P_MAX - 0.1f) { goal = P_MAX - 0.1f; }    /* не виходити за шкалу мотора ±12.5 рад */
      if (goal < P_MIN + 0.1f) { goal = P_MIN + 0.1f; }
      float step = ROLL_SLEW_RAD_S * dt;                   /* плавна зміна цілі */
      if (goal > cmd_pos + step) goal = cmd_pos + step;
      if (goal < cmd_pos - step) goal = cmd_pos - step;
      cmd_pos = goal;
      roll_send_target(cmd_pos);

      float dpos = roll_pos - origin;
      led(LED_B, (dpos > 0.03f || dpos < -0.03f));
      if (roll_rx_count - blink_mark >= 50U) {
        blink_mark = roll_rx_count;
        HAL_GPIO_TogglePin(GPIOE, LED_G);
      }
    } else {
      /* Стоп: EXIT кожні 100 мс (мотор відпускає вал). Якщо зв'язок фізично зник, мотор цього
         не почує і триматиме останню ціль, бо CAN Timeout = 0. */
      cmd_pos = roll_pos;
      if (now - exit_ms >= 100U) {
        exit_ms = now;
        roll_send_raw(CMD_EXIT);
      }
      in_mode = 0;
      if (fault) {
        led(LED_G, 0);
        led(LED_B, blink_code((uint32_t)roll_err - 7U, now));
      } else if (!link_ok) {
        led(LED_G, 0);
        led(LED_B, (now / 500U) & 1U);
      } else {                                             /* roll_enable == 0 */
        led(LED_G, 1);
        led(LED_B, 0);
      }
    }
    HAL_Delay(10);                                         /* 100 Гц */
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
