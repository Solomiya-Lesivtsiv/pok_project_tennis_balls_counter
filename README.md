# ПОК: двовісний позиціонер камери

Двовісний позиціонер (Pan/Tilt, не гімбал): знає, де ціль (похибка dX, dY від камери або фотодіода), і повертає камеру до неї за енкодерами. Режими: **пошук по спіралі**, потім **стеження**. Мета: утримувати теплу
пляшку в центрі кадра з мінімальною затримкою.

## Що де лежить

| Папка | Що там | Залізо |
|---|---|---|
| `firmware/stellar/` | **Актуальна** прошивка Stellar: спіраль + стеження, керує обома осями по CAN | Stellar H7V2 (STM32H743) |
| `firmware/esc1-pitch/` | Драйвер малого мотора (MCSDK 6.4.2 + CAN-команди). Проєкт CubeIDE: `esc1-pitch/esc1-pitch/MotorControl/STM32CubeIDE` | B-G431B-ESC1 (STM32G431) + GM2804 + магнітний енкодер |
| `vision/` | Запис відео з тепловізора, конвертація кадрів | Rockchip RV1126 + USB-тепловізор |
| `docs/` | Протокол CAN, підключення, живлення | |
| `archive/` | Старі версії прошивки Stellar і тестові проєкти (не прошивати) | |

## Осі
- **Велика вісь (roll)**: CubeMars GL60-II KV28 (вбудований драйвер і енкодер), CAN, ID 1.
- **Мала вісь (pitch)**: GM2804 через B-G431B-ESC1, CAN 0x300 / 0x380.

Протокол: [docs/can-protocol.md](docs/can-protocol.md).

## Що завантажити й встановити (один раз)
1. **STM32CubeIDE** (для збірки обох прошивок).
2. **STM32CubeProgrammer** (прошивка Stellar по USB DFU).
3. **Драйвери ST-LINK** (зазвичай ставляться разом з CubeIDE).
4. **Android platform-tools** (`adb.exe`) для роботи з Rockchip.
5. Python 3 з пакетами `numpy` і `opencv-python` для `vision/convert_raw.py`.
6. Програма **CubeMars Upper Computer** (для зміни режиму GL60-II через UART).

## Як зібрати й прошити

### 1. Stellar (головна прошивка)
1. CubeIDE: File → Import → Existing Projects into Workspace → папка `firmware/stellar`.
2. Project → Build Project. Має з'явитись `.elf` у папці `Debug`.
3. Замкнути на Stellar пади **DFU** і **3V3**, підключити USB, відкрити STM32CubeProgrammer (режим USB) і прошити `.elf` / `.bin`.
4. Відпустити DFU і перезапустити плату.

### 2. Драйвер малого мотора (ESC1)
1. CubeIDE: Import → `firmware/esc1-pitch/esc1-pitch/esc1-pitch/MotorControl/STM32CubeIDE`.
2. Build, потім Run / Debug: прошивка йде через вбудований ST-LINK (USB на платі).
3. **Не прошивати Stellar-проєкт в ESC1 і навпаки**: це різні мікроконтролери (H743 і G431).

### 3. Великий мотор (GL60-II)
Окремої прошивки немає. Мотор має бути в потрібному режимі (див. `ROLL_MODE` у `main.c`; прошивка Stellar сама пробує інший режим, якщо мотор не відповів).
Змінити режим: CubeMars Upper Computer через UART (роз'єм 3 піни: GND, TX, RX), Set Parameters → Read Param → режим → Write Parameters → перезапустити живлення мотора. Не міняти режим під час руху.

### 4. Камера (Rockchip) і тепловізор
- `vision/rec.ps1` записує ролик з тепловізора через adb (покласти поруч з `adb.exe`).
- `vision/convert_raw.py` перетворює `.raw` (1280x512 YUYV) у PNG.
- **Програма стеження `tracker_cam`, яка шле пакети цілі на Stellar, у цьому репозиторії поки відсутня.** Додати її сюди (код або бінарник + інструкцію запуску).

## Порядок запуску системи
1. Під'єднати спільний GND, увімкнути 12 В (Stellar, ESC1, Rockchip) і окреме живлення GL60 (20–24 В).
2. Перед увімкненням поставити камеру в **нульове положення** (нуль = положення при ввімкненні, див. `TRK_PITCH_AXIS_RAD` у `track.h`).
3. Stellar починає **пошук по спіралі**.
4. Запустити на Rockchip `tracker_cam` (baud 115200, має збігатися з `TRK_BAUD`).
5. Коли ціль знайдена, стан змінюється: СКАН → ЗАХОПЛЕННЯ → СТЕЖЕННЯ → ВТРАТА.

Телеметрія Stellar (рядок раз на 100 мс, USART6 TX → Rockchip RX):
```
.\adb shell "stty -F /dev/ttyS3 115200 raw; cat /dev/ttyS3"
```
Формат і налаштування: `firmware/stellar/TRACKING.md`, параметри на початку `track.h` і `main.c`.

## Версії прошивки Stellar
Актуальна: `firmware/stellar` (останній комміт «Added final code closed the contour», 12.12.2026). Старі версії лежать у `archive/stellar_old/` і їх не прошивають.

| Папка в archive/stellar_old | Дата | Що це |
|---|---|---|
| `spiral_final_dec5` | 05.12 | Тільки спіраль, без стеження |
| `scan_v2_tracking_partial_dec11` | 11.12 | Стеження частково, повільні параметри осей |
| `stellar_dec4_big_small` | 04.12 | Перша робоча зв'язка великого й малого мотора |
| `potato2_copy_dec12` | 12.12 | Копія версії від 04.12 |
