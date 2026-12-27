# ПОК: двовісний позиціонер камери

Двовісний позиціонер (Pan/Tilt, не гімбал): знає, де ціль (похибка dX, dY від камери або фотодіода), і повертає камеру до неї за енкодерами. Режими: **пошук по спіралі**, потім **стеження**. Мета: утримувати ціль (тенісний м'яч) в центрі кадра з мінімальною затримкою.

## Що де лежить

| Папка | Що там | Залізо |
|---|---|---|
| `firmware/stellar/` | **Фінальна** прошивка Stellar (27.12.2026): спіраль + стеження, керує обома осями по CAN | Stellar H7V2 (STM32H743) |
| `firmware/esc1-pitch/` | Драйвер малого мотора (MCSDK 6.4.2 + CAN-команди). Проєкт CubeIDE: `esc1-pitch/esc1-pitch/MotorControl/STM32CubeIDE` | B-G431B-ESC1 (STM32G431) + GM2804 + магнітний енкодер |
| `vision/` | Запис відео з тепловізора, конвертація кадрів | Rockchip RV1126 + USB-тепловізор |
| `docs/` | Протокол CAN, підключення, живлення | |
| `firmware/old_firmware/` | Старі версії прошивок і тестові проєкти (не прошивати), опис у `firmware/old_firmware/README.md` | |

## Осі
- **Велика вісь (pan)**: CubeMars GL60-II KV28 (вбудований драйвер і енкодер), CAN, ID 1.
- **Мала вісь (tilt)**: GM2804 через B-G431B-ESC1, CAN 0x300 / 0x380.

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
Окремої прошивки немає. У фінальній прошивці `ROLL_MODE 1` (позиція-швидкість), а автоперемикання режимів вимкнено (`ROLL_TRY_OTHER_MODE 0`), тому мотор має бути саме в цьому режимі, інакше він не відповість.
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
Фінальна: `firmware/stellar` (комміт «final_tochno firmware for stellar», 27.12.2026). Старі версії лежать у `firmware/old_firmware/` і їх не прошивають. Версія від 05.12 «тільки спіраль» є лише в історії git (комміт `f8352e6`).

| Папка в firmware/old_firmware | Дата | Що це |
|---|---|---|
| `stellar_01_dec04_big_small` | 04.12 | Перша робоча зв'язка великого й малого мотора |
| `stellar_03_dec12_closed_contour_potato2_scan_v2` | 12.12 | Спіраль + стеження, режим великого мотора 2 (швидкість), цикл 1 кГц |
| `esc1_first_enc_test` | жовтень | Перший тест енкодера на G431 (TIM4) |
