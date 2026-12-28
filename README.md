# ПОК: позиціонер камери

Двовісний позиціонер: знає, де ціль (похибка dX, dY від камери або фотодіода), і повертає камеру до неї за енкодерами. Це не гімбал, IMU-стабілізації немає.

## Структура

| Папка | Що там | Залізо |
|---|---|---|
| `firmware/stellar/` | Головна прошивка Stellar: керує обома осями по CAN | Stellar H7V2 (STM32H743) |
| `firmware/esc1-pitch/` | Прошивка драйвера малого мотора (MCSDK 6.4.2 + CAN-команди) | B-G431B-ESC1 (STM32G431) + GM2804 + магнітний енкодер |
| `vision/` | Запис і конвертація відео з тепловізора, далі трекінг | Rockchip RV1126 «VISION ver1.4» + USB-тепловізор |
| `simulation/` | Моделі фотодіода, FPGA-обробки та замкненого контуру, див. [simulation/README.md](simulation/README.md) | без заліза |
| `docs/` | Протокол CAN, підключення, живлення | |
| `archive/` | Старі тести (енкодер на TIM4 тощо) | B-G431B-ESC1 |

## Осі
- **roll**: CubeMars GL60-II KV28 (вбудований драйвер і енкодер), CAN, режим позиція-швидкість, ID 1.
- **pitch**: GM2804 через B-G431B-ESC1, CAN 0x300/0x380.

Протокол: [docs/can-protocol.md](docs/can-protocol.md).

## Як відкрити в STM32CubeIDE
File → Import → Existing Projects into Workspace:
- Stellar: `firmware/stellar` (у CubeIDE проєкт називається potato2)
- ESC1: `firmware/esc1-pitch/STM32CubeIDE` (проєкт MCSDK лежить у підпапці)

## Як прошивати
- **Stellar**: DFU. Замкнути пади DFU і 3V3, підключити USB, прошити `.elf`/`.bin` через STM32CubeProgrammer (USB).
- **ESC1**: через вбудований ST-LINK (USB на платі) з CubeIDE.
- Не прошивати potato2 в ESC1 і навпаки: це різні мікроконтролери (H743 і G431).
