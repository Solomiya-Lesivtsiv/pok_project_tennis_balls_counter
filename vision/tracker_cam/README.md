# tracker_cam (VISION ver1.51, RV1126B)

Бере кадри з тепловізора FS640 (V4L2, 640x512), запускає YOLO26n (INT8, RKNN) на NPU
і відправляє зміщення цілі (dX, dY) на Stellar по UART (пакет 18 байт, див. `trk_link.h`).

- `tracker_cam` - готовий бінарник для aarch64 (v3). Закинути на плату: `adb push tracker_cam /userdata/`
- `Makefile` - збірка будь-яким `aarch64-linux-gnu-gcc`. **Вихідного коду `tracker_cam.c` у репо поки немає.**
- `trk_link.h` - формат пакета; той самий файл використовується в прошивці Stellar.
- `yolo26_post.h` - декодування 6 "сирих" виходів YOLO26 (з `training/export_raw_onnx.py`).
- `rknn_api.h` - заголовок RKNN API від Rockchip.

Запуск на платі (моделі лежать у /userdata):
```
./tracker_cam -u /dev/ttyS3 -b 115200 -v 5000   # UART на Stellar + живий перегляд
./tracker_cam -u /dev/ttyS3 -T                  # самотест UART, синтетична ціль
```
За замовчуванням масштаб k = 0.0755 °/px (FS640, 9.1 мм), поріг впевненості 0.40.
Живий перегляд на ноуті: `adb forward tcp:5000 tcp:5000`, потім `python tools/viewer.py`.
