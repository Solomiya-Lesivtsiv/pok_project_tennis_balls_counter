# YOLO26n → RV1126 NPU

## Файли
| Файл | Що робить | Де запускати |
|---|---|---|
| `train_colab.py` | навчання YOLO26n на старому датасеті | Colab (GPU) |
| `yolo26n-noattn.yaml` | запасна модель без attention (C2PSA → C3k2) | Colab |
| `export_raw_onnx.py` | ONNX з 6 окремими виходами, без TopK і NMS | Colab |
| `check_onnx.py` | перевіряє, що декодування ONNX = Ultralytics | Colab |
| `convert_rknn2.py` | **ONNX → RKNN INT8 для RV1126B (rknn-toolkit2) — для нової плати** | Colab |
| `convert_rknn.py` | ONNX → RKNN для старого RV1126 (toolkit 1.7) — не потрібен для нової плати | Docker |
| `yolo26_post.h` | декодування на платі (C), для `tracker_cam` | RV1126 |

## Нова плата = RV1126B
`/proc/device-tree/compatible` = `rockchip,rv1126b`, `/dev/rknpu`, `librknnrt.so` → конвертація через `convert_rknn2.py` прямо в Colab (Docker не потрібен).

## Кроки
1. **Colab**: завантажити `dataset.zip` і всі `.py`/`.yaml` з цієї папки. Виконати клітинки `train_colab.py` по черзі.
2. **Перевірка** (клітинка 6): `середній IoU > 0.9` і `розбіжностей` ≈ 0. Якщо ні, не конвертувати, а прислати вивід.
3. **Docker** (той самий, де робили `target_v2.rknn`): скопіювати `.onnx`, `.json`, `convert_rknn.py` і 100–300 кадрів у `calib_imgs/`.
   ```
   python3 convert_rknn.py best_raw_640.onnx --images calib_imgs
   python3 convert_rknn.py best_raw_320.onnx --images calib_imgs
   ```
4. **Якщо `build failed`** на операціях MatMul/Softmax/Reshape (attention у C2PSA): у клітинці 3 замінити рядок на
   `model = YOLO("yolo26n-noattn.yaml").load("yolo26n.pt")`, навчити заново, повторити кроки 2–3.
5. **Швидкість на платі**: `--perf` (плата по adb, `rknn_server` запущений). Записати час `Total Time`.
6. `adb push best_raw_640.rknn best_raw_320.rknn /userdata/` і далі інтеграція в `tracker_cam`.

## Що НЕ перевірено
`export_raw_onnx.py`, `check_onnx.py` і `convert_rknn.py` написані за вихідним кодом Ultralytics (голова `Detect`, `one2one_cv2/cv3`, `reg_max=1`), але в моєму середовищі не запускались: немає torch і rknn-toolkit. Саме для цього є крок 2. `yolo26_post.h` перевірено: на тестових даних дає ті самі рамки, що й `decode()` у `check_onnx.py`.
