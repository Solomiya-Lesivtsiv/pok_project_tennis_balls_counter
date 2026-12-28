# ============================================================
#  Навчання YOLO26n на старому датасеті (Google Colab, GPU T4)
#  Кожен блок "# %%" = окрема клітинка в Colab.
# ============================================================

# %% 1. Встановлення (свіжа версія ultralytics, YOLO26 є з 8.4)
!pip install -U ultralytics onnx onnxslim onnxruntime
import ultralytics; print(ultralytics.__version__)

# %% 2. Датасет: той самий zip, що й для v2 (формат YOLO + data.yaml)
#     Завантажте zip у Colab (ліва панель -> Files) і розпакуйте:
!unzip -q /content/dataset.zip -d /content/dataset
!cat /content/dataset/data.yaml
#     У data.yaml шлях має бути: path: /content/dataset

# %% 3. Навчання
from ultralytics import YOLO

model = YOLO("yolo26n.pt")          # попередньо навчені ваги (COCO)
# Запасний варіант, якщо RKNN не конвертує attention (див. README, крок 4):
# model = YOLO("yolo26n-noattn.yaml").load("yolo26n.pt")

model.train(
    data="/content/dataset/data.yaml",
    imgsz=640,
    epochs=150,
    patience=40,
    batch=32,
    # тепловізор = сірий: колір не чіпаємо, лише яскравість
    hsv_h=0.0, hsv_s=0.0, hsv_v=0.3,
    fliplr=0.5, degrees=5,
    mosaic=1.0, close_mosaic=15,
    # сильне масштабування: модель бачить і дрібні цілі
    # (нова камера 9.1 мм дає цілі у ~2.7 раза менші, ніж старий датасет)
    scale=0.9,
    name="yolo26n_v3",
)

# %% 4. Метрики
m = YOLO("/content/runs/detect/yolo26n_v3/weights/best.pt")
r = m.val(data="/content/dataset/data.yaml", imgsz=640)
print("P", r.box.mp, "R", r.box.mr, "mAP50", r.box.map50, "mAP50-95", r.box.map)

# %% 5. Експорт "сирого" ONNX для RV1126 (два розміри: повний кадр і ROI)
!python export_raw_onnx.py --weights /content/runs/detect/yolo26n_v3/weights/best.pt --imgsz 640
!python export_raw_onnx.py --weights /content/runs/detect/yolo26n_v3/weights/best.pt --imgsz 320

# %% 6. Перевірка, що декодування ONNX збігається з Ultralytics
!python check_onnx.py --weights /content/runs/detect/yolo26n_v3/weights/best.pt \
    --onnx best_raw_640.onnx --images /content/dataset/images/val --n 30

# %% 7. Скачати: best.pt, best_raw_640.onnx, best_raw_320.onnx, *.json
from google.colab import files
for f in ["best_raw_640.onnx", "best_raw_640.json", "best_raw_320.onnx", "best_raw_320.json"]:
    files.download(f)
files.download("/content/runs/detect/yolo26n_v3/weights/best.pt")
