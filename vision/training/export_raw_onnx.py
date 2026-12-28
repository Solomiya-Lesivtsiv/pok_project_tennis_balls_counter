"""Експорт YOLO26 у "сирий" ONNX для RKNN-Toolkit 1.x (RV1126).

Чому не model.export(format="rknn"):
  * Ultralytics RKNN-експорт працює через rknn-toolkit2 (RK3588, RV1126B ...),
    а звичайний RV1126 підтримує лише rknn-toolkit 1.x.
  * Кінцевий вихід YOLO26 (1,300,6) має TopK/Gather, які RKNN не підтримує,
    а вихід (1,4+nc,8400) склеює координати (0..640) і ймовірності (0..1)
    в один тензор - при INT8 ймовірності "з'їдаються" до нуля.

Тому голову обрізаємо до 6 окремих виходів:
    box_s8  [1,4,H/8,W/8]    відстані l,t,r,b у клітинках сітки
    cls_s8  [1,nc,H/8,W/8]   ймовірності (sigmoid уже всередині)
    box_s16, cls_s16, box_s32, cls_s32
Використовується голова one-to-one (end2end) -> NMS не потрібен.
Декодування: yolo26_post.h (C) або decode() у check_onnx.py.
"""
import argparse
import json
import types

import torch
from ultralytics import YOLO


def raw_forward(self, x):
    box = getattr(self, "one2one_cv2", None)
    cls = getattr(self, "one2one_cv3", None)
    if box is None or cls is None:  # модель без end2end -> one2many (тоді потрібен NMS)
        box, cls = self.cv2, self.cv3
    out = []
    for i in range(self.nl):
        out.append(box[i](x[i]))
        out.append(cls[i](x[i]).sigmoid())
    return tuple(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--opset", type=int, default=12)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    yolo = YOLO(a.weights)
    m = yolo.model.float().eval()
    head = m.model[-1]
    one2one = getattr(head, "one2one_cv2", None) is not None
    print("head:", type(head).__name__, "| one2one (NMS-free):", one2one, "| reg_max:", head.reg_max)
    assert head.reg_max == 1, "очікується YOLO26 (reg_max=1, без DFL)"
    head.forward = types.MethodType(raw_forward, head)
    for p in m.parameters():
        p.requires_grad_(False)

    strides = [int(s) for s in head.stride.tolist()]
    names = []
    for s in strides:
        names += [f"box_s{s}", f"cls_s{s}"]

    out = a.out or f"best_raw_{a.imgsz}.onnx"
    dummy = torch.zeros(1, 3, a.imgsz, a.imgsz)
    with torch.no_grad():
        ys = m(dummy)
    for n, y in zip(names, ys):
        print(f"  {n:8s} {tuple(y.shape)}")

    kw = dict(opset_version=a.opset, input_names=["images"], output_names=names, do_constant_folding=True)
    try:
        torch.onnx.export(m, dummy, out, dynamo=False, **kw)  # нові torch: старий експортер
    except TypeError:
        torch.onnx.export(m, dummy, out, **kw)

    try:
        import onnx
        import onnxslim
        onnx.save(onnxslim.slim(onnx.load(out)), out)
        print("onnxslim: ok")
    except Exception as e:  # noqa: BLE001
        print("onnxslim пропущено:", e)

    meta = {"imgsz": a.imgsz, "strides": strides, "nc": int(head.nc),
            "names": yolo.names, "outputs": names, "one2one": one2one}
    with open(out.replace(".onnx", ".json"), "w") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    print("saved", out)


if __name__ == "__main__":
    main()
