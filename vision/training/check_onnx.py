"""Порівнює "сирий" ONNX + наше декодування з model.predict() Ultralytics.
Якщо середній IoU > 0.9 і цілі збігаються - декодування правильне,
і той самий алгоритм у yolo26_post.h дасть ті самі рамки на платі."""
import argparse
import glob
import json
import os

import cv2
import numpy as np


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nw, nh = round(w * r), round(h * r)
    px, py = (size - nw) / 2, (size - nh) / 2
    out = np.full((size, size, 3), 114, np.uint8)
    l, t = round(px - 0.1), round(py - 0.1)
    out[t:t + nh, l:l + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, l, t


def decode(outs, strides, thr=0.25, topk=10):
    """outs: [box_s8, cls_s8, box_s16, ...] у форматі NCHW (batch 1)."""
    dets = []
    for i, s in enumerate(strides):
        box, cls = outs[2 * i][0], outs[2 * i + 1][0]   # [4,H,W], [nc,H,W]
        H, W = box.shape[1:]
        sc = cls.max(0)
        ci = cls.argmax(0)
        ys, xs = np.nonzero(sc > thr)
        for y, x in zip(ys, xs):
            ax, ay = x + 0.5, y + 0.5
            l, t, r, b = box[:, y, x]
            dets.append(((ax - l) * s, (ay - t) * s, (ax + r) * s, (ay + b) * s, float(sc[y, x]), int(ci[y, x])))
    dets.sort(key=lambda d: -d[4])
    return dets[:topk]   # one-to-one голова: NMS не потрібен


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--conf", type=float, default=0.25)
    a = ap.parse_args()

    import onnxruntime as ort
    from ultralytics import YOLO
    meta = json.load(open(a.onnx.replace(".onnx", ".json")))
    S, strides = meta["imgsz"], meta["strides"]
    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    yolo = YOLO(a.weights)

    files = sorted(glob.glob(os.path.join(a.images, "*.*")))[: a.n]
    ious, miss = [], 0
    for f in files:
        img = cv2.imread(f)
        lb, r, l, t = letterbox(img, S)
        x = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255
        d = decode(sess.run(None, {"images": x}), strides, a.conf)
        d = [((x1 - l) / r, (y1 - t) / r, (x2 - l) / r, (y2 - t) / r, s, c) for x1, y1, x2, y2, s, c in d]
        ref = yolo.predict(img, imgsz=S, conf=a.conf, verbose=False)[0].boxes
        ref = [(*bb.xyxy[0].tolist(), float(bb.conf), int(bb.cls)) for bb in ref]
        if not ref and not d:
            continue
        if bool(ref) != bool(d):
            miss += 1
            print(f"{os.path.basename(f)}: ultralytics {len(ref)} / onnx {len(d)}")
            continue
        best = max(iou(d[0], q) for q in ref)
        ious.append(best)
        print(f"{os.path.basename(f)}: top conf onnx {d[0][4]:.2f} ref {ref[0][4]:.2f}  IoU {best:.3f}")
    print(f"\nсередній IoU {np.mean(ious) if ious else 0:.3f}  розбіжностей {miss}/{len(files)}")


if __name__ == "__main__":
    main()
