"""ONNX -> RKNN для RV1126B (rknn-toolkit2). Запускати в Colab (Linux x86, Python <= 3.12).

    !pip install rknn-toolkit2
    !python convert_rknn2.py best_raw_640.onnx --images "$VAL"
    !python convert_rknn2.py best_raw_320.onnx --images "$VAL"
    !python convert_rknn2.py best_raw_640.onnx --images "$VAL" --check   # + перевірка на симуляторі
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np
from rknn.api import RKNN


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nw, nh = round(w * r), round(h * r)
    out = np.full((size, size, 3), 114, np.uint8)
    l, t = (size - nw) // 2, (size - nh) // 2
    out[t:t + nh, l:l + nw] = cv2.resize(img, (nw, nh))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("onnx")
    ap.add_argument("--images", required=True)
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--target", default="rv1126b")
    ap.add_argument("--no-quant", action="store_true")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()

    meta = json.load(open(a.onnx.replace(".onnx", ".json")))
    size = meta["imgsz"]
    calib_dir = f"calib_{size}"
    os.makedirs(calib_dir, exist_ok=True)
    files = sorted(glob.glob(os.path.join(a.images, "*.*")))[: a.n]
    with open(f"calib_{size}.txt", "w") as f:
        for p in files:
            img = cv2.imread(p)
            if img is None:
                continue
            q = os.path.join(calib_dir, os.path.basename(p).rsplit(".", 1)[0] + ".jpg")
            cv2.imwrite(q, letterbox(img, size))
            f.write(os.path.abspath(q) + "\n")
    print("calib images:", len(files))

    rknn = RKNN(verbose=False)
    rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform=a.target)
    assert rknn.load_onnx(model=a.onnx) == 0, "load_onnx failed"
    assert rknn.build(do_quantization=not a.no_quant, dataset=f"calib_{size}.txt") == 0, "build failed"
    out = a.onnx.replace(".onnx", f"_{a.target}.rknn")
    assert rknn.export_rknn(out) == 0
    print("saved", out)

    if a.check:  # симулятор на ПК: порівняти INT8-модель з ONNX
        import onnxruntime as ort
        from check_onnx import decode
        sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
        assert rknn.init_runtime() == 0
        for p in files[:10]:
            rgb = cv2.cvtColor(letterbox(cv2.imread(p), size), cv2.COLOR_BGR2RGB)
            d_r = decode(rknn.inference(inputs=[rgb[None]], data_format="nhwc"), meta["strides"])
            d_o = decode(sess.run(None, {"images": rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255}), meta["strides"])
            fmt = lambda d: f"{d[0][4]:.2f} @({(d[0][0]+d[0][2])/2:.0f},{(d[0][1]+d[0][3])/2:.0f})" if d else "-"
            print(f"{os.path.basename(p)}: onnx {fmt(d_o)} | rknn int8 {fmt(d_r)}")
    rknn.release()


if __name__ == "__main__":
    main()
