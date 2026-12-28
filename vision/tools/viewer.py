"""Живий перегляд камери з плати (tracker_cam -v 5000).

На ноутбуці (у папці platform-tools, в іншому вікні PowerShell):
    .\\adb forward tcp:5000 tcp:5000
    python viewer.py
Потрібно: pip install numpy opencv-python

Клавіші: q — вихід, s — зберегти кадр (png), g — сітка градусів вкл/викл,
         + / - — масштаб вікна.
"""
import socket
import struct
import sys
import time

import cv2
import numpy as np

HOST, PORT = "127.0.0.1", int(sys.argv[1]) if len(sys.argv) > 1 else 5000
K_DEG = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0755   # градусів на піксель (як -k)


def recv_exact(s, n):
    b = bytearray()
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            raise ConnectionError("з'єднання закрите")
        b += c
    return bytes(b)


def main():
    print(f"Підключаюсь до {HOST}:{PORT} ... (спершу: adb forward tcp:{PORT} tcp:{PORT})")
    s = socket.create_connection((HOST, PORT), timeout=10)
    s.settimeout(5)
    scale, grid, saved = 1.5, True, 0
    cv2.namedWindow("tracker_cam", cv2.WINDOW_NORMAL)
    sized = None
    while True:
        h = recv_exact(s, 44)
        if h[:4] != b"TRK3":
            raise RuntimeError("неправильний пакет — перезапустіть tracker_cam і viewer")
        W, H = struct.unpack_from("<HH", h, 4)
        mode, has = h[8], h[9]
        x1, y1, x2, y2, score, dx, dy, fps = struct.unpack_from("<8f", h, 12)
        img = np.frombuffer(recv_exact(s, W * H), np.uint8).reshape(H, W)
        v = np.ascontiguousarray(np.stack([img, img, img], axis=-1))   # без cv2.resize (масштабує саме вікно)
        if sized != (W, H, scale):
            cv2.resizeWindow("tracker_cam", int(W * scale), int(H * scale)); sized = (W, H, scale)
        cx, cy = W / 2, H / 2
        if grid:  # сітка через кожні 5°
            step = 5.0 / K_DEG
            for i in range(-6, 7):
                x = int(cx + i * step)
                if 0 <= x < v.shape[1]:
                    cv2.line(v, (x, 0), (x, v.shape[0]), (60, 60, 60), 1)
                    if i:
                        cv2.putText(v, f"{i*5:+d}", (x + 2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 120, 120), 1)
                y = int(cy + i * step)
                if 0 <= y < v.shape[0]:
                    cv2.line(v, (0, y), (v.shape[1], y), (60, 60, 60), 1)
        cv2.drawMarker(v, (int(cx), int(cy)), (0, 255, 255), cv2.MARKER_CROSS, 24, 1)
        if has:
            p1 = (int(x1), int(y1))
            p2 = (int(x2), int(y2))
            col = (0, 255, 0) if mode else (0, 165, 255)
            cv2.rectangle(v, p1, p2, col, 2)
            cv2.line(v, (int(cx), int(cy)), ((p1[0] + p2[0]) // 2, (p1[1] + p2[1]) // 2), col, 1)
            cv2.putText(v, f"{score:.2f}", (p1[0], max(p1[1] - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
        txt = (f"{'TRACK' if mode else 'SCAN'}  {fps:4.1f} fps   "
               + (f"dx {dx:+6.2f}  dy {dy:+6.2f} deg" if has else "no target")
               + f"   FOV {W*K_DEG:.1f} x {H*K_DEG:.1f} deg")
        cv2.rectangle(v, (0, v.shape[0] - 24), (v.shape[1], v.shape[0]), (0, 0, 0), -1)
        cv2.putText(v, txt, (8, v.shape[0] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        cv2.imshow("tracker_cam", v)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("s"):
            fn = f"view_{time.strftime('%H%M%S')}_{saved}.png"; saved += 1
            cv2.imwrite(fn, img); print("збережено", fn)
        if k == ord("g"):
            grid = not grid
        if k in (ord("+"), ord("=")):
            scale = min(scale + 0.25, 3)
        if k == ord("-"):
            scale = max(scale - 0.25, 0.5)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
