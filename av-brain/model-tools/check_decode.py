"""Compare signs.OnnxDetector against Ultralytics on synthetic sign images (decode / letterbox check).

Runs on the PC, in a venv that has ultralytics (see docs/wiki/Sign-Detection.md).
Model folder: av-brain/model-tools/models/ (or set TSD_MODELS) holding tsd/best.pt and onnx/tsd_256x320.onnx.
"""
import os
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))           # av-brain/ (signs.py)
import signs
from ultralytics import YOLO

MODELS = Path(os.environ.get("TSD_MODELS", HERE / "models"))
OUT = MODELS / "test"
OUT.mkdir(exist_ok=True)


def background(seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((480, 640, 3), 110, np.uint8)
    img[:230] = (150, 140, 130)
    img += rng.integers(0, 12, img.shape, dtype=np.uint8)
    return img


def stop_sign(img, cx, cy, r):
    ang = np.deg2rad(22.5 + 45 * np.arange(8))
    pts = np.stack([cx + r * np.cos(ang), cy + r * np.sin(ang)], 1).astype(np.int32)
    cv2.fillPoly(img, [pts], (255, 255, 255))
    ang2 = np.deg2rad(22.5 + 45 * np.arange(8))
    pts2 = np.stack([cx + 0.9 * r * np.cos(ang2), cy + 0.9 * r * np.sin(ang2)], 1).astype(np.int32)
    cv2.fillPoly(img, [pts2], (30, 30, 200))
    cv2.putText(img, "STOP", (int(cx - 0.62 * r), int(cy + 0.2 * r)), cv2.FONT_HERSHEY_DUPLEX,
                r / 38, (255, 255, 255), max(2, int(r / 14)), cv2.LINE_AA)
    return img


def speed_sign(img, x, y, w):
    h = int(w * 1.25)
    cv2.rectangle(img, (x, y), (x + w, y + h), (255, 255, 255), -1)
    cv2.rectangle(img, (x + 3, y + 3), (x + w - 3, y + h - 3), (0, 0, 0), max(2, w // 25))
    cv2.putText(img, "SPEED", (x + int(w * .14), y + int(h * .22)), cv2.FONT_HERSHEY_DUPLEX, w / 90, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.putText(img, "LIMIT", (x + int(w * .17), y + int(h * .38)), cv2.FONT_HERSHEY_DUPLEX, w / 90, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.putText(img, "25", (x + int(w * .22), y + int(h * .82)), cv2.FONT_HERSHEY_DUPLEX, w / 38, (0, 0, 0), 4, cv2.LINE_AA)
    return img


cases = {
    "stop_big": stop_sign(background(1), 320, 150, 70),
    "stop_small": stop_sign(background(2), 470, 140, 36),
    "speed_big": speed_sign(background(3), 260, 60, 110),
    "speed_small": speed_sign(background(4), 400, 90, 60),
    "empty": background(5),
}

pt = YOLO(str(MODELS / "tsd" / "best.pt"))
det = signs.OnnxDetector(str(MODELS / "onnx" / "tsd_256x320.onnx"))

for name, img in cases.items():
    cv2.imwrite(str(OUT / f"{name}.jpg"), img)
    r = pt.predict(img, imgsz=(256, 320), conf=0.25, verbose=False)[0]
    ref = [(pt.names[int(c)], round(float(s), 2), [round(float(v)) for v in b])
           for c, s, b in zip(r.boxes.cls, r.boxes.conf, r.boxes.xyxy)]
    mine = det.detect(img, 0.25)
    mine_s = [(d.name, round(d.conf, 2), [round(d.x), round(d.y), round(d.x + d.w), round(d.y + d.h)]) for d in mine]
    print(f"{name:12s} ultralytics: {ref}\n{'':12s} signs.py   : {mine_s}")
    vis = img.copy()
    for d in mine:
        cv2.rectangle(vis, (int(d.x), int(d.y)), (int(d.x + d.w), int(d.y + d.h)), (0, 255, 0), 2)
        cv2.putText(vis, f"{d.name} {d.conf:.2f}", (int(d.x), max(12, int(d.y) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    cv2.imwrite(str(OUT / f"{name}_det.jpg"), vis)
