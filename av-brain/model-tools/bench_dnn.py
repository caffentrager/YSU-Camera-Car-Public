#!/usr/bin/env python3
"""Latency of the YOLO11n traffic sign ONNX models with cv2.dnn on the Pi (random input, timing only)."""
import sys
import time

import cv2
import numpy as np

sizes = {"256x320": (320, 256), "320": (320, 320), "416": (416, 416), "640": (640, 640)}
threads = int(sys.argv[1]) if len(sys.argv) > 1 else 3
cv2.setNumThreads(threads)
rng = np.random.default_rng(0)
frame = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)

for tag, (w, h) in sizes.items():
    net = cv2.dnn.readNetFromONNX(f"tsd_{tag}.onnx")
    ts = []
    for i in range(18):
        t0 = time.perf_counter()
        blob = cv2.dnn.blobFromImage(frame, 1 / 255.0, (w, h), swapRB=True, crop=False)
        net.setInput(blob)
        out = net.forward()
        ts.append((time.perf_counter() - t0) * 1000)
    ts = sorted(ts[3:])         # drop warm-up
    print(f"{tag:8s} threads={threads} out={out.shape} median={ts[len(ts) // 2]:6.1f} ms "
          f"min={ts[0]:6.1f} max={ts[-1]:6.1f} -> {1000 / ts[len(ts) // 2]:4.1f} fps")
