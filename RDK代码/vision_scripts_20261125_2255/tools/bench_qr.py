#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""bench_qr.py —— 在本机测二维码解码各条路径的耗时（不需要摄像头）。

用途：判断扫码“卡”到底卡在哪一步，并挑出最快且不失精度的组合。
"""
import statistics
import time

import cv2
import numpy as np

TEXT = '156123516231'


def make_frame(qr_px, canvas=(640, 480), blur=0):
    enc = cv2.QRCodeEncoder_create()
    qr = enc.encode(TEXT)
    qr = np.asarray(qr)
    if qr.ndim == 3 and qr.shape[2] == 1:
        qr = qr[:, :, 0]
    qr = cv2.resize(qr, (qr_px, qr_px), interpolation=cv2.INTER_NEAREST)
    if qr.ndim == 2:
        qr = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
    w, h = canvas
    frame = np.full((h, w, 3), 255, np.uint8)
    x = (w - qr_px) // 2
    y = (h - qr_px) // 2
    frame[y:y + qr_px, x:x + qr_px] = qr
    # 加一点噪声，接近真实画面
    noise = np.random.default_rng(0).normal(0, 6, frame.shape)
    frame = np.clip(frame.astype(np.int16) + noise, 0, 255).astype(np.uint8)
    if blur:
        frame = cv2.GaussianBlur(frame, (blur, blur), 0)
    return frame


def bench(fn, frame, n=5):
    fn(frame)                                  # 预热
    ts = []
    for _ in range(n):
        t0 = time.perf_counter()
        out = fn(frame)
        ts.append((time.perf_counter() - t0) * 1000.0)
    return statistics.median(ts), out


def main():
    det = cv2.QRCodeDetector()
    aruco = cv2.QRCodeDetectorAruco()
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    def plain(d, frame):
        text, pts, _ = d.detectAndDecode(frame)
        return bool(text)

    def gray_plain(d, frame):
        text, pts, _ = d.detectAndDecode(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        return bool(text)

    def zoom_cubic(d, frame):
        g = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        big = cv2.resize(g, None, fx=2.0, fy=2.0,
                         interpolation=cv2.INTER_CUBIC)
        text, pts, _ = d.detectAndDecode(big)
        return bool(text)

    def zoom_linear(d, frame):
        g = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        big = cv2.resize(g, None, fx=2.0, fy=2.0,
                         interpolation=cv2.INTER_LINEAR)
        text, pts, _ = d.detectAndDecode(big)
        return bool(text)

    print(f'{"场景":<26}{"路径":<14}{"中位耗时(ms)":>12}  解出')
    for qr_px in (300, 200, 120, 90):
        frame = make_frame(qr_px, blur=3 if qr_px <= 120 else 0)
        cases = [
            ('普通', det, plain),
            ('普通-灰度', det, gray_plain),
            ('放大2x-CUBIC', det, zoom_cubic),
            ('放大2x-LINEAR', det, zoom_linear),
            ('普通', aruco, plain),
            ('放大2x-LINEAR', aruco, zoom_linear),
        ]
        for name, d, fn in cases:
            ms, ok = bench(lambda f, d=d, fn=fn: fn(d, f), frame)
            print(f'QR {qr_px}px {name:<22}{ms:>10.1f}      {ok}', flush=True)

    # 线程数影响
    frame = make_frame(200)
    for threads in (1, 2, 4, 8):
        cv2.setNumThreads(threads)
        ms, ok = bench(lambda f: plain(det, f), frame)
        print(f'线程={threads:<3} 普通解码        {ms:>10.1f}      {ok}')
    cv2.setNumThreads(8)


if __name__ == '__main__':
    main()
