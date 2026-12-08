"""圆环组精修（ring_refine.py）离线回归：各环各自出圆 → 合成圆心（合成场景，无需相机/串口）。

场景按规则尺寸合成：三工位间距 150mm，每站六个虚线同心环，半径
26.5/29/32.5/37.5/42.5/47.5mm，线宽 1.5mm，比例尺 1.014px/mm（150mm=152.1px）。
"""

import argparse
import math
import sys
import time
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import logistics_vision_main as main
from ring_refine import RingRefiner, RING_RADIUS_MM
from stacked_detector import StackedDetector

PX_PER_MM = 152.1 / 150.0
CENTERS = ((168, 240), (320, 240), (472, 240))    # 与 test_line_yaw / test_stacked 同款
OUTER_R = [r * PX_PER_MM for r in RING_RADIUS_MM]
SS = 4                                             # 细线先画大 4 倍再缩小
CLAHE = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))


def station_image(gain=1.0, contrast=1.0, blank=False, seed=0):
    """合成圆环场景。gain：整体曝光倍数；contrast：线与底的对比度倍数。

    blank：只有底色和噪声（没有线）。"""
    big = np.full((480 * SS, 640 * SS), 210, np.uint8)
    if not blank:
        for cx, cy in CENTERS:
            for ri, r_mm in enumerate(RING_RADIUS_MM):
                radius = r_mm * PX_PER_MM * SS
                n = max(8, round(2 * math.pi * radius / (15.0 * PX_PER_MM * SS)))
                for k in range(n):                # 虚线：周期约 15mm，段占六成
                    a0 = 2 * math.pi * k / n + ri * 0.7
                    # 画在 4 倍图的格子中心，缩小后圆心正好落在 (cx, cy)
                    cv2.ellipse(big, (round(cx * SS + SS / 2), round(cy * SS + SS / 2)),
                                (round(radius), round(radius)), 0,
                                math.degrees(a0),
                                math.degrees(a0 + 0.6 * 2 * math.pi / n), 20,
                                round(1.5 * SS), cv2.LINE_AA)
    gray = cv2.resize(big, (640, 480), interpolation=cv2.INTER_AREA)
    gray = 210.0 + (gray.astype(np.float32) - 210.0) * contrast
    noise = np.random.default_rng(seed).normal(0, 4, gray.shape)
    return np.clip(gray * gain + noise, 0, 255).astype(np.uint8)


def prep(gray):
    """同圆环模式：3x3 高斯 → CLAHE → float32。"""
    return CLAHE.apply(cv2.GaussianBlur(gray, (3, 3), 1.0)).astype(np.float32)


def wait_for(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError('等待工作线程结果超时')


class IdentityUndistorter:
    def remap(self, frame):
        return frame


class RingRefinerTests(unittest.TestCase):
    def setUp(self):
        self.refiner = RingRefiner()

    def refine(self, **kwargs):
        # 初值故意偏离真值 (1.5, -1.0)：霍夫给的圆心本来就有偏差
        return [self.refiner.site(prep(station_image(**kwargs)), cx + 1.5, cy - 1.0)
                for cx, cy in CENTERS]

    def test_four_outer_rings_and_merged_center(self):
        # 四个外环各自出圆；合成圆心回到真值；最外环半径正确
        for (cx, cy), result in zip(CENTERS, self.refine()):
            self.assertIsNotNone(result)
            self.assertLess(math.dist((result['cx'], result['cy']), (cx, cy)), 0.2)
            self.assertEqual(len(result['rings']), 4)
            self.assertAlmostEqual(result['r_outer'], OUTER_R[5], delta=0.5)
            for ring, truth in zip(result['rings'], OUTER_R[2:]):
                self.assertAlmostEqual(ring['r'], truth, delta=0.6)

    def test_tolerates_lighting_changes(self):
        # 现场光线变了：门限跟着本图的线深走，结果不变
        for kwargs in (dict(gain=0.4), dict(gain=2.0), dict(contrast=0.3),
                       dict(gain=0.5, contrast=0.4)):
            for (cx, cy), result in zip(CENTERS, self.refine(**kwargs)):
                self.assertIsNotNone(result, kwargs)
                self.assertLess(math.dist((result['cx'], result['cy']), (cx, cy)), 0.2, kwargs)

    def test_tolerates_center_offset(self):
        # 霍夫给的圆心偏了十来个像素：以外环为准再找，还是回到真值
        result = self.refiner.site(prep(station_image()), 168 + 10, 240 - 6)
        self.assertIsNotNone(result)
        self.assertLess(math.dist((result['cx'], result['cy']), (168, 240)), 0.2)

    def test_blank_image_gives_up(self):
        # 没有可辨认的线：放弃精修，由调用方保持霍夫结果
        self.assertIsNone(self.refiner.site(prep(station_image(blank=True)), 168, 240))

    def test_uint8_input_still_works(self):
        # 传 8 位图不会被亮度判据静默带偏（内部转成浮点）
        result = self.refiner.site(
            CLAHE.apply(cv2.GaussianBlur(station_image(), (3, 3), 1.0)), 168 + 1.5, 240 - 1.0)
        self.assertIsNotNone(result)
        self.assertLess(math.dist((result['cx'], result['cy']), (168, 240)), 0.2)


class RingWorkerRefineTests(unittest.TestCase):
    def tearDown(self):
        self.worker.close()
        self.assertFalse(self.worker._thread.is_alive())

    def make_worker(self, refine):
        det_args = argparse.Namespace(
            scale=1.0, roi=False, roi_full_scan_interval=15,
            min_dist=60.0, min_r=20, max_r=60, dp=1.0,
            param1=210.0, param2=60.0, no_verify=False, coverage=0.7,
            merge_dist=20.0)
        self.worker = main.RingModeWorker(IdentityUndistorter(), det_args,
                                          blur_k=3, refine=refine)
        self.worker.start_mode()
        return self.worker

    def process(self, worker, count):
        frame = cv2.cvtColor(station_image(), cv2.COLOR_GRAY2BGR)
        for _ in range(count):
            source = time.monotonic_ns()
            worker.submit(frame, source)
            wait_for(lambda: worker.latest_source_ns == source)
        with worker.lock:
            return list(worker.latest_sites), worker.latest_refined

    def test_worker_outputs_merged_centers(self):
        # 确认后的三工位圆心是合成圆心（不是霍夫圆心），显示用的半径是最外环
        worker = self.make_worker(refine=True)
        sites, refined = self.process(worker, 12)
        self.assertEqual([s['id'] for s in sites], [1, 2, 3])
        self.assertEqual(refined, 3)
        for site, (cx, cy) in zip(sites, CENTERS):
            self.assertLess(math.dist((site['x'], site['y']), (cx, cy)), 0.3)

    def test_refine_flag_off_keeps_hough_only(self):
        # --no-refine：不做精修，工位数 0，行为与改动前一致
        worker = self.make_worker(refine=False)
        sites, refined = self.process(worker, 12)
        self.assertEqual([s['id'] for s in sites], [1, 2, 3])
        self.assertEqual(refined, 0)
        self.assertIsNone(worker._refiner)


def shifted(gray, dx):
    """整幅图横移 dx 像素（模拟小车运动），露出来的地方填底色，不环绕。"""
    out = np.full_like(gray, 210)
    x0, x1 = max(0, dx), min(gray.shape[1], gray.shape[1] + dx)
    out[:, x0:x1] = gray[:, x0 - dx:x1 - dx]
    return out


class StackedRefineTests(unittest.TestCase):
    """码垛模式用同一套精修：中环圆心是合成圆心，报的半径是最外环。"""

    @staticmethod
    def feed(detector, gray, count):
        frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        result = None
        for _ in range(count):
            result, _ = detector.process(frame)
        return result

    def test_middle_center_is_merged_center(self):
        result = self.feed(StackedDetector(), station_image(), 6)
        self.assertTrue(result['detected'], result['failure_reason'])
        self.assertEqual((result['refined_count'], result['confirmed_count']), (3, 3))
        center = result['middle_center_px']
        self.assertLess(math.dist((center['x'], center['y']), CENTERS[1]), 0.2)
        self.assertAlmostEqual(result['middle_radius_px'], OUTER_R[5], delta=0.5)

    def test_follows_moving_rings(self):
        # 每帧横移 6px：跟踪器给的圆心初值是滞后的，精修跟的是当帧画面
        base, detector = station_image(), StackedDetector()
        for i in range(25):
            dx = 6 * i - 72
            result, _ = detector.process(
                cv2.cvtColor(shifted(base, dx), cv2.COLOR_GRAY2BGR))
        self.assertTrue(result['detected'], result['failure_reason'])
        self.assertEqual(result['refined_count'], 3)
        self.assertLess(abs(result['middle_center_px']['x'] - (CENTERS[1][0] + dx)), 0.2)

    def test_refine_flag_off_keeps_hough_only(self):
        detector = StackedDetector(refine=False)
        result = self.feed(detector, station_image(), 6)
        self.assertTrue(result['detected'], result['failure_reason'])
        self.assertEqual(result['refined_count'], 0)
        self.assertIsNone(detector._refiner)


if __name__ == '__main__':
    unittest.main()
