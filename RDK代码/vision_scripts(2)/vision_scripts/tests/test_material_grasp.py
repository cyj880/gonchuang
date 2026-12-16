"""物料抓取判定离线验收：转盘运动状态机 / 抓取区 / 0x11 连续流（2026-10-31）。

历史沿革：几何链用例随 10-30 矩心化删除；10-31 停稳判断升级为
"固定抓取区 + 先见运动 + 低速证据"状态机（cyqm 移植适配），旧矩心门控
用例随之重写。转盘外圆检测器（turntable 模式在用）的两条用例保留。"""

import json
import math
from collections import deque
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, call, patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import logistics_vision_main as main
import material_color_detect as colors
import material_grasp as grasp
from material_grasp import (STATE_MOVING, STATE_MULTI, STATE_NOT_VISIBLE,
                            STATE_OUT_OF_REGION, STATE_READY, STATE_SETTLING,
                            STATE_WAITING_MOTION)
from material_modes import MaterialModeWorker
from turntable_detector import TurntableDetector


class CalibratedUndistorter:
    size = calibration_size = (640, 480)
    new_K = np.array([[320., 0, 320], [0, 320., 240], [0, 0, 1.]])

    def remap(self, frame):
        return frame


def material_image(center=(400, 240), radius=30):
    """灰色背景上一个红色圆柱物料（顶视），色块矩质心即圆心。"""
    frame = np.full((480, 640, 3), 180, np.uint8)
    cv2.circle(frame, tuple(center), radius, (0, 0, 160), -1)
    return frame


def blob(center=(320.0, 240.0), bbox=None):
    cx, cy = center
    box = bbox or (int(cx - 40), int(cy - 40), 80, 80)
    return colors.MaterialBlob(color_id=4, name='green', center=tuple(center),
                               area_px=2000.0, confidence=0.9, bbox=box)


DT = 0.08     # 12.5fps 量级帧间隔


class StateMachineTests(unittest.TestCase):
    """GraspMotionJudge：先见运动 → 转动确认 → 低速证据 → READY。"""

    def setUp(self):
        self.judge = grasp.GraspMotionJudge(grasp.GraspParams())

    def feed(self, steps, t0=0.0):
        states, t = [], t0
        for step in steps:
            t += DT
            states.append(self.judge.update(t, *step)[0])
        return states

    def stationary(self, n):
        return [(blob(), True, False)] * n

    def moving(self, n):
        # 12px / 0.08s = 150px/s：落在规则折算的转动速度带内
        return [(blob((320.0 + 12.0 * i, 240.0)), True, False)
                for i in range(n)]

    def test_initial_static_never_ready(self):
        # 用户决定③：开机看到静止必须先等转盘转过，禁止直接 READY
        states = self.feed(self.stationary(12))
        self.assertTrue(all(s == STATE_WAITING_MOTION for s in states))
        self.assertFalse(self.judge.motion_confirmed)

    def test_motion_then_stop_ready(self):
        steps = self.moving(4)
        last = (320.0 + 12.0 * 3, 240.0)                    # 从末速位置停住
        states = self.feed(steps + [(blob(last), True, False)] * 8)
        self.assertEqual(states[0], STATE_WAITING_MOTION)   # 首帧建基线
        self.assertEqual(list(states[1:4]), [STATE_MOVING] * 3)
        self.assertTrue(self.judge.motion_confirmed)
        self.assertEqual(list(states[4:8]), [STATE_SETTLING] * 4)
        self.assertEqual(states[8], STATE_READY)            # 低速证据攒满
        self.assertTrue(all(s == STATE_READY for s in states[8:]))

    def test_ready_requires_region(self):
        self.feed(self.moving(4))                           # 确认转动
        t = 5 * DT                                          # 时间延续（单调）
        states = []
        for _ in range(6):
            t += DT
            states.append(self.judge.update(
                t, blob((80.0, 240.0)), False, False)[0])
        self.assertEqual(states[0], STATE_MOVING)   # 位置瞬变如实视为运动
        self.assertTrue(all(s == STATE_OUT_OF_REGION for s in states[1:]))
        states = self.feed(self.stationary(6), t)
        self.assertEqual(states[-1], STATE_READY)

    def test_loss_preserves_motion_confirmed(self):
        self.feed(self.moving(4))
        self.assertTrue(self.judge.motion_confirmed)
        states = self.feed([(None, False, False)] * 4)
        self.assertTrue(all(s == STATE_NOT_VISIBLE for s in states))
        states = self.feed(self.stationary(6))
        self.assertEqual(states[-1], STATE_READY)           # 无需重新确认转动

    def test_multi_in_region_invalid(self):
        self.feed(self.moving(4))
        states = self.feed([(None, False, True)] * 3)
        self.assertTrue(all(s == STATE_MULTI for s in states))
        states = self.feed(self.stationary(6))
        self.assertEqual(states[-1], STATE_READY)           # 恢复后重新攒证据

    def test_frame_gap_rebuilds_baseline(self):
        self.feed(self.moving(4))
        t = 5 * DT + 1.0                                    # 断流 1s 的大间隔
        state, speed = self.judge.update(t, blob(), True, False)
        self.assertEqual(state, STATE_SETTLING)
        self.assertEqual(speed, 0.0)
        self.assertTrue(self.judge.motion_confirmed)        # 已转动事实保留
        states = self.feed(self.stationary(6))
        self.assertEqual(states[-1], STATE_READY)

    def test_soft_rearm_preserves_motion_confirmed(self):
        # 乙路线（2026-11-15）：同色重臂只清低速证据/测速基线，保留
        # "已确认转动"——停着的盘上重发命令后重攒 5 帧低速即 READY，
        # 无需再等先见运动；换色/进模式仍走 reset()（全清）。
        judge = grasp.GraspMotionJudge(grasp.GraspParams())
        judge.update(0.0, blob((200, 300)), True, False)     # 基线
        judge.update(DT, blob((280, 300)), True, False)      # 高速 → moving 1
        judge.update(2 * DT, blob((360, 300)), True, False)  # → moving 2 → 确认
        self.assertTrue(judge.motion_confirmed)
        judge.soft_rearm()
        self.assertTrue(judge.motion_confirmed)              # 保留
        self.assertFalse(judge.settled)                      # 低速证据已清
        state = None
        for i in range(1, 7):
            state, _ = judge.update(1.0 + i * DT, blob((360, 300)), True, False)
        self.assertEqual(state, STATE_READY)                 # 重攒证据即 READY

    def test_edge_guarded_blob_not_measured(self):
        self.feed(self.moving(4))
        clipped = blob((10.0, 240.0), bbox=(0, 200, 60, 80))  # 触左边距圈
        states = self.feed([(clipped, False, False)] * 3)
        self.assertTrue(all(s == STATE_OUT_OF_REGION for s in states))
        self.assertIsNone(self.judge._previous)               # 测速基线已重建

    def test_param_validation(self):
        with self.assertRaises(ValueError):
            grasp.GraspParams(moving_speed_px_s=30.0, near_stop_speed_px_s=30.0)
        with self.assertRaises(ValueError):
            grasp.GraspParams(required_low_speed_frames=0)
        p = grasp.GraspParams()
        self.assertTrue(p.in_region((320, 360)))
        self.assertFalse(p.in_region((100, 240)))
        # 三抓取区（2026-11-16 现场微调默认值）：近端(320,360) 180x160 /
        # 左远端(180,160) / 右远端(460,160) 各 170x160
        self.assertEqual(p.region_of((320, 360)), grasp.REGION_NEAR)
        self.assertEqual(p.region_of((180, 160)), grasp.REGION_LEFT)
        self.assertEqual(p.region_of((460, 160)), grasp.REGION_RIGHT)
        self.assertEqual(p.region_of((320, 100)), grasp.REGION_NONE)
        self.assertEqual(tuple(r[0] for r in p.regions()),
                         (grasp.REGION_NEAR, grasp.REGION_LEFT,
                          grasp.REGION_RIGHT))


class TurntableDetectorTests(unittest.TestCase):
    """转盘外圆检测器（turntable 模式与其它用途共享）的回归。"""

    def tray_scene(self, radius_px=160):
        frame = np.full((480, 640, 3), 120, np.uint8)
        cv2.circle(frame, (320, 240), radius_px, (220, 220, 220), -1)
        return frame

    def test_extracted_tray_detector_and_current_miss(self):
        frame = self.tray_scene()
        detector = TurntableDetector()
        result = None
        for _ in range(6):
            result, _, _ = detector.detect(frame)
        self.assertIsNotNone(result)
        self.assertTrue(result['stable'])
        self.assertLess(math.dist((result['center_u'], result['center_v']), (320, 240)), 2)
        lost, _, _ = detector.detect(np.full_like(frame, 120))
        self.assertIsNone(lost)

    def test_current_tray_fit_is_not_hidden_by_history_median(self):
        detector = TurntableDetector()
        frame = self.tray_scene()

        def fit(u):
            return dict(u=u, v=240., radius=160., confidence=1., fit_rms_px=0.)

        with patch.object(detector, '_global_refine', return_value=fit(320.)), \
                patch.object(detector, '_refine', return_value=fit(320.)) as refine:
            for _ in range(6):
                detector.detect(frame)
            refine.return_value = fit(324.)
            result, _, _ = detector.detect(frame)
        self.assertTrue(result['stable'])
        self.assertEqual(result['center_u'], 320)
        self.assertEqual(result['current_center'], (324., 240.))
        self.assertEqual(result['current_radius_px'], 160.)

    def test_height_from_focal_and_rules_diameter(self):
        # 规则 ⌀300mm（半径150mm）：focal=320px、实测盘半径160px
        # → Z = 320×150/160 = 300mm
        detector = TurntableDetector(focal_px=320.0)
        frame = self.tray_scene(radius_px=160)
        result = None
        for _ in range(6):
            result, _, _ = detector.detect(frame)
        self.assertTrue(result['stable'])
        self.assertIsNotNone(result['height_mm'])
        self.assertLess(abs(result['height_mm'] - 300.0), 4.0)

    def test_height_none_without_focal(self):
        detector = TurntableDetector()               # 无内参兜底窗 → 无高度
        frame = self.tray_scene()
        result, _, _ = detector.detect(frame)
        self.assertIsNone(result['height_mm'])


class WireTests(unittest.TestCase):
    def test_material_state_frame_bytes(self):
        # 0x11 帧家族（三抓取区版 2026-11-15）:
        # AA 55 11 03 STATE COLOR REGION CK 0D 0A
        # CK = (0x11 + 0x03 + STATE + COLOR + REGION) & 0xFF
        cases = ((grasp.STATE_READY, 3, 0, 'aa5511030503001c0d0a'),   # 停稳无有效区
                 (grasp.STATE_READY, 1, 1, 'aa5511030501011b0d0a'),   # 近端 READY
                 (grasp.STATE_READY, 1, 2, 'aa5511030501021c0d0a'),   # 左远端 READY
                 (grasp.STATE_READY, 1, 3, 'aa5511030501031d0d0a'),   # 右远端 READY
                 (grasp.STATE_WAITING_MOTION, 1, 0, 'aa551103020100170d0a'),
                 (grasp.STATE_NOT_VISIBLE, 1, 0, 'aa551103000100150d0a'),
                 (grasp.STATE_MULTI, 6, 0, 'aa551103060600200d0a'))
        for state, color, region, expected in cases:
            frame = main.encode_material_state_frame(state, color, region)
            self.assertEqual(frame.hex(), expected, (state, color, region))
            self.assertEqual(len(frame), 10)
        for state, color, region in ((7, 1, 0), (-1, 1, 0), (5, 0, 0),
                                     (5, 7, 0), (5, 1, 4), (5, 1, -1)):
            with self.assertRaises(ValueError):
                main.encode_material_state_frame(state, color, region)

    @staticmethod
    def make_publisher(latest, active_mode='material_track 3'):
        worker = Mock()
        worker.lock = threading.Lock()
        worker.generation = 7
        worker.grasp_params = grasp.GraspParams()
        worker.latest = dict(latest)
        manager = Mock(active_mode=active_mode)
        link = Mock()
        link.send.return_value = True
        publisher = main.VisionPublisher(link, {'material_track': worker},
                                         manager)
        worker.latest_source_ns = time.monotonic_ns()   # 源帧在命令之后
        return publisher, worker, link

    def test_publisher_resends_while_settled(self):
        # 停稳期间 10Hz 持续发送（单片机收首帧即夹取，多余帧无害）
        publisher, worker, link = self.make_publisher(
            {'grasp_ready': True, 'settled': True, 'generation': 7,
             'track_color': 3, 'state': grasp.STATE_READY, 'region': 1})
        publisher._next_material_tx = 0.0
        publisher._publish_material()
        self.assertEqual(link.send.call_count, 1)
        publisher._next_material_tx = 0.0
        publisher._publish_material()                 # 停稳期间持续重发
        self.assertEqual(link.send.call_count, 2)
        self.assertEqual(link.send.call_args.args[0],
                         main.encode_material_state_frame(
                             grasp.STATE_READY, 3, 1))

    def test_publisher_forwards_report_region(self):
        # REGION 字节随 0x11 透传：READY 时告诉单片机目标在哪个抓取区
        publisher, worker, link = self.make_publisher(
            {'grasp_ready': True, 'settled': True, 'generation': 7,
             'track_color': 3, 'state': grasp.STATE_READY, 'region': 2})
        publisher._next_material_tx = 0.0
        publisher._publish_material()
        self.assertEqual(link.send.call_args.args[0],
                         main.encode_material_state_frame(
                             grasp.STATE_READY, 3, 2))

    def test_publisher_reports_empty_region_when_settled_outside(self):
        # 盘已停稳但目标在区外: 持续发送 STATE=1（抓取区内还没有物料）
        publisher, worker, link = self.make_publisher(
            {'grasp_ready': False, 'settled': True, 'generation': 7,
             'track_color': 3, 'state': grasp.STATE_OUT_OF_REGION,
             'region': 0})
        publisher._next_material_tx = 0.0
        publisher._publish_material()
        self.assertEqual(link.send.call_count, 1)
        self.assertEqual(link.send.call_args.args[0],
                         main.encode_material_state_frame(
                             grasp.STATE_OUT_OF_REGION, 3, 0))
        publisher._next_material_tx = 0.0
        publisher._publish_material()                 # 停稳期间持续重发
        self.assertEqual(link.send.call_count, 2)

    def test_publisher_silent_when_not_settled(self):
        # 未停稳（转动中）/区内多物料/目标不可见 → 静默
        for state in (grasp.STATE_MOVING, grasp.STATE_MULTI,
                      grasp.STATE_NOT_VISIBLE):
            publisher, worker, link = self.make_publisher(
                {'grasp_ready': False, 'settled': False, 'generation': 7,
                 'track_color': 3, 'state': state})
            publisher._next_material_tx = 0.0
            publisher._publish_material()
            self.assertEqual(link.send.call_count, 0, state)

    def test_publisher_send_failure_retries_next_tick(self):
        # 写失败下个节拍用新鲜帧自动重试（无锁存状态，停稳期间一直重试）
        publisher, worker, link = self.make_publisher(
            {'grasp_ready': True, 'settled': True, 'generation': 7,
             'track_color': 3, 'state': grasp.STATE_READY})
        link.send.return_value = False
        publisher._next_material_tx = 0.0
        publisher._publish_material()
        self.assertEqual(link.send.call_count, 1)
        link.send.return_value = True
        publisher._next_material_tx = 0.0
        publisher._publish_material()
        self.assertEqual(link.send.call_count, 2)

    def test_material_track_ack_bytes(self):
        # 0x18 应答: AA 55 18 01 COLOR CK 0D 0A, CK=(0x18+0x01+COLOR)&0xFF
        self.assertEqual(main.encode_material_track_ack(3).hex(),
                         'aa551801031c0d0a')
        self.assertEqual(main.encode_material_track_ack(6).hex(),
                         'aa551801061f0d0a')
        self.assertEqual(len(main.encode_material_track_ack(1)), 8)
        for color in (0, 7):
            with self.assertRaises(ValueError):
                main.encode_material_track_ack(color)

    def test_region_colors_frame_bytes(self):
        self.assertEqual(main.encode_material_region_colors((1, 4, 0)),
                         bytes.fromhex('AA 55 1A 03 01 04 00 22 0D 0A'))
        self.assertEqual(main.encode_material_region_colors((255, 0, 6)),
                         bytes.fromhex('AA 55 1A 03 FF 00 06 22 0D 0A'))
        for colors_in_frame in ((0, 0), (0, 0, 7), (0, 0, 0, 0)):
            with self.assertRaises(ValueError):
                main.encode_material_region_colors(colors_in_frame)

    @patch.object(main.time, 'monotonic_ns', time.perf_counter_ns)
    def test_serial_selects_one_report_format_per_cycle(self):
        worker = Mock(generation=1, lock=threading.Lock(), latest={}, latest_source_ns=0,
                      grasp_params=grasp.GraspParams())
        workers = {'material_track': worker}
        manager = main.ModeManager('raw', workers, None, True)
        link = main.SerialLink('unused', 115200, manager.request_mode)
        link._handle = Mock(in_waiting=64)
        link.send = Mock(return_value=True)
        publisher = main.VisionPublisher(link, workers, manager)
        manager.publisher = publisher
        legacy = main.encode_mode(main.MATERIAL_TRACK, 3)
        regions = main.encode_mode(main.MATERIAL_TRACK, 3, report_format=1)
        explicit_legacy = main.encode_mode(main.MATERIAL_TRACK, 3, report_format=0)
        invalid = main.encode_frame(main.COMMAND, bytes((3, 3, 2)))
        self.assertEqual(regions, bytes.fromhex('AA 55 10 03 03 03 01 1A 0D 0A'))
        ack = main.encode_material_track_ack(3)
        legacy_result = main.encode_material_state_frame(grasp.STATE_OUT_OF_REGION, 3)
        regions_result = main.encode_material_region_colors((1, 4, 0))

        def publish():
            publisher._next_material_tx = 0
            publisher._publish_material()

        for request, result in ((legacy, legacy_result), (regions, regions_result),
                                (explicit_legacy, legacy_result), (regions, regions_result),
                                (legacy, legacy_result)):
            with self.subTest(request=request.hex()):
                link.send.reset_mock()
                link._handle.read.return_value = request
                link._poll()
                publish()  # 上一周期的结果时间戳早于当前请求，只能收到 ACK
                self.assertEqual(link.send.call_args_list, [call(ack)])
                worker.latest = dict(settled=True, track_color=3,
                                     generation=worker.generation,
                                     state=grasp.STATE_OUT_OF_REGION,
                                     region_colors=(1, 4, 0))
                worker.latest_source_ns = time.monotonic_ns()
                publish()
                publish()
                self.assertEqual(link.send.call_args_list,
                                 [call(ack), call(result), call(result)])
        self.assertEqual(worker.start_mode.call_args_list,
                         [call(color=3, preserve_motion=False)]
                         + [call(color=3, preserve_motion=True)] * 4)

        link.send.reset_mock()
        link._handle.read.return_value = invalid
        link._poll()
        self.assertFalse(link.send.called)
        self.assertEqual(worker.start_mode.call_count, 5)

        link._handle.read.return_value = regions
        link._poll()
        link.send.reset_mock()
        worker.latest_source_ns = time.monotonic_ns()
        for state in (grasp.STATE_MOVING, grasp.STATE_NOT_VISIBLE):
            worker.latest.update(state=state, settled=False)
            publish()
        worker.latest.update(state=grasp.STATE_OUT_OF_REGION, settled=True)
        worker.latest_source_ns -= 400_000_000
        publish()
        self.assertFalse(link.send.called)

        manager.request_mode('material_track 3')  # 窗口进入时回到旧协议
        worker.latest_source_ns = time.monotonic_ns()
        publish()
        link.send.assert_called_once_with(legacy_result)

    def test_serial_link_acks_track_commands(self):
        # 每条追踪命令（含同色重复）回一帧 ACK；非追踪命令不回
        sent = []
        link = main.SerialLink('unused', 115200, lambda s: None)
        link.send = sent.append

        class Handle:
            in_waiting = 1024

            def read(self, count):
                return self.parts.popleft() if self.parts else b''

        handle = Handle()
        handle.parts = deque([main.encode_mode(main.MATERIAL_TRACK, 3),
                              main.encode_mode(main.MATERIAL_TRACK, 3),
                              main.encode_mode(main.RAW, None)])
        link._handle = handle
        for _ in range(3):                 # 每次 _poll 读一个分段
            link._poll()
        self.assertEqual(sent, [main.encode_material_track_ack(3),
                                main.encode_material_track_ack(3)])

    def test_publisher_rejections(self):
        worker = Mock()
        worker.lock = threading.Lock()
        worker.generation = 7
        worker.grasp_params = grasp.GraspParams()
        worker.latest_source_ns = time.monotonic_ns()
        worker.latest = {'grasp_ready': True, 'generation': 7,
                         'track_color': 3}
        manager = Mock(active_mode='material_track 3')
        link = Mock()
        publisher = main.VisionPublisher(link, {'material_track': worker},
                                         manager)
        for change in ('stale', 'future', 'color', 'generation', 'precommand',
                       'not_ready'):
            worker.latest_source_ns = time.monotonic_ns()
            worker.latest = {'grasp_ready': True, 'settled': True,
                             'state': grasp.STATE_READY, 'generation': 7,
                             'track_color': 3,
                             'grasp_center': (320.0, 240.0)}
            if change == 'stale':
                worker.latest_source_ns -= 400_000_000
            elif change == 'future':
                worker.latest_source_ns += 1_000_000_000
            elif change == 'color':
                worker.latest['track_color'] = 2
            elif change == 'generation':
                worker.latest['generation'] = 6
            elif change == 'precommand':
                publisher._mode_since_ns = time.monotonic_ns() + 1_000_000_000
            elif change == 'not_ready':
                worker.latest['grasp_ready'] = False
                worker.latest['settled'] = False
            publisher._publish_material()
            self.assertFalse(link.send.called, change)

    def test_serial_send_reports_full_write_only(self):
        link = main.SerialLink('unused', 115200, lambda s: None)
        link._handle = Mock()
        link._handle.write.return_value = 3
        self.assertTrue(link.send(b'abc'))
        self.assertEqual(link.tx_count, 1)
        handle = link._handle
        handle.write.return_value = 1
        self.assertFalse(link.send(b'abc'))
        self.assertIsNone(link._handle)
        handle.close.assert_called_once()


class GraspWorkerTests(unittest.TestCase):
    def test_initial_static_waits_for_motion(self):
        # 真实检测管线 + 静止物料：先见运动语义（初始静止永远不 READY）
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'colors.json'
            path.write_text(json.dumps(colors.build_default_color_config()),
                            encoding='utf-8')
            worker = MaterialModeWorker(CalibratedUndistorter(), str(path), True)
            try:
                worker.start_mode(color=1)
                image = material_image(center=(320, 360))  # 近端区内静止
                start = time.monotonic_ns()
                for i in range(13):
                    source = start + i * 100_000_000
                    worker.submit(image, source)
                    deadline = time.monotonic() + 3
                    while worker.latest_source_ns != source and \
                            time.monotonic() < deadline:
                        time.sleep(0.002)
                    self.assertEqual(worker.latest_source_ns, source,
                                     worker.last_error)
                result = worker.latest
                self.assertFalse(result['grasp_ready'], result.get('reason'))
                self.assertEqual(result['state'], grasp.STATE_WAITING_MOTION)
                self.assertTrue(result['in_region'])
                self.assertLess(math.dist(result['grasp_center'], (320, 360)), 2)
                source += 100_000_000
                worker.submit(np.full_like(image, 180), source)
                deadline = time.monotonic() + 3
                while worker.latest_source_ns != source and \
                        time.monotonic() < deadline:
                    time.sleep(0.002)
                self.assertEqual(worker.latest['state'], grasp.STATE_NOT_VISIBLE)
                self.assertIsNone(worker.latest.get('grasp_center'))
                worker.stop_mode()
                worker.start_mode(color=1)
                self.assertEqual(worker.latest['state'], 0)
                self.assertEqual(worker.error_count, 0)
            finally:
                worker.close()

    def test_settled_resends_until_material_gone(self):
        # 停稳期间持续发送（单片机收首帧即夹取，多余帧无害）；物料夹走→
        # 未停稳静默；新命令重臂新周期；区外停稳→STATE=1 持续发送
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'colors.json'
            path.write_text(json.dumps(colors.build_default_color_config()),
                            encoding='utf-8')
            worker = MaterialModeWorker(CalibratedUndistorter(), str(path), True)
            workers = {'material_track': worker}
            manager = main.ModeManager('raw', workers, None, True)
            link = main.SerialLink('unused', 115200, manager.request_mode)
            handle = Mock()
            handle.write.side_effect = len
            link._handle = handle
            publisher = main.VisionPublisher(link, workers, manager)
            manager.publisher = publisher
            publisher.start()

            def feed(frames):
                for image in frames:
                    # 实时发送测试仍需满足状态机的最小帧间隔。
                    time.sleep(0.04)
                    source = time.monotonic_ns()
                    worker.submit(image, source)
                    deadline = time.monotonic() + 2
                    while worker.latest_source_ns != source and \
                            time.monotonic() < deadline:
                        time.sleep(0.002)
                    self.assertEqual(worker.latest_source_ns, source,
                                     worker.last_error)

            def cycle_frames(moving_xs, settle_x, y=240):
                # 时间戳用真实单调钟（合成时钟会超前真实时间，触发"源帧
                # 来自未来"拒收）。运动 3 帧（≈126px/s ≥60 确认转动）+
                # 静止 7 帧（攒满 5 帧低速证据）+ 5 帧（停稳期供持续重发）
                return ([material_image(center=(cx, y))
                         for cx in moving_xs] +
                        [material_image(center=(settle_x, y))] * 12)

            try:
                manager.request_mode('material_track 1')   # 颜色命令开启周期
                # 近端区（2026-11-16 调整后 x 230~410、y 280~440）内停稳
                feed(cycle_frames((320, 332, 344), 344, y=360))
                deadline = time.monotonic() + 2
                while handle.write.call_count < 2 and \
                        time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertGreaterEqual(handle.write.call_count, 2)
                self.assertEqual(handle.write.call_args.args[0],
                                 main.encode_material_state_frame(
                                     grasp.STATE_READY, 1, grasp.REGION_NEAR))
                count = handle.write.call_count
                # 物料夹走（空白帧）: 未停稳 → 静默（先等过渡期与 TTL 走完
                # 再取基线——最后一次停稳快照在转静默时还会发出一帧）
                feed([np.full((480, 640, 3), 180, np.uint8)] * 3)
                time.sleep(0.5)
                count = handle.write.call_count
                time.sleep(0.4)
                self.assertEqual(handle.write.call_count, count)
                # 同色命令软重臂（乙路线：保留已确认转动）——若全清则此
                # 处静止盘永远等不到先见运动而静默，本段即失败；区外停稳
                # → STATE=1+REGION=0 持续发送
                manager.request_mode('material_track 1')
                feed(cycle_frames((320, 308, 296), 296, y=100))
                deadline = time.monotonic() + 2
                while handle.write.call_count <= count and \
                        time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertGreater(handle.write.call_count, count)
                self.assertEqual(handle.write.call_args.args[0],
                                 main.encode_material_state_frame(
                                     grasp.STATE_OUT_OF_REGION, 1,
                                     grasp.REGION_NONE))

                manager.request_mode('material_track 1',
                                     report_format=main.MATERIAL_REPORT_REGIONS)
                handle.write.reset_mock()
                # 同色切协议后保持静止，重新积累低速证据即可发三区颜色。
                feed([material_image(center=(296, 100))] * 12)
                deadline = time.monotonic() + 2
                while handle.write.call_count < 2 and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertGreaterEqual(handle.write.call_count, 2)
                frame = main.encode_material_region_colors((0, 0, 0))
                sent = list(handle.write.call_args_list)
                self.assertEqual(sent, [call(frame)] * len(sent))
            finally:
                publisher.stop()
                worker.close()


if __name__ == '__main__':
    unittest.main()
