#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""qr_scanner.py —— qr 模式（串口模式号 0x06）专用扫码工作线程。

接口对齐 ModeWorker（start_mode/stop_mode/close/submit/lock/latest/
latest_canvas/generation/last_error），由 ModeManager 随模式切换启停：
进入 qr 模式开始扫码，切走立即停止并清缓存。

扫码用 --qr-device 指定的相机（默认 cam2 = UNIQUESKY），识别模式用
--device（默认 cam1 = HJ，识别主相机）。两台相机共用一条 USB 2.0 总线，
同时取流会因带宽不足失败，所以扫码/预览期间让识别相机暂停，退出后恢复。
FrameDispatcher 开关两路相机，并只把扫码相机的画面交给本模块。

性能（2026-11-25 本机实测）：cv2.QRCodeDetector.detectAndDecode 在
640x480 上约 150 ms/帧，“灰度+CLAHE+2 倍放大”的补救路径约 1000 ms。
所以这里做了两件事：
    1. 取流/预览与本线程上的解码分离，
       预览始终按相机帧率走，不会因为解码慢而卡住窗口；
    2. 放大补救默认关闭（--qr-zoom 才开），且最多每 3 秒一次。
装了 pyzbar（sudo apt install python3-pyzbar libzbar0）会自动优先使用，
解码约 10~20 ms；没装则退回 OpenCV，功能不受影响。

当前会话语义：
    - 进入 qr 模式即开始扫码，**每扫到一次任务码就发一次 0x19**；
    - 同一个码一直摆在画面里只算一次（不重复发）；离开画面超过
      RELOCK_GAP_S（1s）再出现，算新的一次，会再发；
    - 扫到另一个码立即算新的一次；
    - 重复收到 06（active_mode 不变）不会重启，会话保持；
    - 切走立即停止并清缓存，再进入重新识别。
    - 画面上用绿框标出二维码位置（检测到后 0.6s 内保持，避免闪烁）。
"""

import re
import threading
import time

import cv2
import numpy as np

# 任务码：四组三位，每组只允许 1~6；两种写法——带加号（允许空白）或 12 位连写
TASK_QR = re.compile(r'(?:[1-6]{12}|[1-6]{3}(?:\s*\+\s*[1-6]{3}){3})')
ZOOM_MIN_INTERVAL_S = 3.0      # 放大补救最小间隔（仅 --qr-zoom 打开时）
RELOCK_GAP_S = 1.0             # 同码离开画面超过这么久再出现 = 新的一次扫码
BOX_HOLD_S = 0.6               # 检测框保持时间（帧率 30fps 但解码只有 ~6Hz）

try:                            # 可选加速：pyzbar 解码比 OpenCV 快一个量级
    from pyzbar import pyzbar as _pyzbar
except Exception:               # noqa: BLE001 没装就退回 OpenCV
    _pyzbar = None


def parse_task_qr(text):
    """合法则返回 12 位数字串（如 '156123516231'），否则 None。

    整段匹配：不从 URL/混杂内容里抠数字，也不接受含 0、7~9 或缺段/多段的码。
    """
    if not text:
        return None
    text = text.strip()
    if TASK_QR.fullmatch(text) is None:
        return None
    return ''.join(re.findall(r'[1-6]', text))


class QrScanner(threading.Thread):
    """异步解码最新扫码帧；相机由 FrameDispatcher 独占切换。"""

    def __init__(self, confirm=1, zoom=False):
        super().__init__(daemon=True, name='qr-decode')
        self.confirm = max(1, int(confirm))
        self.zoom = bool(zoom)
        self.lock = threading.Lock()
        self.generation = 0
        self.scan_id = 0              # 每发生一次“扫码事件” +1（发送侧按它去重）
        self.latest = {'status': 'IDLE', 'digits': '', 'text': '',
                       'generation': 0}
        self.latest_canvas = None
        self.last_error = ''
        self.error_count = 0
        self.backend = 'pyzbar' if _pyzbar is not None else 'opencv'
        self._detector = cv2.QRCodeDetector()
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._active = False
        self._result_text = ''
        self._candidate = ''
        self._hits = 0
        self._last_digits = ''         # 上一次扫码事件的任务码
        self._seen_t = 0.0             # 上一次在画面里看到它的时刻
        self._frame = None             # 最新帧（取流线程写，解码线程只读）
        self._points = None            # 最近一次检测到的四边形（画框用）
        self._points_t = 0.0
        self._last_zoom_t = 0.0
        self._decode_ms = 0.0
        self._decodes = 0
        self._stop_evt = threading.Event()
        self._frame_ready = threading.Event()
        self._mode_since_ns = 0
        self._closed = False

    # ---- ModeWorker 兼容接口 ----
    def start_mode(self, **options):
        with self.lock:
            self.generation += 1
            self._mode_since_ns = time.monotonic_ns()
            self._frame = None
            self._active = True
            self._result_text = ''
            self._candidate = ''
            self._hits = 0
            self._last_digits = ''
            self._seen_t = 0.0
            self._points = None
            self._points_t = 0.0
            self.latest = {'status': 'SCANNING', 'digits': '', 'text': '',
                           'generation': self.generation}
            self.latest_canvas = None
            self.last_error = ''
        print('[qr] 进入扫码模式')

    def stop_mode(self):
        with self.lock:
            self.generation += 1
            self._frame = None
            self._active = False
            self._result_text = ''
            self._candidate = ''
            self._hits = 0
            self._last_digits = ''
            self._seen_t = 0.0
            self._points = None
            self._points_t = 0.0
            self.latest = {'status': 'IDLE', 'digits': '', 'text': '',
                           'generation': self.generation}
            self.latest_canvas = None
        print('[qr] 退出扫码模式，缓存已清')

    def submit(self, frame, source_ns):
        """只接收扫码相机的帧；预览可以出画面，但不解码。"""
        with self.lock:
            if self._active and not self._closed and source_ns > self._mode_since_ns:
                self._frame = frame
                self._frame_ready.set()
        self._draw(frame)

    def close(self):
        self.stop_mode()
        self._closed = True
        self._stop_evt.set()
        self._frame_ready.set()
        if self.is_alive():
            self.join(timeout=2.0)

    # ---- 识别 ----
    def decode(self, frame):
        """解码，返回 (text, points)；points 为 Nx2 浮点数组或 None。"""
        if _pyzbar is not None:
            return self._decode_pyzbar(frame)
        text, points, _ = self._detector.detectAndDecode(frame)
        text = text.strip('\x00').strip() if text else ''
        return text, points

    def _decode_pyzbar(self, frame):
        gray = frame if frame.ndim == 2 else cv2.cvtColor(
            frame, cv2.COLOR_BGR2GRAY)
        try:
            found = _pyzbar.decode(gray, symbols=[_pyzbar.ZBarSymbol.QRCODE])
        except Exception:            # noqa: BLE001 zbar 抛错按“没扫到”处理
            return '', None
        for sym in found:
            text = sym.data.decode('utf-8', 'ignore').strip()
            if not text:
                continue
            pts = np.array([[p.x, p.y] for p in sym.polygon], np.float32)
            return text, pts.reshape(1, -1, 2)
        return '', None

    def _decode_zoom(self, frame):
        """补救检测：灰度 + CLAHE + 2 倍放大，坐标除回原尺度。"""
        gray = self._clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        big = cv2.resize(gray, None, fx=2.0, fy=2.0,
                         interpolation=cv2.INTER_LINEAR)
        text, points, _ = self._detector.detectAndDecode(big)
        text = text.strip('\x00').strip() if text else ''
        if text and points is not None:
            pts = np.asarray(points, dtype=np.float32).reshape(-1, 2) / 2.0
            points = pts.reshape(1, -1, 2)
        return text, points

    def feed_text(self, text, now=None):
        """自测入口：走与线程完全相同的校验/事件判定路径。"""
        return self._consider(text, now=now)

    def _consider(self, text, now=None, generation=None):
        """登记一次扫码事件；同一个码不离画面不重复算，返回是否新的一次。

        判定规则（2026-11-25 用户确认“扫码一次发一次”）：
            - 与上一次的码不同 → 新事件；
            - 同一个码，上一次看到它已超过 RELOCK_GAP_S（说明中间离开过）
              → 新事件；
            - 否则（一直摆在画面里）→ 不重复算。
        """
        if not text:
            return False
        digits = parse_task_qr(text)
        if digits is None:
            return False
        now = time.monotonic() if now is None else now
        with self.lock:
            if not self._active or (generation is not None and generation != self.generation):
                return False
            if digits == self._candidate:
                self._hits += 1
            else:
                self._candidate, self._hits = digits, 1
            if self._hits < self.confirm:
                return False
            fresh = (digits != self._last_digits or
                     now - self._seen_t > RELOCK_GAP_S)
            self._last_digits = digits
            self._seen_t = now
            if not fresh:
                return False
            self._result_text = text.strip()
            self.scan_id += 1
            self.latest = {'status': 'SENT', 'digits': digits,
                           'text': self._result_text,
                           'generation': self.generation}
        print(f'[qr] 扫到任务码: {digits}（原文 {self._result_text!r}）')
        return True

    def run(self):
        """只解码最新帧，并在提交前确认会话没有切换。"""
        while not self._stop_evt.is_set():
            self._frame_ready.wait()
            if self._stop_evt.is_set():
                break
            with self.lock:
                self._frame_ready.clear()
                frame, self._frame = self._frame, None
                generation = self.generation
            if frame is None:
                continue
            t0 = time.perf_counter()
            try:
                text, points = self.decode(frame)
                if not text and self.zoom and t0 - self._last_zoom_t >= ZOOM_MIN_INTERVAL_S:
                    self._last_zoom_t = t0
                    text, points = self._decode_zoom(frame)
            except (cv2.error, UnicodeError) as exc:
                with self.lock:
                    if self._active and generation == self.generation:
                        self.error_count += 1
                        if self.last_error != str(exc):
                            print(f'[qr][警告] 本帧解码失败: {exc}')
                        self.last_error = str(exc)
                continue
            self._decode_ms = (time.perf_counter() - t0) * 1000.0
            self._decodes += 1
            with self.lock:
                if not self._active or generation != self.generation:
                    continue
                self.last_error = ''
                self._points = points
                if points is not None:
                    self._points_t = time.monotonic()
            if text:
                self._consider(text, generation=generation)

    def _draw(self, frame):
        """画预览：二维码位置画绿框（保持 0.6s，避免 6Hz 解码导致闪烁）。"""
        canvas = frame.copy()
        now = time.monotonic()
        with self.lock:
            status = self.latest.get('status', '')
            digits = self.latest.get('digits', '')
            active = self._active
            box = self._points if now - self._points_t < BOX_HOLD_S else None
        if box is not None:
            pts = np.asarray(box, dtype=np.int32).reshape(-1, 2)
            cv2.polylines(canvas, [pts], True, (0, 255, 0), 3)
            x, y = int(pts[:, 0].min()), int(pts[:, 1].min())
            cv2.putText(canvas, digits or 'QR', (x, max(18, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3,
                        cv2.LINE_AA)
            cv2.putText(canvas, digits or 'QR', (x, max(18, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1,
                        cv2.LINE_AA)
        if not active:
            line, color = 'PREVIEW SCAN CAM  (j: back)', (220, 220, 220)
        elif status == 'NO CAMERA':
            line, color = 'QR: no camera', (0, 0, 255)
        else:
            line = None                # 扫描中：标题由主窗口统一画，避免重叠
        if line:
            cv2.putText(canvas, line, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, line, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        color, 1, cv2.LINE_AA)
        with self.lock:
            self.latest_canvas = canvas
