#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按《RDK扫码开发说明》自测：任务码解析、0x19 编码、06 模式、会话锁定、100ms 重发。

不需要摄像头。用法:
    PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 test_qr_scanner.py
"""
import os
import sys
import threading
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
for _cand in (os.path.join(_HERE, '..', 'vision_scripts'),
              '/home/sunrise/vision_scripts'):
    if os.path.isdir(_cand):
        sys.path.insert(0, os.path.abspath(_cand))
        break

import cv2
import numpy as np

import qr_scanner
import logistics_vision_main as lvm

FAILS = []
# 说明文档给的校验向量：AA 55 19 0C 31 35 36 31 32 33 35 31 36 32 33 31 89 0D 0A
VECTOR = bytes.fromhex('AA55190C313536313233353136323331890D0A')


def check(name, cond, extra=''):
    print(('PASS  ' if cond else 'FAIL  ') + name + (('  ' + extra) if extra else ''))
    if not cond:
        FAILS.append(name)


def info(name, text):
    print(f'INFO  {name}  {text}')


def test_parse():
    print('--- 任务码解析（整段匹配，只允许 1~6）---')
    good = {
        '156+123+516+231': '156123516231',
        ' 156 + 123 + 516 + 231 ': '156123516231',
        '156123516231': '156123516231',
        '634+312+452+123': '634312452123',
    }
    for text, want in good.items():
        got = qr_scanner.parse_task_qr(text)
        check(f'接受 {text!r}', got == want, f'-> {got}')
    bad = [
        '', 'abcdef',
        '156+123+516+23',              # 组短
        '156+123+516+2310',            # 组长
        '156+123+516',                 # 缺组
        '156+123+516+231+111',         # 多组
        '156-123-516-231',             # 分隔符不是加号
        '156 123 516 231',             # 只有空格没有加号
        '156+123+516+230',             # 含 0
        '156+123+516+278',             # 含 7、8
        'https://x/156+123+516+231',   # URL
        'CODE 156+123+516+231',        # 混杂前缀
        '1561235162310',               # 13 位连写
    ]
    for text in bad:
        got = qr_scanner.parse_task_qr(text)
        check(f'拒绝 {text!r}', got is None, f'-> {got}')


def test_encode():
    print('--- 0x19 帧编码 ---')
    frame = lvm.encode_task_qr('156+123+516+231')
    check('文档校验向量一致', frame == VECTOR, frame.hex(' ').upper() if frame else 'None')
    check('命令号 0x19 / 长度 0x0C / 总长 19',
          frame[2] == 0x19 and frame[3] == 0x0C and len(frame) == 19)
    check('载荷是 ASCII 数字', frame[4:16] == b'156123516231')
    frames = lvm.FrameParser().feed(frame)
    check('FrameParser 回读一致', frames == [(0x19, b'156123516231')])
    for text in ('156-123-516-231', '156+123+516+230', 'https://x/156123516231'):
        check(f'非法码返回 None: {text!r}', lvm.encode_task_qr(text) is None)


def test_mode_table():
    print('--- 06 模式表 / 串口命令 ---')
    check('MODE_NAMES[6] == qr', lvm.MODE_NAMES[6] == 'qr')
    check('NAME_TO_MODE[qr] == 6', lvm.NAME_TO_MODE['qr'] == 6)
    check('decode_mode(06)', lvm.decode_mode(bytes((6,))) == (6, None))
    check('mode_command(6) == qr', lvm.mode_command(6) == 'qr')
    check('进入命令 AA 55 10 01 06 17 0D 0A',
          lvm.encode_mode(6) == bytes.fromhex('AA55100106170D0A'))
    check('退出命令 AA 55 10 01 00 11 0D 0A',
          lvm.encode_mode(0) == bytes.fromhex('AA55100100110D0A'))


def test_session():
    print('--- 会话：扫一次发一次 / 同码不重复 / 切走清空 ---')
    s = qr_scanner.QrScanner(confirm=1)
    check('初始 IDLE', s.latest['status'] == 'IDLE')
    s.start_mode()
    gen1 = s.generation
    check('进入后 SCANNING', s.latest['status'] == 'SCANNING' and gen1 == 1)
    check('未扫到时不发（digits 空）', s.latest['digits'] == '')
    check('非法码不算扫码', s.feed_text('156-123-516-231') is False)
    t0 = 1000.0
    check('合法码算一次扫码', s.feed_text('156+123+516+231', now=t0) is True)
    check('扫码内容正确',
          s.latest['status'] == 'SENT' and s.latest['digits'] == '156123516231'
          and s.latest['text'] == '156+123+516+231')
    check('同一个码一直摆着不重复算',
          s.feed_text('156+123+516+231', now=t0 + 0.15) is False
          and s.scan_id == 1)
    check('同码离开 >1s 再出现算新的一次',
          s.feed_text('156+123+516+231', now=t0 + 1.5) is True
          and s.scan_id == 2)
    check('换一个码立即算新的一次',
          s.feed_text('634+312+452+123', now=t0 + 1.6) is True
          and s.latest['digits'] == '634312452123' and s.scan_id == 3)
    s.stop_mode()
    check('切走清缓存', s.latest['status'] == 'IDLE' and s.latest['digits'] == ''
          and s.latest['text'] == '')
    s.start_mode()
    check('再次进入是新会话（同码可再扫）', s.generation == gen1 + 2
          and s.feed_text(' 634 + 312 + 452 + 123 ', now=2000.0) is True
          and s.latest['digits'] == '634312452123')

    s2 = qr_scanner.QrScanner(confirm=2)
    s2.start_mode()
    check('confirm=2 第一次不算',
          s2.feed_text('156+123+516+231', now=3000.0) is False)
    check('confirm=2 第二次算一次（空白不同也算同一码）',
          s2.feed_text(' 156+123+516+231 ', now=3000.1) is True)


def test_image():
    print('--- 真实二维码图像：解码 → 锁定 / 非法码拒绝 ---')
    encoder = cv2.QRCodeEncoder_create()

    def qr_image(text, size, angle=0.0):
        result = encoder.encode(text)
        qr = result[1] if isinstance(result, tuple) else result
        canvas = np.full((480, 640, 3), 255, np.uint8)
        q = cv2.cvtColor(cv2.resize(qr, (size, size),
                                    interpolation=cv2.INTER_NEAREST),
                         cv2.COLOR_GRAY2BGR)
        if angle:
            h, w = q.shape[:2]
            m = cv2.getRotationMatrix2D((w / 2, h / 2), angle, 1.0)
            q = cv2.warpAffine(q, m, (w, h), borderValue=(255, 255, 255))
        y0, x0 = (480 - size) // 2, (640 - size) // 2
        canvas[y0:y0 + size, x0:x0 + size] = q
        return canvas

    img = qr_image('156+123+516+231', 300)
    s = qr_scanner.QrScanner(confirm=1)
    s.start_mode()
    text, points = s.decode(img)
    check('300px 解码出任务码', qr_scanner.parse_task_qr(text) == '156123516231',
          f'-> {text!r}')
    check('返回检测框', points is not None and np.asarray(points).size >= 8)
    check('喂入后锁定', s.feed_text(text) is True
          and s.latest['digits'] == '156123516231')

    text2, _ = s.decode(qr_image('156-123-516-231', 300))
    check('带横线的码不能通过校验',
          text2 != '' and qr_scanner.parse_task_qr(text2) is None, f'-> {text2!r}')

    text3, _ = s.decode(qr_image('156+123+516+231', 200))
    info('200px 解码', f'{"可解" if qr_scanner.parse_task_qr(text3) else "未解出"}')
    text4, _ = s.decode(qr_image('156+123+516+231', 300, 15))
    info('300px 旋转 15°', f'{"可解" if qr_scanner.parse_task_qr(text4) else "未解出"}')


def test_mode_manager():
    print('--- 模式路由：06 进入 / 重复 06 保持会话 / 切走清空 ---')

    class FakePub:
        def __init__(self):
            self.changed = 0

        def on_mode_changed(self):
            self.changed += 1

    s = qr_scanner.QrScanner(confirm=1)
    m = lvm.ModeManager('raw', {'qr': s}, FakePub(), serial_enabled=True)
    check('初始 raw', m.active_mode == 'raw')
    m.request_mode('qr')
    check('进入 06 后 active_mode=qr', m.active_mode == 'qr'
          and s.latest['status'] == 'SCANNING')
    s.feed_text('156+123+516+231')
    gen = s.generation
    m.request_mode('qr')
    check('重复 06 不重启会话（结果保留）',
          s.generation == gen and s.latest['digits'] == '156123516231')
    m.request_mode('raw')
    check('切走清缓存', s.latest['status'] == 'IDLE'
          and s.latest['digits'] == '')
    m.request_mode('qr')
    check('再进入是新会话', s.generation > gen
          and s.latest['status'] == 'SCANNING')


def test_preview():
    print('--- j 键预览及串口模式优先 ---')
    scanner = qr_scanner.QrScanner()
    manager = lvm.ModeManager('raw', {'qr': scanner}, None, True)
    manager.toggle_qr_preview()
    check('预览选择扫码相机', manager.camera_role() == 'qr')
    scanner.submit(np.zeros((480, 640, 3), np.uint8), time.monotonic_ns())
    check('预览有画面但不提交解码', scanner.latest_canvas is not None
          and scanner._frame is None)
    manager.request_mode('raw')
    check('即使仍是 raw，串口模式命令也取消预览', manager.camera_role() == 'main')

def test_scan_key():
    print('--- s 键：进入/退出扫码模式 ---')

    class FakePub:
        def on_mode_changed(self):
            pass

    s = qr_scanner.QrScanner(confirm=1)
    m = lvm.ModeManager('raw', {'qr': s}, FakePub(), serial_enabled=True)
    consumed, prev = lvm.handle_scan_key(ord('s'), m, None)
    check('s 进入扫码模式', consumed and m.active_mode == 'qr' and prev == 'raw')
    consumed, prev = lvm.handle_scan_key(ord('s'), m, prev)
    check('再按 s 回到原模式', consumed and m.active_mode == 'raw'
          and prev is None)
    m.request_mode('ring')
    consumed, prev = lvm.handle_scan_key(ord('s'), m, None)
    check('从 ring 进入并记住 prev', prev == 'ring' and m.active_mode == 'qr')
    consumed, prev = lvm.handle_scan_key(ord('s'), m, prev)
    check('再按 s 回到 ring', m.active_mode == 'ring' and prev is None)
    check('其它键不被消费',
          lvm.handle_scan_key(ord('1'), m, None) == (False, None))
    m.request_mode('qr')
    consumed, prev = lvm.handle_scan_key(ord('s'), m, None)
    check('串口进入的扫码，按 s 退回 raw',
          m.active_mode == 'raw' and prev is None)


def test_resolve_camera():
    from unittest.mock import patch

    nodes = ['/sys/class/video4linux/video0', '/sys/class/video4linux/video2']
    paths = {node: '/sys/devices/usb1/1-2/1-2.%d:1.0/video4linux/%s' %
             (n, node.rsplit('/', 1)[1]) for n, node in enumerate(nodes, 1)}
    props = {node + '/index': '0' for node in nodes}
    for n, vid, pid, desc in ((1, '1bcf', '0b09', 'UNIQUESKY'),
                              (2, '0c45', '636b', 'HJ')):
        base = '/sys/bus/usb/devices/1-2.%d' % n
        props.update({base + '/idVendor': vid, base + '/idProduct': pid,
                      base + '/product': desc})
    with patch.object(lvm.glob, 'glob', return_value=nodes), \
            patch.object(lvm.os.path, 'realpath', side_effect=paths.get), \
            patch.object(lvm, '_read_text', side_effect=lambda key: props.get(key, '')):
        check('cam1 按 USB ID 选主相机', lvm.resolve_camera('cam1') ==
              ('/dev/video2', 'HJ 0c45:636b'))
        check('cam2 按 USB ID 选扫码相机', lvm.resolve_camera('cam2') ==
              ('/dev/video0', 'UNIQUESKY 1bcf:0b09'))
    check('显式路径原样返回',
          lvm.resolve_camera('/dev/video9') == ('/dev/video9', '/dev/video9'))


def test_scanner_thread():
    """端到端：假相机 30fps 喂二维码帧，验证“预览不被解码阻塞 + 能锁定”。"""
    print('--- 扫码线程端到端（假相机）---')
    enc = cv2.QRCodeEncoder_create()
    out = enc.encode('156123516231')
    qr = out[1] if isinstance(out, tuple) else out
    qr = np.asarray(qr)
    if qr.ndim == 3 and qr.shape[2] == 1:
        qr = qr[:, :, 0]
    if qr.ndim == 2:
        qr = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
    canvas = np.full((480, 640, 3), 255, np.uint8)
    q = cv2.resize(qr, (300, 300), interpolation=cv2.INTER_NEAREST)
    canvas[90:390, 170:470] = q

    scanner = qr_scanner.QrScanner()
    scanner.start_mode()
    scanner.start()
    try:
        count, deadline = 0, time.monotonic() + 1.5
        while time.monotonic() < deadline:
            scanner.submit(canvas, time.monotonic_ns())
            count += 1
            time.sleep(0.03)
        check('线程扫到并锁定', scanner.latest['digits'] == '156123516231')
        check('预览画布已生成', scanner.latest_canvas.shape == canvas.shape)
        check('预览不等待解码', count > 22, f'{count} frames')
    finally:
        scanner.close()


def test_pyzbar_path():
    """装上 pyzbar 后走的分支：用桩验证返回格式，避免线上才炸。"""
    print('--- pyzbar 后端（桩）---')

    class Sym:
        def __init__(self, data):
            self.data = data
            self.polygon = [type('P', (), {'x': x, 'y': y})()
                            for x, y in ((10, 10), (110, 10), (110, 110),
                                         (10, 110))]

    class FakeZbar:
        ZBarSymbol = type('S', (), {'QRCODE': 'QRCODE'})

        @staticmethod
        def decode(gray, symbols=None):
            return [Sym(b'156123516231'), Sym(b'')]   # 空数据要跳过

    old = qr_scanner._pyzbar
    qr_scanner._pyzbar = FakeZbar
    try:
        s = qr_scanner.QrScanner()
        check('backend 标为 pyzbar', s.backend == 'pyzbar', s.backend)
        text, pts = s.decode(np.zeros((480, 640, 3), np.uint8))
        check('pyzbar 文本解析', text == '156123516231', text)
        arr = None if pts is None else np.asarray(pts).reshape(-1, 2)
        check('pyzbar 四边形坐标 4x2', arr is not None and arr.shape == (4, 2),
              str(None if arr is None else arr.shape))
        s.start_mode()
        check('pyzbar 解出的码能锁定', s.feed_text(text) is True
              and s.latest['digits'] == '156123516231')
        s.stop_mode()
    finally:
        qr_scanner._pyzbar = old


def wait_for(predicate, seconds=3):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


def test_switch_order():
    """通过实际串口解析触发切换，模拟打开延迟和旧相机暂时无法关闭。"""
    from unittest.mock import patch

    events = []
    opened = set()
    stop_can_finish = threading.Event()
    opening_main = threading.Event()
    main_can_finish = threading.Event()
    main_frame = np.full((480, 640, 3), 128, np.uint8)

    class Camera:
        def __init__(self, device, *args):
            self.device = device
            if opened:
                events.append(('overlap', device))
            opened.add(device)
            events.append(('open', device))
            if device == 'main' and not opening_main.is_set():
                opening_main.set()
                main_can_finish.wait(3)

        def close(self):
            if not stop_can_finish.is_set():
                events.append(('waiting', self.device))
                return False
            events.append(('closed', self.device))
            opened.remove(self.device)
            return True

        def read_sample(self):
            time.sleep(0.005)
            return main_frame, time.monotonic_ns()

    scanner = qr_scanner.QrScanner()
    scanner.decode = lambda frame: ('156+123+516+231', None)
    manager = lvm.ModeManager('raw', {'qr': scanner}, None, True)
    link = lvm.SerialLink('unused', 115200, on_mode=manager.request_mode)
    sent = []

    class Port:
        in_waiting = 8

        def read(self, count):
            return self.data

        def write(self, frame):
            sent.append(frame)
            return len(frame)

    port = Port()
    link._handle = port
    publisher = lvm.VisionPublisher(link, manager.workers, manager)
    manager.publisher = publisher

    def switch(mode):
        port.data = lvm.encode_mode(mode)
        link._poll()

    with patch.object(lvm, 'Camera', Camera):
        dispatch = lvm.FrameDispatcher(manager, 'main', 'qr')
        scanner.start()
        publisher.start()
        dispatch.start()
        try:
            check('cam1 模拟正在打开', opening_main.wait(3))
            switch(6)
            check('cam1 打开期间串口可立即切换到 qr', manager.active_mode == 'qr')
            generation = scanner.generation
            switch(6)
            check('正在切换相机时，重复 06 不重开会话', scanner.generation == generation)
            check('cam1 打开期间没有打开 cam2', events == [('open', 'main')])
            main_can_finish.set()
            check('cam1 未释放时等待', wait_for(lambda: ('waiting', 'main') in events))
            check('cam1 未释放时不打开 cam2', ('open', 'qr') not in events)
            stop_can_finish.set()
            check('cam1 释放后才打开 cam2', wait_for(lambda: ('open', 'qr') in events)
                  and events.index(('closed', 'main')) < events.index(('open', 'qr')))
            check('扫码结果通过同一串口发送', wait_for(lambda: sent == [
                bytes.fromhex('AA55190C313536313233353136323331890D0A')]))
            switch(6)
            check('扫到码后，重复 06 不清结果、不重新发码',
                  scanner.generation == generation and scanner.scan_id == 1
                  and publisher._qr_sent_count == 1)
            check('重复 06 不开关扫码相机', events.count(('open', 'qr')) == 1
                  and ('closed', 'qr') not in events)
            stop_can_finish.clear()
            switch(0)
            check('STM32 发 00 后模式立刻回 raw', manager.active_mode == 'raw')
            check('cam2 未关闭时不恢复 cam1',
                  wait_for(lambda: ('waiting', 'qr') in events)
                  and events.count(('open', 'main')) == 1)
            stop_can_finish.set()
            check('cam2 释放后，cam1 自动恢复实时画面', wait_for(
                lambda: dispatch.latest_frame is main_frame)
                and events.index(('closed', 'qr')) < len(events) - 1
                and events[-1] == ('open', 'main'))
            check('始终只有一台相机取流', all(event[0] != 'overlap' for event in events))
        finally:
            main_can_finish.set()
            stop_can_finish.set()
            dispatch.stop()
            publisher.stop()
            scanner.close()
    check('退出后相机均释放', not opened)


def test_camera_release():
    from unittest.mock import patch
    from camera_base import Camera

    reading, resume, released = (threading.Event() for _ in range(3))

    class Cap:
        def isOpened(self):
            return True

        def set(self, prop, value):
            pass

        def get(self, prop):
            return 0

        def read(self):
            reading.set()
            resume.wait(3)
            return False, None

        def release(self):
            released.set()

    with patch.object(cv2, 'VideoCapture', return_value=Cap()):
        cam = Camera('test', 640, 480, 30)
        try:
            check('V4L2 模拟正在读取', reading.wait(3))
            check('读取未返回时 close 不宣称已经释放',
                  cam.close() is False and not released.is_set())
        finally:
            resume.set()
            check('读取返回后，采集线程先释放句柄再报告关闭',
                  cam.close() is True and released.is_set())


def test_publisher():
    print('--- qr 模式发送：扫到一次只发一次 ---')

    class FakeLink:
        def __init__(self):
            self.frames = []

        def send(self, frame):
            self.frames.append(frame)
            return True

    s = qr_scanner.QrScanner(confirm=1)
    link = FakeLink()
    pub = lvm.VisionPublisher(serial_link=link, workers={'qr': s},
                              mode_manager=None)
    s.start_mode()
    pub._publish_qr()
    check('无结果不发', len(link.frames) == 0)
    s.feed_text('156+123+516+231')
    pub._publish_qr()
    check('锁定后立即发一帧且字节一致',
          len(link.frames) == 1 and link.frames[0] == VECTOR)
    for _ in range(6):                 # 模拟 publisher 每 33ms 跑一轮
        pub._publish_qr()
        time.sleep(0.04)
    check('之后不再重发（扫到一次发一次）', len(link.frames) == 1,
          f'{len(link.frames)} 帧')
    check('scan_id 为 1', s.scan_id == 1, str(s.scan_id))

    # 新一轮会话：退出再进入，锁到另一个码 → 再发一帧
    s.stop_mode()
    s.start_mode()
    s.feed_text('634+312+452+123')
    pub._publish_qr()
    check('新会话锁定后再发一帧', len(link.frames) == 2
          and link.frames[1] == lvm.encode_task_qr('634+312+452+123'),
          f'{len(link.frames)} 帧')

    # --qr-repeat N：同一码额外重发 N 次
    s2 = qr_scanner.QrScanner(confirm=1)
    link2 = FakeLink()
    pub2 = lvm.VisionPublisher(serial_link=link2, workers={'qr': s2},
                               mode_manager=None)
    pub2.qr_repeat = 2
    s2.start_mode()
    s2.feed_text('156+123+516+231')
    for _ in range(8):
        pub2._publish_qr()
        time.sleep(0.04)
    check('--qr-repeat 2 共发 3 帧（1+2）', len(link2.frames) == 3,
          f'{len(link2.frames)} 帧')

    # 发送失败要在下个周期重试，成功后才算发过
    class ToggleLink(FakeLink):
        def __init__(self):
            super().__init__()
            self.ok = False

        def send(self, frame):
            if not self.ok:
                return False
            self.frames.append(frame)
            return True

    s3 = qr_scanner.QrScanner(confirm=1)
    tlink = ToggleLink()
    pub3 = lvm.VisionPublisher(serial_link=tlink, workers={'qr': s3},
                               mode_manager=None)
    s3.start_mode()
    s3.feed_text('156+123+516+231')
    pub3._publish_qr()
    check('发送失败不计入已发', len(tlink.frames) == 0)
    tlink.ok = True
    pub3._publish_qr()
    check('恢复后补发一次', len(tlink.frames) == 1)
    pub3._publish_qr()
    check('补发成功后不再重复', len(tlink.frames) == 1)

    # 切走模式后停发
    s.stop_mode()
    pub._publish_qr()
    check('切走后停发', len(link.frames) == 2)


def test_decode_loop():
    scanner = qr_scanner.QrScanner()
    started, resume, next_decode = (threading.Event() for _ in range(3))
    first = np.zeros((480, 640, 3), np.uint8)
    second = first.copy()

    def decode(frame):
        if frame is first:
            started.set()
            resume.wait(3)
            return '156+123+516+231', None
        next_decode.set()
        return '634+312+452+123', None

    scanner.decode = decode
    scanner.start_mode()
    scanner.start()
    try:
        source = scanner._mode_since_ns + 1
        scanner.submit(first, source)
        check('旧会话进入解码', started.wait(3))
        scanner.stop_mode()
        scanner.start_mode()
        scanner.submit(first, scanner._mode_since_ns - 1)
        check('新会话丢弃旧采集帧', scanner._frame is None)
        scanner.submit(second, scanner._mode_since_ns + 1)
        resume.set()
        check('新会话只接受新解码结果', next_decode.wait(3)
              and wait_for(lambda: scanner.latest['digits'] == '634312452123')
              and scanner.scan_id == 1)
    finally:
        resume.set()
        scanner.close()


def test_display():
    print('--- qr 模式画面（不抛异常）---')

    class FakeWorker:
        def __init__(self):
            self.lock = threading.Lock()
            self.latest_canvas = None
            self.latest = {'status': 'LOCKED', 'digits': '156123516231',
                           'text': '156+123+516+231', 'generation': 1}
            self.last_error = ''

    class FakeManager:
        def __init__(self):
            self._lock = threading.Lock()
            self.active_mode = 'qr'
            self.qr_preview = False
            self.workers = {'qr': FakeWorker()}

    class FakeDispatcher:
        def __init__(self):
            self.cam = None
            self.lock = threading.Lock()
            self.latest_frame = None

    try:
        canvas = lvm.display_frame(FakeManager(), FakeDispatcher())
        check('display_frame(qr) 输出 640x480', canvas.shape == (480, 640, 3))
    except Exception as exc:                     # noqa: BLE001
        check('display_frame(qr) 输出 640x480', False, repr(exc))


def test_args():
    print('--- 命令行参数 ---')
    old = sys.argv
    try:
        sys.argv = ['x']
        a = lvm.parse_args()
        check('识别主相机默认 cam1（HJ，主功能）', a.device == 'cam1', a.device)
        check('扫码相机默认 cam2（UNIQUESKY）', a.qr_device == 'cam2',
              a.qr_device)
        check('qr-confirm 默认 1（首个合法结果）', a.qr_confirm == 1)
        check('qr-repeat 默认 0（只发一次）', a.qr_repeat == 0, str(a.qr_repeat))
        check('qr-zoom 默认关（1s/次太慢）', a.qr_zoom is False)
        sys.argv = ['x', '--start-mode', 'qr']
        check('--start-mode qr 可解析', lvm.parse_args().start_mode == 'qr')
    finally:
        sys.argv = old


test_parse()
test_encode()
test_mode_table()
test_session()
test_image()
test_mode_manager()
test_preview()
test_scan_key()
test_resolve_camera()
test_switch_order()
test_camera_release()
test_scanner_thread()
test_pyzbar_path()
test_publisher()
test_decode_loop()
test_display()
test_args()
print()
print('全部通过' if not FAILS else f'失败项: {FAILS}')
sys.exit(0 if not FAILS else 1)
