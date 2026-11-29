#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_protocol_modes.py —— 串口帧与模式切换的独立复核（不需要摄像头）。

做三件事：
  1. 把所有“视觉→STM32”的帧按**独立实现**（不复用项目里的 _checksum）
     重新算一遍：帧头/命令/长度/payload/校验/帧尾/总长，逐字节打印；
  2. 用项目自己的 FrameParser 反解，并测噪声、分段、坏校验、坏帧尾；
  3. 用真实 worker + 真实 ModeManager 跑 7 个模式的切换矩阵，
     再用真实 VisionPublisher 跑一遍“qr 模式发 0x19 / 切走后不发”。
"""
import struct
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

import numpy as np                                        # noqa: E402

import logistics_vision_main as lvm                       # noqa: E402

HEAD = b'\xaa\x55'
TAIL = b'\x0d\x0a'
FAILS = []


def check(name, cond, extra=''):
    print(('PASS  ' if cond else 'FAIL  ') + name
          + (('  ' + str(extra)) if extra else ''))
    if not cond:
        FAILS.append(name)


def hexs(b):
    return ' '.join('%02X' % x for x in b)


def verify_frame(name, frame, cmd, payload, total_len=None):
    """独立校验一帧（第二个实现，不调用项目的 _checksum）。"""
    n = len(payload)
    ok = True
    why = []
    if frame[0:2] != HEAD:
        ok, why = False, why + ['帧头不是 AA 55']
    if frame[2] != cmd:
        ok, why = False, why + [f'命令号 {frame[2]:#04x} != {cmd:#04x}']
    if frame[3] != n:
        ok, why = False, why + [f'LEN={frame[3]} != payload {n} 字节']
    if frame[4:4 + n] != payload:
        ok, why = False, why + ['payload 不一致']
    ck = sum(frame[2:4 + n]) & 0xFF          # 命令 + 长度 + 全部 payload
    if frame[4 + n] != ck:
        ok, why = False, why + [f'CK={frame[4 + n]:#04x} != {ck:#04x}']
    if frame[-2:] != TAIL:
        ok, why = False, why + ['帧尾不是 0D 0A']
    if len(frame) != n + 7:
        ok, why = False, why + [f'总长 {len(frame)} != LEN+7={n + 7}']
    if total_len is not None and len(frame) != total_len:
        ok, why = False, why + [f'总长 {len(frame)} != 约定 {total_len}']
    check(f'{name} 帧格式', ok, hexs(frame) if ok else '；'.join(why))
    return ok


def audit_frames():
    print('\n========== 一、视觉→STM32 帧（逐字节） ==========')

    # ---- 0x11 物料状态/夹取帧 ----
    f = lvm.encode_material_state_frame(5, 1, 2)
    verify_frame('0x11 READY/红/左远端', f, 0x11,
                 bytes((5, 1, 2)), total_len=10)
    check('0x11 长度字段=3', f[3] == 3, hexs(f))
    check('0x11 字节序 STATE COLOR REGION',
          f[4:7] == bytes((5, 1, 2)), hexs(f[4:7]))
    bad = 0
    for state in range(7):
        for color in range(1, 7):
            for region in range(4):
                fr = lvm.encode_material_state_frame(state, color, region)
                if not (fr[0:2] == HEAD and fr[3] == 3 and fr[-2:] == TAIL
                        and fr[4 + 3] == sum(fr[2:7]) & 0xFF):
                    bad += 1
    check('0x11 全参数组合(7×6×4=168 帧)校验自洽', bad == 0, f'{bad} 帧异常')

    # ---- 0x13 圆环识别结果（带工位号） ----
    sites3 = [{'id': 1, 'x': 100, 'y': 200}, {'id': 2, 'x': 300, 'y': 240},
              {'id': 3, 'x': 500, 'y': 260}]
    f = lvm.encode_identified_ring_result(sites3)
    verify_frame('0x13 三环', f, 0x13, f[4:4 + f[3]])
    check('0x13 三环 LEN=4+3*5=19', f[3] == 19, f'LEN={f[3]}')
    check('0x13 count=3 yaw_valid=1',
          f[4] == 3 and f[5] == 1, hexs(f[4:8]))
    check('0x13 站点按 x 排序且带 id',
          f[8] == 1 and f[13] == 2 and f[18] == 3, hexs(f[8:19]))
    check('0x13 坐标小端 100,200',
          struct.unpack('<HH', f[9:13]) == (100, 200),
          hexs(f[9:13]))
    f0 = lvm.encode_identified_ring_result([])
    verify_frame('0x13 空结果', f0, 0x13, bytes((0, 0, 0, 0)), total_len=11)
    check('0x13 空结果 count=0 yaw_valid=0', f0[4] == 0 and f0[5] == 0)

    # ---- 0x14 码垛 ----
    f = lvm.encode_stacked_result({'detected': True,
                                   'middle_center_px': {'x': 320, 'y': 240},
                                   'station_yaw_deg': -12.34})
    verify_frame('0x14 检出', f, 0x14, f[4:4 + f[3]], total_len=14)
    check('0x14 FLAGS=1 U=320 V=240 YAW=-1234',
          f[4] == 1 and struct.unpack('<HHh', f[5:11]) == (320, 240, -1234),
          hexs(f[4:11]))
    fn = lvm.encode_stacked_result({})
    check('0x14 未检出 FLAGS=0 且全 0',
          fn[4] == 0 and fn[5:11] == b'\x00' * 6, hexs(fn))

    # ---- 0x18 追踪应答 ----
    for color in range(1, 7):
        f = lvm.encode_material_track_ack(color)
        verify_frame(f'0x18 ACK 颜色{color}', f, 0x18, bytes((color,)),
                     total_len=8)

    # ---- 0x19 任务码 ----
    vec = bytes.fromhex('AA55190C313536313233353136323331890D0A')
    f = lvm.encode_task_qr('156+123+516+231')
    verify_frame('0x19 文档向量', f, 0x19, b'156123516231', total_len=19)
    check('0x19 与《RDK扫码开发说明》给的向量逐字节一致', f == vec, hexs(f))
    check('0x19 载荷是 ASCII 0x31~0x36',
          all(0x31 <= b <= 0x36 for b in f[4:16]), hexs(f[4:16]))
    for text in ('156123516231', ' 156 + 123 + 516 + 231 ',
                 '634+312+452+123'):
        fr = lvm.encode_task_qr(text)
        verify_frame(f'0x19 {text!r}', fr, 0x19, fr[4:16], total_len=19)
    check('0x19 非法码返回 None',
          lvm.encode_task_qr('156-123-516-231') is None
          and lvm.encode_task_qr('123+456+789+123') is None)

    # ---- 转盘旧版中心帧（不是 AA55 格式）----
    f = lvm.legacy_center_frame((320, 240))
    check('转盘中心帧 66 01 x y 77（大端 int16）',
          f == bytes.fromhex('6601' '0140' '00F0' '77'), hexs(f))
    check('转盘中心帧 7 字节', len(f) == 7, str(len(f)))


def audit_parser():
    print('\n========== 二、反解（FrameParser 收帧） ==========')
    good = lvm.encode_task_qr('156+123+516+231')
    p = lvm.FrameParser()
    check('单帧可解', p.feed(good) == [(0x19, b'156123516231')])
    p = lvm.FrameParser()
    check('前面有噪声仍可解',
          p.feed(b'\x00\x01\xaa' + good) == [(0x19, b'156123516231')])
    p = lvm.FrameParser()
    half = len(good) // 2
    got = p.feed(good[:half]) + p.feed(good[half:])
    check('分两段发送可解', got == [(0x19, b'156123516231')])
    p = lvm.FrameParser()
    broken = bytearray(good)
    broken[16] ^= 0xFF
    check('校验错拒收', p.feed(bytes(broken)) == [])
    p = lvm.FrameParser()
    broken = good[:-2] + b'\x00\x00'
    check('帧尾错拒收', p.feed(broken) == [])
    p = lvm.FrameParser()
    two = good + lvm.encode_material_state_frame(5, 2, 1)
    check('连发两帧都能解', p.feed(two) ==
          [(0x19, b'156123516231'), (0x11, bytes((5, 2, 1)))])

    # STM32 → 视觉 的模式命令
    print('\n---- STM32→视觉 0x10 模式命令（项目内置 encode_mode 生成的样本）----')
    names = {0: 'raw', 1: 'ring', 2: 'material_all', 3: 'material_track',
             4: 'turntable', 5: 'stacked', 6: 'qr'}
    for mode, name in names.items():
        color = 2 if mode == 3 else None
        f = lvm.encode_mode(mode, color)
        verify_frame(f'0x10 → {name}' + (f' 颜色{color}' if color else ''),
                     f, 0x10, f[4:4 + f[3]])
        p = lvm.FrameParser()
        frames = p.feed(f)
        decoded = lvm.decode_mode(frames[0][1]) if frames else None
        check(f'0x10 {name} 反解正确',
              decoded is not None and lvm.mode_command(*decoded)
              == (name + (f' {color}' if color else '')),
              hexs(f))
    check('0x10 非法模式号被拒',
          lvm.decode_mode(bytes((7,))) is None
          and lvm.decode_mode(bytes((3,))) is None      # 追踪缺颜色
          and lvm.decode_mode(bytes((1, 2))) is None)   # 非追踪多带字节


def build_workers():
    """真实 worker（不需要摄像头：只 start/stop 模式，不喂帧）。"""
    und = lvm.Undistorter('/home/sunrise/logistics_vision_data/calibration/'
                          'camera_640x480.yaml', (640, 480))
    det_args = lvm.argparse.Namespace(
        scale=1.0, roi=False, roi_full_scan_interval=15, min_dist=60.0,
        min_r=20, max_r=60, dp=1.0, param1=210.0, param2=60.0,
        no_verify=False, coverage=0.7, merge_dist=20.0)
    return {
        'ring': lvm.RingModeWorker(und, det_args, blur_k=3),
        'turntable': lvm.TurntableWorker(und),
        'stacked': lvm.StackedModeWorker(und),
        'material_all': lvm.MaterialModeWorker(und, lvm.DEFAULT_CONFIG),
        'material_track': lvm.MaterialModeWorker(
            und, lvm.DEFAULT_CONFIG, track=True,
            grasp_params=lvm.GraspParams()),
        'qr': lvm.QrScanner(confirm=1),
    }


def audit_modes():
    print('\n========== 三、模式切换（真实 worker + 真实 ModeManager） ==========')
    workers = build_workers()
    calls = []                       # (worker_key, 'start'/'stop')
    originals = {}
    for key, w in workers.items():
        originals[key] = (w.start_mode, w.stop_mode)

        def make_start(k=key, orig=w.start_mode):
            def _start(**kw):
                calls.append((k, 'start'))
                return orig(**kw)
            return _start

        def make_stop(k=key, orig=w.stop_mode):
            def _stop(*a, **kw):
                calls.append((k, 'stop'))
                return orig(*a, **kw)
            return _stop

        w.start_mode = make_start()
        w.stop_mode = make_stop()

    class Pub:
        def __init__(self):
            self.n = 0

        def on_mode_changed(self):
            self.n += 1

    pub = Pub()
    mgr = lvm.ModeManager('raw', workers, publisher=pub, serial_enabled=True)

    targets = ['raw', 'ring', 'material_all', 'material_track 1', 'turntable',
               'stacked', 'qr']
    ok_all, detail = True, []
    for src_i, dst in enumerate(targets):
        for dst_i, dst2 in enumerate(targets):
            calls.clear()
            before = mgr.active_mode
            pub.n = 0
            mgr.request_mode(dst2)
            expect = dst2
            started = [k for k, a in calls if a == 'start']
            stopped = [k for k, a in calls if a == 'stop']
            base_old = before.split()[0]
            base_new = expect.split()[0]
            ok = (mgr.active_mode == expect)
            if base_new != 'raw':
                ok = ok and started == [base_new]
            else:
                ok = ok and started == []
            if base_old != 'raw':
                ok = ok and stopped == [base_old]
            if base_old != base_new:
                ok = ok and pub.n >= 1
            if not ok:
                ok_all = False
                detail.append(f'{before}->{expect}: start={started} '
                              f'stop={stopped} pub={pub.n} '
                              f'active={mgr.active_mode}')
    check('7×7=49 次切换全部正确（旧停/新启/模式名/清缓存）', ok_all,
          '; '.join(detail[:3]))

    # 重复同一模式：qr/ring 等不重启；material_track 同色是重臂（会重启）
    for same in ('raw', 'ring', 'turntable', 'stacked', 'qr'):
        mgr.request_mode(same)
        calls.clear()
        pub.n = 0
        mgr.request_mode(same)
        check(f'重复 {same} 不重启、不清缓存',
              calls == [] and pub.n == 0, f'{calls} pub={pub.n}')
    mgr.request_mode('material_track 3')
    calls.clear()
    mgr.request_mode('material_track 3')
    check('同色 material_track 重发 = 软重臂（停+启）',
          calls == [('material_track', 'stop'), ('material_track', 'start')],
          f'{calls}')
    check('软重臂也会清 publisher 缓存（原实现，用于丢掉旧帧）', pub.n >= 1,
          f'pub={pub.n}')
    calls.clear()
    mgr.request_mode('material_track 5')
    check('换色 material_track = 全清重臂',
          calls == [('material_track', 'stop'), ('material_track', 'start')]
          and pub.n >= 1, f'{calls} pub={pub.n}')

    # 键盘映射与串口 0x10 映射一致
    kmap = {ord('0'): 'raw', ord('1'): 'ring', ord('2'): 'material_all',
            ord('3'): 'material_track', ord('4'): 'turntable',
            ord('5'): 'stacked', ord('6'): 'qr'}

    class M:
        def __init__(self):
            self.seen = None

        def request_mode(self, s):
            self.seen = s

        def cycle_track_color(self):
            pass

    same_map = True
    for key, mode in kmap.items():
        m = M()
        lvm.handle_key(key, m)
        if m.seen != mode:
            same_map = False
            print('   键盘差异:', key, m.seen, mode)
    check('键盘 0~6 与串口 0x10 模式号一致', same_map)
    check('键盘 3 的裸模式名会被规范化成带颜色',
          lvm.ModeManager('raw', {}, publisher=None,
                          serial_enabled=True)._normalize('material_track')
          == 'material_track 1')

    # 扫码相关：06 重复保持会话 / 切走清缓存 / 再进是新会话
    mgr.request_mode('qr')
    qr = workers['qr']
    qr.feed_text('156+123+516+231')
    gen, digits, scan_id = qr.generation, qr.latest['digits'], qr.scan_id
    mgr.request_mode('qr')
    check('qr 状态下重复 06：会话保持（generation/结果不变）',
          qr.generation == gen and qr.latest['digits'] == digits
          and qr.scan_id == scan_id,
          f'gen={qr.generation} digits={qr.latest["digits"]}')
    mgr.request_mode('turntable')
    check('切到转盘：扫码停止并清缓存',
          qr._active is False and qr.latest['digits'] == ''
          and qr.latest['status'] == 'IDLE', qr.latest)

    # 收尾
    for key, w in workers.items():
        w.start_mode, w.stop_mode = originals[key]
        try:
            w.close()
        except Exception as exc:                       # noqa: BLE001
            print('close 异常', key, exc)


def audit_publisher():
    print('\n========== 四、真实 publisher 发帧（qr 只发一次 / 切走停发） ==========')
    workers = build_workers()
    qr = workers['qr']

    class Link:
        def __init__(self):
            self.frames = []

        def send(self, frame):
            self.frames.append(frame)
            return True

    link = Link()
    pub = lvm.VisionPublisher(serial_link=link, workers=workers,
                              mode_manager=None)
    mgr = lvm.ModeManager('raw', workers, publisher=pub, serial_enabled=True)
    pub.manager = mgr
    pub.start()
    try:
        mgr.request_mode('qr')
        qr.feed_text('156+123+516+231')
        time.sleep(0.35)
        qr_frames = [f for f in link.frames if f[:3] == b'\xaa\x55\x19']
        check('进入 qr 并扫到码：只发 1 帧 0x19', len(qr_frames) == 1,
              f'{len(qr_frames)} 帧')
        check('发出的就是 19 字节标准帧',
              len(qr_frames) == 1 and len(qr_frames[0]) == 19
              and qr_frames[0] == lvm.encode_task_qr('156+123+516+231'),
              hexs(qr_frames[0]) if qr_frames else '')
        time.sleep(0.5)
        qr_frames = [f for f in link.frames if f[:3] == b'\xaa\x55\x19']
        check('持续 0.5s 不再重发（扫一次发一次）', len(qr_frames) == 1,
              f'{len(qr_frames)} 帧')
        n_before = len(link.frames)
        mgr.request_mode('turntable')
        time.sleep(0.35)
        qr_frames = [f for f in link.frames if f[:3] == b'\xaa\x55\x19']
        check('切到转盘后不再发 0x19', len(qr_frames) == 1,
              f'{len(qr_frames)} 帧')
        # 转盘模式发的是旧版 66 01 … 77（中心未检出时不发）
        after = link.frames[n_before:]
        legacy = [f for f in after if f[:2] == b'\x66\x01']
        check('切到转盘后没有 AA55 帧（只有可能的 66xx 旧帧）',
              not any(f[:2] == b'\xaa\x55' for f in after),
              f'{len(after)} 帧新流量，其中 66xx {len(legacy)} 帧')
        mgr.request_mode('qr')
        qr.feed_text('634+312+452+123')
        time.sleep(0.35)
        qr_frames = [f for f in link.frames if f[:3] == b'\xaa\x55\x19']
        check('再进 qr 扫新码：再发 1 帧', len(qr_frames) == 2,
              f'{len(qr_frames)} 帧')
    finally:
        pub.stop()
        for w in workers.values():
            try:
                w.close()
            except Exception:                          # noqa: BLE001
                pass


if __name__ == '__main__':
    audit_frames()
    audit_parser()
    audit_modes()
    audit_publisher()
    print()
    print('全部通过' if not FAILS else f'失败项: {FAILS}')
    sys.exit(0 if not FAILS else 1)
