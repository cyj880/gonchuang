#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
logistics_vision_main.py —— 单进程多模式视觉主程序（无 ROS2）

定位：
    以 logistics_ws 独立圆环脚本（ring_hough_standalone.py，检测算法来源）
    为内核，移植 ROS2 桥接层（ring_serial_bridge_node / ring_serial_protocol /
    mode_gate）的语义，构成单进程多模式框架。实现 raw/ring/material_all/
    material_track/turntable/stacked/qr 全部七模式（qr=扫码，2026-11-25）。物料追踪以固定抓取区+
    转盘运动状态机判停稳（material_grasp.py），0x11 或 0x1A 以约 10Hz 回传
    状态与矩质心（草案）。

线程架构（照抄 ROS 节点语义，线程替代节点）：
    Camera 线程 ──取帧──> FrameDispatcher ──投递给激活模式──> RingModeWorker
                                                                │ sites+yaw
    SerialLink 线程（RX 模式命令→ModeManager；TX 自愈）<────────┘
    RingPublisher 线程（30Hz ring 发送 / 过期空帧 / 防重发）
    QrScanner 线程（只做解码；由 FrameDispatcher 切换和分发扫码相机帧）

模式隔离（各模式互不影响的三重保障）：
    1. 每模式独立工作线程 + 独立最新帧信箱 + 独立状态对象，切换模式时
       stop 旧线程并清空其状态，不共享任何可变对象；
    2. 未激活模式收不到帧 → 零 CPU（等价 ROS 的停订语义）；
    3. 模式内部异常被 worker 捕获上报，不杀死相机线程/串口线程；
       串口故障自愈重开（告警一次），也不影响视觉。

串口协议（移植自 ring_serial_protocol.py，语义原样）：
    帧 = AA 55 + 命令 + 长度 + payload + 校验和 + 0D 0A；
    checksum = (命令+长度+payload和) & 0xFF；
    0x10 模式命令（STM32→视觉）：material_track 载荷为 03 COLOR [FORMAT]，
         FORMAT 省略或为 00 时回传 0x11，为 01 时回传 0x1A。
    0x11 物料状态/夹取帧（视觉→STM32，三抓取区版 2026-11-15）：
         AA 55 11 03 STATE COLOR REGION CK 0D 0A（STATE 用 material_grasp
         枚举，5=READY；REGION 0=无/1=近端/2=左远端/3=右远端，仅 STATE=5
         有意义）；转盘确认转动且停稳后以 10Hz 持续发送——目标在优先级
         最高的有效区为 STATE=5+REGION（可夹取），无有效区为
         STATE=0/1/6+REGION=0；单片机收到首帧即夹取并关闭通道，多余帧
         被丢弃（对 RDK 无影响，RDK 不需要单片机任何回传）；未停稳静默；
         单片机抓取条件 = STATE==5 且 COLOR==期望，按 REGION 对应机构
         位姿；乙路线：每抓一次重发一条同色命令开新周期（同色重臂保留
         motion_confirmed）。
    0x1A 三抓取区颜色（视觉→STM32）：停稳期间约 10Hz，载荷按左上、右上、
         中下排列，每区一个字节：00=空，01~06=颜色，FF=歧义。
    0x13 已识别圆环结果（视觉→STM32）：
         payload = count + yaw_valid + yaw×100(int16) + 每环[id, x:u16, y:u16]，
         站点按 (x,y) 排序、最多 3 个、绝对 640x480 像素坐标。
    0x19 扫码结果（视觉→STM32，2026-11-25，按《RDK扫码开发说明》）：
         AA 55 19 0C + 12 个 ASCII 数字（'1'~'6'）+ CK + 0D 0A，共 19 字节；
         进入 qr 模式后保留首个确认码。首帧完整写出后锁定扫码并回到 raw。
         STM32 重发 06 时补发同一帧，下一条有效的非扫码模式指令取消补发。
         --qr-repeat N 可额外重发 N 次（100ms 间隔），默认 0。

ring 发送语义（逐条复刻 ring_serial_bridge_node）：
    仅 ring 模式发送；30Hz；结果时间戳超 0.3s 视为过期发空帧；ring_pending
    防止重发同一结果；乱序/过期/早于模式切换时刻的源帧拒收（不重臂）；
    写失败关串口自愈；串口不可用时视觉照常（仅告警一次）。

用法：
    python3 logistics_vision_main.py --start-mode ring            # 带串口闭环
    python3 logistics_vision_main.py --no-serial --display        # 纯视觉调试
    python3 logistics_vision_main.py --start-mode raw             # 上电静默（只收命令）

相机分工（2026-11-25）：cam1 = HJ USB 2.0 Camera（--device，识别主相机，
0~5 全部识别模式）；cam2 = UNIQUESKY_CAR_CAMERA（--qr-device，扫码）。
每次打开或重连都校验 USB ID 和采集节点。两路共用 USB 2.0 总线，切换时等
旧相机释放再打开新相机。完成本轮扫码后，重启主程序才可再次启用 cam2。
"""

import argparse
import glob
import math
import os
import re
import stat
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from functools import partial

import cv2
import numpy as np

try:
    import serial
except ImportError:      # 串口不可用时视觉照常，仅告警一次
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from ring_hough_standalone import (Camera, Undistorter, RingDetector,
                                   GroupTracker, select_three)
from qr_scanner import QrScanner, TASK_QR
from mode_worker import ModeWorker
from material_modes import MaterialModeWorker, REGION_COLOR_AMBIGUOUS
from turntable_detector import TurntableDetector, focal_px_of
from material_grasp import GraspParams, STATE_READY
from material_color_detect import DEFAULT_CONFIG, COLOR_NAMES, draw_debug_label
from stacked_detector import StackedDetector
from line_yaw import BandLineFinder
from ring_refine import RingRefiner


# ---------------------------------------------------------------------------
# 串口协议（移植自 ring_serial_protocol.py，语义原样）
#
# 一帧长这样：  AA 55  命令  长度  载荷……  校验和  0D 0A
#   帧头 AA 55、帧尾 0D 0A 固定不变；“长度”是载荷的字节数；校验和 =
#   （命令 + 长度 + 载荷各字节）加起来取低 8 位。
# 例：STM32 让视觉进 raw 模式 → AA 55 10 01 00 11 0D 0A
# 所有发出去的帧都由下面的 encode_frame() 拼出来；收进来的由 FrameParser 拆开。
#
# 命令号一览（方向以视觉端为准）：
#   0x10  收  模式命令，STM32 → 视觉（material_track 带颜色和可选的回传格式）
#   0x11  发  物料状态/夹取帧，视觉 → STM32
#   0x12  发  旧版圆环结果帧（没有工位编号），0x13 借用它的打包函数
#   0x13  发  圆环结果（带工位编号 1/2/3），圆环模式 30Hz 发这个
#   0x14  发  码垛结果（中环圆心和 yaw）
#   0x18  发  物料追踪命令的应答
#   0x19  发  扫码结果（任务码）
#   0x1A  发  左上、右上、中下三个抓取区的颜色
# 模式号：0 raw、1 ring、2 material_all、3 material_track、4 turntable、
#         5 stacked、6 qr
# ---------------------------------------------------------------------------
HEAD = b"\xAA\x55"
TAIL = b"\x0D\x0A"
COMMAND = 0x10
RING_RESULT = 0x12
RING_IDENTIFIED_RESULT = 0x13
MATERIAL_GRASP_RESULT = 0x11
STACKED_RESULT = 0x14
MATERIAL_TRACK_ACK = 0x18
QR_RESULT = 0x19
MATERIAL_REGION_COLORS_RESULT = 0x1A
MATERIAL_REPORT_LEGACY, MATERIAL_REPORT_REGIONS = 0, 1
QR_MODE = 0x06
QR_PERIOD_S = 0.10          # 扫码结果重发的间隔（秒）

RAW, RING = 0, 1
MATERIAL_ALL, MATERIAL_TRACK, TURNTABLE, STACKED = 2, 3, 4, 5

MODE_NAMES = {              # 模式号 → 模式名
    RAW: "raw", RING: "ring", MATERIAL_ALL: "material_all",
    MATERIAL_TRACK: "material_track", TURNTABLE: "turntable", STACKED: "stacked",
    QR_MODE: "qr",
}
NAME_TO_MODE = {v: k for k, v in MODE_NAMES.items()}
IMAGE_W, IMAGE_H = 640, 480     # 处理分辨率；标定、各模式的像素尺寸都按它来

# 相机分工（按 USB ID 认设备，/dev/videoN 编号随枚举顺序变化不可靠）
#   cam1 = HJ USB 2.0 Camera（0c45:636b）——识别主相机，0~5 全部识别模式
#   cam2 = UNIQUESKY_CAR_CAMERA（1bcf:0b09）——扫码相机，只在 qr 模式/预览时用
# 值是 (厂商号, 产品号)，换相机型号时改这里
CAMERA_IDS = {'cam1': ('0c45', '636b'), 'cam2': ('1bcf', '0b09')}


def _read_text(path):
    """读一个文本文件并去掉首尾空白；读不到返回空串。用来读 /sys 下面的小文件。"""
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


@dataclass(frozen=True)
class CaptureIdentity:
    usb_id: tuple
    product: str
    sysfs_node: str
    usb_address: str
    device_stat: tuple


def _capture_identity(path):
    """通过字符设备号关联 sysfs，读取采集节点及 USB 身份。"""
    try:
        device = os.stat(path)
    except OSError:
        return None
    if not stat.S_ISCHR(device.st_mode):
        return None
    number = f'{os.major(device.st_rdev)}:{os.minor(device.st_rdev)}'
    node = os.path.realpath('/sys/dev/char/' + number)
    if not re.search(r'/video4linux/video\d+$', node) or \
            _read_text(node + '/index') != '0':
        return None
    parent = os.path.dirname(node)
    while parent != '/sys' and parent.startswith('/sys/'):
        usb_id = (_read_text(parent + '/idVendor'), _read_text(parent + '/idProduct'))
        if all(usb_id):
            address = _read_text(parent + '/devnum')
            if not address:
                return None       # 设备可能刚从 sysfs 移除
            return CaptureIdentity(usb_id, _read_text(parent + '/product'), node,
                                   address, (device.st_dev, device.st_ino, device.st_rdev))
        parent = os.path.dirname(parent)
    return None


def _resolve_capture(spec, camera_name):
    """优先使用已校验的指定路径，否则查找角色对应的唯一采集节点。"""
    expected = CAMERA_IDS[camera_name]
    if spec not in CAMERA_IDS:
        identity = _capture_identity(spec)
        if identity is not None and identity.usb_id == expected:
            return spec, identity
    matches = []
    for node in sorted(glob.glob('/sys/class/video4linux/video*')):
        path = '/dev/' + os.path.basename(node)
        identity = _capture_identity(path)
        if identity is not None and identity.usb_id == expected:
            matches.append((path, identity))
    if len(matches) == 1:
        return matches[0]
    reason = '未找到对应的采集节点' if not matches else '找到多个匹配的采集节点'
    raise RuntimeError(f'{camera_name} ({":".join(expected)}): {reason}')


def _validate_capture(path, expected):
    if _capture_identity(path) != expected:
        raise RuntimeError(f'{path} 打开期间采集节点或 USB 身份发生变化')


def resolve_camera(spec, camera_name=None):
    """为启动日志和独立查询解析设备，提供角色时校验显式路径。"""
    if camera_name is None and spec not in CAMERA_IDS:
        return spec, spec
    try:
        path, identity = _resolve_capture(spec, camera_name or spec)
    except RuntimeError as exc:
        return spec, str(exc)
    return path, f'{identity.product} {":".join(identity.usb_id)}'


def _checksum(command, payload):
    """校验和 =（命令 + 长度 + 载荷各字节之和）取低 8 位。"""
    return (command + len(payload) + sum(payload)) & 0xFF


def encode_frame(command, payload=b""):
    """把命令号和载荷拼成一帧：AA 55 + 命令 + 长度 + 载荷 + 校验和 + 0D 0A。

    所有发给 STM32 的帧最后都经过这里。command 必须是 0~255，载荷最多 255
    字节，否则抛 ValueError。"""
    if not 0 <= command <= 0xFF:
        raise ValueError("command must fit in one byte")
    if len(payload) > 0xFF:
        raise ValueError("payload is too long")
    return (HEAD + bytes((command, len(payload))) + payload
            + bytes((_checksum(command, payload),)) + TAIL)


def encode_mode(mode, color=None, report_format=None):
    """0x10 模式选择帧（STM32→视觉）。

    material_track 必须带颜色 1~6，可带回传格式 0 或 1。
    主要给自检脚本（tools/verify_protocol_modes.py）造测试帧用。"""
    if mode not in MODE_NAMES:
        raise ValueError("unknown mode: %s" % mode)
    if mode == MATERIAL_TRACK:
        if color is None or not 1 <= int(color) <= 6:
            raise ValueError("material_track requires color 1..6")
        payload = bytes((mode, int(color)))
        if report_format is not None:
            if report_format not in (MATERIAL_REPORT_LEGACY, MATERIAL_REPORT_REGIONS):
                raise ValueError("material report format must be 0 or 1")
            payload += bytes((report_format,))
    elif color is not None or report_format is not None:
        raise ValueError("color and report format are only valid for material_track")
    else:
        payload = bytes((mode,))
    return encode_frame(COMMAND, payload)


def decode_mode(payload):
    """拆 0x10 载荷，返回 (模式号, 颜色号[, 回传格式])，非法返回 None。

    颜色号只有 material_track 有（1~6），其它模式是 None。非法载荷直接当
    没收到，不报错。"""
    if not payload or payload[0] not in MODE_NAMES:
        return None
    mode = payload[0]
    if mode == MATERIAL_TRACK:
        if len(payload) not in (2, 3) or not 1 <= payload[1] <= 6:
            return None
        if len(payload) == 3:
            if payload[2] not in (MATERIAL_REPORT_LEGACY, MATERIAL_REPORT_REGIONS):
                return None
            return mode, payload[1], payload[2]
        return mode, payload[1]
    if len(payload) != 1:
        return None
    return mode, None


def mode_command(mode, color=None):
    """把模式号翻译成 ModeManager 认的模式字符串，例如 (3, 2) →
    'material_track 2'、(1, None) → 'ring'。载荷不合法抛 ValueError。"""
    decoded = decode_mode(bytes((mode,)) if color is None else
                          bytes((mode, color)))
    if decoded is None:
        raise ValueError("invalid mode payload")
    selected, selected_color = decoded
    command = MODE_NAMES[selected]
    if selected == MATERIAL_TRACK:
        command += " %d" % selected_color
    return command


def ring_yaw(sites):
    """站点基线角（度）：最左和最右两个工位连线的角度。

    图像坐标 x 向右、y 向下，所以连线水平向右是 0°，向下为正。不足两个点、
    或两个点重合时没有方向，返回 None。"""
    points = sorted((float(s["x"]), float(s["y"])) for s in sites)
    if len(points) < 2 or points[0] == points[-1]:
        return None
    dx = points[-1][0] - points[0][0]
    dy = points[-1][1] - points[0][1]
    return round(math.degrees(math.atan2(dy, dx)), 2)


def encode_ring_result(sites, yaw=None):
    """0x12：0~3 环快照，绝对 640x480 像素，小端。

    yaw=None 时按站点坐标现算基线角（原行为）；显式传入（如基准线角）
    则覆盖——0x13 线角优先移植使用，帧格式不变。

    载荷布局：环数(1字节) + 有无yaw(1字节) + yaw×100(2字节,带符号) +
    每环 x(2字节) + y(2字节)。环按 x 从小到大排。0x12 是旧版格式（不带
    工位编号），现在圆环模式实际发的是 0x13，它借用了这里的打包。"""
    points = []
    for site in sites:
        x, y = float(site["x"]), float(site["y"])
        if not math.isfinite(x) or not math.isfinite(y) or \
                not (0 <= x < IMAGE_W and 0 <= y < IMAGE_H):
            raise ValueError("ring coordinate outside 640x480")
        # 取整后夹到画面内：x 最大 639、y 最大 479（坐标从 0 数起）
        points.append((min(639, int(round(x))), min(479, int(round(y)))))
    if len(points) > 3 or len(set(points)) != len(points):
        raise ValueError("expected at most three distinct ring centers")
    points.sort()
    if yaw is None:
        yaw = ring_yaw([{"x": x, "y": y} for x, y in points])
    payload = struct.pack("<BBh", len(points), int(yaw is not None),
                          0 if yaw is None else int(round(yaw * 100)))
    payload += b"".join(struct.pack("<HH", x, y) for x, y in points)
    return encode_frame(RING_RESULT, payload)


def encode_identified_ring_result(sites, yaw=None):
    """0x13：固定工位编号（0=未知），部分观测不重编号；yaw 显式传入时
    覆盖坐标现算值（圆环模式基准线角优先），None 保持原行为。

    载荷布局：环数 + 有无yaw + yaw×100（这 4 个字节和 0x12 相同），
    然后每环 5 字节 = 编号(1字节) + x(2字节) + y(2字节)。sites 里每个
    元素是 {'x':.., 'y':.., 'id':..}，id 是 1/2/3，没确认编号时是 0。"""
    sites = list(sites)
    legacy = encode_ring_result(sites, yaw)
    # 环的顺序必须和 encode_ring_result 里排好的一致（先按 x、再按 y），
    # 这样才能把编号插到对应的坐标前面
    ordered = sorted(sites, key=lambda s: (min(639, int(round(float(s['x'])))),
                                           min(479, int(round(float(s['y']))))))
    payload = legacy[4:8]
    seen = set()
    for index, site in enumerate(ordered):
        identity = site.get('id', 0)
        if type(identity) is not int or not 0 <= identity <= 3:
            raise ValueError('ring id must be 0..3')
        if identity and identity in seen:
            raise ValueError('duplicate fixed ring id')
        seen.add(identity)
        # legacy[8 + 4*index : 12 + 4*index] 就是第 index 个环的 x、y 四个字节
        payload += bytes((identity,)) + legacy[8 + 4 * index:12 + 4 * index]
    return encode_frame(RING_IDENTIFIED_RESULT, payload)


def encode_material_state_frame(state, color, region=0):
    """0x11：物料状态/夹取帧（视觉→STM32，三抓取区版，2026-11-15）。

    AA 55 11 03 STATE COLOR REGION CK 0D 0A（总长 10 字节，LEN=3）；
    STATE 用 material_grasp 状态枚举（5=READY），COLOR 为本周期跟踪
    颜色 1~6，REGION 为抓取区编号（0=无 / 1=近端 / 2=左远端 /
    3=右远端；仅 STATE=5 时有意义）。转盘停稳（settled）后以 10Hz
    持续发送：目标在优先级最高的有效区 → STATE=5+REGION（可夹取），
    无有效区 → STATE=0/1/6 且 REGION=0；单片机抓取条件 = STATE==5
    且 COLOR==期望，按 REGION 对应机构位姿（乙路线：每抓一次重发
    一条同色命令开新周期，同色重臂保留 motion_confirmed）。"""
    # 载荷就是三个字节：状态、颜色、抓取区
    if not 0 <= int(state) <= 6:
        raise ValueError("state must fit material_grasp enum 0..6")
    if not 1 <= int(color) <= 6:
        raise ValueError("color must be 1..6")
    if not 0 <= int(region) <= 3:
        raise ValueError("region must be 0..3")
    payload = struct.pack('<BBB', int(state), int(color), int(region))
    return encode_frame(MATERIAL_GRASP_RESULT, payload)


def encode_material_track_ack(color):
    """0x18：追踪命令应答（视觉→STM32）。收到六色追踪命令之一并完成重臂
    （新周期已开启）后立即回一帧；每条命令（含同色重复）各回一帧，
    键盘/启动参数切换不回（仅串口命令回）。

    AA 55 18 01 COLOR CK 0D 0A，CK = (0x18 + 0x01 + COLOR) & 0xFF；
    COLOR = 已接受并进入追踪的颜色 1~6。单片机收到即知"命令已收到、
    已切换追踪色"，报告等待超时窗可从 ACK 到达起算。注意：抓取触发
    接收通道打开期间单片机解析器也要接受本帧（旧固件通道期只认 0x11
    会把 ACK 丢掉）。"""
    if not 1 <= int(color) <= 6:
        raise ValueError("color must be 1..6")
    return encode_frame(MATERIAL_TRACK_ACK, bytes((int(color),)))


def encode_material_region_colors(region_colors):
    """0x1A 左上、右上、中下各一个颜色字节。0 为空，0xFF 为歧义。"""
    payload = bytes(region_colors)
    if len(payload) != 3 or any(color not in COLOR_NAMES
                                and color not in (0, REGION_COLOR_AMBIGUOUS)
                                for color in payload):
        raise ValueError("expected three region colors (0..6 or 0xFF)")
    return encode_frame(MATERIAL_REGION_COLORS_RESULT, payload)


def encode_stacked_result(result):
    """0x14：码垛连续流帧（草案，待下位机确认冻结）；未检出发 FLAGS=0 空帧。

    FLAGS bit0=detected（bit1 预留恒 0）；U/V=平滑中环圆心 u16 小端；
    YAW=station_yaw_deg×100 int16 小端。"""
    detected = bool(result.get('detected'))
    flags = 1 if detected else 0
    center = result.get('middle_center_px') or {}
    u = v = yaw = 0
    # 圆心夹到画面范围内（x 0~639、y 0~479），因为 U、V 是不带符号的 16 位数
    if detected and center:
        u = min(639, max(0, int(round(float(center.get('x', 0.0))))))
        v = min(479, max(0, int(round(float(center.get('y', 0.0))))))
    station_yaw = result.get('station_yaw_deg')
    if detected and station_yaw is not None:
        yaw = max(-32768, min(32767, int(round(float(station_yaw) * 100))))
    # <BHHh：FLAGS 1 字节、U 和 V 各 2 字节（不带符号）、YAW 2 字节（带符号），
    # 都是 小端 = 低位字节在前
    return encode_frame(STACKED_RESULT, struct.pack('<BHHh', flags, u, v, yaw))


def encode_task_qr(text):
    """0x19：任务码（视觉→STM32），12 个 ASCII 数字，长度固定 0x0C。

    AA 55 19 0C + 12 个数字字符（0x31~0x36）+ CK + 0D 0A，共 19 字节。
    只接受两种写法：`156+123+516+231`（加号附近允许空白）或 `156123516231`，
    每段只允许 1~6，整段匹配（不从混杂内容里抠数字）。不合法返回 None。
    校验向量：encode_task_qr('156+123+516+231') ==
    AA 55 19 0C 31 35 36 31 32 33 35 31 36 32 33 31 89 0D 0A"""
    text = text.strip()
    if TASK_QR.fullmatch(text) is None:
        return None
    payload = ''.join(re.findall(r'[1-6]', text)).encode('ascii')
    return encode_frame(QR_RESULT, payload)


class FrameParser:
    """串口接收的解析器：从一连串字节里把完整的帧拆出来（移植原实现）。

    为什么需要它：串口数据是字节流，一次可能只到半帧，也可能好几帧连着到，
    中间还可能混进噪声。所以要把收到的字节先攒进缓冲区，再从中找“帧头对、
    长度对、帧尾对、校验和对”的完整帧；对不上的字节当噪声丢掉。"""

    def __init__(self):
        """缓冲区：攒着收到了但还没解析的字节。"""
        self._buffer = bytearray()

    def feed(self, data):
        """喂进新收到的字节，返回这次解出来的 [(命令号, 载荷), ...]。

        反复做下面几件事，直到缓冲区里凑不出完整的一帧：
          ① 丢掉帧头 AA 55 之前的字节（噪声）；最后单独剩一个 AA 时留着，
             它可能是下一帧的开头；
          ② “长度”字段大于 64 的不合法，丢一个字节重新找帧头；
          ③ 按长度算出整帧还差多少字节，不够就等下次再收；
          ④ 帧尾不是 0D 0A、或校验和不对，丢一个字节重新找；
          ⑤ 四样都对，取出 (命令号, 载荷)，整帧从缓冲区删掉。"""
        self._buffer.extend(data)
        frames = []
        while True:
            start = self._buffer.find(HEAD)
            if start < 0:
                if self._buffer[-1:] == HEAD[:1]:
                    self._buffer.clear()
                    self._buffer.extend(HEAD[:1])
                else:
                    self._buffer.clear()
                break
            if start:
                del self._buffer[:start]
            # 到这里缓冲区开头一定是 AA 55；command 在第 3 个字节，length 在第 4 个
            if len(self._buffer) < 4:
                break
            length = self._buffer[3]
            if length > 64:
                del self._buffer[0]
                continue
            # 整帧 = 帧头 2 + 命令 1 + 长度 1 + 载荷 + 校验和 1 + 帧尾 2
            total = 2 + 1 + 1 + length + 1 + len(TAIL)
            if len(self._buffer) < total:
                break
            frame = bytes(self._buffer[:total])
            command = frame[2]
            payload = frame[4:4 + length]
            if frame[-2:] != TAIL:
                del self._buffer[0]
                continue
            if frame[4 + length] != _checksum(command, payload):
                del self._buffer[0]
                continue
            del self._buffer[:total]
            frames.append((command, payload))
        return frames


# ---------------------------------------------------------------------------
# RingModeWorker：ring 模式工作线程（最新帧信箱 + 检测管道）
#
# 圆环模式每帧做的事（细节见 _process 的说明）：
#   去畸变 → 灰度 → 高斯模糊 → CLAHE 提对比度 → 霍夫找圆 → 覆盖率验证 →
#   同心分组成“环组” → 跟踪器确认 → 精修圆心 → 选出三工位 → 找基准线定 yaw →
#   画图、发布结果
# 窗口上看到的：绿色粗圈 = 每组的最外环，青色十字 = 圆心，ID1/2/3 从左到右，
# 品红色直线 = 找到的基准线；标题里的 ref=精修成功的组数/组数。
# ---------------------------------------------------------------------------
class RingModeWorker(ModeWorker):
    """圆环检测 + 码垛式基准线定 yaw（线角优先、基线角兜底，2026-11-14）。

    yaw 来源（码垛模式同款语义，line_yaw.BandLineFinder 共享模块）：
    三环 FULL 后在上侧（2026-10-27 实拍探针实锤：粗加工/暂存区仅地图
    边界侧黑线明显）距环心线半个实测间距（=75mm，理论 73.2px）处找
    边界线——线角优先，失线回退三环基线角；EMA 平滑 + 15° 跳变吸附。
    无冻结状态（offset 每帧由实测间距现算），原 LineAssist 的
    "学习垂距过时→永不重捕获"一类缺陷结构性不存在。

    圆心（2026-12-06）：霍夫对同一组同心环只留得票最高的一个圆，最外环基本
    不出圆。所以霍夫只给圆心初值，确认后的三组各自由 ring_refine.RingRefiner
    沿半径找线——四个外环各自出圆、合成一个圆心；找不到可辨认的线的组保持
    霍夫结果。窗口上每组只画最外环；--no-refine 关闭，回到只用霍夫。

    要调参看哪里（按“先调哪个”排序）：
      - det_args：霍夫参数（param1、param2、min_r/max_r、min_dist），在 main
        里构造，含义见 RingDetector（ring_hough_standalone.py）；
      - _reset_state()：跟踪器的确认帧数、平滑方式，CLAHE 的强度；
      - YAW_EMA_W：yaw 平滑力度；
      - 精修的门限：ring_refine.py 的 RingRefiner 类常量；
      - select_three 的 expected_spacing、min_span_ratio：场地尺寸变了要改。"""

    # yaw EMA 新值权重（码垛录像寻优值移植；圆环现场偏滞后/偏抖可调）。
    #   每帧 yaw = 旧值 + YAW_EMA_W ×（新测值 − 旧值）。越接近 1 越跟手但越抖，
    #   越小越稳但越滞后。
    YAW_EMA_W = 0.8

    def __init__(self, und, det_args, blur_k=3, refine=True):
        """und：去畸变器（camera_base.Undistorter）；det_args：霍夫参数，
        见 main 里的构造；blur_k：高斯模糊的核大小（3/5/7，越小环线越锐）；
        refine：是否开启圆环组精修（命令行 --no-refine 关闭）。"""
        super().__init__('ring-worker')
        self.und = und
        self.det_args = det_args
        self.blur_k = blur_k
        self.refine = refine
        self._clear_output()
        self._start_worker()

    def _clear_output(self):
        """清空输出。输出字段（显示和发送线程会来读，读时要拿着 self.lock）：
        latest_sites  [{'x','y','id'}] 三个工位的圆心，id 从左到右 1/2/3；
                      没凑够三组时是已确认的组，id=0 表示编号未知
        latest_yaw    发给下位机的 yaw（度），没有就是 None
        latest_line_source  yaw 是怎么来的：'line' 基准线 / 'baseline' 三环
                      连线 / 'none'
        latest_refined 精修成功的组数（窗口标题里的 ref）
        latest_canvas 画好标注的画面
        latest_source_ns 这一帧的采集时刻，发送线程用它判断结果过没过期"""
        super()._clear_output()
        self.latest_sites = []
        self.latest_time = None
        self.latest_yaw = None
        self.latest_line_source = 'none'
        self.latest_refined = 0

    def _reset_state(self):
        """进入圆环模式时新建各种“有记忆”的对象。各参数的含义：
        GroupTracker（跟踪器，ring_hough_standalone.py）：
          assoc_dist=60    新检出的组离已有轨迹 60 像素以内才算同一个组。
                           必须小于工位间距（152 像素），否则相邻工位会被并成一个
          confirm_hits=8  累计命中 8 帧才确认是真正的环组（挡掉闪一两帧的假圆）。
                           调小出结果快但容易误检，调大稳但启动慢
          miss_tol=3       连丢超过 3 帧，命中计数清零重来
          remove_misses=8  连丢超过 8 帧，这条轨迹删除
          display_hold=2   已确认的组偶尔丢 1~2 帧仍然照常输出（防闪烁）
          smooth_mode='alphabeta'  圆心平滑用 α-β 滤波（默认 α=0.3、β=0.15）；
                           'ema' 是简单平均（smooth_w 是新值权重），'median' 是
                           取最近几帧的中位数
        CLAHE：把画面切成 8x8 个小块分别拉对比度，压掉过亮的部分。光线不匀、
               有局部反光时靠它。clipLimit 越大拉得越狠（3.0 是实测值）。
        _line_sign：基准线在环心连线的哪一侧找。-1.0 = 上方（现在的安装
               朝向），+1.0 = 下方。换了小车朝向、线找不到了，改这里。"""
        self._tracker = GroupTracker(assoc_dist=60.0, confirm_hits=8,
                                     miss_tol=3, remove_misses=8,
                                     display_hold=2, smooth_w=0.5,
                                     smooth_mode='alphabeta')
        self._det = RingDetector(self.det_args)     # 霍夫圆检测器
        self._clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        self._line_finder = BandLineFinder()
        self._line_sign = -1.0     # 搜环心线上侧；上车朝向不同改此值
        self._yaw = None
        self._refiner = RingRefiner() if self.refine else None

    def _process(self, frame, source_ns, generation):
        """处理一帧（在工作线程里被基类调用）。顺序：
        ① 去畸变；② 转灰度、高斯模糊、CLAHE（后面霍夫和精修都用这张图）；
        ③ 单独算一张 Canny 边缘图（找基准线用）；④ 霍夫找圆并做覆盖率验证；
        ⑤ 跟踪器确认；⑥ 精修圆心；⑦ 选出三工位；⑧ 找基准线定 yaw；
        ⑨ 画标注并把结果发布出去。"""
        # 去畸变先行：与独立脚本/物料/转盘路径及标定几何（间距152.1px等）
        # 的前提一致。预计算 map，每帧仅 remap（实测约 +5.4ms）。
        frame = self.und.remap(frame)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # GaussianBlur(…)：3x3 的高斯模糊，先把噪声抹平，不然霍夫会冒出很多假圆
        blur = cv2.GaussianBlur(gray, (self.blur_k, self.blur_k), 1.0)
        blur = self._clahe.apply(blur)
        # 线检测边缘图按码垛原配方（5x5 高斯 + Canny 30/100）单独计算，
        # 与 CLAHE 后的霍夫输入解耦，保证移植行为一致。
        # Canny 是边缘检测：30、100 是双阈值，只有和强边缘相连的弱边缘才保留
        edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0), 30, 100)
        # 霍夫找圆 + 覆盖率验证。groups 是同心分好的环组，每组一个字典
        # {'cx','cy','r_inner','r_outer','members'}
        raw, verified, groups, region, t_hough, t_verify = \
            self._det.detect(gray, blur)
        # 跟踪器：把这一帧的组和前几帧的对上号，累计命中够 8 帧才算确认
        confirmed, candidates = self._tracker.update(groups)
        # 精修成功的工位圆心换成了合成圆心，下面的三工位判断、基准线、
        # 坐标发送和显示用的都是这份副本。
        refined = 0
        if self._refiner is not None:
            confirmed, refined = self._refiner.refine_tracks(blur, confirmed)
        # 从确认的组里挑出最像“三个工位”的一组。
        #   expected_spacing=152.1  相邻工位的距离（像素，对应场地 150mm）
        #   spacing_gate=False      不按这个距离硬卡，只用来打分
        #   min_span_ratio=0.35     三个工位首尾跨度至少要占画面宽度的 35%
        triple, relation, rest = select_three(
            confirmed, gray.shape[1], expected_spacing=152.1,
            spacing_gate=False, min_span_ratio=0.35)
        canvas = cv2.cvtColor(blur, cv2.COLOR_GRAY2BGR)
        yaw_out = None
        line_source = 'none'
        if triple is not None:
            # 找到三工位：relation = (左间距, 右间距, 共线度, 三环连线角度)
            sites = []
            for i, t in enumerate(triple, start=1):
                t = dict(t)
                t['id'] = i
                sites.append({'x': t['cx'], 'y': t['cy'], 'id': i})
                # 每组只画最外环（精修成功时圆心是合成圆心）
                cv2.circle(canvas, (int(t['cx']), int(t['cy'])),
                           int(t['r_outer']), (0, 255, 0), 2)
                cv2.drawMarker(canvas, (int(t['cx']), int(t['cy'])),
                               (255, 255, 0), cv2.MARKER_CROSS, 12, 2)
                cv2.putText(canvas, f'ID{i}', (int(t['cx']) - 12,
                                               int(t['cy']) - int(t['r_outer']) - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            # 基准线定 yaw：offset=半实测间距（75mm），线角优先，
            # 失线回退三环基线角（不断流）。
            cx, cy = triple[1]['cx'], triple[1]['cy']
            # 在中间那个工位的上方多远找线：两个间距的平均值的一半（=75mm）
            offset = (relation[0] + relation[1]) / 4.0
            diameter = 2.0 * triple[1]['r_outer']
            # prior 是上一帧的 yaw，告诉找线器大概该找什么方向的线
            prior = self._yaw if self._yaw is not None else relation[3]
            line = self._line_finder.find(edges, cx, cy, offset, diameter,
                                          prior, self._line_sign)
            if line is not None:
                # line = (…, 线的角度, 线的两个端点)
                yaw_raw, line_source = line[1], 'line'
                cv2.line(canvas, *line[2], (255, 0, 255), 2)
            else:
                yaw_raw, line_source = relation[3], 'baseline'
            # yaw 平滑：和上一帧差超过 15° 直接采信新值（小车转弯时跟得上），
            # 否则按 YAW_EMA_W 的比例慢慢跟上
            if self._yaw is None or abs(yaw_raw - self._yaw) > 15:
                self._yaw = yaw_raw
            else:
                self._yaw += self.YAW_EMA_W * (yaw_raw - self._yaw)
            yaw_out = self._yaw
        else:
            # 没凑够三组：有确认的组但不足三个是 PARTIAL，一个都没有是 NONE。
            # 这时窗口上只显示 RING PARTIAL / RING NONE，不画圆。
            self._line_finder.clear_seed()   # 丢失清种子，防过时种子拉偏
            # PARTIAL/NONE：发已确认组的未知编号观测（协议允许 0=未知）；
            # yaw 维持原行为——latest_yaw=None，由编码器按 ≥2 点坐标现算。
            # 确认组 >3 超出 0x13 编码上限（≤3 且互异），按空观测上报——
            # 不编造数据，也不触发编码异常（历史漏洞：曾致发送线程死亡）。
            if len(confirmed) > 3:
                sites = []
            else:
                sites = [{'x': t['cx'], 'y': t['cy'], 'id': 0}
                         for t in confirmed]
            status = 'PARTIAL' if confirmed else 'NONE'
            cv2.putText(canvas, f'RING {status}', (10, 460),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        self._publish(generation, latest_sites=sites,
                      latest_time=time.monotonic(), latest_source_ns=source_ns,
                      latest_yaw=yaw_out, latest_line_source=line_source,
                      latest_refined=refined,
                      latest_canvas=canvas, last_error='')


# ---------------------------------------------------------------------------
# SerialLink：串口自愈线程（RX 模式命令；TX 由 send() 调用，锁保护）
# ---------------------------------------------------------------------------
class SerialLink(threading.Thread):
    """串口线程：负责和 STM32 之间收发数据。

    收（RX）：这个线程自己每 20 毫秒轮询一次串口，收到 0x10 模式命令就通过
    回调交给 ModeManager 去切模式。
    发（TX）：发送线程等各处调 send()，内部有锁，不会两个线程同时写。
    自愈：串口打不开、读写出错都不结束线程，只是关掉下次重开——所以视觉
    照常运行，只是暂时收发不了；没插串口线程序也不会崩。
    要调参看哪里：轮询间隔在 run()（0.02 秒）；端口和波特率是命令行参数
    （--serial、--baudrate，默认 /dev/ttyS1、115200）。"""

    def __init__(self, port, baudrate, on_mode):
        """port：串口设备（默认 /dev/ttyS1）；baudrate：波特率（115200）；
        on_mode：收到合法的模式命令后调用的回调，参数是模式字符串，例如
        'ring'、'material_track 2'。"""
        super().__init__(daemon=True, name='serial-link')
        self.port, self.baudrate = port, baudrate
        self.on_mode = on_mode              # 回调 mode_command 字符串
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._handle = None                 # 当前的串口句柄，None 表示没打开
        self._parser = FrameParser()
        self._last_open_error = ''
        self.tx_count = 0                   # 一共发出去多少帧（统计用）
        self._last_rx_err = ''
        self._last_rx_err_t = 0.0

    def run(self):
        """线程主体：每 20 毫秒轮询一次。出任何异常都不退出线程（只打印，
        同一条错误信息 5 秒内不重复打印）。"""
        while not self._stop_evt.is_set():
            # 异常自愈：接收/模式切换链路上的未知异常只跳过本拍——
            # RX 线程退出 = 永久失聪（TX 照常，症状隐蔽且切模式自救
            # 依赖的正是本线程），与 publisher 同类漏洞统一防护。
            try:
                self._poll()                # RX：20ms 轮询（照搬 bridge）
            except Exception as exc:
                now = time.monotonic()
                if str(exc) != self._last_rx_err or \
                        now - self._last_rx_err_t >= 5.0:
                    print(f'[serial][警告] 接收处理异常（本拍跳过，'
                          f'线程继续）: {exc}')
                    self._last_rx_err, self._last_rx_err_t = str(exc), now
            time.sleep(0.02)

    def _open(self):
        """打开串口（已经开着、或没装 pyserial，就什么都不做）。打不开只
        警告一次，下次轮询再试。timeout=0 表示读写都不等待。"""
        if self._handle is not None or serial is None:
            return
        try:
            self._handle = serial.Serial(self.port, self.baudrate,
                                         timeout=0, write_timeout=0)
            self._last_open_error = ''
            print(f'[serial] 已连接 STM32 串口 {self.port} @ {self.baudrate}')
        except (serial.SerialException, OSError, ValueError) as exc:
            if str(exc) != self._last_open_error:
                print(f'[serial][警告] 打开串口失败: {exc}')
                self._last_open_error = str(exc)

    def _close(self):
        """关掉串口，并清空解析缓冲（半截的帧不要留到下次）。"""
        if self._handle is not None:
            try:
                self._handle.close()
            except (serial.SerialException, OSError):
                pass
        self._handle = None
        self._parser = FrameParser()

    def _poll(self):
        """收一次：把读到的字节喂给 FrameParser，解出 0x10 模式命令就交给
        on_mode 回调去切模式；如果是物料追踪命令，再回一帧 0x18 应答。
        读失败就关掉串口，等下次轮询重开。"""
        try:
            with self._lock:
                self._open()
                if self._handle is None:
                    return
                # 缓冲区里攒了多少字节就全读出来；一个都没有也读 1 个字节
                # （不等待），好让下面的异常处理能发现串口断了
                waiting = self._handle.in_waiting
                data = self._handle.read(waiting or 1)
        except (serial.SerialException, OSError) as exc:
            print(f'[serial][警告] 串口读取失败: {exc}')
            with self._lock:
                self._close()
            return
        # 无空闲重置（2026-11-15 修复随机丢指令漏洞）：一帧分多次到达
        # （任意间隔）都由缓冲拼接完成；假帧由长度上限/帧尾/校验和/
        # 逐字节滑动重同步四道防线挡住。原 50ms 空闲重置会把跨间隙的
        # 半帧整体丢弃（实测分片 80ms 指令蒸发、RDK 保持 raw），且
        # 违背"解析容忍噪声/拆包/粘包"的协议契约。
        for command, payload in self._parser.feed(data):
            # 现在只认 0x10 这一种命令；别的命令号和非法载荷都直接丢
            if command != COMMAND:
                continue
            decoded = decode_mode(payload)
            if decoded is None:
                continue
            command = mode_command(*decoded[:2])
            if len(decoded) == 3 and decoded[2] == MATERIAL_REPORT_REGIONS:
                self.on_mode(command, report_format=MATERIAL_REPORT_REGIONS)
            else:
                self.on_mode(command)
            if decoded[0] == MATERIAL_TRACK:
                # 命令应答（0x18）：重臂完成后立即回执，含同色重复命令
                self.send(encode_material_track_ack(decoded[1]))

    def send(self, frame):
        """发一帧给 STM32（发送线程和这里都会调，靠 _lock 排队）。返回是否
        完整写出；没打开、或写失败就关掉串口，下次自动重开。"""
        with self._lock:
            self._open()
            if self._handle is None:
                return False
            try:
                written = self._handle.write(frame)
                if written != len(frame):
                    raise serial.SerialTimeoutException(
                        f'partial write: {written}/{len(frame)}')
                self.tx_count += 1
                return True
            except (serial.SerialException, OSError, AttributeError) as exc:
                print(f'[serial][警告] 串口发送失败: {exc}')
                self._close()
                return False

    def stop(self):
        """程序退出时调用：停线程并关串口。"""
        self._stop_evt.set()
        self.join(timeout=1.0)
        self._close()


# ---------------------------------------------------------------------------
# TurntableWorker：转盘外圆检测（移植 turntable_detect_node.py:144-422 算法）
# 流程：霍夫粗定位（0.35 缩放找 r∈[120,230]px 大圆）→ 极坐标径向扫描精修
# （MAD 稳健圆拟合 + 可见弧长校验 + 置信度）→ 5 帧中位数稳定判定。
# 未移植：_material_seed（Lab 前景粗种子，全局霍夫+精修路径可独立工作）。
# ---------------------------------------------------------------------------
class TurntableWorker(ModeWorker):
    """转盘模式的工作线程：只做去畸变和发布，检测算法全在
    turntable_detector.py 的 TurntableDetector 里（参数也在那边）。

    窗口上：绿色圆 = 检测到的转盘外圆，红色十字 = 圆心，画面上方一行
    TURNTABLE STABLE / ACQUIRING（后面跟圆心和离盘高度）；主程序加的标题
    MODE=turntable 后面的 STABLE / ACQUIRING / SEARCHING 是稳定 / 刚检出还
    不稳 / 没检出。"""
    def __init__(self, und, blur_k=5):
        """und：去畸变器。（blur_k 这个参数保留着，但本类没有用到。）"""
        super().__init__('turntable-worker')
        self.und = und
        self._clear_output()
        self._start_worker()

    def _clear_output(self):
        """清空输出。输出字段 latest 是一个字典：
        detected 是否检出；center_u、center_v 外圆的圆心；radius_px 半径
        （像素）；stable 是否已经稳定；confidence 置信度 0~1；
        tracking_mode 搜索状态。"""
        super()._clear_output()
        self.latest = {'detected': False, 'center_u': None, 'center_v': None,
                       'radius_px': None, 'stable': False,
                       'confidence': 0.0, 'tracking_mode': 'search'}

    def _reset_state(self):
        """进入转盘模式时新建检测器。
        _hold：单帧检测失败时，允许沿用上一帧结果的帧数。1 表示只沿用 1 帧
        （转盘静止时偶尔丢一帧，画面不会闪）；连续失败就如实报“没检出”。"""
        # 半径窗由相机高度带推导（r = f×150/Z），不写死像素
        self._detector = TurntableDetector(focal_px=focal_px_of(self.und))
        # 单帧检测失败保持额度：静止盘上 33ms 陈旧输出无影响，
        # 连续失败立即如实置空（防止画面状态绿/黄/红闪烁）。
        self._hold = 1
        self._last_latest = None
        self._last_canvas = None

    def _process(self, frame, source_ns, generation):
        """处理一帧：去畸变后交给检测器。best 是检测结果（没检出是 None），
        mode 是搜索状态，canvas 是画好标注的画面。"""
        best, mode, canvas = self._detector.detect(self.und.remap(frame))
        if best is None and self._hold > 0 and self._last_latest is not None:
            # 这一帧没检出，但还有“沿用额度”：把上一帧的结果原样再发一次
            self._hold -= 1
            self._publish(generation, latest=self._last_latest,
                          latest_canvas=self._last_canvas,
                          latest_source_ns=source_ns, last_error='')
            return
        self._hold = 1
        latest = {'detected': best is not None,
                  'center_u': best['center_u'] if best else None,
                  'center_v': best['center_v'] if best else None,
                  'radius_px': best['radius_px'] if best else None,
                  'stable': best['stable'] if best else False,
                  'confidence': best['confidence'] if best else 0.0,
                  'tracking_mode': mode}
        self._last_latest = dict(latest)
        self._last_canvas = canvas
        self._publish(generation, latest=latest, latest_canvas=canvas,
                      latest_source_ns=source_ns, last_error='')


# ---------------------------------------------------------------------------
# StackedModeWorker：码垛模式工作线程（全图霍夫三环取中 + 基准线 + 推算侧站）
# 算法与设计决定见 stacked_detector.py / 交接文档 §15。
# ---------------------------------------------------------------------------
class StackedModeWorker(ModeWorker):
    """码垛模式的工作线程：只做去畸变和发布，算法全在 stacked_detector.py 的
    StackedDetector 里（参数也在那边）。

    窗口上：绿色圆 = 中间那个环组的最外环，青色十字 = 中环圆心，两个橙色
    十字 = 推算出的左右工位，品红线 = 找到的上下基准线。"""
    def __init__(self, und, refine=True):
        """und：去畸变器；refine：是否开启圆环组精修（命令行 --no-refine 关闭）。"""
        super().__init__('stacked-worker')
        self.und = und
        self.refine = refine
        self._clear_output()
        self._start_worker()

    def _clear_output(self):
        """清空输出。输出字段 latest 是一个字典：
        detected 是否检出中环；state 'tracking' 或 'search'；
        middle_center_px 中环圆心 {'x','y'}；station_yaw_deg 工位 yaw（度）；
        side_centers_inferred 推算出的左右工位；refined_count /
        confirmed_count 精修成功的组数 / 确认的组数（标题里的 ref）；
        failure_reason 没检出时的原因。"""
        super()._clear_output()
        self.latest = {'detected': False, 'stable': False, 'state': 'WAITING',
                       'middle_center_px': None, 'station_yaw_deg': None,
                       'side_centers_inferred': None, 'failure_reason': '',
                       'tracking_mode': 'search'}

    def _reset_state(self):
        """进入码垛模式时新建检测器。"""
        self._detector = StackedDetector(refine=self.refine)

    def _process(self, frame, source_ns, generation):
        """处理一帧：去畸变后交给检测器，结果原样发布。"""
        result, canvas = self._detector.process(self.und.remap(frame))
        latest = dict(result)
        latest.setdefault('tracking_mode', result.get('state', 'search'))
        self._publish(generation, latest=latest, latest_canvas=canvas,
                      latest_source_ns=source_ns, last_error='')


# ---------------------------------------------------------------------------
# RingPublisher → VisionPublisher：各模式各自的 TX 语义
# ---------------------------------------------------------------------------
LEGACY_HEAD = 0x66
LEGACY_CMD_CENTER = 0x01
LEGACY_TAIL = 0x77


def legacy_center_frame(center):
    """转盘旧版中心帧（视觉→STM32）：66 01 <x:int16大端> <y:int16大端> 77。

    这是转盘模式专用的老格式，不走上面的 AA 55 协议。">hh"：两个带符号的
    16 位数、大端（高位字节在前），x、y 各占 2 个字节。"""
    x, y = center
    payload = struct.pack(">hh", int(x), int(y))
    return bytes((LEGACY_HEAD, LEGACY_CMD_CENTER)) + payload + \
        bytes((LEGACY_TAIL,))


class VisionPublisher(threading.Thread):
    """发送线程：按各模式自己的节奏，把 worker 的结果打包成帧发往串口。

    各模式的发送规则（细节见各个 _publish_ 开头的方法）：
      ring            30Hz 发 0x13。同一个结果只发一次，等下一个新结果；
                      结果超过 0.3 秒没更新就发空帧，告诉下位机“现在没有”
      turntable       10Hz，检出时发旧版 66 01 x y 77 帧，没检出不发
      stacked         10Hz，每周期发一帧 0x14，没检出发空帧
      material_track  转盘停稳期间约 10Hz 发 0x11 或 0x1A
      qr              扫到一次发一次 0x19，--qr-repeat 可额外重发几次
    raw、material_all 只出画面，不发。
    线程每 33 毫秒转一圈（按最快的 ring 算），别的模式各自记“下次该发的
    时刻”，把自己降到 10Hz。
    任何一拍出异常都只跳过这一拍，线程不退出——线程一退出那个模式就永远
    不发了，切模式也救不回来。

    要调参看哪里：各模式的发送周期是 __init__ 里的 *_period；圆环结果的
    过期时间（0.3 秒）写在 _publish_ring 里。"""

    def __init__(self, serial_link, workers, mode_manager):
        """serial_link：SerialLink；用 --no-serial 启动时是 None，表示不发。
        workers：所有模式的 worker 组成的字典；mode_manager：ModeManager，
        用它知道现在是什么模式。"""
        super().__init__(daemon=True, name='vision-publisher')
        self.link = serial_link
        self.workers = workers
        self.manager = mode_manager
        # 发送周期（秒）：圆环 30Hz，其余 10Hz
        self.ring_period = 1.0 / 30.0
        self.turntable_period = 1.0 / 10.0
        self.stacked_period = 1.0 / 10.0
        self.material_period = 1.0 / 10.0
        self._stop_evt = threading.Event()
        self._pending = False
        self._latest_frame = encode_identified_ring_result([])
        self._latest_time = None
        self._last_source_ns = 0
        self._mode_since = time.monotonic()
        self._mode_since_ns = time.monotonic_ns()
        self._tx_ages = deque(maxlen=512)
        self._stats_time = time.monotonic()
        self._next_turntable_tx = 0.0
        self._next_stacked_tx = 0.0
        self._tt_reported = False
        self._next_material_tx = 0.0
        self.qr_repeat = 0
        self._qr_frame = None          # 首帧写出后，保留到 STM32 发来下一模式
        self._next_qr_tx = 0.0
        self._qr_repeats_left = 0
        self._qr_retry_requested = False
        self._last_warn = ''
        self._last_warn_t = 0.0

    def _warn_tx(self, mode, exc):
        """发送异常节流告警：同一原因 5s 内只打一次。"""
        now = time.monotonic()
        msg = f'{mode}: {exc}'
        if msg != self._last_warn or now - self._last_warn_t >= 5.0:
            print(f'[publisher][警告] {mode} 发送异常（本拍跳过，'
                  f'线程继续）: {exc}')
            self._last_warn, self._last_warn_t = msg, now

    def on_mode_changed(self):
        """模式切换：清空缓存结果（复刻 bridge 语义，防旧结果泄漏新模式）。"""
        self._latest_frame = encode_identified_ring_result([])
        self._latest_time = None
        self._pending = False
        self._last_source_ns = 0
        # 记下切换时刻：比它还早的结果一律不要
        self._mode_since = time.monotonic()
        self._mode_since_ns = time.monotonic_ns()
        self._tt_reported = False
        self._next_material_tx = 0.0

    def request_qr_retry(self):
        """STM32 重发 06 时调度一次补发。调用方持有模式锁。"""
        if self._qr_frame is not None:
            self._qr_retry_requested = True

    def confirm_qr_delivery(self):
        """STM32 进入下一模式时取消所有补发。调用方持有模式锁。"""
        self._qr_frame = None
        self._qr_repeats_left = 0
        self._qr_retry_requested = False

    def run(self):
        """线程主体：每圈读一次当前模式，调用对应的 _publish_*。"""
        while not self._stop_evt.is_set():
            loop_start = time.monotonic()
            # 切换与发送互斥，避免已切到物料/raw后仍发送一次旧模式结果。
            with self.manager._lock:
                mode = self.manager.active_mode
                try:
                    qr = self.workers.get('qr')
                    if mode == 'qr' or (qr is not None and not self.manager.qr_locked
                                        and qr.first_task is not None):
                        self._publish_qr()
                        mode = self.manager.active_mode
                    if self.link is not None and mode != 'qr':
                        self._publish_qr_retry()
                        if mode == 'ring':
                            self._publish_ring()
                        elif mode == 'turntable':
                            self._publish_turntable()
                        elif mode == 'stacked':
                            self._publish_stacked()
                        elif mode.startswith('material_track '):
                            self._publish_material()
                except Exception as exc:
                    self._warn_tx(mode, exc)
            self._stop_evt.wait(max(
                0.0, min(self.ring_period, self.turntable_period) -
                (time.monotonic() - loop_start)))

    def _publish_ring(self):
        """圆环模式的发送（每圈都调，约 30Hz）。

        ① 从圆环 worker 取最新结果；
        ② 四道检查全过才收下：带着采集时刻、不晚于现在、离现在不超过
           0.3 秒、不早于这次切进圆环模式的时刻、比上次收的结果新；
        ③ 清洗站点：越界的、坐标取整后重复的丢掉，最多留 3 个，然后打包；
        ④ 发送规则：手里的结果超过 0.3 秒没更新 → 发空帧；有还没发过的
           新结果 → 发它。同一个结果只发一次。
        每 5 秒打印一行 [RING TX] source_age_p95：结果从采集到发出的延迟。"""
        # 从 worker 取最新结果（校验：过期/乱序/早于切换时刻拒收）
        with self.workers['ring'].lock:
            sites = list(self.workers['ring'].latest_sites)
            source_ns = self.workers['ring'].latest_source_ns
            yaw = self.workers['ring'].latest_yaw
        now_ns = int(time.monotonic() * 1e9)
        valid = (type(source_ns) is int and source_ns > 0 and      # 有采集时刻
                 source_ns <= now_ns and                           # 不来自“未来”
                 now_ns - source_ns <= 300_000_000 and             # 不超过 0.3 秒
                 source_ns >= self._mode_since * 1e9 - 1e6 and     # 不早于切换进来的时刻
                 source_ns > self._last_source_ns)                 # 比上次的要新
        if valid:
            # yaw：worker 发布值（FULL=线角/基线角 EMA）优先，PARTIAL 为
            # None 时编码器按站点坐标现算（原行为）。
            # 防御性清洗（保持原站点对象与 id 不变）：丢弃取整后重复/
            # 越界/非有限坐标的站点并上限 3——保证 0x13 编码契约
            # （≤3 且互异且在 640x480 内）恒成立，编码不可能抛异常。
            seen, clean = set(), []
            for s in sites:
                try:
                    px, py = int(round(float(s['x']))), int(round(float(s['y'])))
                except (TypeError, ValueError, OverflowError):
                    continue
                if not (0 <= px < IMAGE_W and 0 <= py < IMAGE_H):
                    continue
                if (px, py) in seen:
                    continue
                seen.add((px, py))
                clean.append(s)
                if len(clean) == 3:
                    break
            self._latest_frame = encode_identified_ring_result(clean, yaw)
            self._latest_time = time.monotonic()
            self._last_source_ns = source_ns
            self._pending = True
        # 发送规则：手里的结果超过 0.3 秒没更新 → 发空帧（下位机据此知道
        # “现在没有”，不会拿旧坐标去用）；有还没发过的新结果 → 发它。
        fresh = (self._latest_time is not None and
                 time.monotonic() - self._latest_time <= 0.3)
        if not fresh:
            self.link.send(encode_identified_ring_result([]))
        elif self._pending:
            self.link.send(self._latest_frame)
            self._tx_ages.append((time.monotonic() - self._latest_time) *
                                 1000.0)
            self._pending = False
        # 每 5 秒统计一次“从有新结果到发出去”的延迟（95% 分位），用来观察
        # 处理跟不跟得上。这个数一直很大说明每帧处理太慢
        now = time.monotonic()
        if now - self._stats_time >= 5.0:
            ages = sorted(self._tx_ages)
            if ages:
                print(f'[RING TX] source_age_p95='
                      f'{ages[int((len(ages) - 1) * 0.95)]:.1f}ms '
                      f'samples={len(ages)}')
            self._tx_ages.clear()
            self._stats_time = now

    def _publish_turntable(self):
        """转盘模式的发送：10Hz（还没到下一次发送时刻就直接返回）。检出时
        发一帧旧格式的圆心，没检出不发；第一次发时打印一行 [TURNTABLE TX]。
        注意这里没有过期保护：相机断流时会一直发最后一次的圆心。"""
        now = time.monotonic()
        if now < self._next_turntable_tx:
            return
        self._next_turntable_tx = now + self.turntable_period
        with self.workers['turntable'].lock:
            latest = dict(self.workers['turntable'].latest)
        if latest.get('detected') and latest.get('center_u') is not None:
            frame = legacy_center_frame((latest['center_u'],
                                         latest['center_v']))
            self.link.send(frame)
            if not self._tt_reported:
                print(f'[TURNTABLE TX] 首帧: {frame.hex(" ").upper()}')
                self._tt_reported = True

    def _publish_material(self):
        """停稳期间以约 10Hz 发送本周期选定的 0x11 或 0x1A。"""
        now = time.monotonic()
        if now < self._next_material_tx:
            return
        self._next_material_tx = now + self.material_period
        color = int(self.manager.active_mode.split()[1])
        worker = self.workers['material_track']
        with worker.lock:
            result = dict(worker.latest)
            source = worker.latest_source_ns
        if (not result.get('settled') or
                result.get('generation') != worker.generation or
                result.get('track_color') != color or
                source < self._mode_since_ns or
                not 0 <= time.monotonic_ns() - source <=
                worker.grasp_params.result_ttl_s * 1e9):
            return
        # 上面五个条件全满足才发，缺一个就不发（静默）：
        #   worker 判断转盘已经停稳；
        #   结果是这次会话算出来的（代次一致，不是切换前剩下的）；
        #   追踪的颜色就是当前命令里的颜色；
        #   结果不早于这次切进物料模式的时刻；
        #   结果足够新（没超过 grasp_params.result_ttl_s）。
        if self.manager.material_report_format == MATERIAL_REPORT_REGIONS:
            self.link.send(encode_material_region_colors(result['region_colors']))
            return
        # 可夹取时 STATE 固定发 5（READY），否则发 worker 算出来的状态码
        state = STATE_READY if result.get('grasp_ready') else \
            int(result.get('state', 0))
        region = int(result.get('region', 0) or 0)
        self.link.send(encode_material_state_frame(state, color, region))

    def _publish_qr(self):
        """完整写出首帧后锁定扫码并恢复 raw。调用方持有模式锁。"""
        worker = self.workers.get('qr')
        if worker is None:
            return
        task = worker.first_task
        if task is None:
            with worker.lock:
                result = worker.latest
                if result.get('generation') != worker.generation:
                    return
                task = result.get('digits', '')
        frame = encode_task_qr(task)
        if frame is None:
            return
        if self.manager.serial_enabled:
            if self.link is None or not self.link.send(frame):
                return
            self._qr_frame = frame
            self._qr_repeats_left = self.qr_repeat
            self._next_qr_tx = time.monotonic() + QR_PERIOD_S
            print(f'[QR TX] 已发送: {frame.hex(" ").upper()}')
        else:
            print(f'[QR] 任务码已确认（纯视觉）: {task}')
        self.manager._complete_qr_locked()

    def _publish_qr_retry(self):
        """按现有间隔补发缓存帧。相机和模式切换由 ModeManager 负责。"""
        if self._qr_frame is None or not (self._qr_retry_requested or self._qr_repeats_left):
            return
        now = time.monotonic()
        if now < self._next_qr_tx:
            return
        self._next_qr_tx = now + QR_PERIOD_S
        if self.link.send(self._qr_frame):
            self._qr_retry_requested = False
            self._qr_repeats_left = max(0, self._qr_repeats_left - 1)
            print(f'[QR TX] 补发: {self._qr_frame.hex(" ").upper()}')

    def _publish_stacked(self):
        """码垛连续流: 10Hz 每周期发一帧, 未检测发 FLAGS=0 空帧(0x14 草案)。
        和转盘一样没有过期保护。"""
        now = time.monotonic()
        if now < self._next_stacked_tx:
            return
        self._next_stacked_tx = now + self.stacked_period
        with self.workers['stacked'].lock:
            result = dict(self.workers['stacked'].latest)
        self.link.send(encode_stacked_result(result))

    def stop(self):
        """程序退出时调用：停发送线程。"""
        self._stop_evt.set()
        self.join(timeout=1.0)


# ---------------------------------------------------------------------------
# ModeManager：active_mode 状态机（模式切换互不影响的核心）
# ---------------------------------------------------------------------------
class ModeManager:
    """模式管理器：记录“现在是什么模式”（active_mode），并负责切换。

    模式的写法：'raw'、'ring' 这样的普通模式；material_track 要带颜色号，
    写成 'material_track 2'（数字是 1~6）。
    切换的入口只有一个：request_mode('模式名')。串口命令和窗口按键都走它。
    切换时做的事：让旧模式的 worker 停下并清空 → 告诉发送线程“模式变了”
    → 让新模式的 worker 启动。所以旧模式算到一半的结果不会漏进新模式。
    没开串口（--no-serial）时照常能切模式，只是不发结果。

    新加一种模式时要在这里登记：模式名（NAME_TO_MODE）、worker 放进
    workers 字典、窗口按键（handle_key）、串口命令号（MODE_NAMES）。"""

    def __init__(self, start_mode, workers, publisher, serial_enabled,
                 track_color=1):
        """start_mode：启动时的模式（命令行 --start-mode）；workers：所有
        模式的 worker 组成的字典；publisher：发送线程（可以是 None）；
        serial_enabled：有没有开串口；track_color：物料追踪默认追的颜色。"""
        self.workers = workers
        self.publisher = publisher
        self.serial_enabled = serial_enabled
        self.track_color = track_color
        self.material_report_format = MATERIAL_REPORT_LEGACY
        self._lock = threading.Lock()
        self.implemented = set(workers.keys())
        self.qr_preview = False        # 是否在用窗口预览扫码相机（按 j）
        self.qr_locked = False         # 本次进程已完成首扫
        self.active_mode = self._normalize(start_mode)
        self._activate(self.active_mode)
        print(f'[mode] 初始模式: {self.active_mode}'
              + ('' if serial_enabled else '（串口已禁用，仅视觉）'))

    def _normalize(self, mode_str):
        """把模式字符串整理成标准写法并检查合不合法：material_track 不带
        颜色号时补上默认颜色。不合法抛 ValueError。"""
        parts = mode_str.split()
        if not parts or parts[0] not in NAME_TO_MODE:
            raise ValueError('unknown mode: ' + mode_str)
        if parts[0] == 'material_track':
            if len(parts) > 2:
                raise ValueError('material_track requires one color')
            color = int(parts[1]) if len(parts) == 2 else self.track_color
            if color not in COLOR_NAMES:
                raise ValueError('track color must be 1..6')
            return f'material_track {color}'
        if len(parts) != 1:
            raise ValueError('color is only valid for material_track')
        return parts[0]

    def _activate(self, mode_str, preserve_motion=False):
        """让新模式开始工作：调它 worker 的 start_mode()。material_track 把
        颜色号传进去；preserve_motion=True 表示同色重发，保留“转盘确认转动
        过”这个结论，只清后面的证据。"""
        parts = mode_str.split()
        worker = self.workers.get(parts[0])
        if parts[0] == 'material_track':
            self.track_color = int(parts[1])
            if worker is not None:
                worker.start_mode(color=self.track_color,
                                  preserve_motion=preserve_motion)
        elif worker is not None:
            worker.start_mode()

    def request_serial_mode(self, mode_str, *, report_format=MATERIAL_REPORT_LEGACY):
        return self.request_mode(mode_str, report_format=report_format, from_serial=True)

    def request_mode(self, mode_str, *, report_format=MATERIAL_REPORT_LEGACY,
                     from_serial=False):
        """切模式的唯一入口（串口命令和窗口按键都调它）。

        串口/键盘共用入口；material_track 命令重臂新周期——同色重发
        为软重臂（清低速证据/测速基线/区域选择，保留 motion_confirmed，
        乙路线：盘停后重发 ≈0.4s 重攒证据即可 READY）；换色或从其他模式
        进入为全清重臂（先见运动重新要求）。report_format 由串口命令选择，
        与模式切换一同更新，省略时使用旧协议。"""
        with self._lock:
            mode_str = self._normalize(mode_str)
            base = mode_str.split()[0]
            if self.qr_locked:
                if base == 'qr':
                    if from_serial and self.publisher is not None:
                        self.publisher.request_qr_retry()
                    return
                if from_serial and self.publisher is not None:
                    self.publisher.confirm_qr_delivery()
            self._switch_mode_locked(mode_str, report_format)

    def _complete_qr_locked(self):
        """由发布线程在持有模式锁时完成扫码。"""
        self.qr_locked = True
        self._switch_mode_locked('raw', MATERIAL_REPORT_LEGACY)
        print('[qr] 本轮扫码完成，锁定 cam2，恢复 cam1')

    def _switch_mode_locked(self, mode_str, report_format):
        base = mode_str.split()[0]
        if self.qr_preview:
            self._set_qr_preview(False)
        old = self.active_mode
        if old == mode_str and base != 'material_track':
            return  # 扫码中重复 06 保留相机、解码及发送状态
        rearm = base == 'material_track' and old == mode_str
        old_worker = self.workers.get(old.split()[0])
        if old_worker is not None:
            old_worker.stop_mode()
        self.active_mode = mode_str
        self.material_report_format = report_format
        if self.publisher is not None:
            self.publisher.on_mode_changed()
        self._activate(mode_str, preserve_motion=rearm)
        if base in self.workers:
            print(f'[mode] {old} -> {mode_str}（工作线程已启动）')
        elif base == 'raw':
            print(f'[mode] {old} -> raw（相机画面，全部识别停止）')
        else:
            print(f'[mode] {old} -> {mode_str}（该模式尚未实现，'
                  f'视觉处理停止，等待后续命令）')

    def _set_qr_preview(self, enabled):
        """开或关扫码相机预览（窗口按 j）。开的时候清掉缓存的画面，免得闪一下
        旧图。"""
        self.qr_preview = enabled
        worker = self.workers.get('qr')
        if worker is not None:
            with worker.lock:
                worker.latest_canvas = None

    def toggle_qr_preview(self):
        """窗口按 j 调这里：切换扫码相机预览。已经在 qr 模式时不响应。"""
        with self._lock:
            if not self.qr_locked and self.active_mode != 'qr':
                self._set_qr_preview(not self.qr_preview)

    def toggle_scan(self, previous_mode):
        """处理 s 键，模式查询和切换由同一把锁保护。"""
        with self._lock:
            if self.qr_locked:
                return None
            if self.active_mode == 'qr':
                target = previous_mode or 'raw'
                print(f'[按键] 退出扫码模式 -> {target}')
                self._switch_mode_locked(target, MATERIAL_REPORT_LEGACY)
                return None
            previous_mode = self.active_mode
            self._switch_mode_locked('qr', MATERIAL_REPORT_LEGACY)
            print(f'[按键] 进入扫码模式（再按 s 返回 {previous_mode}）')
            return previous_mode

    def camera_role(self):
        """现在该由哪台相机出图：'qr'（qr 模式，或预览中）或 'main'（识别
        相机）。调用方持有模式锁。FrameDispatcher 每圈都来问。"""
        return 'qr' if self.active_mode == 'qr' or self.qr_preview else 'main'

    def cycle_track_color(self):
        """窗口按 c 调这里：物料追踪模式下换下一种颜色（1→2→…→6→1）。"""
        # request_mode 自己获取锁，不能在持锁状态下调用。
        with self._lock:
            if not self.active_mode.startswith('material_track '):
                return
            next_color = self.track_color % 6 + 1
        self.request_mode(f'material_track {next_color}')


# ---------------------------------------------------------------------------
# FrameDispatcher：唯一打开、关闭相机的线程；先释放旧相机，再打开新相机。
# ---------------------------------------------------------------------------
class FrameDispatcher(threading.Thread):
    """相机分发线程：整个程序里只有它开关相机、读帧。

    为什么要只有一个线程碰相机：两台相机接在同一条 USB 2.0 总线上，带宽
    只够一台出图，同时开就报 Not enough bandwidth。所以这里保证任何时刻
    只有一台相机开着——先关旧的，等它真的关掉了，再开新的。
    每圈做三件事：问 ModeManager 现在该用哪台相机（camera_role）；相机
    不对就换；从相机取最新的一帧，投给当前模式的 worker。raw 模式没有
    worker，帧直接存到 latest_frame 给窗口显示。
    相机打不开、读不出帧不会报错退出，而是每秒重试。
    要调参看哪里：重试间隔 1 秒写在 run() 里；分辨率、帧率在 __init__。"""

    def __init__(self, manager, device, qr_device, width=640, height=480, fps=30):
        """manager：ModeManager；device、qr_device：两台相机的名字或节点
        （cam1、cam2 或 /dev/videoN）；width、height、fps：识别相机想要的
        分辨率和帧率（扫码相机固定 640x480@30）。"""
        super().__init__(daemon=True, name='frame-dispatcher')
        self.manager = manager
        # 两台相机各自的（设备, 宽, 高, 帧率）。'main' 是识别相机，'qr' 是扫码相机
        self.specs = {'main': (device, width, height, fps),
                      'qr': (qr_device, IMAGE_W, IMAGE_H, 30)}
        self._stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.latest_frame = None       # raw 模式下最新的一帧（给窗口显示）

    def run(self):
        """线程主体。cam 是当前的相机，role 是它的角色（'main' 或 'qr'）。"""
        cam = role = retry_role = None
        retry_at = 0.0
        waiting_close = False
        next_warn = 0.0
        try:
            while not self._stop_evt.is_set():
                with self.manager._lock:
                    wanted = self.manager.camera_role()
                # 需要的相机和现在开着的不一样：先关旧的。close() 返回 False
                # 表示还没关利索，等 50 毫秒再看，绝不在这时去开新的
                if cam is not None and (role != wanted or waiting_close or cam.needs_reopen):
                    with self.lock:
                        self.latest_frame = None
                    if cam.close() is False:
                        if not waiting_close:
                            print(f'[camera][等待] {role} 尚未释放，等待关闭')
                        waiting_close = True
                        self._stop_evt.wait(0.05)
                        continue
                    print(f'[camera] {role} 已关闭')
                    cam = role = None
                    waiting_close = False
                    retry_at = 0.0
                    continue  # 关闭期间可能又收到了模式命令，重新读取当前目标。
                # 还没有相机：打开现在需要的那台。打不开就每秒重试一次，
                # 同一条等待信息 5 秒内只打一次。每次打开前都重新按 USB ID
                # 解析一次设备节点
                if cam is None:
                    now = time.monotonic()
                    if retry_role == wanted and now < retry_at:
                        self._stop_evt.wait(0.02)
                        continue
                    retry_role, retry_at = wanted, now + 1.0
                    spec, *settings = self.specs[wanted]
                    try:
                        camera_name = 'cam1' if wanted == 'main' else 'cam2'
                        device, identity = _resolve_capture(spec, camera_name)
                        with self.manager._lock:
                            if wanted != self.manager.camera_role():
                                continue
                        cam = Camera(device, *settings, auto_reopen=False,
                                     validate_open=partial(_validate_capture,
                                                           expected=identity))
                    except (RuntimeError, cv2.error, OSError) as exc:
                        if now >= next_warn:
                            next_warn = now + 5.0
                            print(f'[camera][等待] {wanted}: {exc}')
                        continue
                    role = wanted
                    vid, pid = identity.usb_id
                    print(f'[camera] {role} 已打开: {device} {identity.product} {vid}:{pid}')
                    continue  # 不给已经切走的模式投递画面。

                # 取相机的最新一帧；没有新帧就等 5 毫秒
                frame, source_ns = cam.read_sample()
                if frame is None:
                    self._stop_evt.wait(0.005)
                    continue
                with self.manager._lock:
                    # 取帧和投递之间可能又切了模式，这里再确认一次
                    if role != self.manager.camera_role():
                        continue
                    base = self.manager.active_mode.split()[0]
                    if role == 'main':
                        with self.lock:
                            self.latest_frame = frame
                        if frame.shape[:2] != self.specs['main'][1:3][::-1]:
                            continue  # 不把分辨率不符的画面用于定位。
                    # 扫码相机出图时帧给扫码 worker（qr 模式或按 j 预览都一样）；
                    # 否则给当前模式的 worker。raw 模式没有 worker，只是存上面那帧
                    worker = self.manager.workers.get('qr' if role == 'qr' else base)
                    if worker is not None:
                        worker.submit(frame, source_ns)
        finally:
            # 程序退出：关相机
            if cam is not None:
                cam.close()

    def stop(self):
        """程序退出时调用：停分发线程。"""
        self._stop_evt.set()
        self.join(timeout=2.0)


# ---------------------------------------------------------------------------
def display_frame(manager, dispatcher):
    """窗口每帧调用一次：取当前模式的画面副本，在上面叠一行标题和一行按键
    提示，返回叠好字的画面（main 里再把它显示出来）。

    取的是副本：worker 的画布是工作线程自己的，窗口线程不能直接在上面画。
    标题的含义：
      圆环  MODE=ring FULL[line] yaw=1.90 ref=3/3
            FULL / PARTIAL（确认的组不足三个）/ NONE；[line] 表示 yaw 来自
            基准线、[baseline] 表示来自三环连线；ref 是精修成功的组数
      码垛  MODE=stacked TRACKING yaw=0.1 ref=3/3（没检出是 SEARCHING）
      转盘  MODE=turntable STABLE / ACQUIRING / SEARCHING
      物料  MODE=material_all 状态；追踪时后面跟状态名和目标质心 C=(x,y)
      扫码  MODE=qr LOCKED / SENT 以及解出的数字
    标题颜色：绿色 = 正常，橙色 = 等待，红色 = 出错（后面跟 ERROR - see
    terminal，具体错误看终端）。"""
    with manager._lock:
        mode = manager.active_mode
        base = mode.split()[0]
        if base != 'qr' and manager.qr_preview:
            worker = manager.workers['qr']
            with worker.lock:
                if worker.latest_canvas is not None:
                    return worker.latest_canvas.copy()
            canvas = np.zeros((IMAGE_H, IMAGE_W, 3), np.uint8)
            draw_debug_label(canvas, 'SCAN CAM opening... (j: back)', (8, 24))
            return canvas
        worker = manager.workers.get(base)
        canvas, sites, result, error = None, [], {}, ''
        stale_material = False
        ring_yaw_out, ring_line_source = None, 'none'
        if worker is not None:
            with worker.lock:
                canvas = worker.latest_canvas
                if canvas is not None:
                    canvas = canvas.copy()
                error = worker.last_error
                if base == 'ring':
                    sites = list(worker.latest_sites)
                    ring_yaw_out = getattr(worker, 'latest_yaw', None)
                    ring_line_source = getattr(worker, 'latest_line_source',
                                               'none')
                    ring_refined = getattr(worker, 'latest_refined', 0)
                else:
                    result = dict(worker.latest)
                if base == 'material_track' and worker.latest_source_ns:
                    stale_material = (time.monotonic_ns() - worker.latest_source_ns >
                                      worker.grasp_params.result_ttl_s * 1e9)
        elif base == 'raw':
            with dispatcher.lock:
                if dispatcher.latest_frame is not None:
                    canvas = dispatcher.latest_frame.copy()
    if canvas is None:
        canvas = np.zeros((IMAGE_H, IMAGE_W, 3), np.uint8)
    color = (0, 200, 255)
    # 下面按模式拼标题文字 info 和标题颜色 color
    if base == 'ring':
        # FULL 显示 worker 发布的 yaw（与 TX 一致，标题带线/基线来源）；
        # PARTIAL 无发布值时按坐标现算（与编码器回退一致）。
        yaw = ring_yaw_out if ring_yaw_out is not None else \
            (ring_yaw(sites) if len(sites) >= 2 else None)
        full = len(sites) == 3 and all(s['id'] for s in sites)
        status = 'FULL' if full else ('PARTIAL' if sites else 'NONE')
        src = f'[{ring_line_source}]' if full else ''
        yaw_txt = f'{yaw:.2f}' if yaw is not None else '--'
        # ref=精修成功的工位数/工位数
        info = (f'MODE=ring {status}{src} yaw={yaw_txt} '
                f'ref={ring_refined}/{len(sites)}')
        color = (0, 255, 0) if full else color
    elif base == 'turntable':
        status = ('STABLE' if result.get('stable') else
                  'ACQUIRING' if result.get('detected') else 'SEARCHING')
        info = f'MODE=turntable {status}'
        color = (0, 255, 0) if result.get('stable') else color
        # 转盘算法自己已在y=28画状态；公共标题另起一行。
    elif base in ('material_all', 'material_track'):
        status = result.get('status', 'WAITING')
        info = f'MODE={mode} {status}'
        if base == 'material_track':
            status = ('STALE FRAME' if stale_material else
                      result.get('state_name', 'WAITING'))
            info = f'MODE={mode} {status}'
            target = result.get('target')
            if target is not None:
                info += ' C=(%d,%d)' % tuple(round(v) for v in target.center)
        color = (0, 255, 0) if status in ('READY', 'DETECTED') else color
    elif base == 'stacked':
        status = 'TRACKING' if result.get('detected') else 'SEARCHING'
        info = f'MODE=stacked {status}'
        if result.get('detected'):
            yaw = result.get('station_yaw_deg')
            info += f' yaw={yaw:.1f}' if yaw is not None else ' yaw=--'
        # ref=精修成功的组数/确认组数
        info += (f" ref={result.get('refined_count', 0)}"
                 f"/{result.get('confirmed_count', 0)}")
        color = (0, 255, 0) if result.get('detected') else color
    elif base == 'qr':
        status = result.get('status', 'WAITING')
        digits = result.get('digits', '')
        info = f'MODE=qr {status}' + (f' {digits}' if digits else '')
        color = (0, 255, 0) if status in ('LOCKED', 'SENT') else (0, 200, 255)
    elif base == 'raw':
        info, color = 'MODE=raw CAMERA', (255, 255, 255)
    else:
        info = f'MODE={base} NOT IMPLEMENTED'
    if error:
        # worker 出过错：标题变红，提醒去看终端
        info += ' ERROR - see terminal'
        color = (0, 0, 255)
    if base in ('turntable', 'stacked'):
        # 转盘/码垛算法自己在 y=28 画状态；公共标题另起一行。
        title_y, help_y = 56, 80
    else:
        title_y, help_y = 24, 50
    draw_debug_label(canvas, info, (8, title_y), color, 0.52)
    # 按键提示行。各个键的作用见 handle_key、handle_scan_key 和 main 的窗口循环
    help_line = '0:raw 1:ring 2:all 3:track 4:turn 5:stk 6/s:qr j:view c:color q:quit'
    draw_debug_label(canvas, help_line, (8, help_y))
    if stale_material:
        # 覆盖旧画布上的READY提示，避免断流后窗口仍显示旧的放行结论。
        draw_debug_label(canvas, 'GRASP STALE FRAME - TX BLOCKED',
                         (8, 128), (0, 0, 255))
    return canvas


def handle_key(key, manager):
    """窗口按键：0~6 切模式，c 换追踪颜色。返回 True 表示用户要退出
    （按了 q 或 ESC）。"""
    if key in (ord('q'), 27):
        return True
    # 按键 → 模式名。3 按下去是 material_track，颜色用当前默认的
    key_map = {ord('0'): 'raw', ord('1'): 'ring', ord('2'): 'material_all',
               ord('3'): 'material_track', ord('4'): 'turntable',
               ord('5'): 'stacked', ord('6'): 'qr'}
    if key in key_map:
        manager.request_mode(key_map[key])
    elif key == ord('c'):
        manager.cycle_track_color()
    return False


def handle_scan_key(key, manager, prev_mode):
    """s 键：进入扫码模式；再按一次回到进入前的模式。

    返回 (是否消费了该键, 新的 prev_mode)。prev_mode 由调用方保存；用串口
    进入扫码时它为 None，此时按 s 退回 raw（相机预览）。
    """
    if key != ord('s'):
        return False, prev_mode
    return True, manager.toggle_scan(prev_mode)


def parse_args():
    """命令行参数。按用途分四类：

    相机：--device（识别相机）、--qr-device（扫码相机）、--calib（标定文件）、
          --width / --height / --fps
    启动：--start-mode（启动后进哪个模式，默认 raw）、--serial / --no-serial
          （串口设备 / 不用串口）、--baudrate、--display（带调试窗口）
    各模式的调参：圆环 --blur、--no-refine；扫码 --qr-confirm、--qr-repeat、
          --qr-zoom；物料 --material-config（阈值文件）、--track-color、
          --grasp-*（每个夹取参数一个，名字同 GraspParams 的字段，下划线换成
          横线，例如 --grasp-result-ttl-s）
    运行 python3 logistics_vision_main.py -h 能列出全部参数和默认值。"""
    p = argparse.ArgumentParser(
        description='单进程多模式视觉主程序（无 ROS2）：圆环/物料/转盘')
    p.add_argument('--device', default='cam1',
                   help='识别主相机 cam1（HJ USB 2.0，模式 0~5）。'
                        '可优先指定路径，打开前后校验 USB ID')
    p.add_argument('--qr-device', default='cam2',
                   help='扫码相机 cam2（UNIQUESKY）。可优先指定路径，'
                        '首帧 0x19 完整写出后锁定至进程退出')
    p.add_argument('--qr-confirm', type=int, default=1,
                   help='同一任务码连续识别 N 次才算一次扫码（默认 1=解出即发）')
    p.add_argument('--qr-repeat', type=int, default=0,
                   help='首帧写出后额外重发次数（默认 0），STM32 切到下一模式后停发')
    p.add_argument('--qr-zoom', action='store_true',
                   help='开启“放大 2 倍”补救检测（本机约 1s/次，默认关）')
    p.add_argument('--calib', default='/home/sunrise/logistics_vision_data/'
                                      'calibration/camera_640x480.yaml',
                   help='识别模式相机的标定文件')
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=480)
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--blur', type=int, choices=(3, 5, 7), default=3)
    p.add_argument('--no-refine', action='store_true',
                   help='关闭圆环组精修（各环各自出圆后合成圆心），圆环和码垛'
                        '模式都只用霍夫结果；圆环模式每帧省约 36ms')
    p.add_argument('--start-mode', default='raw',
                   choices=('raw', 'ring', 'material_all', 'material_track',
                            'turntable', 'stacked', 'qr'),
                   help='上电初始模式（默认 raw=上电静默，等 STM32 命令）')
    p.add_argument('--serial', default='/dev/ttyS1',
                   help='STM32 串口（与 ROS 桥一致）')
    p.add_argument('--no-serial', action='store_true',
                   help='禁用串口（纯视觉调试）')
    p.add_argument('--material-config', default=DEFAULT_CONFIG,
                   help='物料六色 HSV 阈值 JSON；首次进入物料模式时加载')
    p.add_argument('--track-color', type=int, choices=range(1, 7), default=1,
                   help='启动物料跟踪颜色（默认1红色；运行时c循环切色）')
    # 夹取参数集中定义于GraspParams，命令行同名映射，避免两套默认值。
    for name, value in vars(GraspParams()).items():
        p.add_argument('--grasp-' + name.replace('_', '-'), type=type(value),
                       default=value, help=f'夹取参数{name}（默认{value}）')
    p.add_argument('--baudrate', type=int, default=115200)
    p.add_argument('--display', action='store_true',
                   help='调试窗口（raw/圆环/物料/转盘）')
    return p.parse_args()


def main():
    """启动流程：① 解析参数，把 kill / Ctrl+C 变成正常退出（这样才能走收尾
    流程把相机关掉）；② 定霍夫参数；③ 按 USB ID 找两台相机；④ 建去畸变器
    和各模式的 worker；⑤ 建模式管理器和发送线程；⑥ 需要时建串口线程；
    ⑦ 启动各线程；⑧ 有 --display 就进窗口循环，没有就挂着等退出信号。"""
    args = parse_args()
    # 命令行上的 --grasp-* 收集成抓取参数（定义在 material_grasp.py）
    grasp_params = GraspParams(**{name: getattr(args, 'grasp_' + name)
                                  for name in vars(GraspParams())})
    # SIGTERM/SIGINT 转 SystemExit：所有线程为 daemon，主线程退出即收尾
    import signal
    signal.signal(signal.SIGTERM, lambda s, f: sys.exit(0))
    signal.signal(signal.SIGINT, lambda s, f: sys.exit(0))

    # 圆环模式（码垛模式另有一份数值相同的）用的霍夫参数。每个参数的含义和
    # 调整方向见 ring_hough_standalone.py 的 RingDetector.__init__，速查：
    #   param2  票数阈值 60：检不到圆 → 调小；假圆多 → 调大
    #   param1  Canny 高阈值 210：环线很淡、检不到 → 调小
    #   min_r / max_r  圆的半径范围 28~90 像素：相机高度变了要改
    #   min_dist  60：同一组同心环里只留得票最高的一个圆（所以另加了精修）
    #   coverage  覆盖率门槛 0.7：有边缘的扇区要占七成才算真圆
    #   scale 1.0 不缩放；roi False 不锁局部区域
    det_args = argparse.Namespace(
        scale=1.0, roi=False, roi_full_scan_interval=15,
        min_dist=60.0, min_r=28, max_r=90, dp=1.0,
        param1=210.0, param2=60.0, no_verify=False, coverage=0.7,
        merge_dist=20.0)

    device_path, device_desc = resolve_camera(args.device, 'cam1')
    qr_path, qr_desc = resolve_camera(args.qr_device, 'cam2')
    print(f'[camera] 识别相机 {args.device} -> {device_path}（{device_desc}）')
    print(f'[camera] 扫码相机 {args.qr_device} -> {qr_path}（{qr_desc}）')

    und = Undistorter(args.calib, (args.width, args.height))
    ring_worker = RingModeWorker(und, det_args, blur_k=args.blur,
                                 refine=not args.no_refine)
    turntable_worker = TurntableWorker(und)
    stacked_worker = StackedModeWorker(und, refine=not args.no_refine)
    qr_worker = QrScanner(confirm=args.qr_confirm, zoom=args.qr_zoom, single_result=True)
    qr_worker.start()
    # ModeManager 与 VisionPublisher 互相引用：先建 Manager（publisher 占位），
    # 再建 Publisher 并回填——request_mode 只在两者就绪后才可能被调用
    # 每种模式一个 worker，键名就是模式名。material_all 和 material_track
    # 用同一个类，后者多带 track=True 和抓取参数
    workers = {'ring': ring_worker, 'turntable': turntable_worker,
               'stacked': stacked_worker, 'qr': qr_worker,
               'material_all': MaterialModeWorker(und, args.material_config),
               'material_track': MaterialModeWorker(und, args.material_config,
                                                     track=True,
                                                     grasp_params=grasp_params)}
    manager = ModeManager(args.start_mode, workers,
                          publisher=None,
                          serial_enabled=args.no_serial is False,
                          track_color=args.track_color)
    publisher = VisionPublisher(serial_link=None, workers=workers,
                                mode_manager=manager)
    manager.publisher = publisher
    publisher.qr_repeat = max(0, args.qr_repeat)
    if os.path.abspath(device_path) == os.path.abspath(qr_path):
        print('[main][警告] --device 与 --qr-device 相同，'
              '请核对相机配置')

    serial_link = None
    if not args.no_serial:
        # 串口线程收到模式命令 → 通过这个回调交给模式管理器去切模式
        serial_link = SerialLink(args.serial, args.baudrate,
                                 on_mode=manager.request_serial_mode)
        publisher.link = serial_link

    if serial_link is not None:
        serial_link.start()
    publisher.start()
    dispatcher = FrameDispatcher(manager, args.device, args.qr_device,
                                 args.width, args.height, args.fps)
    dispatcher.start()

    print(f'[main] 运行中：模式={args.start_mode} 串口='
          f'{"关" if serial_link is None else args.serial} '
          f'识别相机={device_path} 扫码相机={qr_path}'
          f'（Ctrl+C 退出；--display 时按 q 退出）')

    try:
        if args.display:
            cv2.namedWindow('Logistics Vision Main', cv2.WINDOW_AUTOSIZE)
            scan_prev = None
            while True:
                # 每圈：等 30 毫秒看有没有按键 → 处理按键 → 刷新一次画面
                key = cv2.waitKey(30) & 0xFF
                if key == ord('j'):
                    manager.toggle_qr_preview()
                else:
                    consumed, scan_prev = handle_scan_key(key, manager, scan_prev)
                    if not consumed and handle_key(key, manager):
                        break
                cv2.imshow('Logistics Vision Main', display_frame(manager, dispatcher))
        else:
            threading.Event().wait()    # 无窗口：阻塞至 SIGTERM/SIGINT
    finally:
        # 收尾顺序：先停分发线程（它会关相机）和发送、串口线程，再关各模式
        # 的 worker，最后关窗口
        dispatcher.stop()
        publisher.stop()
        if serial_link is not None:
            serial_link.stop()
        for worker in workers.values():
            worker.close()
        cv2.destroyAllWindows()
        print('[main] 已退出')


if __name__ == '__main__':
    main()
