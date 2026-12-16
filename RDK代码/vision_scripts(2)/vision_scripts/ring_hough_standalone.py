#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ring_hough_standalone.py —— 独立圆环识别（经典梯度霍夫，无 ROS2）

快速导读（2026-12-06 补）：
① 这个文件是干什么的：圆环检测的“内核”。主程序从这里 import 四样东西：
   RingDetector（霍夫找圆 + 覆盖率验证 + 同心分组）、GroupTracker（跟踪器）、
   select_three（从环组里挑出三个工位），以及从 camera_base 转手的
   Camera、Undistorter。圆环模式和码垛模式用的都是这一套。
   它自己也能单独运行：打开相机，在一个能按键实时调霍夫参数的窗口里调试；
   或者喂一张图片离线出结果。注意：单独运行时只用霍夫，没有接圆环组精修
   （ring_refine.py）；要看精修后的效果，用主程序的圆环模式。
② 在主程序里的位置：RingModeWorker（圆环）和 StackedDetector（码垛）每帧
   依次调 RingDetector.detect() → GroupTracker.update() → select_three()。
③ 数据怎么流：一帧灰度图 → 霍夫找出一堆圆 → 覆盖率验证去掉假圆 →
   同心分组成“环组” → 跟踪器确认 → 选出三工位。
④ 要调参看哪里：霍夫参数的含义写在 RingDetector.__init__（主程序里这些
   参数写在 main 的 det_args）；跟踪器参数在 GroupTracker.__init__；三工位
   筛选在 select_three。单独运行时的命令行参数见 parse_args()。
⑤ 相关文件：camera_base.py（相机、去畸变）、ring_refine.py（圆心精修）、
   line_yaw.py（基准线定 yaw）、logistics_vision_main.py、stacked_detector.py。

以下是原有的详细说明：

用途：
    独立脚本（无 ROS），依赖 opencv-python + numpy + 同目录 camera_base.py。
    用 cv2.HoughCircles 的经典梯度法（HOUGH_GRADIENT）识别场地圆环组
    （粗加工区/暂存区的 1~6 号同心圆环），并显示调试画面。

摄像头与去畸变与 logistics_ws 现役链路一致（实现在 camera_base.py，
2026-10-29 迁入 vision_scripts 时与 material 系脚本改为共享同一份）：
    - 打开方式照搬 camera_capture_node.py：CAP_V4L2，MJPG → 640x480 → 30fps
      （set 顺序保持 FOURCC → WIDTH → HEIGHT → FPS，C100 实测可行顺序）
    - 去畸变照搬 camera_undistort_node.py：读 camera_640x480.yaml，
      getOptimalNewCameraMatrix(alpha=0) + initUndistortRectifyMap(CV_16SC2)
      预计算 map 只算一次，每帧仅 remap(INTER_LINEAR)；
      yaml 缺失时回退到内嵌的同数值标定。

识别链路（每帧）：
    最新帧 → 去畸变 → 5x5 高斯 + CLAHE → 搜索区域(全图/ROI) → 梯度霍夫
    → 覆盖率验证 → 同心聚类 → 时域跟踪确认
    → 三环组判定(ID1/2/3) + yaw → 标注显示

关键机制：
    1. 后台线程只保留最新帧，处理不排队；
    2. 去畸变 map 预计算（CV_16SC2）；
    3. 高斯模糊（--blur 3/5/7，b 键运行时 3/5 切换）+ CLAHE(clip=3.0)
       应对局部反光（c 键 A/B 对比，--no-clahe 关闭）；环线在 640x480 下
       仅约 1.6px：核越大视觉越粗、霍夫票越少（blur_node 实测 3x3 保留
       97% 边缘、5x5 起变软、7x7 只剩 22%），默认 5x5 抑噪，求环线细腻
       用 --blur 3；若虚线外圈漏检可运行时收紧 param2；
    4. 霍夫半径窗 [minR, maxR] 收紧是耗时大头；--scale 0.5 半分辨率粗定位；
    5. --roi 确认后锁定局部检测，每 N 帧全图复查（复刻 hough_classic _search）；
    6. 覆盖率验证在搜索分辨率上做（霍夫在哪张图找到的圆就在哪张图验证）；
    7. 时域跟踪 GroupTracker（ROS RingTracker 语义）：最近邻关联 + EMA
       （--smooth 新值权重，默认 0.5 低延迟）+ hits>=8 确认（--confirm）+
       连丢 3 帧命中史清零（--miss-tol，防间歇假组攒数）+ 连丢 8 帧删除
       （--remove-misses）；确认后丢失 <=2 帧仍显示（比 ROS 宽松处，防真组
       单帧丢失闪烁）；
    8. 三环组判定 select_three（ROS ring_geometry 逐行移植）：间距
       152.1px±20%、等距比 >=0.85、共线度 <=0.08，评分最小者胜出；
       左→右 ID1/ID2/ID3；yaw=基线角 atan2(dy,dx)（右/下为正）；
    9. （2026-11-14 已删除）黑线辅助 LineAssist 自本脚本移除——主程序
       圆环模式改用码垛式基准线定 yaw（line_yaw.BandLineFinder，见
       logistics_vision_main.py RingModeWorker：线角优先、基线角兜底、
       无冻结状态），本脚本回归纯圆环检测与调试用途。

调试画面（cv2.imshow）：
    暗红细圈=原始霍夫圆；暗黄圈=未确认轨迹；
    绿色粗圈+ID1/2/3=确认三工位（PARTIAL 时暗黄绿 S 编号）；
    底部状态行 RING FULL/PARTIAL/NONE yaw=xx.xx；
    按键：q/ESC 退出，p 暂停，s 截图，w/e 调 param2 ±5，a/d 调 param1 ±10，
    v 切换覆盖率验证，c 切换 CLAHE，r 切换 ROI。

示例：
    python3 ring_hough_standalone.py
    python3 ring_hough_standalone.py --device /dev/video1 --scale 0.5 --roi
    python3 ring_hough_standalone.py --image test.png        # 离线测试单张图
"""

import argparse
import math
import os
import signal
import sys
import time
from itertools import combinations

import cv2
import numpy as np

# 相机采集与去畸变：vision_scripts 文件夹共享模块（行为与迁移前内嵌
# 实现逐行一致：V4L2+MJPG+640x480@30、最新帧信箱、自救重开、map 预计算）
from camera_base import Camera, Undistorter, DEFAULT_CALIB

WINDOW_NAME = 'Ring Hough Standalone'

# 三工位圆环组中心间距参考值（150mm × 1.014 mm/px，见 validate_node.py）
EXPECTED_SPACING_PX = 152.1


# ---------------------------------------------------------------------------
# 圆环检测：梯度霍夫 + 覆盖率验证 + 同心聚类
# ---------------------------------------------------------------------------
def circle_coverage(canny, cx, cy, r, sectors=12, samples=30):
    """圆周覆盖率：12 扇区 × 每扇区 30 点采样，命中边缘的扇区占比。
    对应 ring_geometry.circle_groups 的轻量版（0.2ms 量级）。

    用途：验证霍夫找出的圆是不是真的有一圈边缘。做法是沿圆周均匀取 360
    个点，分成 12 个扇区，看每个扇区里有没有点正好落在 Canny 边缘图上。
    返回有边缘的扇区占多少（0~1）：真圆接近 1，凭空冒出来的假圆很低。
    cx、cy、r 用的是 canny 这张图自己的坐标。"""
    total = sectors * samples
    angs = np.arange(total, dtype=np.float64) * (2.0 * math.pi / total)
    h, w = canny.shape[:2]
    xs = np.clip(np.round(cx + r * np.cos(angs)).astype(np.int32), 0, w - 1)
    ys = np.clip(np.round(cy + r * np.sin(angs)).astype(np.int32), 0, h - 1)
    hits = canny[ys, xs] > 0
    return hits.reshape(sectors, samples).any(axis=1).mean()


def group_circles(circles, merge_dist=20.0):
    """同心聚类：圆心距 ≤ merge_dist 的圆并为一组（并查集思想的贪心实现）。
    输出 [{'cx','cy','r_inner','r_outer','members'}]，纯内存操作，开销可忽略。

    用途：一组圆环是很多个同心圆，霍夫可能找出其中的一个或几个，圆心都
    挤在同一个小范围内。这里把圆心相距不超过 merge_dist（像素）的圆归成
    一个“环组”：组的圆心取各成员圆心的中位数，r_inner / r_outer 是组里
    最小 / 最大的半径，members 是成员 (x, y, r) 列表。"""
    groups = []           # 每项: {'cx','cy','members':[ (x,y,r), ... ]}
    # 从半径最大的圆开始放：大圆先占住位置，后面的小圆往它身上并
    for x, y, r in sorted(circles, key=lambda c: -c[2]):
        placed = False
        for g in groups:
            if math.hypot(x - g['cx'], y - g['cy']) <= merge_dist:
                g['members'].append((x, y, r))
                xs = [m[0] for m in g['members']]
                ys = [m[1] for m in g['members']]
                g['cx'], g['cy'] = float(np.median(xs)), float(np.median(ys))
                placed = True
                break
        if not placed:
            groups.append({'cx': float(x), 'cy': float(y),
                           'members': [(x, y, r)]})
    for g in groups:
        rs = [m[2] for m in g['members']]
        g['r_inner'], g['r_outer'] = float(min(rs)), float(max(rs))
    return groups


def select_three(groups, image_width=640,
                 expected_spacing=EXPECTED_SPACING_PX, spacing_gate=False,
                 tolerance=0.2, min_span_ratio=0.35,
                 max_collinearity=0.08):
    """三工位三元组筛选（cyqm ring_station_detector._select_triple 移植
    + 可选绝对间距门）。

    用大白话说：确认的环组可能不止三个（有假组），这里每三个一组地去试，
    哪一组最像“场地上的三个工位”就选哪一组。像不像看四道门（过了才有
    资格）和一个打分（分越低越好）：
    门（全部通过才入选）：
    - 跨度下限：span >= image_width × min_span_ratio——挤在角落、间距碰巧
      合格的假三元组一票否决；
    - 中点分数：中点在两端连线上的投影分数落在 0.2~0.8——取代旧的
      "等距比 >=0.85" 硬门（斜视时近端间距天然小于远端，硬门会误杀真实
      三元组；透视不平衡改由评分中的间距平衡项惩罚）；
    - 共线度 <= max_collinearity；
    - 绝对间距门（可选，--spacing-gate 开启才生效）：
      |avg − 期望间距| <= 期望间距 × tolerance。
    评分（越小越好，cyqm 公式）：
      8.0×共线度 + 0.35×|log(间距比)| + 2.0×环径惩罚 − 0.015×同心支持数；
      环径惩罚：每环 2×r_outer 与该环间距之比超出 [0.25, 1.10] 的部分求和，
      把环尺寸与工位间距绑定的物理一致性检查。
    返回 (按 x 排序三元组 | None, (first, second, col, 基线角deg) | None,
    其余组)。"""
    best = None      # 目前最好的一组：(得分, 按x排好的三个环组, (左间距, 右间距, 共线度, 连线角度))
    for triple in combinations(groups, 3):
        pts = list(triple)
        # 最远点对作为端点（cyqm 原逻辑：三点斜排时最远对未必是 x 两端）
        span, ia, ic = max(
            (math.hypot(pts[a]['cx'] - pts[b]['cx'],
                        pts[a]['cy'] - pts[b]['cy']), a, b)
            for a in range(3) for b in range(a))
        if span < image_width * min_span_ratio or span <= 0:
            continue
        ib = 3 - ia - ic
        p1, pm, p2 = pts[ia], pts[ib], pts[ic]
        lx, ly = p2['cx'] - p1['cx'], p2['cy'] - p1['cy']
        ox, oy = pm['cx'] - p1['cx'], pm['cy'] - p1['cy']
        # fraction：中间那个点在两端连线上的位置，0.5 是正中间。限制在
        # 0.2~0.8 之间，太靠边的说明不是“中间工位”
        fraction = (ox * lx + oy * ly) / (span * span)
        if not 0.2 < fraction < 0.8:
            continue
        # col：共线度 = 中间点到两端连线的垂直距离 ÷ 跨度。越小三点越在一条线上
        col = abs(lx * oy - ly * ox) / (span * span)
        if col > max_collinearity:
            continue
        # 按从左到右排好，算相邻两个工位的间距
        ordered = sorted(pts, key=lambda g: g['cx'])
        first = math.hypot(ordered[1]['cx'] - ordered[0]['cx'],
                           ordered[1]['cy'] - ordered[0]['cy'])
        second = math.hypot(ordered[2]['cx'] - ordered[1]['cx'],
                            ordered[2]['cy'] - ordered[1]['cy'])
        avg = (first + second) / 2
        if spacing_gate and abs(avg - expected_spacing) > \
                expected_spacing * tolerance:
            continue
        # 环径惩罚：每个环的直径（2×最外环半径）和它旁边的工位间距之比应该在
        # 0.25~1.10 之间。对不上说明环的大小和间距不配（比如把别的小圆当成了工位）
        diameter_penalty = 0.0
        for item, spacing in zip(ordered, (first, avg, second)):
            ratio = (2.0 * item['r_outer']) / spacing if spacing > 0 else 99.0
            if ratio < 0.25:
                diameter_penalty += 0.25 - ratio
            elif ratio > 1.10:
                diameter_penalty += ratio - 1.10
        # support：三个环组里一共多少个成员圆，越多越可信，所以打分里减一点
        support = sum(len(g.get('members', [])) or 1 for g in ordered)
        # 总分（越低越好）：共线度 + 两个间距相差多少 + 环径惩罚 − 成员数奖励
        score = (8.0 * col + 0.35 * abs(math.log(first / second)) +
                 2.0 * diameter_penalty - 0.015 * support)
        if best is None or score < best[0]:
            best = (score, ordered, (first, second, col, math.degrees(
                math.atan2(ordered[2]['cy'] - ordered[0]['cy'],
                           ordered[2]['cx'] - ordered[0]['cx']))))
    if best is None:
        return None, None, list(groups)
    return best[1], best[2], [g for g in groups if g not in best[1]]


def baseline_yaw(sites):
    """工位基线角（ROS ring_serial_protocol.ring_yaw 移植）：
    最左→最右站点连线的 atan2 角度，图像系右/下为正，(-90,90) 度。"""
    pts = sorted((float(g['cx']), float(g['cy'])) for g in sites)
    if len(pts) < 2 or pts[0] == pts[-1]:
        return None
    return math.degrees(math.atan2(pts[-1][1] - pts[0][1],
                                   pts[-1][0] - pts[0][0]))


class GroupTracker:
    """时域稳定层（ROS RingTracker 语义移植，防间歇假组）。

    用大白话说：霍夫每一帧找出的环组都不太一样——这帧多一个假圆、下帧少
    一个。跟踪器给每个环组建一条“轨迹”，逐帧维护它：
      - 这一帧的环组离哪条旧轨迹最近（assoc_dist 以内），就归到那条轨迹上；
      - 每条轨迹把几帧的圆心平滑一下，输出更稳的圆心；
      - 一条新轨迹要累计命中 confirm_hits 帧才算“确认”，偶尔冒出来的假圆
        攒不够数；
      - 连续好几帧没对上，就清零或删掉。
    只有“已确认”的轨迹才交给后面当工位用。

    要调参看哪里：
      confirm_hits  启动时出结果慢 → 调小；静止时也偶尔冒出假工位 → 调大
      assoc_dist    必须小于工位间距（152 像素），否则相邻工位会并成一条轨迹
      alpha、beta   小车运动时圆心明显滞后 → 调大（跟得快，但更抖）；
                    静止时抖 → 调小
      jump_reset    小车突然大范围移动，圆心“慢慢滑过去” → 调小（更快吸附）
    开了圆环组精修之后，输出的圆心是精修算出来的，这里的平滑只影响给精修
    的初值，所以平滑参数不像以前那么关键。

    以下是原有的逐条说明：
    - 最近邻关联（assoc_dist 内贪心配对）+ 圆心平滑（--smooth-mode 选择）：
        ema：smoothed = w*new + (1-w)*smoothed（w=--smooth，1=不平滑）；
        median：最近 --median-window 帧原始位置的分量中位数（压尖峰最强，
                但运动时滞后大，适合纯静态观察）；
        alphabeta：常速模型 α-β 滤波（默认，2026-10-28 实测帕累托优于
                EMA w=0.5：静止抖动 −41%、运动偏差 −26%；匀速跟随好）；
    - 半径通道一律弱滤波（EMA w=0.5，突变 >8px 吸附）——半径波动不影响圆心；
    - 中心跳变 >jump_reset 直接吸附并复位滤波器状态；
    - 新轨迹累计 hits >= confirm_hits（ROS 默认 8）才确认；
    - 连丢 > miss_tol 帧命中史清零（防间歇假组攒数，ROS 同款机制）；
    - 连丢 > remove_misses 帧删除轨迹；
    - 已确认轨迹丢失 <= display_hold 帧内仍输出（比 ROS 的 misses==0 宽松，
      防真组单帧丢失造成画面闪烁）；
    - 输出按中心 x 从左到右排序；另维护 yaw 的 EMA（跳变 >15° 吸附）。
    """

    def __init__(self, assoc_dist=60.0, confirm_hits=8, miss_tol=3,
                 remove_misses=8, display_hold=2, smooth_w=0.5,
                 jump_reset=20.0, smooth_mode='alphabeta',
                 median_window=7, alpha=0.3, beta=0.15,
                 kalman_q=0.15, kalman_r=4.8):
        """各参数的含义：
        assoc_dist=60.0   帧间关联距离（像素）：新环组离旧轨迹这么近才算同一个
        confirm_hits=8    累计命中这么多帧才确认
        miss_tol=3        连丢超过这么多帧，命中计数清零
        remove_misses=8   连丢超过这么多帧，删除轨迹
        display_hold=2    已确认的轨迹丢这么多帧以内仍然照常输出
        smooth_w=0.5      ema 平滑的新值权重（0~1，越大越跟手）
        jump_reset=20.0   圆心一帧跳了超过这么多像素，直接吸附到新位置
        smooth_mode       'ema' / 'median' / 'alphabeta' / 'kalman'
        median_window=7   median 方式取最近几帧
        alpha=0.3, beta=0.15   alphabeta 的位置增益、速度增益
        kalman_q=0.15, kalman_r=4.8  kalman 的过程噪声、测量噪声（像素²）"""
        self.assoc_dist = assoc_dist
        self.confirm_hits = confirm_hits
        self.miss_tol = miss_tol
        self.remove_misses = remove_misses
        self.display_hold = display_hold
        self.w = smooth_w
        self.jump_reset = jump_reset
        self.smooth_mode = smooth_mode
        self.median_window = median_window
        self.alpha = alpha
        self.beta = beta
        self.kalman_q = kalman_q
        self.kalman_r = kalman_r
        self.tracks = []          # {'cx','cy','r_inner','r_outer','hits','missed'}
        self.last_confirmed = []  # 上帧确认轨迹快照
        self.smoothed_yaw = None

    # 完整卡尔曼常量矩阵（CV 模型，dt=1 帧）
    _KF_F = np.array([[1, 0, 1, 0], [0, 1, 0, 1],
                      [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)
    _KF_H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
    _KF_QBLOCK = np.array([[0.25, 0, 0.5, 0], [0, 0.25, 0, 0.5],
                           [0.5, 0, 1.0, 0], [0, 0.5, 0, 1.0]], dtype=float)

    def _kalman_predict(self, x, P):
        """kalman 模式用：按匀速模型预测下一帧的位置 x 和不确定度 P。"""
        Q = self.kalman_q * self._KF_QBLOCK
        x = self._KF_F @ x
        P = self._KF_F @ P @ self._KF_F.T + Q
        return x, P

    def _kalman_update(self, x, P, z):
        """kalman 模式用：用这一帧测到的位置 z 修正预测。"""
        H = self._KF_H
        y = np.array(z, dtype=float) - H @ x
        S = H @ P @ H.T + self.kalman_r * np.eye(2)
        K = P @ H.T @ np.linalg.inv(S)
        x = x + K @ y
        P = (np.eye(4) - K @ H) @ P
        return x, P

    def _smooth_center(self, t, g, jumped):
        """按 smooth_mode 更新轨迹圆心（jumped=吸附时复位滤波状态）。"""
        gx, gy = g['cx'], g['cy']
        if jumped:
            t['cx'], t['cy'] = gx, gy
            t['_hist'] = [(gx, gy)]
            t['_fx'] = np.array([gx, gy], dtype=float)
            t['_fv'] = np.zeros(2)
            t['_kx'] = np.array([gx, gy, 0.0, 0.0])
            t['_kP'] = np.eye(4) * 10.0
            return
        # median：取最近几帧坐标的中位数，抗单个坏点最强，但动起来滞后大
        if self.smooth_mode == 'median':
            hist = t.get('_hist') or [(gx, gy)]
            hist.append((gx, gy))
            t['_hist'] = hist[-self.median_window:]
            arr = np.asarray(t['_hist'], dtype=float)
            t['cx'] = float(np.median(arr[:, 0]))
            t['cy'] = float(np.median(arr[:, 1]))
        # alphabeta（默认）：假设圆心在做匀速运动，用位置增益 alpha、速度增益
        # beta 修正预测。静止时抖得小，动起来也跟得上
        elif self.smooth_mode == 'alphabeta':
            fx = t.get('_fx')
            if fx is None:
                fx = np.array([gx, gy], dtype=float)
                fv = np.zeros(2)
            else:
                fv = t.get('_fv', np.zeros(2))
                resid = np.array([gx, gy], dtype=float) - (fx + fv)
                fx = fx + fv + self.alpha * resid
                fv = fv + self.beta * resid
            t['_fx'], t['_fv'] = fx, fv
            t['cx'], t['cy'] = float(fx[0]), float(fx[1])
        # kalman：完整的卡尔曼滤波，丢帧时按速度外推
        elif self.smooth_mode == 'kalman':
            kx = t.get('_kx')
            if kx is None:
                kx = np.array([gx, gy, 0.0, 0.0])
                kP = np.eye(4) * 10.0
            else:
                kx, kP = self._kalman_predict(kx, t['_kP'])
                kx, kP = self._kalman_update(kx, kP, (gx, gy))
            t['_kx'], t['_kP'] = kx, kP
            t['cx'], t['cy'] = float(kx[0]), float(kx[1])
        else:                                   # ema（原有行为）
            w = self.w
            t['cx'] = w * gx + (1 - w) * t['cx']
            t['cy'] = w * gy + (1 - w) * t['cy']

    def update(self, groups):
        """喂进这一帧的环组列表（group_circles 的输出），返回
        (已确认的轨迹列表, 还没确认的候选列表)，都按 x 从左到右排好。
        一条轨迹是一个字典：cx、cy 平滑后的圆心；r_inner、r_outer 平滑后的
        半径；hits 累计命中数；missed 连丢数。"""
        # 1) 贪心最近邻关联
        pairs = []
        for ti, t in enumerate(self.tracks):
            for gi, g in enumerate(groups):
                d = math.hypot(g['cx'] - t['cx'], g['cy'] - t['cy'])
                if d <= self.assoc_dist:
                    pairs.append((d, ti, gi))
        pairs.sort()
        used_t, used_g = set(), set()
        for d, ti, gi in pairs:
            if ti in used_t or gi in used_g:
                continue
            used_t.add(ti)
            used_g.add(gi)
            t, g = self.tracks[ti], groups[gi]
            if d > self.jump_reset:                     # 大幅移动：吸附+复位滤波
                self._smooth_center(t, g, jumped=True)
                t['r_inner'], t['r_outer'] = g['r_inner'], g['r_outer']
            else:
                self._smooth_center(t, g, jumped=False)
                # 半径弱滤波：EMA w=0.5；突变 >8px（NMS 内外圈胜者翻转）直接吸附
                if abs(g['r_inner'] - t['r_inner']) > 8:
                    t['r_inner'] = g['r_inner']
                else:
                    t['r_inner'] = 0.5 * g['r_inner'] + 0.5 * t['r_inner']
                if abs(g['r_outer'] - t['r_outer']) > 8:
                    t['r_outer'] = g['r_outer']
                else:
                    t['r_outer'] = 0.5 * g['r_outer'] + 0.5 * t['r_outer']
            t['hits'] += 1
            t['missed'] = 0
        # 2) 未关联轨迹：计丢失；连丢超容忍帧数命中史清零（防假组攒数）
        for ti, t in enumerate(self.tracks):
            if ti not in used_t:
                t['missed'] += 1
                if t['missed'] > self.miss_tol:
                    t['hits'] = 0
                if self.smooth_mode == 'kalman' and '_kx' in t:
                    # 丢帧仅预测：按速度外推保持位置连续；P 增大→恢复后增益自动升高
                    t['_kx'], t['_kP'] = self._kalman_predict(t['_kx'], t['_kP'])
                    t['cx'], t['cy'] = float(t['_kx'][0]), float(t['_kx'][1])
        # 3) 删除超时轨迹
        self.tracks = [t for t in self.tracks
                       if t['missed'] <= self.remove_misses]
        # 4) 未配对的检出组建新轨迹
        for gi, g in enumerate(groups):
            if gi not in used_g:
                self.tracks.append({'cx': g['cx'], 'cy': g['cy'],
                                    'r_inner': g['r_inner'],
                                    'r_outer': g['r_outer'],
                                    'hits': 1, 'missed': 0})
        # 5) 确认/候选划分（确认轨迹允许 display_hold 帧内的短暂丢失）
        confirmed = [t for t in self.tracks
                     if t['hits'] >= self.confirm_hits
                     and t['missed'] <= self.display_hold]
        confirmed_ids = {id(t) for t in confirmed}
        candidates = [t for t in self.tracks if id(t) not in confirmed_ids]
        confirmed.sort(key=lambda t: t['cx'])
        candidates.sort(key=lambda t: t['cx'])
        self.last_confirmed = list(confirmed)
        return confirmed, candidates

    def smooth_yaw(self, angle):
        """yaw 的 EMA；跳变 >15° 或清空（PARTIAL/NONE）时直接置值/复位。

        angle 是这一帧测到的角度（度），没测到传 None。返回平滑后的角度。"""
        if angle is None:
            self.smoothed_yaw = None
            return None
        if self.smoothed_yaw is None or abs(angle - self.smoothed_yaw) > 15:
            self.smoothed_yaw = angle
        else:
            self.smoothed_yaw += self.w * (angle - self.smoothed_yaw)
        return round(self.smoothed_yaw, 2)


class RingDetector:
    """封装霍夫参数与搜索区域（全图 / ROI / 缩放）状态。

    这是圆环检测的第一步：用霍夫变换在图里找圆。霍夫找圆的思路是——先用
    Canny 找出所有边缘点，每个边缘点“投票”给它可能在的各种圆（圆心位置 ×
    半径），得票多的就是圆。所以有两个最重要的门槛：边缘算不算边缘
    （param1），和得多少票才算圆（param2）。"""

    def __init__(self, args):
        """args 是一组霍夫参数（主程序里是 main 的 det_args，单独运行时是
        parse_args 的结果）。各参数的含义和调整方向：
        scale     缩放比例。1.0 = 原分辨率；0.5 = 先把图缩一半再霍夫（快约
                  4 倍，但细环线容易丢，只适合粗定位）
        roi       True = 确认过环组后，只在上一帧环组附近的矩形里找（省时间），
                  每隔 roi_full_scan_interval 帧全图复查一次。主程序固定 False
        roi_full_scan_interval  ROI 模式下每隔多少帧全图扫一次
        min_dist  霍夫的 minDist（像素）：两个圆的圆心至少离这么远才算两个圆。
                  60 的效果是同一组同心环里只留下得票最高的那一个圆
        min_r, max_r   要找的圆的半径范围（像素）。相机高度变了要跟着改
        dp        霍夫内部累加器的分辨率，1 = 和原图一样大。越小越精细也越慢
        param1    Canny 的高阈值（低阈值自动取它的一半）。环线很淡、检不到时调小
        param2    票数阈值：圆周上至少这么多边缘点投票才认。调小出更多圆
                  （假圆也多），调大更严（可能漏检）
        no_verify True = 不做覆盖率验证
        coverage  覆盖率门槛（0~1）：12 个扇区里有边缘的要占这么多才保留
        merge_dist  同心分组的合并距离（像素）：圆心相距不超过它的圆算同一组"""
        self.args = args
        self.last_groups = []         # 上帧确认的环组，用于 ROI 锁定
        self.roi_frame_count = 0

    def detect(self, gray, blur):
        """对一帧做检测。gray 是没模糊的灰度图（这里只用来取画面尺寸），
        blur 是高斯模糊 + CLAHE 之后的图，霍夫的输入。
        返回六个值：原始霍夫圆（数组，每行 x、y、r）、通过覆盖率验证的圆、
        同心分好的环组、搜索区域说明、霍夫耗时（毫秒）、验证耗时（毫秒）。"""
        a = self.args
        # ---- 选择搜索区域 ----
        search = blur
        off_x, off_y = 0, 0
        scale = a.scale
        region = 'full'
        if a.roi and self.last_groups:
            self.roi_frame_count += 1
            # ROI：上帧全部确认环组的外接包围盒，外扩 margin
            margin = a.max_r + 32
            xs = [g['cx'] for g in self.last_groups]
            ys = [g['cy'] for g in self.last_groups]
            rs = [g['r_outer'] for g in self.last_groups]
            x0 = int(max(0, min(xs) - max(rs) - margin))
            y0 = int(max(0, min(ys) - max(rs) - margin))
            x1 = int(min(gray.shape[1], max(xs) + max(rs) + margin))
            y1 = int(min(gray.shape[0], max(ys) + max(rs) + margin))
            if x1 - x0 > 2 * a.min_r and y1 - y0 > 2 * a.min_r:
                search = blur[y0:y1, x0:x1]
                off_x, off_y = x0, y0
                region = f'roi[{x0},{y0},{x1 - x0}x{y1 - y0}]'
                if self.roi_frame_count % a.roi_full_scan_interval == 0:
                    region += '+periodic-full'
                    search = blur
                    off_x = off_y = 0
        else:
            self.roi_frame_count = 0

        # ---- 可选缩放（只影响霍夫这一步）----
        hough_min_dist = a.min_dist
        hough_r = (a.min_r, a.max_r)
        if scale != 1.0:
            if search is not blur:
                search = cv2.resize(search, None, fx=scale, fy=scale,
                                    interpolation=cv2.INTER_AREA)
            else:
                search = cv2.resize(blur, None, fx=scale, fy=scale,
                                    interpolation=cv2.INTER_AREA)
            # 缩放后距离/半径窗同步缩小，还原时坐标 ÷ scale
            hough_min_dist = max(3.0, a.min_dist * scale)
            hough_r = (max(3, int(a.min_r * scale)),
                       max(4, int(a.max_r * scale)))

        # ---- 梯度霍夫（经典 HOUGH_GRADIENT）----
        # minDist、minRadius、maxRadius 的单位都是像素（缩放时已经换算过）
        t0 = time.perf_counter()
        raw = cv2.HoughCircles(
            search, cv2.HOUGH_GRADIENT, dp=a.dp, minDist=hough_min_dist,
            param1=a.param1, param2=a.param2,
            minRadius=hough_r[0], maxRadius=hough_r[1])
        t_hough = (time.perf_counter() - t0) * 1000.0

        # ---- 覆盖率验证：在搜索分辨率上做（霍夫在哪张图上找到的圆，
        #      就在哪张图上验证），缩放/ROI 时 Canny 也只算对应区域 ----
        t0 = time.perf_counter()
        raw_circles, verified = [], []
        if raw is not None:
            canny = cv2.Canny(search, a.param1 * 0.5, a.param1)
            for x, y, r in raw[0]:          # 此时 x,y,r 为搜索坐标
                # 还原到全图坐标
                fx, fy, fr = x / scale + off_x, y / scale + off_y, r / scale
                raw_circles.append((fx, fy, fr))
                # 圆周上有足够多扇区落在边缘上，才算一个真的圆
                if a.no_verify or \
                        circle_coverage(canny, x, y, r) >= a.coverage:
                    verified.append((fx, fy, fr))
        t_verify = (time.perf_counter() - t0) * 1000.0

        # 通过验证的圆再做同心分组
        groups = group_circles(verified, a.merge_dist)
        return np.array(raw_circles, dtype=np.float32).reshape(-1, 3), \
            verified, groups, region, t_hough, t_verify


# ---------------------------------------------------------------------------
# 画面标注与 HUD
# ---------------------------------------------------------------------------
def annotate(canvas, raw, candidates, sites, status, yaw,
             region, stats, args, undist_src):
    """独立工具的画图函数（主程序不调用它；主程序的标注画在各模式的
    worker 里）。在画布上依次画：暗红细圈 = 原始霍夫圆，暗黄圈 = 未确认的
    候选，绿色粗圈 + ID = 确认的工位，品红线 = 相邻工位间距，顶部四行 =
    耗时、参数、数量，底部一行 = 状态。"""
    h, w = canvas.shape[:2]
    # 原始霍夫圆：暗红细圈
    for x, y, r in raw:
        cv2.circle(canvas, (int(x), int(y)), int(r), (0, 0, 160), 1)
    # 未确认轨迹：暗黄圈
    for g in candidates:
        cv2.circle(canvas, (int(g['cx']), int(g['cy'])),
                   int(g['r_inner']), (0, 170, 170), 1)
    # 输出工位：FULL 时绿色粗圈 + ID1/2/3，PARTIAL 时暗黄绿 S 编号
    for i, g in enumerate(sites):
        color = (0, 255, 0) if status == 'FULL' else (0, 220, 220)
        cv2.circle(canvas, (int(g['cx']), int(g['cy'])),
                   int(g['r_inner']), color, 2)
        cv2.circle(canvas, (int(g['cx']), int(g['cy'])),
                   int(g['r_outer']), (255, 255, 0), 1)
        cv2.drawMarker(canvas, (int(g['cx']), int(g['cy'])), (255, 255, 0),
                       cv2.MARKER_CROSS, 12, 2)
        label = f'ID{i + 1}' if status == 'FULL' else f'S{i + 1}'
        label_org = (int(g['cx']) - 20, int(g['cy'] - g['r_outer']) - 6)
        cv2.putText(canvas, f'{label} ({int(g["cx"])},{int(g["cy"])})',
                    label_org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    # 工位间距线
    for i in range(1, len(sites)):
        p0 = (int(sites[i - 1]['cx']), int(sites[i - 1]['cy']))
        p1 = (int(sites[i]['cx']), int(sites[i]['cy']))
        cv2.line(canvas, p0, p1, (255, 0, 255), 1)
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        cv2.putText(canvas, f'{dist:.0f}px', ((p0[0] + p1[0]) // 2 + 4,
                                              (p0[1] + p1[1]) // 2 - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 255), 1)

    # HUD
    a = args
    clahe_txt = 'off' if stats.get('clahe') is None else f'clip={stats["clahe"]}'
    hud = [
        f'FPS {stats["fps"]:.1f} | undist {stats["undist"]:.1f}ms '
        f'blur+clahe {stats["blur"]:.1f}ms hough {stats["hough"]:.1f}ms '
        f'verify {stats["verify"]:.1f}ms '
        f'total {stats["total"]:.1f}ms',
        f'HOUGH_GRADIENT dp={a.dp} minDist={a.min_dist} p1={a.param1} '
        f'p2={a.param2} r=[{a.min_r},{a.max_r}] scale={a.scale} '
        f'blur={stats["blur_k"]}x{stats["blur_k"]} {clahe_txt} region={region}',
        f'raw={len(raw)} cand={len(candidates)} '
        f'conf={len(sites)} '
        f'| calib={undist_src} | {w}x{h}',
        # cv2.putText 仅支持 ASCII，中文会画成乱码，HUD 一律用英文
        'q:quit p:pause s:snapshot w/e:p2-/+5 a/d:p1-/+10 v:verify '
        'c:CLAHE b:blur3/5 r:ROI',
    ]
    for i, line in enumerate(hud):
        y = 20 + i * 20
        cv2.putText(canvas, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(canvas, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 255, 255), 1, cv2.LINE_AA)
    # 底部状态行（仿 ROS annotate_ring）
    status_color = {'FULL': (0, 255, 0), 'PARTIAL': (0, 165, 255),
                    'NONE': (0, 0, 255)}[status]
    yaw_txt = f'{yaw:.2f}' if yaw is not None else '--'
    status_line = f'RING {status} yaw={yaw_txt}deg'
    cv2.putText(canvas, status_line, (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(canvas, status_line, (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, status_color, 2, cv2.LINE_AA)
    return canvas


# ---------------------------------------------------------------------------
# 主循环
# ---------------------------------------------------------------------------
def run_camera(args):
    """单独运行时的主循环（带能实时调参的窗口）。

    按键：q / ESC 退出，p 暂停，s 截图，w / e 把 param2 减 / 加 5，
    a / d 把 param1 减 / 加 10，b 切换高斯核 3 / 5，v 开关覆盖率验证，
    c 开关 CLAHE，r 开关 ROI。每 5 秒打印一行 [RING PERF] 性能统计。
    这是调霍夫参数最方便的地方：对着圆环按 w/e、a/d，看画面上圈的变化。"""
    cam = Camera(args.device, args.width, args.height, args.fps)
    und = Undistorter(args.calib, (cam.real_w, cam.real_h))
    det = RingDetector(args)
    # CLAHE 实例只创建一次（clipLimit 越大对局部对比度拉伸越猛）
    clahe = None if args.no_clahe else cv2.createCLAHE(
        clipLimit=args.clip, tileGridSize=(8, 8))
    tracker = GroupTracker(assoc_dist=args.assoc, confirm_hits=args.confirm,
                           miss_tol=args.miss_tol,
                           remove_misses=args.remove_misses,
                           display_hold=args.hold, smooth_w=args.smooth,
                           smooth_mode=args.smooth_mode,
                           median_window=args.median_window,
                           alpha=args.alpha, beta=args.beta,
                           kalman_q=args.kalman_q, kalman_r=args.kalman_r)
    # 高斯核：3=保边（环线视觉最细、霍夫票数最足），5=抑噪；b 键运行时切换
    blur_k = args.blur
    blur_sigma = {3: 1.0, 5: 1.2, 7: 2.0}[blur_k] \
        if args.blur_sigma is None else args.blur_sigma

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    print('[hint] 调试窗口已打开；对准圆环区域后按 w/e、a/d 可实时调参。')

    fps, last_t = 0.0, time.perf_counter()
    perf_win_t, perf_frames, perf_total = time.perf_counter(), 0, 0.0
    paused = False
    last_canvas = None
    t_undist = 0.0
    try:
        while True:
            frame = cam.read()
            if not paused and frame is not None:
                # ---- 去畸变（预计算 map，仅 remap）----
                t0 = time.perf_counter()
                undist = und.remap(frame)
                t_undist = (time.perf_counter() - t0) * 1000.0

                # ---- 灰度 + 高斯 + CLAHE（应对局部反光/曝光不均）----
                t0 = time.perf_counter()
                gray = cv2.cvtColor(undist, cv2.COLOR_BGR2GRAY)
                blur = cv2.GaussianBlur(gray, (blur_k, blur_k), blur_sigma)
                if clahe is not None:
                    blur = clahe.apply(blur)    # 后续霍夫/验证/画布共用此图
                t_blur = (time.perf_counter() - t0) * 1000.0

                # ---- 梯度霍夫 + 覆盖率验证 + 同心聚类 ----
                raw, verified, groups, region, t_hough, t_verify = \
                    det.detect(gray, blur)

                # ---- 时域稳定层（ROS RingTracker 语义，防间歇假组）----
                confirmed, candidates = tracker.update(groups)

                # ---- 三环组判定 + ID1/2/3 + yaw ----
                triple, relation, rest = select_three(
                    confirmed, gray.shape[1], expected_spacing=args.spacing,
                    spacing_gate=args.spacing_gate,
                    min_span_ratio=args.min_span_ratio)
                if triple is not None:
                    status = 'FULL'
                    sites = [dict(t, id=i + 1) for i, t in enumerate(triple)]
                    yaw_raw = relation[3]
                elif 1 <= len(confirmed) <= 2:
                    status, sites = 'PARTIAL', confirmed
                    yaw_raw = baseline_yaw(confirmed)
                else:
                    status, sites, yaw_raw = 'NONE', [], None
                yaw = tracker.smooth_yaw(yaw_raw if status == 'FULL'
                                         else yaw_raw if status == 'PARTIAL'
                                         else None)

                det.last_groups = sites if sites else confirmed
                total = t_undist + t_blur + t_hough + t_verify

                now = time.perf_counter()
                dt, last_t = now - last_t, now
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps

                canvas = cv2.cvtColor(blur, cv2.COLOR_GRAY2BGR)
                annotate(canvas, raw, candidates, sites,
                         status, yaw, region,
                         {'fps': fps, 'undist': t_undist, 'blur': t_blur,
                          'hough': t_hough, 'verify': t_verify,
                          'total': total, 'blur_k': blur_k,
                          'clahe': None if clahe is None else args.clip},
                         args, os.path.basename(und.source))
                last_canvas = canvas

                # 每 5 秒打印一次性能统计
                perf_frames += 1
                perf_total += total
                if now - perf_win_t >= 5.0:
                    yaw_txt = f'{yaw:.2f}' if yaw is not None else '--'
                    print(f'[RING PERF] process={fps:.1f}Hz '
                          f'avg_total={perf_total / max(perf_frames, 1):.1f}ms '
                          f'undist={t_undist:.1f}ms blur={t_blur:.1f}ms '
                          f'hough={t_hough:.1f}ms verify={t_verify:.1f}ms '
                          f'region={region} '
                          f'raw={len(groups)} conf={len(confirmed)} '
                          f'status={status} yaw={yaw_txt}')
                    perf_win_t, perf_frames, perf_total = now, 0, 0.0
            elif paused and frame is not None:
                pass                    # 暂停期间照样取走新帧，恢复时画面即最新

            if last_canvas is not None:
                cv2.imshow(WINDOW_NAME, last_canvas)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('p'):
                paused = not paused
                print(f'[hint] {"已暂停" if paused else "继续"}')
            elif key == ord('s'):
                if last_canvas is not None:
                    name = time.strftime('snapshot_%Y%m%d_%H%M%S.png')
                    cv2.imwrite(name, last_canvas)
                    print(f'[hint] 截图已保存: {name}')
            elif key == ord('w'):
                args.param2 = max(1, args.param2 - 5)
                print(f'[hint] param2 -> {args.param2}')
            elif key == ord('e'):
                args.param2 += 5
                print(f'[hint] param2 -> {args.param2}')
            elif key == ord('a'):
                args.param1 = max(1, args.param1 - 10)
                print(f'[hint] param1 -> {args.param1}')
            elif key == ord('d'):
                args.param1 += 10
                print(f'[hint] param1 -> {args.param1}')
            elif key == ord('b'):
                blur_k = 3 if blur_k != 3 else 5
                blur_sigma = {3: 1.0, 5: 1.2, 7: 2.0}[blur_k] \
                    if args.blur_sigma is None else args.blur_sigma
                print(f'[hint] 高斯核 -> {blur_k}x{blur_k} σ{blur_sigma}')
            elif key == ord('v'):
                args.no_verify = not args.no_verify
                print(f'[hint] 覆盖率验证 {"关闭" if args.no_verify else "开启"}')
            elif key == ord('c'):
                if clahe is None:
                    clahe = cv2.createCLAHE(clipLimit=args.clip,
                                            tileGridSize=(8, 8))
                else:
                    clahe = None
                print(f'[hint] CLAHE {"开启 clip=" + str(args.clip) if clahe is not None else "关闭"}')
            elif key == ord('r'):
                args.roi = not args.roi
                det.last_groups = []
                print(f'[hint] ROI 模式 {"开启" if args.roi else "关闭"}')
    finally:
        cam.close()
        cv2.destroyAllWindows()


# ---------------------------------------------------------------------------
# 离线单图测试：不出窗口，直接打印结果并保存标注图
# ---------------------------------------------------------------------------
def run_image(args):
    """离线模式（--image 图片路径）：不开相机、不出窗口，打印霍夫找到的圆、
    环组和三工位判定，并把标注图存成 ring_hough_result.png。"""
    frame = cv2.imread(args.image)
    if frame is None:
        print(f'无法读取图片: {args.image}')
        return 1
    und = Undistorter(args.calib, (frame.shape[1], frame.shape[0]))
    undist = und.remap(frame)
    gray = cv2.cvtColor(undist, cv2.COLOR_BGR2GRAY)
    blur_k = args.blur
    blur_sigma = {3: 1.0, 5: 1.2, 7: 2.0}[blur_k] \
        if args.blur_sigma is None else args.blur_sigma
    blur = cv2.GaussianBlur(gray, (blur_k, blur_k), blur_sigma)
    if not args.no_clahe:
        blur = cv2.createCLAHE(clipLimit=args.clip,
                               tileGridSize=(8, 8)).apply(blur)
    det = RingDetector(args)
    raw, verified, groups, region, t_hough, t_verify = det.detect(gray, blur)
    print(f'原始霍夫圆 {len(raw)} 个: '
          f'{[(int(x), int(y), int(r)) for x, y, r in raw]}')
    print(f'验证通过 {len(verified)} 个，环组 {len(groups)} 组:')
    for i, g in enumerate(groups):
        print(f'  S{i + 1}: 中心=({g["cx"]:.1f},{g["cy"]:.1f}) '
              f'r_inner={g["r_inner"]:.1f} r_outer={g["r_outer"]:.1f} '
              f'成员数={len(g["members"])}')
    # 三环组判定（单图无时域层，直接对环组判定）
    triple, relation, rest = select_three(
        groups, frame.shape[1], expected_spacing=args.spacing,
        spacing_gate=args.spacing_gate, min_span_ratio=args.min_span_ratio)
    if triple is not None:
        status = 'FULL'
        sites = [dict(t, id=i + 1) for i, t in enumerate(triple)]
        yaw = relation[3]
        print(f'三环组判定: FULL 间距=({relation[0]:.1f},{relation[1]:.1f})px '
              f'共线度={relation[2]:.3f} yaw={yaw:.2f}deg')
    elif groups:
        status, sites = 'PARTIAL', groups
        yaw = baseline_yaw(groups)
        print(f'三环组判定: PARTIAL（{len(groups)} 组，无达标三元组）')
    else:
        status, sites, yaw = 'NONE', [], None
    print(f'耗时: hough={t_hough:.1f}ms verify={t_verify:.1f}ms '
          f'region={region}')
    canvas = cv2.cvtColor(blur, cv2.COLOR_GRAY2BGR)
    annotate(canvas, raw, [], sites, status, yaw, region,
             {'fps': 0, 'undist': 0, 'blur': 0, 'hough': t_hough,
              'verify': t_verify, 'total': t_hough + t_verify,
              'blur_k': blur_k,
              'clahe': None if args.no_clahe else args.clip},
             args, und.source)
    out = 'ring_hough_result.png'
    cv2.imwrite(out, canvas)
    print(f'标注图已保存: {out}')
    return 0


# ---------------------------------------------------------------------------
def parse_args():
    """单独运行时的命令行参数。主程序不走这里——主程序的霍夫参数写在它
    自己 main 的 det_args 里，数值和这里的默认值相同（只有 --blur 不同：
    这里默认 5，主程序默认 3）。"""
    p = argparse.ArgumentParser(
        description='独立圆环识别（经典梯度霍夫，无 ROS2），'
                    '摄像头与去畸变参数同 logistics_ws 现役链路')
    p.add_argument('--device', default='/dev/video0', help='摄像头设备节点')
    p.add_argument('--calib', default=DEFAULT_CALIB, help='标定 yaml 路径')
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=480)
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--scale', type=float, default=1.0,
                   help='霍夫检测缩放（0.5 = 半分辨率粗定位后还原）')
    p.add_argument('--roi', action='store_true',
                   help='确认环组后锁定局部区域检测（再按 r 键可切换）')
    p.add_argument('--roi-full-scan-interval', type=int, default=15,
                   help='ROI 模式下每 N 帧强制全图复查')
    p.add_argument('--blur', type=int, choices=(3, 5, 7), default=5,
                   help='高斯核尺寸：3=环线视觉最细且边缘票数最足（实测保留97%%），'
                        '5=抑噪优先；按 b 键运行时在 3/5 间切换')
    p.add_argument('--blur-sigma', type=float, default=None,
                   help='高斯 σ（默认按核配对：3→1.0、5→1.2、7→2.0）')
    p.add_argument('--no-clahe', action='store_true',
                   help='关闭 CLAHE（按 c 键可运行时切换）')
    p.add_argument('--clip', type=float, default=3.0,
                   help='CLAHE clipLimit，越大局部对比度拉伸越强')
    p.add_argument('--no-verify', action='store_true',
                   help='关闭覆盖率验证门（按 v 键可切换）')
    p.add_argument('--coverage', type=float, default=0.7,
                   help='覆盖率门限（12 扇区命中占比）')
    p.add_argument('--dp', type=float, default=1.0)
    p.add_argument('--min-dist', type=float, default=60.0)
    p.add_argument('--param1', type=float, default=210.0,
                   help='Canny 高阈值（2026-10-28 起默认 210）')
    p.add_argument('--param2', type=float, default=60.0,
                   help='累加器票数阈值（经典法语义，越大越严；'
                        '2026-10-28 起默认 60）')
    p.add_argument('--min-r', type=int, default=20)
    p.add_argument('--max-r', type=int, default=60)
    p.add_argument('--merge-dist', type=float, default=20.0,
                   help='同心聚类圆心距门限 px')
    p.add_argument('--smooth', type=float, default=0.5,
                   help='EMA 新值权重 0~1（仅 --smooth-mode ema 时生效）')
    p.add_argument('--smooth-mode', choices=('ema', 'median', 'alphabeta',
                                             'kalman'),
                   default='alphabeta',
                   help='圆心平滑算法（2026-10-28 实测 alphabeta 帕累托优于'
                        ' ema：静止抖动 -41%%、运动偏差 -26%%；kalman=完整'
                        '自适应卡尔曼，干净场景下与 alphabeta 打平，遮挡/'
                        '丢帧场景有自愈优势）')
    p.add_argument('--median-window', type=int, default=7,
                   help='median 模式窗口帧数（运动时滞后大，适合纯静态）')
    p.add_argument('--alpha', type=float, default=0.3,
                   help='alphabeta 模式位置增益（实测最优 0.3）')
    p.add_argument('--beta', type=float, default=0.15,
                   help='alphabeta 模式速度增益（实测最优 0.15）')
    p.add_argument('--kalman-q', type=float, default=0.15,
                   help='kalman 模式过程噪声（实测均衡点 0.15）')
    p.add_argument('--kalman-r', type=float, default=4.8,
                   help='kalman 模式测量噪声 px²（本机静止段实测，'
                        '换相机/场景后重估）')
    p.add_argument('--confirm', type=int, default=8,
                   help='轨迹累计命中 N 帧才确认（ROS 默认 8，防间歇假组）')
    p.add_argument('--miss-tol', type=int, default=3,
                   help='连丢超 N 帧命中史清零（防间歇假组攒数）')
    p.add_argument('--remove-misses', type=int, default=8,
                   help='连丢超 N 帧删除轨迹')
    p.add_argument('--hold', type=int, default=2,
                   help='确认后丢失 N 帧内仍显示')
    p.add_argument('--assoc', type=float, default=60.0,
                   help='帧间轨迹关联距离 px（须小于工位间距152）')
    p.add_argument('--spacing', type=float, default=EXPECTED_SPACING_PX,
                   help='三工位期望间距 px（仅 --spacing-gate 开启时生效）')
    p.add_argument('--spacing-gate', action='store_true',
                   help='启用绝对间距门（|avg−152.1|≤20%%，默认关闭：'
                        '绝对像素间距随拍摄高度变化，默认不以此否决）')
    p.add_argument('--min-span-ratio', type=float, default=0.35,
                   help='三环组跨度下限占画面宽度的比例（cyqm 移植，'
                        '角落小跨度假三元组一票否决）')
    p.add_argument('--image', default=None,
                   help='离线测试：喂一张静态图，不出窗口直接报结果')
    return p.parse_args()


def main():
    """单独运行的入口：给了 --image 就走离线模式，否则开相机进窗口。"""
    args = parse_args()
    # SIGTERM/SIGINT 转 SystemExit，保证 run_camera 的 finally 执行
    # cam.close()——被 timeout/kill 强杀时若无释放动作，UVC 相机会停在
    # streaming 状态，下一次 STREAMON 报 Protocol error（须重载 uvcvideo）。
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda s, f: sys.exit(0))
    if args.image:
        return run_image(args)
    run_camera(args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
