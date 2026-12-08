#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_refine.py —— 圆环组精修：各环各自出圆，再合成圆心（圆环模式用）。

背景（2026-12-06 实拍）：霍夫对同一组同心环只留得票最高的一个圆，而且最外环
基本不出圆（min_dist 调到 3，外环 10 帧只出 0~3 次，与票数阈值无关）。本模块
不靠霍夫出圆：霍夫只给圆心初值，然后沿半径方向找线——

    1. 定外环：从外向内，每个方向上第一条线就是最外环（内外两侧都比它亮）；
    2. 四个外环各自出圆：沿 ANGLES 个方向，在各环初值 ±BAND 像素里找最暗点，
       够多方向找到线才拟合成圆（最小二乘 + 剔除离群点）；
    3. 合成圆心：各环圆心按内点数加权平均，各环的位置都改用这个圆心。

最内两环不参与：规则上两环只隔 2.5mm，减去线宽剩 1mm，在 640x480 下不到
1 像素，分不开。其余三个外环的初值按规则半径比、由外环定尺度给出。

“这里有没有线”不写死灰度：门限取本图典型线深（各方向最深处的中位数）的比例，
并带保底，现场光线、线色、对比度变了门限跟着走。典型线深低于 MIN_LINE_DEPTH
（没有可辨认的线）时放弃精修，调用方保持原有霍夫结果。

输入：去畸变、3x3 高斯、CLAHE 之后的灰度图，转成 float32（uint8 相减会下溢
回绕，亮度判据会全部失效）。码垛模式喂的是它自己的 5x5 高斯 + CLAHE 图，
平滑程度和 3x3 相当，实测两种图算出的圆心相差不到 0.01 像素。

要调参看哪里：全部在 RingRefiner 的类常量里，逐个的含义见类说明。
"""

import math

import cv2
import numpy as np

# 六环外径的一半（mm），规则表 3，φ=50mm；这里只用它们的比值
RING_RADIUS_MM = (26.5, 29.0, 32.5, 37.5, 42.5, 47.5)
# 最外环半径的搜索范围（像素）：现在的相机高度下外环约 45px，相机高度变了要改
OUTER_SEARCH = (34.0, 56.0)


class RingRefiner:
    """无状态：一个实例可以反复用于不同帧、不同工位。

    要调参看哪里（都是下面的类常量）：
      OUTER_SEARCH     最外环半径的搜索范围（像素，34~56）。相机高度变了、环
                       在画面里明显变大或变小 → 改它；超出范围的环找不到
      ANGLES           沿圆周取样的方向数（240）。越多越准也越慢
      STEP             沿半径采样的步长（像素，0.25）
      BAND             其它三个环找线的半宽（像素，2）。相邻环只隔约 5 像素，
                       再宽会吃到邻环
      MIN_HIT_RATIO    一个环至少多大比例的方向找到线才出圆（0.40）。环被挡住
                       一部分时仍想出圆 → 调小；想更严 → 调大
      OUTER_DEPTH_RATIO、BAND_DEPTH_RATIO
                       判“这里有线”的门限 = 这张图的典型线深 × 这个比例
                       （0.40 / 0.35）。光线差、线很淡，精修老失败（标题里 ref
                       变小）→ 调小；把污点、阴影当成了线 → 调大
      DEPTH_FLOOR、DEPTH_CAP  上面两个门限的下限、上限（防纯噪声误触发、
                       防门限过严）
      MIN_LINE_DEPTH   这张图的典型线深低于它（30）就认为画面里没有线，放弃
                       精修。光线极暗时精修不工作 → 调小
      OUTLIER_FLOOR、OUTLIER_CAP  拟合圆时剔除离群点的残差门限（像素）
      CENTER_TOLERANCE 见下面注释
    """

    ANGLES = 240               # 沿圆周取样的方向数
    STEP = 0.25                # 沿半径采样的步长（像素）
    BAND = 2.0                 # 各环找线的半宽（像素）；外环彼此相距约 5px，再宽会吃到邻环
    MIN_HIT_RATIO = 0.40       # 一个环上至少这么大比例的方向找到线，才算出圆
    OUTER_DEPTH_RATIO = 0.40   # 定外环的门限 = 典型线深 × 这个比例
    BAND_DEPTH_RATIO = 0.35    # 各环找线的门限 = 典型线深 × 这个比例
    DEPTH_FLOOR = (12.0, 10.0)  # 两个门限的保底下限（防纯噪声误触发）
    DEPTH_CAP = (40.0, 25.0)   # 两个门限的上限
    MIN_LINE_DEPTH = 30.0      # 典型线深低于它：没有可辨认的线，放弃精修
    OUTLIER_FLOOR, OUTLIER_CAP = 0.8, 3.0   # 剔除离群点的残差门限（像素）
    # 初值偏得多时各方向是斜着穿过环线的，第一次外环拟合会偏：拟合圆心离初值超过
    # 这个距离，就以它为准再找一次外环（初值准时不触发，不增加耗时）
    CENTER_TOLERANCE = 1.5

    _RATIO = np.array(RING_RADIUS_MM[2:]) / RING_RADIUS_MM[-1]   # 参与精修的四个外环

    def __init__(self):
        """预先算好 ANGLES 个方向的余弦、正弦表，取样时直接查表；
        _min_points 是出一个圆至少需要几个方向找到线。"""
        angles = np.arange(self.ANGLES) * (2.0 * math.pi / self.ANGLES)
        self._cos = np.cos(angles).astype(np.float32)[:, None]
        self._sin = np.sin(angles).astype(np.float32)[:, None]
        self._min_points = int(self.MIN_HIT_RATIO * self.ANGLES)

    def site(self, gray_f, cx, cy):
        """圆心初值 (cx, cy)（霍夫或平滑后的圆心）→ 字典，失败返回 None。

        cx, cy  合成圆心；r_outer  最外环半径；rings  出了圆的那几个环的半径和
        内点数（由内到外）；line_depth  本图的典型线深。"""
        if gray_f.dtype != np.float32:      # uint8 相减会下溢回绕，亮度判据会全部失效
            gray_f = gray_f.astype(np.float32)
        outer = self._outer_circle(gray_f, cx, cy)
        if outer is None:
            return None
        ox, oy, r_outer, depth = outer
        for _ in range(3):                  # 初值偏得多时才走到这里，见 _outer_circle
            if math.hypot(ox - cx, oy - cy) <= self.CENTER_TOLERANCE:
                break
            cx, cy = ox, oy
            again = self._outer_circle(gray_f, cx, cy)
            if again is None:
                break
            ox, oy, r_outer, depth = again
        band_depth = float(np.clip(self.BAND_DEPTH_RATIO * depth,
                                   self.DEPTH_FLOOR[1], self.DEPTH_CAP[1]))
        rings = self._refine_rings(gray_f, ox, oy, self._RATIO * float(r_outer),
                                   band_depth)
        if len(rings) < 3:                  # 四个外环里至少三个出了圆才合成
            return None
        centers = np.array([[x['cx'], x['cy']] for x in rings])
        weights = np.array([x['n'] for x in rings], dtype=np.float64)
        merged = (centers * weights[:, None]).sum(axis=0) / weights.sum()
        return {'cx': float(merged[0]), 'cy': float(merged[1]),
                'r_outer': float(rings[-1]['r']),
                'rings': [{'r': float(x['r']), 'n': x['n']} for x in rings],
                'line_depth': depth}

    def refine_tracks(self, gray_f, confirmed):
        """各环组精修：对跟踪器确认后的轨迹列表逐组调 site()。

        返回 (轨迹副本列表, 精修成功的组数)。精修成功的组圆心换成合成圆心，
        r_inner/r_outer 都是最外环半径；失败的组原样返回，和不精修时一样。
        不改传入的轨迹对象（那是跟踪器自己的状态）。"""
        if not confirmed:
            return confirmed, 0
        if gray_f.dtype != np.float32:      # uint8 相减会下溢回绕，亮度判据会全部失效
            gray_f = gray_f.astype(np.float32)
        tracks = []
        for track in confirmed:
            result = self.site(gray_f, track['cx'], track['cy'])
            if result is None:
                tracks.append(dict(track))
            else:
                tracks.append(dict(track, cx=result['cx'], cy=result['cy'],
                                   r_inner=result['r_outer'],
                                   r_outer=result['r_outer'], refined=True))
        return tracks, sum('refined' in t for t in tracks)

    def _outer_circle(self, gray_f, cx, cy):
        """最外环：从 (cx, cy) 看出去每个方向上的第一条线，拟合成圆。
        返回 (圆心x, 圆心y, 半径, 典型线深)；没有可辨认的线时返回 None。"""
        radii, hit, depth = self._locate_outer(gray_f, cx, cy)
        if np.count_nonzero(hit) < self._min_points or depth < self.MIN_LINE_DEPTH:
            return None
        # 外环圆心：相对 (cx, cy) 的坐标
        dx = (radii * self._cos[:, 0])[hit, None]
        dy = (radii * self._sin[:, 0])[hit, None]
        ox, oy, radius, kept = self._fit_circles(dx, dy, np.ones((len(dx), 1)), rounds=2)
        if kept[0] < self._min_points:      # 剔除离群点后仍然够多方向站得住
            return None
        return cx + float(ox[0]), cy + float(oy[0]), float(radius[0]), depth

    def _sample(self, gray_f, cx, cy, radii):
        """沿 ANGLES 个方向，在各方向的半径 radii 处采样 → (方向数, len(radii))。"""
        return cv2.remap(gray_f, np.asarray(cx + self._cos * radii[None, :], np.float32),
                         np.asarray(cy + self._sin * radii[None, :], np.float32),
                         cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    def _locate_outer(self, gray_f, cx, cy):
        """从外向内找每个方向上的第一条线 → 该方向的半径、是否命中、典型线深。"""
        radii = np.arange(OUTER_SEARCH[0], OUTER_SEARCH[1], self.STEP, dtype=np.float32)
        prof = self._sample(gray_f, cx, cy, radii)
        n = len(radii)
        # 线上的一点比内外两侧 2px 处都暗；depth 是“两侧中较暗一侧 − 本点”
        depth = np.minimum(prof[:, :n - 16], prof[:, 16:]) - prof[:, 8:n - 8]
        typical = float(np.median(depth.max(axis=1)))        # 各方向最深处的中位数
        threshold = float(np.clip(self.OUTER_DEPTH_RATIO * typical,
                                  self.DEPTH_FLOOR[0], self.DEPTH_CAP[0]))
        hit = (depth >= threshold)[:, ::-1]                 # 从外向内，取最靠外的一处
        found = hit.any(axis=1)
        edge = n - 9 - hit.argmax(axis=1)                   # 线的外缘在 prof 里的列
        cols = np.arange(n)[None, :]
        window = (found[:, None] & (cols >= (edge - 12)[:, None])
                  & (cols <= (edge + 2)[:, None]))          # 外缘往内 3px 到往外 0.5px
        jc = np.where(window, prof, np.inf).argmin(axis=1)  # 线心：窗口里最暗处
        rows = np.arange(self.ANGLES)
        f0 = prof[rows, jc]
        fm = prof[rows, np.clip(jc - 1, 0, None)]
        fp = prof[rows, np.clip(jc + 1, None, n - 1)]
        shift = self._subpixel(fm, f0, fp)
        return radii[jc] + shift * self.STEP, found, typical

    def _refine_rings(self, gray_f, cx, cy, inits, depth_min):
        """各环一起：在各环初值 ±BAND 里逐方向找最暗点，拟合成圆。
        返回 [{'cx','cy','r','n'}]，只列出了圆的环。"""
        offs = np.arange(-self.BAND, self.BAND + 1e-9, self.STEP, dtype=np.float32)
        count = len(offs)
        inits = np.asarray(inits, dtype=np.float32)
        radii = (inits[:, None] + offs[None, :]).ravel()
        prof = self._sample(gray_f, cx, cy, radii).reshape(-1, count)
        j = prof.argmin(axis=1)
        rows = np.arange(len(prof))
        f0 = prof[rows, j]
        fm = prof[rows, np.clip(j - 1, 0, None)]
        fp = prof[rows, np.clip(j + 1, None, count - 1)]
        offset = offs[j] + self._subpixel(fm, f0, fp) * self.STEP   # 最暗点离初值的偏移
        j, f0 = j.reshape(self.ANGLES, -1), f0.reshape(self.ANGLES, -1)
        offset = offset.reshape(self.ANGLES, -1)
        both_ends = prof.reshape(self.ANGLES, -1, count)[:, :, [0, -1]].min(axis=2)
        # 线心落在带中间（|偏移| ≤ 1px）、不是带的边缘、两侧都比它亮
        valid = ((both_ends - f0 >= depth_min) & (j > 0) & (j < count - 1)
                 & (np.abs(offset) <= 1.0))
        keep = np.flatnonzero(np.count_nonzero(valid, axis=0) >= self._min_points)
        if not keep.size:
            return []
        radius = inits[None, keep] + offset[:, keep]
        cxk, cyk, rk, nk = self._fit_circles(radius * self._cos, radius * self._sin,
                                             valid[:, keep], rounds=1)
        return [{'cx': float(cx + cxk[i]), 'cy': float(cy + cyk[i]),
                 'r': float(rk[i]), 'n': int(nk[i])} for i in range(len(keep))]

    @staticmethod
    def _subpixel(fm, f0, fp):
        """三点抛物线插值：最小值相对采样点的偏移（单位是采样步长，−1~1）。"""
        denom = fm - 2.0 * f0 + fp
        return np.clip(np.where(denom > 0, 0.5 * (fm - fp) / np.where(denom > 0, denom, 1.0), 0.0),
                       -1.0, 1.0)

    def _fit_circles(self, dx, dy, valid, rounds):
        """按列批量圆拟合（最小二乘），残差大的点剔除后重算，共 rounds 轮。
        dx, dy, valid: (方向数, 环数)，坐标相对参考点。返回圆心、半径、内点数。"""
        w = valid.astype(np.float64)
        cx, cy, r = self._solve(dx, dy, w)
        for _ in range(rounds):
            residual = np.abs(np.hypot(dx - cx, dy - cy) - r)
            residual[w <= 0] = np.inf
            ordered = np.argsort(residual, axis=0)
            median = np.take_along_axis(
                residual, ordered, axis=0)[((w > 0).sum(axis=0) - 1) // 2, np.arange(dx.shape[1])]
            limit = np.minimum(self.OUTLIER_CAP,
                               np.maximum(self.OUTLIER_FLOOR, 4.0 * median))
            w = ((residual <= limit) & (w > 0)).astype(np.float64)
            cx, cy, r = self._solve(dx, dy, w)
        return cx, cy, r, w.sum(axis=0)

    @staticmethod
    def _solve(dx, dy, w):
        """加权最小二乘圆拟合 x²+y² = a·x + b·y + c，圆心 (a/2, b/2)，按列批量求解。"""
        x = np.empty(dx.shape + (3,))
        x[:, :, 0], x[:, :, 1], x[:, :, 2] = dx, dy, 1.0
        sol = np.linalg.solve(np.einsum('aki,akj->kij', w[:, :, None] * x, x),
                              np.einsum('ak,akj->kj', w * (dx * dx + dy * dy), x))
        cx, cy = sol[:, 0] * 0.5, sol[:, 1] * 0.5
        return cx, cy, np.sqrt(np.maximum(sol[:, 2] + cx * cx + cy * cy, 0.0))
