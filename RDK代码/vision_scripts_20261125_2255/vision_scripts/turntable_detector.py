#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""turntable_detector.py —— 共享转盘外圆检测器：保留原有霍夫、径向精修和
稳定窗口；含离盘高度解算。

① 这个文件是干什么的
    在一张画面里找到转盘（原料区的圆形托盘）的“外圆”，给出圆心的像素
    坐标和半径；给了相机焦距的话，再算出相机离盘面有多高（离盘高度）。
    检测分三步，后一步以前一步的结果为起点：
      1. 霍夫粗定位（_global_coarse）：把图缩小后在整幅图里找圆，得到几个
         粗略的“圆心 + 半径”候选；
      2. 径向扫描精修（_refine）：从候选圆心向四周发一圈射线，在每条射线
         上找盘沿在哪，得到一圈盘沿点，再用这些点拟合出一个精确的圆；
      3. 稳定窗口（detect 里的 _samples）：把最近几帧的结果放在一起取
         中位数、看抖动，够稳才标 STABLE。
    算法移植自 turntable_detect_node（本文件注释里的“turntable_detect_node:
    数字”指的是那个文件的行号）；它的 _material_seed 种子路径没有移植。
    本文件不开相机、不起线程，只做纯计算。

② 它在整个程序里的位置
    谁调用它（都在主程序 logistics_vision_main.py 里）：
      - TurntableWorker._reset_state()：每次进入 turntable 模式新建一个
        检测器，TurntableDetector(focal_px=focal_px_of(self.und))；
      - TurntableWorker._process()：每帧调一次 detect(去畸变后的图)，把
        结果里的 center_u / center_v / radius_px / stable / confidence /
        tracking_mode 存进 worker.latest；
      - VisionPublisher._publish_turntable()：每秒 10 次，检测到就把
        center_u、center_v 按旧版串口帧 66 01 x y 77 发给 STM32。
    主程序对单帧失败有保护：detect 返回 None 的第一帧，对外仍沿用上一帧
    的结果，连续失败才报“没检测到”。
    它调用谁：只用 cv2（OpenCV）、numpy 和标准库 math、collections。
    离线单元测试 tests/test_material_grasp.py 也直接用它。

③ 数据怎么流
    输入：detect(frame) 的 frame 是一帧三通道彩色图，640x480，BGR 格式
    （OpenCV 的存法：每个像素按蓝、绿、红三个 0~255 的数）；而且已经去过
    畸变（按标定结果把镜头造成的画面弯曲掰直；主程序先做
    self.und.remap(frame)）。
    输出：三元组 (result, mode, annotated)。
      - result：字典；没检测到时是 None。
          detected            恒为 True；
          center_u、center_v  圆心像素坐标（整数），稳定窗口的中位数；
          radius_px           半径（像素），稳定窗口的中位数；
          stable              最近几帧够不够稳；
          confidence          当前这一帧拟合的置信度，0~1；
          tracking_mode       同下面的 mode。
        主程序只用上面这几个键。另外几个键主程序目前不读（单元测试或
        调试时才看）：
          height_mm          离盘高度（毫米）；没给焦距时为 None；
          current_center、current_radius_px  当前这一帧自己的拟合值；
          visible_arc_deg    看到的盘沿弧长（度）；
          fit_rms_px         圆拟合误差（像素）。
      - mode：字符串。'search' 没找到；'local' 顺着上一帧的位置跟到的；
        'reacquired' 靠全局搜索重新找到的。
      - annotated：frame 的副本，上面画了绿圆、红色十字和一行状态文字，
        主程序把它当预览画面显示。

④ 要调参看哪里
    参数都在下面的 TURNTABLE_P 字典里，每个参数的含义、单位写在它上方
    的注释里。按作用分四组：
      粗定位（霍夫找圆）：coarse_scale、coarse_min_radius、
          coarse_max_radius、coarse_param1、coarse_param2、coarse_min_dist
      精修（径向扫描）：refine_half_width、angular_step_deg、
          min_edge_strength、saturated_pixel_threshold、max_fit_rms、
          min_visible_arc
      稳定判定：stable_frames、max_center_jitter、max_radius_jitter
      跟踪策略：recheck_conf_below、recheck_rms_above、recheck_interval、
          reacquire_jump、seed_hold_frames
    字典之外的：
      TRAY_RADIUS_MM   转盘半径，150 毫米，算离盘高度用；
      tray_height_min_mm、tray_height_max_mm   相机离盘面的最近、最远
          高度（构造检测器的参数，默认 120、600 毫米），决定找圆的半径
          范围。

⑤ 相关文件
    logistics_vision_main.py：TurntableWorker、VisionPublisher。
    camera_base.py：Undistorter（去畸变；new_K 里有所用的焦距）。
    tests/test_material_grasp.py：TurntableDetectorTests 单元测试。
    交接文档 §4（运行时架构）、§5（串口协议）、§6（离线测试命令）。
"""
import math
from collections import deque
import cv2
import numpy as np

# 规则《竞赛命题与运行》P4 表2：原料区顶面为直径300mm的圆盘（盘总高
# 80~100mm 为盘体结构高度，与相机距离无关）。高度解算用半径 150mm。
# 转盘半径，单位毫米。detect() 用它算离盘高度。注意：下面
# radius_window_for_height() 里写死的 150.0 也是这个数，换转盘尺寸时两处
# 要一起改。
TRAY_RADIUS_MM = 150.0

# 算法参数表：名字以 coarse 开头的是霍夫粗定位的参数，recheck_ /
# reacquire_ / seed_ 开头的是 detect() 里跟踪策略的门槛，其余是精修和
# 稳定判定的门槛。各参数的含义和单位写在它正上方的注释里。
# 每个检测器在 __init__ 里复制一份存成 self.p，所以改这里的值只影响
# 之后新建的检测器。
TURNTABLE_P = dict(  # 源自 turntable_detect_node 默认参数；coarse 半径窗默认值
    # 仅为无内参时的兜底（构造时传入焦距会按相机高度带重新推导，见下）
    # reference_center / reference_radius：turntable_detect_node 留下的参考
    # 圆心和参考半径（像素）。本文件只把 reference_center 存成
    # self.reference，之后没有再读它；reference_radius 没有任何地方用到。
    reference_center=(320.0, 240.0), reference_radius=185.0,
    # coarse_scale：粗定位前把图缩小到原来的几分之几（0.35 = 长宽各 35%，
    #   640x480 变成 224x168）。调小更快，但细节丢得更多。
    # coarse_min_radius / coarse_max_radius：找圆的半径范围（像素，按原图
    #   640x480 计），同时也是精修后半径的合格范围。给了焦距时，这两个值
    #   会被按相机高度带算出来的值覆盖（见 radius_window_for_height），
    #   所以这两个默认值只在没给焦距时起作用。
    coarse_scale=0.35, coarse_min_radius=120.0, coarse_max_radius=230.0,
    # coarse_param1：霍夫找圆之前先做 Canny 边缘检测（一种找出图里明暗
    #   突变的算法），这是它两个门槛里高的那个，低的自动取一半。调大 →
    #   只有更强的边才被保留。
    # coarse_param2：一个位置要得到多少票才算圆心。调大 → 候选圆更少、
    #   更可靠，但盘沿不明显时可能一个都找不到；调小 → 误检变多。
    # coarse_min_dist：两个候选圆的圆心至少相隔多少（像素，按原图计）。
    coarse_param1=60.0, coarse_param2=28.0, coarse_min_dist=80.0,
    # refine_half_width：径向扫描时，在候选半径的内、外各找多少像素去找
    #   盘沿。调大 → 候选偏得多也能找到，但更容易被别的边抢走。
    # angular_step_deg：径向扫描每隔多少度发一条射线（度）。默认 4，即
    #   360 / 4 = 90 条。调小 → 射线更密、更慢。
    # min_visible_arc：至少要看到多少度的盘沿才算检测成功（度）。
    refine_half_width=28.0, angular_step_deg=4.0, min_visible_arc=90.0,
    # max_fit_rms：圆拟合误差的上限（像素），超过就判这次拟合失败。
    # min_edge_strength：盘沿处颜色变化的下限（0~255 的颜色差量级，见
    #   _refine 里的 gradients），不到它就不算一条边。
    # stable_frames：稳定窗口里放最近几帧的结果（帧）；窗口攒满才可能
    #   判 STABLE。调大 → 更稳但确认更慢。
    max_fit_rms=7.0, min_edge_strength=4.0, stable_frames=5,
    # max_center_jitter / max_radius_jitter：稳定窗口内各帧的圆心、半径离
    #   它们的中位数最多允许偏多少（像素）。调大更容易判 STABLE，但输出
    #   的圆心可能更抖。
    # saturated_pixel_threshold：饱和度高于它的采样点不参与找盘沿。饱和度
    #   是颜色的鲜艳程度，0~255（白、灰、黑接近 0）。调大 → 更多彩色像素
    #   会被允许当盘沿。
    #   下面注释里的 cyqm 是转盘算法的来源：创源启明工训视觉开源代码
    #   （交接文档 §8）；“同款”指和它一样的做法。
    max_center_jitter=10.0, max_radius_jitter=5.0,
    saturated_pixel_threshold=90,  # cyqm 同款：高饱和（彩色物料）像素不参与外圆扫描
    # 下面五个是 detect() 里跟踪策略的门槛：
    # recheck_conf_below：局部跟踪的置信度低于它就算“质量差”（0~1）。
    # recheck_rms_above：局部跟踪的拟合误差高于它就算“质量差”（像素）。
    # recheck_interval：质量差时，两次全局搜索之间至少隔几帧。
    # reacquire_jump：新结果和上一帧的圆相差超过它（像素）就清空稳定
    #   窗口，重新攒帧。
    # seed_hold_frames：连续失败超过这么多帧，才丢掉上一帧的位置（帧）。
    recheck_conf_below=0.70, recheck_rms_above=4.0,
    recheck_interval=5, reacquire_jump=15.0, seed_hold_frames=3)


def radius_window_for_height(focal_px, height_min_mm, height_max_mm):
    """由相机高度带换算转盘像素半径窗：r = f × 150 / Z（规则转盘 ⌀300mm）。

    先验写在物理量上（相机离盘多近多远），不写死像素——像素窗随内参
    分辨率自动适配，换相机/换分辨率不需要重标窗口。

    “内参”是描述相机成像的几个数，焦距（单位像素）是其中之一。针孔相机
    模型下：物体在画面里的像素大小 = 焦距 × 实际大小 ÷ 离相机的距离。
    所以相机离得越远（Z 越大），转盘在画面里的半径越小：
      最近的高度 height_min_mm 对应最大的半径 r_max；
      最远的高度 height_max_mm 对应最小的半径 r_min。
    举例：焦距 320 像素、高度带 120~600 毫米，r_min = 320×150÷600 = 80，
    r_max = 320×150÷120 = 400（都是像素）。

    参数：focal_px —— 焦距，像素；height_min_mm、height_max_mm —— 相机
        离盘面的最近、最远高度，毫米，要满足 0 < min < max。
    返回：(r_min, r_max)，像素；r_min 最小取 20。
    参数不合法时抛 ValueError。
    谁调用：TurntableDetector.__init__，只在给了 focal_px 时。
    注意：函数里写死的 150.0 就是常量 TRAY_RADIUS_MM（转盘半径，毫米），
    换转盘尺寸要两处一起改。"""
    if not (focal_px > 0 and 0 < height_min_mm < height_max_mm):
        raise ValueError('焦距或高度带无效')
    r_min = focal_px * 150.0 / height_max_mm
    r_max = focal_px * 150.0 / height_min_mm
    return max(20.0, r_min), r_max


def focal_px_of(und):
    """从去畸变内参取焦距；对象不含 new_K 时返回 None（回退兜底像素窗）。

    参数：und —— 主程序里的去畸变器（camera_base.py 的 Undistorter）。
        去畸变 = 按标定结果把镜头造成的画面弯曲掰直；und.new_K 是掰直
        之后那幅图对应的内参矩阵（3x3），对角线前两个数是 x、y 两个方向
        的焦距，单位像素。
    返回：两个焦距的平均值（像素，float）；und 没有 new_K、或取值出错时
        返回 None，调用方就退回 TURNTABLE_P 里的兜底像素窗。
    谁调用：主程序 TurntableWorker._reset_state()。"""
    try:
        return float((und.new_K[0, 0] + und.new_K[1, 1]) / 2)
    except (AttributeError, TypeError, IndexError, ValueError):
        return None


def _fit_circle(points):
    """最小二乘拟合一个圆：返回 (center, radius)，点太少或算不出返回 None。

    参数：points —— N 行 2 列的数组，每行是一个点的 (x, y) 像素坐标，
        至少 3 个点。
    原理：圆上的点都满足 x² + y² = a·x + b·y + c，其中 a、b、c 是未知数。
        把它当成关于 a、b、c 的“线性”方程，用最小二乘（挑一组解，使所有
        点的误差平方和最小）一次解出来；圆心就是 (a/2, b/2)，半径由 c 和
        圆心算出。
    返回：center 是 [cx, cy]（float32 数组），radius 是 float，都是像素。
        半径的平方不是正数或不是有限数时返回 None。
    谁调用：_robust_fit_circle()。
    缺点：它对离群的坏点很敏感，一个坏点就能把圆拉偏——所以外面套了
        _robust_fit_circle() 来先剔掉坏点。"""
    if len(points) < 3:
        return None
    x, y = points[:, 0], points[:, 1]
    matrix = np.column_stack((x, y, np.ones(len(points))))
    target = x * x + y * y
    solution, _, _, _ = np.linalg.lstsq(matrix, target, rcond=None)
    cx, cy = solution[0] / 2.0, solution[1] / 2.0
    radius_sq = solution[2] + cx * cx + cy * cy
    if radius_sq <= 0 or not np.isfinite(radius_sq):
        return None
    return np.array([cx, cy], dtype=np.float32), float(math.sqrt(radius_sq))


def _robust_fit_circle(points, min_r, max_r):
    """5 轮 MAD 剔野最小二乘圆拟合（turntable_detect_node:356-381）。

    “剔野”= 剔除野点（离群点）。做法：先拟合一次，算每个点到圆周的距离
    （残差），把残差太大的点扔掉再拟合，最多重复 5 轮。
    多大算太大：用 MAD（中位绝对偏差，一种不怕少量坏点的“典型误差”
    尺度）——门槛 = 残差中位数 + 3 × 1.4826 × MAD，再夹在 1.5~5.0 像素
    之间。1.4826 是把 MAD 换算成标准差的系数。
    参数：points —— N×2 的点集 (x, y)，像素；min_r、max_r —— 半径的合格
        范围（像素）。
    返回：(center, radius, keep)。keep 是布尔数组，标记哪些点最后被采用。
        输入点数不足 20、中途拟合失败、或最终半径不在 [min_r, max_r] 内
        时返回 None。
    谁调用：_refine()。"""
    if len(points) < 20:
        return None
    keep = np.ones(len(points), dtype=bool)
    circle = _fit_circle(points)
    if circle is None:
        return None
    for _ in range(5):
        center, radius = circle
        residuals = np.abs(np.linalg.norm(points - center, axis=1) - radius)
        active = residuals[keep]
        median = float(np.median(active))
        mad = float(np.median(np.abs(active - median))) + 1e-6
        threshold = max(1.5, min(5.0, median + 3.0 * 1.4826 * mad))
        updated = residuals <= threshold
        if np.count_nonzero(updated) < 20:
            break
        keep = updated
        circle = _fit_circle(points[keep])
        if circle is None:
            return None
    center, radius = circle
    if not (min_r <= radius <= max_r):
        return None
    return center, radius, keep


def _longest_arc_angles(angles):
    """最长连续可见弧：盘沿被看到的最长一段连续圆弧，返回度数（0~360）。

    参数：angles —— 一组角度，弧度，范围 [0, 2π)，是各个盘沿点相对圆心
        的方向。
    做法（5° 分箱）：把一整圈切成 72 个 5° 的格子，哪个格子里有点就标记
        上，再数连续有标记的格子最多有几格，乘以 5 就是弧长（度）。
    两个细节（对应下面两行代码）：
      - np.roll 一行：左右两格都有点的空格也算有点，用来填上小缺口；
      - np.tile 一行：把 72 格首尾相接再数一遍，跨过 0° 的弧不会被从
        中间打断。
    精度：只精确到 5°。返回值是度数（浮点）；一个点都没有时返回 0.0。
    谁调用：_refine()，结果和 min_visible_arc 比较。"""
    if len(angles) == 0:
        return 0.0
    bins = np.zeros(72, dtype=bool)
    bins[np.mod((angles / (2 * np.pi) * 72).astype(int), 72)] = True
    bins = bins | (np.roll(bins, 1) & np.roll(bins, -1))
    best = current = 0
    for value in np.tile(bins, 2):
        current = current + 1 if value else 0
        best = max(best, current)
    return float(min(best, 72) * 5.0)


class TurntableDetector:
    """转盘外圆检测器。无相机/线程依赖；调用方传入去畸变后的新鲜图像。

    用法（两步）：
        det = TurntableDetector(focal_px=...)        # 进入模式时新建一个
        result, mode, canvas = det.detect(frame)     # 每帧调一次
    它有“记忆”（上一帧的圆、最近几帧的结果），所以要一帧接一帧喂同一个
    场景的画面；换场景就新建一个，或者调 reset() 把记忆清掉。

    focal_px 传入去畸变内参焦距时：①检测半径窗按相机高度带
    [tray_height_min_mm, tray_height_max_mm] 推导（台架默认 120~600mm，
    上车后按实际安装高度收紧）；②每帧结果带 height_mm = f×150/r_px
    （相机离盘面高度，规则转盘 ⌀300mm）。不传 focal_px 则用兜底像素窗，
    height_mm=None。

    构造参数：focal_px —— 焦距，像素，来自 focal_px_of()；不给、给 0 或
        负数都按“没有焦距”处理。
        tray_height_min_mm、tray_height_max_mm —— 相机离盘面的最近、最远
        高度，毫米；只在给了 focal_px 时用来换算半径窗。
    建好后可以看的属性：self.focal_px —— 焦距（像素）或 None；
        self.p —— 本检测器自己的参数副本（TURNTABLE_P 的拷贝）。
    内部状态（都是“记忆”，reset() 会清）：_samples —— 稳定窗口，最近
        stable_frames 帧的检测结果；_seed —— 种子，上一帧的圆
        (u, v, 半径)，下一帧先在它附近找；_seed_miss —— 连续失败了几帧；
        _since_recheck —— 距上一次全局搜索过了几帧。

    谁创建它：主程序 TurntableWorker._reset_state()；离线单元测试。"""
    def __init__(self, focal_px=None,
                 tray_height_min_mm=120.0, tray_height_max_mm=600.0):
        """按焦距和相机高度带建一个检测器。参数的含义见类的文档字符串。"""
        # dict(...) 是复制一份：每个检测器改自己的 self.p，不会动到模块级
        # 的 TURNTABLE_P。
        self.p = dict(TURNTABLE_P)
        # 焦距：正数才采用，否则记成 None（表示没有焦距）。
        self.focal_px = float(focal_px) if focal_px and focal_px > 0 else None
        if self.focal_px is not None:
            # 有焦距：按相机高度带换算出半径窗，覆盖兜底的 120~230。
            r_min, r_max = radius_window_for_height(
                self.focal_px, tray_height_min_mm, tray_height_max_mm)
            self.p['coarse_min_radius'] = r_min
            self.p['coarse_max_radius'] = r_max
        # 参考圆心：turntable_detect_node 留下的，本文件存了之后没有再读
        # （见 TURNTABLE_P 处的说明）。
        self.reference = np.array(self.p['reference_center'], np.float32)
        # 清空所有记忆（_samples、_seed、_seed_miss、_since_recheck）。
        self.reset()

    def reset(self):
        """清掉所有“记忆”：稳定窗口、种子、失败计数和复查计数。

        参数（self.p）和焦距不动。调用之后要重新攒满 stable_frames 帧才会
        再判 STABLE。
        谁调用：__init__ 的最后一步。主程序目前不直接调它（每次进入模式
        都新建一个检测器）。"""
        # _samples 用 deque（定长队列）实现：最多装 stable_frames 个，装满
        # 后再放新的会把最旧的挤掉。
        self._samples = deque(maxlen=self.p['stable_frames'])
        self._seed = None
        self._seed_miss = 0
        self._since_recheck = 0

    def _global_refine(self, frame):
        """全局霍夫粗定位 → 逐候选精修 → 取置信度最高者
        （turntable_detect_node:208-225，未含 _material_seed 种子路径）。

        “逐候选”：_global_coarse() 给出的每个候选圆都用 _refine() 试一次，
        谁的置信度高留谁。
        参数：frame —— 去畸变后的彩色帧。
        返回：置信度最高的那个精修结果（字典，键的含义见 _refine）；一个
        都不成功就返回 None。
        谁调用：detect()——没有种子时，或者局部跟踪失败、质量变差时。"""
        best = None
        for candidate in self._global_coarse(frame):
            fit = self._refine(frame, candidate)
            if fit is not None and (best is None or
                                    fit['confidence'] > best['confidence']):
                best = fit
        if best is None and self._seed is not None:
            # 粗定位候选全部失败时回退种子精修：个别帧的霍夫漏检不应清空
            # 稳定窗（实测约2%帧漏检，曾是 STABLE<->ACQUIRING 跳动的根源）
            best = self._refine(frame, self._seed)
        return best

    def detect(self, frame):
        """处理一帧：找到转盘外圆，返回 (result, mode, annotated)。

        这是外面每帧要调的方法（此外只有 reset() 是给外面调的）。每一帧的
        流程：
          1. 有种子（上一帧找到过）：先只在种子附近做精修（局部跟踪，
             mode='local'）。结果质量差（置信度低于 recheck_conf_below，
             或拟合误差高于 recheck_rms_above）时，至少隔 recheck_interval
             帧回头做一次全局搜索（mode='reacquired'）；局部跟踪直接
             失败就不等，马上全局搜索。
          2. 没有种子：直接全局搜索（霍夫粗定位 + 精修），
             mode='reacquired'。
          3. 还是没找到：这一帧算失败，返回 (None, 'search', annotated)。
          4. 找到了：和种子比一下有没有“跳”；把结果放进稳定窗口，取
             中位数作为输出，判断稳不稳；算离盘高度；画图。
        参数：frame —— 一帧三通道彩色图（BGR，640x480，已去畸变）。
            不会改动传入的图，画图都画在副本 annotated 上。
        返回：三元组 (result, mode, annotated)，各部分和各键的含义见模块
            文档字符串的 ③。失败时 result 为 None。
        谁调用：主程序 TurntableWorker._process()，每帧一次；离线单元
        测试。"""
        p = self.p
        # annotated 是用来画图的副本；原图 frame 不动，后面的精修还要用它。
        annotated = frame.copy()
        best = None
        # had_seed：进这一帧之前有没有上一帧的圆（种子 self._seed）。
        had_seed = self._seed is not None
        if had_seed:
            # 先只在种子附近精修（局部跟踪）。
            best = self._refine(frame, self._seed)
            # _since_recheck：距上一次全局搜索过了几帧，这里先加一。
            self._since_recheck += 1
            # needs：局部跟踪的结果质量是不是变差了——没结果、置信度低于
            # recheck_conf_below（默认 0.70）、拟合误差高于 recheck_rms_above
            # （默认 4.0 像素），三者有其一。
            needs = (best is None or best['confidence'] < p['recheck_conf_below']
                     or best['fit_rms_px'] > p['recheck_rms_above'])
            # 质量差也不必每帧都做全局搜索（它比只精修一次费时间：要做
            # 霍夫，还可能精修好几个候选），所以限成至少隔 recheck_interval
            # （默认 5）帧一次；但局部跟踪直接失败时不等，马上全局搜索。
            if best is None or (needs and
                                self._since_recheck >= p['recheck_interval']):
                best = self._global_refine(frame)
                mode = 'reacquired'
                self._since_recheck = 0
            else:
                mode = 'local'
        else:
            best = self._global_refine(frame)
            mode = 'reacquired'

        if best is None:
            # 单帧失败不清稳定窗：静止场景下一帧即恢复（实测霍夫单帧漏检率
            # ~0.7%，曾与全局复查失败叠加成 STABLE<->ACQUIRING 跳动）；
            # 连续失败才视为真丢失清窗。
            # 对应下面的代码：连续第 1 次失败什么都不清；第 2 次起清空稳定
            # 窗口；连续失败超过 seed_hold_frames（默认 3）帧才连种子也
            # 丢掉。画面左上角写红色的 TURNTABLE: SEARCHING。
            self._seed_miss += 1
            if self._seed_miss > 1:
                self._samples.clear()
            if self._seed_miss > p['seed_hold_frames']:
                self._seed = None
            tracking_mode = 'search'
            cv2.putText(annotated, 'TURNTABLE: SEARCHING', (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2,
                        cv2.LINE_AA)
            return None, tracking_mode, annotated

        if had_seed:
            # 和上一帧的圆比：圆心距离或半径的变化超过 reacquire_jump（默认
            # 15 像素）就认为结果不连续，清空稳定窗口，要重新攒帧才能再
            # 判 STABLE。
            jump = max(math.hypot(best['u'] - self._seed[0],
                                  best['v'] - self._seed[1]),
                       abs(best['radius'] - self._seed[2]))
            if jump > p['reacquire_jump']:
                self._samples.clear()
        # 走到这里说明这一帧检测成功。先把这一帧的圆记成新的种子（下一帧
        # 从它出发找），失败计数清零，再把结果放进稳定窗口。
        self._seed = np.array([best['u'], best['v'], best['radius']],
                              dtype=np.float32)
        self._seed_miss = 0
        self._samples.append(best)
        # 对外输出的圆心和半径取稳定窗口里各帧的中位数（中位数不怕个别
        # 坏帧）。center_jitter / radius_jitter 是窗口内离中位数最远多少
        # （像素）。
        center = np.median(np.array([[s['u'], s['v']] for s in self._samples]),
                           axis=0)
        radius = float(np.median([s['radius'] for s in self._samples]))
        center_jitter = max(float(np.linalg.norm(
            np.array([s['u'], s['v']]) - center)) for s in self._samples)
        radius_jitter = max(abs(s['radius'] - radius)
                            for s in self._samples)
        # STABLE 的条件：窗口攒满 stable_frames（默认 5）帧，圆心抖动不超过
        # max_center_jitter（默认 10 像素），半径抖动不超过 max_radius_jitter
        # （默认 5 像素）。不满足就是 ACQUIRING（还在确认中）。
        stable = (len(self._samples) == self._samples.maxlen and
                  center_jitter <= p['max_center_jitter'] and
                  radius_jitter <= p['max_radius_jitter'])
        # 离盘高度解算（针孔模型）：Z = f × 盘半径150mm / 实测半径px。
        # 前提：光轴垂直盘面且过盘心（比赛安装满足），倾斜/偏心引入误差。
        # 单位：focal_px 是像素、TRAY_RADIUS_MM 是毫米，除以像素半径后剩下
        # 的是毫米。这里的 radius 是稳定窗口的半径。
        height_mm = None
        if self.focal_px is not None and radius > 0:
            height_mm = self.focal_px * TRAY_RADIUS_MM / radius
        # 画图（都画在副本 annotated 上）：绿色圆 = 稳定窗口的圆；红色十字
        # = 圆心；y=28 处一行状态：TURNTABLE STABLE（绿色）或 TURNTABLE
        # ACQUIRING（橙黄色），后面跟圆心，有焦距时再跟 h=离盘高度。
        # 颜色是 BGR 顺序，三个数依次是蓝、绿、红，各 0~255。
        # 主程序的公共标题因此画在更下面一行（y=56），避免和它重叠。
        cv2.circle(annotated, (int(round(center[0])), int(round(center[1]))),
                   int(round(radius)), (0, 220, 0), 2)
        cv2.drawMarker(annotated, (int(round(center[0])), int(round(center[1]))),
                       (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
        text = f'TURNTABLE {"STABLE" if stable else "ACQUIRING"} ' \
               f'center=({round(center[0])},{round(center[1])})'
        if height_mm is not None:
            text += f' h={height_mm:.0f}mm'
        cv2.putText(annotated, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 0) if stable else (0, 200, 255), 2,
                    cv2.LINE_AA)
        # 整理输出：在当前这一帧的拟合结果 best 上补几个键。注意 center_u /
        # center_v / radius_px 存的是稳定窗口的中位数，当前帧自己的值另存
        # 在 current_center / current_radius_px；最后把 best 里的 u、v、
        # radius 三个键删掉，对外只留改过名的键。
        result = dict(best)
        result.update({'detected': True, 'stable': stable,
                       # 夹取门控使用当前帧拟合值，不能让历史中值掩盖几何抖动。
                       'current_center': (float(best['u']), float(best['v'])),
                       'current_radius_px': float(best['radius']),
                       'center_u': int(round(center[0])),
                       'center_v': int(round(center[1])),
                       'radius_px': radius,
                       'height_mm': round(height_mm, 1)
                       if height_mm is not None else None})
        result.pop('u', None)
        result.pop('v', None)
        result.pop('radius', None)
        return result, mode, annotated

    def _global_coarse(self, frame):
        """全局霍夫粗定位候选（未移植 _material_seed 种子路径）。

        在整幅图里找圆，给出几个“圆心 + 半径”的粗略候选，交给 _refine
        精修。分三步（下面的代码也按这三段写）：
          1. 把图缩小到 coarse_scale 倍，转灰度，做 7x7 的高斯模糊；
          2. 霍夫找圆（cv2.HoughCircles）。霍夫变换是一种“投票”找图形的
             方法：先找出图里所有的边（这里用 Canny 边缘检测，param1 是
             它的高门槛），再让每个边上的点给它可能属于的圆心投票，票数
             超过 param2 的位置才算圆心；
          3. 最多取前 10 个圆，坐标和半径除以 scale 换算回原图。
        参数：frame —— 彩色帧（BGR）。
        返回：列表，每项是 [u, v, 半径]（原图像素坐标，float32）。有种子
            时，离种子圆心超过 120 像素的候选丢掉（认为是别的圆弧）；
            一个都不剩就把种子本身当候选。
        谁调用：_global_refine()。"""
        p = self.p
        scale = p['coarse_scale']
        # 第 1 步：缩小 → 转灰度（每个像素只留一个亮度值）→ 7x7 高斯模糊。
        # INTER_AREA 是缩小时用的插值方式：新像素取落进来的那些原图像素的
        # 平均，不容易丢细节；高斯模糊把细小的噪点抹平，免得被当成边。
        small = cv2.resize(frame, None, fx=scale, fy=scale,
                           interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY),
                                (7, 7), 0)
        # 半径范围和最小圆心间距都按 scale 换算到缩小后的图上。
        min_r = max(2, int(p['coarse_min_radius'] * scale))
        max_r = max(min_r + 1, int(p['coarse_max_radius'] * scale))
        # 第 2 步：霍夫找圆。dp=1.2 表示投票用的格子比像素粗（分辨率是
        # 图像的 1/1.2），省计算。
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=1.2,
            minDist=max(3, int(p['coarse_min_dist'] * scale)),
            param1=p['coarse_param1'], param2=p['coarse_param2'],
            minRadius=min_r, maxRadius=max_r)
        # 第 3 步：换算回原图坐标并筛选。
        output = []
        if circles is not None:
            for x, y, radius in circles[0][:10]:
                candidate = np.array([x / scale, y / scale, radius / scale],
                                     dtype=np.float32)
                if (self._seed is not None and np.linalg.norm(
                        candidate[:2] - self._seed[:2]) > 120.0):
                    continue  # 远离上帧盘心的候选视为杂弧（环板图案等）
                output.append(candidate)
        if self._seed is not None and not output:
            output.append(self._seed.copy())
        return output

    def _refine(self, frame, candidate):
        """极坐标径向扫描精修（turntable_detect_node:305-354）。

        给一个粗略的候选圆（圆心 + 半径），在它附近把圆找精确。“极坐标”
        指不用 (x, y)、而用“相对圆心的角度 + 距离”来表示一个点的位置。
        参数：frame —— 彩色帧（BGR）；candidate —— [u, v, 半径]（像素），
            为 None 时直接返回 None。
        做法分四步（下面的代码也按这四段写）：
          1. 径向采样：从候选圆心出发，每隔 angular_step_deg 发一条射线，
             每条射线上在“候选半径 ± refine_half_width”的范围里每隔 1
             像素取一个点，用 cv2.remap 一次性把这些点的颜色取出来，排成
             一张“射线 × 半径”的表；
          2. 每条射线上找盘沿：盘沿处颜色会突变，所以沿射线方向看颜色变化，
             变化最大的地方就是盘沿（实际取的是“梯度 × 先验”分数最高
             处，先验让离候选半径近的地方占优）。彩色物料（饱和度高）的
             点和靠近画面边缘的点不参与；
          3. 拟合：把各条射线找到的盘沿点（至少 20 条射线有结果）用
             _robust_fit_circle 拟合成一个圆，拟合误差 rms 不能超过
             max_fit_rms；
          4. 验收：盘沿至少要有 min_visible_arc 度被看到；最后算一个
             0~1 的置信度。
        返回：字典 {u, v, radius, visible_arc_deg, fit_rms_px, confidence,
            detail}。u、v 是圆心，radius 是半径，都是像素；detail 是一句
            固定的说明文字。任何一步没通过就返回 None。
        谁调用：_global_refine()（逐个候选试）、detect()（用种子做局部
        跟踪）。"""
        if candidate is None:
            return None
        p = self.p
        # ---- 第 1 步：径向采样 ----
        # half：在候选半径内、外各找多少像素；step：射线间隔（度）。
        half = p['refine_half_width']
        step = p['angular_step_deg']
        # angles 是每条射线的方向（弧度），0~360° 每隔 step 一条，默认 90
        # 条；radii 是每条射线上采样点的半径（像素），从候选半径往里 half、
        # 往外 half，每隔 1 像素一个，下限 5 像素。candidate 是 [u, v, 半径]，
        # 所以 candidate[2] 是候选半径。
        angles = np.deg2rad(np.arange(0.0, 360.0, step))
        radii = np.arange(max(5.0, candidate[2] - half),
                          candidate[2] + half + 1.0, 1.0)
        # map_x、map_y 是所有采样点在原图里的坐标，排成“射线数 × 半径数”的
        # 表：第 i 行第 j 列是第 i 条射线上第 j 个半径那个点。用三角函数
        # 算：x = 圆心x + r·cos(角)，y = 圆心y + r·sin(角)。
        map_x = (candidate[0] + np.cos(angles)[:, None] *
                 radii[None, :]).astype(np.float32)
        map_y = (candidate[1] + np.sin(angles)[:, None] *
                 radii[None, :]).astype(np.float32)
        # h、w 是图的高、宽（像素）。valid：采样点是否离画面四边都至少 3
        # 像素（太靠边取不到完整的邻域）。
        h, w = frame.shape[:2]
        valid = ((map_x >= 3) & (map_x < w - 3) &
                 (map_y >= 3) & (map_y < h - 3))
        # remap：按 map_x、map_y 给的坐标到 frame 里取颜色，得到“射线数 ×
        # 半径数 × 3”的表 colors，最后一位是 B、G、R 三个 0~255 的数。
        # INTER_LINEAR 是双线性插值：坐标不是整数时，用周围四个像素按距离
        # 加权算出来。后面的计算都用浮点数（astype float32）。
        colors = cv2.remap(frame, map_x, map_y, cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT).astype(np.float32)
        # 沿半径方向做 5 个点的高斯平滑（核 (5, 1)：半径方向 5 个点、射线
        # 方向 1 个点，也就是不在射线之间混），压一压噪声。
        colors = cv2.GaussianBlur(colors, (5, 1), 1.0)
        # ---- 第 2 步：每条射线上找盘沿 ----
        # 饱和度（颜色的鲜艳程度，0~255）：三个通道里最大值和最小值差得越多
        # 越鲜艳；白、灰、黑都接近 0。算法是 (最大 − 最小) × 255 ÷ 最大。
        # cyqm 同款饱和度剔除：在采样矩阵上就地按 BGR max/min 算饱和度，
        # 盘上的彩色物料像素不参与外圆边缘扫描（否则物料压边/近边时其
        # 彩色梯度会抢走径向峰值，致稳定窗反复掉落）。
        maximum = np.max(colors, axis=2)
        minimum = np.min(colors, axis=2)
        saturations = (maximum - minimum) * 255.0 / np.maximum(maximum, 1.0)
        # gradients 是“径向梯度”：沿同一条射线相隔 2 像素的两个采样点，BGR
        # 三个数分别相减，再求这三个差的整体大小（0~255 的量级）；颜色突变
        # 越厉害值越大。表的两端算不了差分，所以 valid 和 sample_radii 都
        # 去掉首尾各一个点，让三者行列对齐（列数都是“半径数 − 2”）。
        gradients = np.linalg.norm(colors[:, 2:, :] - colors[:, :-2, :], axis=2)
        valid = valid[:, 1:-1] & valid[:, :-2] & valid[:, 2:]
        sample_radii = radii[1:-1]
        # prior 是“先验”：一条以候选半径为中心的钟形曲线，宽度（标准差）是
        # max(8, half × 0.7) 像素，默认 19.6。离候选半径越远的半径分数越
        # 低——这样别的边即使更强，离候选远一些也不容易抢走。scores = 梯度
        # × 先验；画面外的点和彩色物料的点直接记成负无穷（下面的 argmax
        # 不会选到它们）。
        prior = np.exp(-0.5 * ((sample_radii - candidate[2]) /
                               max(8.0, half * 0.7)) ** 2)
        scores = gradients * prior[None, :]
        scores[~valid] = -np.inf
        scores[saturations[:, 1:-1] >=
               self.p['saturated_pixel_threshold']] = -np.inf
        # 每条射线（表的每一行）取分数最高的那个半径当盘沿；strength 是那里
        # 的梯度。eligible：这条射线的盘沿算不算数——分数是有限值（在画面
        # 内、不是彩色物料），并且梯度不小于 min_edge_strength。
        index = np.argmax(scores, axis=1)
        rows = np.arange(len(angles))
        strength = gradients[rows, index]
        eligible = np.isfinite(scores[rows, index]) & \
            (strength >= p['min_edge_strength'])
        # 够格的射线不足 20 条，这次精修放弃。
        if np.count_nonzero(eligible) < 20:
            return None
        # ---- 第 3 步：拟合 ----
        # 把够格的射线上的盘沿点换算回画面坐标（还是 x = 圆心x + r·cos，
        # y = 圆心y + r·sin），用 _robust_fit_circle 拟合成圆；半径还要在
        # coarse_min_radius ~ coarse_max_radius 之间（在拟合函数里检查）。
        selected_angles = angles[eligible]
        selected_radii = sample_radii[index[eligible]]
        points = np.column_stack((
            candidate[0] + selected_radii * np.cos(selected_angles),
            candidate[1] + selected_radii * np.sin(selected_angles)))
        strengths = strength[eligible]
        circle = _robust_fit_circle(points, p['coarse_min_radius'],
                                    p['coarse_max_radius'])
        if circle is None:
            return None
        center, radius, inliers = circle
        # rms（拟合误差）：被采用的盘沿点到圆周的距离，平方、取平均、再开
        # 方，单位像素。inliers 标记哪些盘沿点最后被采用。
        distances = np.linalg.norm(points[inliers] - center, axis=1)
        rms = float(np.sqrt(np.mean((distances - radius) ** 2)))
        if rms > p['max_fit_rms']:
            return None
        # point_angles：每个被采用的盘沿点相对新圆心的方向（弧度）。
        point_angles = np.mod(np.arctan2(points[inliers, 1] - center[1],
                                         points[inliers, 0] - center[0]),
                              2 * np.pi)
        longest = _longest_arc_angles(point_angles)
        # 只根据一小段弧拟合出来的圆不可靠（弧越短，圆心和半径越不准），所以
        # 要求连续可见的弧至少 min_visible_arc（默认 90）度。
        if longest < p['min_visible_arc']:
            return None
        # ---- 第 4 步：置信度 ----
        # 置信度（0~1）= 三项加权相加，封顶 1：
        #   可见弧长 0.35 × min(1, 弧长 ÷ 180°)：弧长到 180° 就拿满 0.35；
        #   拟合误差 0.50 × max(0, 1 − rms ÷ (max_fit_rms × 1.5))：rms 为 0
        #     拿满 0.50，到 max_fit_rms × 1.5（默认 10.5 像素）降为 0；
        #   边强度 0.15 × edge_score：edge_score = min(1, 梯度中位数 ÷ 20)，
        #     梯度中位数到 20 就拿满 0.15。
        # edge_score 没有放进返回的字典。
        edge_score = min(1.0, float(np.median(strengths[inliers])) / 20.0)
        confidence = min(1.0, 0.35 * min(1.0, longest / 180.0) +
                         0.50 * max(0.0, 1.0 - rms / (p['max_fit_rms'] * 1.5)) +
                         0.15 * edge_score)
        return {'u': float(center[0]), 'v': float(center[1]),
                'radius': float(radius), 'visible_arc_deg': float(longest),
                'fit_rms_px': rms, 'confidence': confidence,
                'detail': 'outer circle refined'}

