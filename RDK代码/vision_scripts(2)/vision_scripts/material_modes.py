#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""物料模式：HSV跟踪、跨颜色仲裁、固定抓取区+转盘运动状态机与连续流回传。

一、这个文件是干什么的
    主程序里“物料模式”的工作线程：拿到相机的一帧图，找出六色物料，画
    到调试画面上。一个类（MaterialModeWorker）管两种模式：
        material_all   六色全检，只显示，不发串口；
        material_track 只盯一种颜色（编号 1~6），判断这种颜色的物料有
                       没有停稳、停在哪个抓取区里，把结论写进结果字典，
                       由主程序的发送线程去发 0x11 帧。
    一帧的处理顺序（MaterialModeWorker._process）：
        去畸变 →（追踪模式）把识别范围外的像素清零 → 找物料
        → 跨颜色仲裁（同一个物料被两种颜色同时认领时只留一个）
        →（追踪模式）只留目标色 → 选上报区和目标 → 转盘运动状态机
        → 画标注和统计文字 → 发布结果。

二、它在整个程序里的位置
    谁调用它：
        - logistics_vision_main.py 启动时创建两个实例，放在
          workers['material_all'] 和 workers['material_track']；
          ModeManager 切到物料模式时调用 start_mode()（追踪模式会带
          color=追踪颜色），FrameDispatcher 每来一帧调用 submit()。
          帧的实际处理由基类线程回调 _process() 完成。
        - 主程序的发送线程（VisionPublisher._publish_material）读
          worker.latest 里的 settled、grasp_ready、state、region、
          track_color，决定 0x11 帧发不发、发什么；显示函数
          display_frame 读 status、state_name、target 画窗口标题。
    它调用谁：
        - material_color_detect.py：找物料、读阈值配置、画标注；
        - material_grasp.py：抓取区定义、转盘运动状态机、状态编号；
        - mode_worker.py：ModeWorker 基类（线程、最新帧信箱、会话隔离）。
    本文件自己不发串口，0x11 帧全部由主程序编码和发送。

三、数据怎么流
    输入（每帧）：相机原始图 frame（BGR，640x480）、这一帧的采集时刻
    source_ns（纳秒，单调时钟）、会话代号 generation（切一次模式加一，
    用来丢弃旧会话的结果）。
    输出：通过基类的 _publish() 写到三处——self.latest（结果字典）、
    self.latest_canvas（画好标注的画面）、self.latest_source_ns。
    latest 里和追踪判断有关的字段：
        status          追踪模式：'TRACKING'（看到目标色）或 'LOST'
                        （没看到）；全检模式：'DETECTED' 或 'NONE'；
                        阈值配置读不出来时两种模式都是 'CONFIG_ERROR'
        materials       这一帧关心的物料列表（追踪模式只有目标色）
        ambiguous       有歧义的色块群，每个元素是并列的几个 MaterialBlob
        target          选出来的那一个目标（MaterialBlob），没有则 None
        state           状态机当前状态，0~6（material_grasp 的 STATE 枚举）
        state_name      状态名，如 'WAIT_MOTION'、'READY'（画面和日志用）
        grasp_ready     True 表示状态为 READY（5），可以抓
        region          上报的抓取区编号：0=没有有效区，1/2/3=近端/左远端
                        /右远端
        in_region       目标是否在上报的抓取区内
        settled         转盘已停稳（不看目标在不在区内）
        speed_px_s      本帧速度（px/s）；没有测速对象时为 None
        grasp_center    目标质心 (x, y)，浮点像素；没有目标或区内多物料
                        时为 None
        track_color     本周期追踪的颜色编号
    全检模式和 CONFIG_ERROR 的结果里没有 state、region、settled 这些
    状态机字段。主程序的发送线程只在 settled 为 True 时以 10Hz 发
    0x11 帧：AA 55 11 03 STATE COLOR REGION CK 0D 0A。有有效区 →
    STATE=5+REGION；没有有效区 → STATE=0/1/6、REGION=0。

四、要调参看哪里
    本文件没有要调的数字，可调的都在别处：
        追踪颜色        --track-color 1~6（主程序命令行）。运行时按 c
                        轮换，或由串口命令（0x10，模式 3 + 颜色）指定
        三个抓取区      material_grasp.py 的 GraspParams，命令行
                        --grasp-region-*、--grasp-region2-*、
                        --grasp-region3-*（cx、cy 是中心，w、h 是宽高，
                        单位 px）。追踪模式的识别范围跟着三个区自动算
                        出来，见 _process_roi
        停稳判断门槛    GraspParams 的 moving_speed_px_s、
                        near_stop_speed_px_s、required_moving_frames、
                        required_low_speed_frames（material_grasp.py），
                        命令行 --grasp-moving-speed-px-s 等
        六色阈值        阈值 JSON 文件（路径见 material_color_detect.py）
        形状过滤参数    material_color_detect.py 的 DEFAULT_DETECT_PARAMS
    本文件里写死的只有显示用的数字：识别范围外的画面压暗到 35%，
    左侧统计文字各行的 y 坐标（78、104、130、154、178）。

五、相关文件
    mode_worker.py            基类：线程、submit、_publish、generation
    material_grasp.py         抓取区、状态机、STATE_* 和 REGION_* 常量
    material_color_detect.py  找物料（MaterialBlob）、阈值配置
    logistics_vision_main.py  创建本类的实例、0x11 编码与发送、窗口显示
    tests/test_material_modes.py、tests/test_material_grasp.py  离线回归
"""

import math
import time

import cv2
import numpy as np

from mode_worker import ModeWorker
from material_grasp import (GraspMotionJudge, GraspParams, IMAGE_H, IMAGE_W,
                            REGION_LEFT, REGION_NEAR, REGION_NONE, REGION_PRIORITY,
                            REGION_RIGHT, STATE_NAMES,
                            STATE_MULTI, STATE_READY)
from material_color_detect import (COLOR_NAMES, ColorConfigError,
                                   annotate_blobs, draw_debug_label, find_material_blobs,
                                   load_color_config)

REGION_COLOR_AMBIGUOUS = 0xFF


def bbox_iou(a, b):
    """两个外接框的重叠度 IoU：交集面积 ÷ 并集面积，取值 0~1。

    a、b：外接框 (x, y, w, h)，左上角坐标加宽、高，单位 px。
    返回：0 表示完全不重叠，越接近 1 重叠得越多，1 表示完全重合。
    分母里的 max(1, …) 是防止两个框都没有面积时除以 0。
    谁调用：resolve_color_overlaps，用来判断两个色块是不是压在一起。"""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    overlap = max(0, min(ax + aw, bx + bw) - max(ax, bx)) * max(
        0, min(ay + ah, by + bh) - max(ay, by))
    return overlap / max(1, aw * ah + bw * bh - overlap)


def resolve_color_overlaps(blobs):
    """跨颜色 IoU>=0.5 连通簇仲裁；同分最高候选作为一处歧义显示。

    为什么需要：同一个物料可能同时符合两种颜色的阈值（例如蓝色和
    浅蓝），于是在 blobs 里出现两个位置几乎重叠、颜色不同的色块。本
    函数决定每一“群”重叠在一起的色块只留哪一个。

    blobs：find_material_blobs 返回的 MaterialBlob 列表（全部颜色）。
    做法：
        1. “颜色不同、并且外接框 IoU ≥ 0.5”的两个色块算相连；相连
           可以传递（A 连 B、B 连 C，则 A、B、C 算一群）；
        2. 每一群里面比 confidence（置信度）：最高的那个胜出；并列
           最高（差值不超过 1e-9）算歧义，整群都不采用；
        3. 同颜色的两个色块之间不算相连——同色出现两个就当是两个
           物料。
    返回 (accepted, ambiguous)：
        accepted   胜出的 MaterialBlob 列表，按（颜色编号，质心 x，
                   质心 y）排序；
        ambiguous  歧义群的列表，每个元素是并列的那几个 MaterialBlob。
    谁调用：MaterialModeWorker._process，每帧一次，在按颜色筛选之前。"""
    # remaining：还没归入任何一群的色块下标。每次从剩下的一堆里取编号
    # 最小的当种子，把和它直接或间接相连的色块全部找出来凑成一群
    # （component），然后在这一群里选出胜者。
    remaining = set(range(len(blobs)))
    accepted, ambiguous = [], []
    while remaining:
        first = min(remaining)
        remaining.remove(first)
        component, pending = [first], [first]
        while pending:
            # neighbors：和当前色块颜色不同、外接框 IoU ≥ 0.5、并且还没
            # 被归群的色块。把它们从 remaining 挪进这一群，再接着找它们
            # 各自的相邻色块（广度优先）。
            current = blobs[pending.pop()]
            neighbors = [i for i in sorted(remaining)
                         if current.color_id != blobs[i].color_id
                         and bbox_iou(current.bbox, blobs[i].bbox) >= 0.5]
            remaining.difference_update(neighbors)
            component.extend(neighbors)
            pending.extend(neighbors)
        # 先找出这一群里的最高置信度；和它并列（差值不超过 1e-9）的都
        # 算并列最高。只有一个 → 采用；不止一个 → 整群记为歧义。
        candidates = [blobs[i] for i in component]
        score = max(b.confidence for b in candidates)
        winners = [b for b in candidates
                   if math.isclose(b.confidence, score, rel_tol=0, abs_tol=1e-9)]
        if len(winners) == 1:
            accepted.append(winners[0])
        else:
            ambiguous.append(winners)
    # 排序让输出顺序稳定：先按颜色编号，再按质心从左到右、从上到下。
    accepted.sort(key=lambda b: (b.color_id, *b.center))
    return accepted, ambiguous


def _region_colors(blobs, ambiguous, grasp_params):
    """用全部颜色统计三个抓取区，按左上、右上、中下返回颜色字节。"""
    colors = {}
    for blob in blobs:
        region = grasp_params.region_of(blob.center)
        if region != REGION_NONE:
            colors[region] = REGION_COLOR_AMBIGUOUS if region in colors else blob.color_id
    for group in ambiguous:
        for blob in group:
            region = grasp_params.region_of(blob.center)
            if region != REGION_NONE:
                colors[region] = REGION_COLOR_AMBIGUOUS
    return tuple(colors.get(region, 0)
                 for region in (REGION_LEFT, REGION_RIGHT, REGION_NEAR))


class MaterialModeWorker(ModeWorker):
    """物料模式的工作线程（material_all 和 material_track 共用这一个类）。

    ModeWorker 基类负责：自己的线程、只保留最新一帧的“信箱”、切换
    模式时用 generation（会话代号）丢弃旧会话的结果、把异常拦在线程
    里。本类只负责“一帧怎么处理”（_process）和“进入模式时怎么复位”
    （_reset_state）；这两个方法都由基类的线程回调，不要在别的线程
    直接调用。结果字典各字段的含义见模块文档字符串。

    本类比基类多出来的属性：
        und           去畸变器（有 remap 方法），由主程序传入
        config_path   阈值 JSON 的路径
        track         True=追踪模式，False=全检模式
        grasp_params  抓取参数（GraspParams）
        _color        追踪的颜色编号（全检模式下没用）
        _judge        转盘运动状态机（GraspMotionJudge，仅追踪模式）
        _judge_color  _judge 是为哪种颜色建的，用来判断是不是“同色”
        _config       读进来的阈值配置；读成功后一直留在内存里
        _config_error 配置读不出来时的错误信息，空字符串表示正常
        _stats_time / _stats_count / _stats_ms
                      终端统计用的计时起点、帧数、累计耗时"""

    def __init__(self, und, config_path, track=False, grasp_params=None):
        """新建一个物料模式工作线程。构造完线程就已经在跑，只是在等帧。

        und：去畸变器，只要有 remap(frame) 方法、返回去畸变后的图即可
            （主程序传的是 Undistorter）。
        config_path：六色阈值 JSON 的路径（主程序传 --material-config）。
        track：True 建追踪模式的线程，False 建全检模式的线程。线程名
            是 'material_track-worker' 或 'material_all-worker'，日志
            前缀用的是模式名。
        grasp_params：抓取参数；不传就用 GraspParams 的默认值（主程序
            会把自己由 --grasp-* 参数拼出来的那份传进来）。
        谁调用：主程序 main()，启动时各建一个，之后一直复用。"""
        self.mode = 'material_track' if track else 'material_all'
        super().__init__(self.mode + '-worker')
        self.und = und
        self.config_path = config_path
        self.track = track
        self.grasp_params = grasp_params or GraspParams()
        # 下面两个是阈值配置的缓存和错误信息，在 _reset_state 里读取。
        self._config = None
        self._config_error = ''
        self._clear_output()
        self._start_worker()

    def _clear_output(self):
        """把输出清成“还没有任何结果”的样子（基类的输出 + 本类的 latest）。

        基类的 _clear_output 清 latest_canvas 和 latest_source_ns；本类
        再把 latest 字典恢复成初始值：状态 WAITING、没有物料和目标、
        没停稳，state 为 0（NOT_VISIBLE）。
        谁调用：__init__；基类的 start_mode 和 stop_mode（切换模式时）；
        基类线程处理某一帧出错时。调用时已持有输出锁。"""
        super()._clear_output()
        self.latest = {'status': 'WAITING', 'materials': [], 'ambiguous': [],
                       'target': None, 'track_color': None, 'elapsed_ms': 0.0,
                       'error': '', 'grasp_ready': False, 'grasp_center': None,
                       'state': 0, 'state_name': 'NOT_VISIBLE',
                       'speed_px_s': None, 'in_region': False,
                       'settled': False, 'generation': self.generation}

    def _reset_state(self, color=1, preserve_motion=False):
        """进入（或重新进入）本模式时复位算法状态。在工作者线程里执行。

        color：要追踪的颜色编号 1~6（全检模式不用它，取默认值 1）。
        preserve_motion：True 表示“同色重臂”——只清状态机的低速证据和
            测速基线，保留“已经见过转盘转动”这个事实；False 表示全清。
            主程序 ModeManager.request_mode 收到和当前同色的追踪命令时
            传 True，换色或从别的模式进来时传 False。
        做的事：
            1. 记下追踪颜色 _color；
            2. 追踪模式：新建一个状态机；同色重臂时改为对原来的状态机
               调用 soft_rearm()；
            3. 清零终端统计（计时起点、帧数、累计耗时）和配置错误信息；
            4. 第一次激活时读阈值配置。只读一次：读成功后一直用内存里
               的那份；读失败就记下错误，画面显示 CONFIG_ERROR，下次
               重新进入模式时会再试。
        谁调用：基类 ModeWorker._run——本线程拿到某个会话的第一帧时；
        处理某一帧出了异常之后，下一帧也会再调用一次。"""
        self._color = color
        if self.track:
            if (preserve_motion and getattr(self, '_judge', None) is not None
                    and getattr(self, '_judge_color', None) == color):
                # 乙路线：同色重臂保留 motion_confirmed——盘停后重发命令
                # 重新攒低速证据即可 READY；换色/进模式走全清分支。
                self._judge.soft_rearm()
            else:
                self._judge = GraspMotionJudge(self.grasp_params)
                self._judge_color = color
        self._stats_time = time.monotonic()
        self._stats_count = 0
        self._stats_ms = 0.0
        self._config_error = ''
        # 首次激活才读取；读取失败后重新进入模式可重试，不影响其余模式。
        if self._config is None:
            try:
                self._config = load_color_config(self.config_path)
                print(f'[{self.mode}] HSV配置: {self.config_path}')
            except ColorConfigError as exc:
                self._config_error = str(exc)
                print(f'[{self.mode}][错误] {exc}')

    def _draw_regions(self, canvas, highlight=0):
        """三抓取区可视化：青色=常规，绿色=当前上报区。

        canvas：要画的图，直接在上面画；highlight：要高亮成绿色的抓取
        区编号，0 表示都不高亮。每个区画一个矩形框，并在框内左上角写
        'GRASP R1' 这样的区号。
        “当前上报区”指区内恰好有 1 个目标色物料、被选为上报对象的那
        一区。从选中起就画成绿色，这时状态可以是 WAIT_MOTION、MOVING
        等，不一定是 READY（停稳之后发 0x11 时它才对应 STATE=5）。
        谁调用：_process（追踪模式），压暗画面后画一次；选出上报区后
        再带 highlight 重画一次。"""
        for rid, cx, cy, w, h in self.grasp_params.regions():
            x0 = int(round(cx - w / 2))
            y0 = int(round(cy - h / 2))
            x1 = int(round(cx + w / 2))
            y1 = int(round(cy + h / 2))
            color = (0, 255, 0) if rid == highlight else (255, 255, 0)
            cv2.rectangle(canvas, (x0, y0), (x1, y1), color, 1, cv2.LINE_AA)
            cv2.putText(canvas, f'GRASP R{rid}', (x0 + 4, y0 + 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1,
                        cv2.LINE_AA)

    def _process_roi(self):
        """追踪模式识别 ROI（2026-11-17 用户定案）：左取 REGION 2 左边界、
        右取 REGION 3 右边界、下取 REGION 1 下边界，上侧不裁——随
        --grasp-region* 参数自动联动，ROI 外像素清零不参与识别。

        ROI = Region of Interest，感兴趣区域，即只处理画面中的这一块。
        返回 (x0, y0, x1, y1)，单位 px：x0 是左边界所在列，x1 是右边界
        的下一列（不含），y0 固定为 0（上侧不裁），y1 是下边界的下一行
        （不含）。按默认抓取区算出来是 x 95~545、y 0~440。结果已经夹在
        画面范围内，x1 至少比 x0 大 1。
        谁调用：_process，追踪模式每帧调用一次。"""
        p = self.grasp_params
        x0 = max(0, min(IMAGE_W - 1, int(round(p.region2_cx - p.region2_w / 2))))
        x1 = max(x0 + 1, min(IMAGE_W, int(round(p.region3_cx + p.region3_w / 2))))
        y1 = max(1, min(IMAGE_H, int(round(p.region_cy + p.region_h / 2))))
        return x0, 0, x1, y1

    def _process(self, frame, source_ns, generation):
        """处理一帧：找物料、选目标、跑状态机、画图、发布结果。

        在工作者线程里执行，每收到一帧调用一次（基类 ModeWorker._run）。
        frame：相机原始图，BGR，640x480。
        source_ns：这一帧的采集时刻，纳秒（单调时钟）。状态机用它算
            帧间隔；主程序用它判断结果是否过期。
        generation：这一帧所属的会话代号。发布时如果它已经和当前代号
            不一致（处理期间切过模式），结果直接丢弃。
        没有返回值。结果通过基类的 _publish() 写到 self.latest、
        self.latest_canvas、self.latest_source_ns，主程序的显示线程和
        发送线程从那里读。"""
        # started 用来统计本帧耗时（毫秒）。先去畸变：相机镜头会让画面
        # 边缘弯曲，用标定参数拉直之后，像素坐标才能用来判断位置。
        # canvas 是给人看的画面（上面画各种标注）；working 是给识别用的
        # 图（追踪模式下会被清零一部分）。
        started = time.monotonic()
        undist = self.und.remap(frame)
        canvas = undist.copy()
        working = undist
        if self.track:
            x0, _, x1, y1 = self._process_roi()
            # ROI 外像素清零不参与识别；画布同步压暗（乘 0.35）直观显示
            # 裁剪范围；区域框在压暗后绘制保持高亮。
            # 清零对各种颜色的效果不一样：彩色物料的出厂阈值下限都要
            # 求一定的饱和度和明度，纯黑像素（S=0、V=0）不会命中；但黑
            # 色阈值的 S、V 下限是 0，纯黑像素会命中黑色掩膜。清零区连
            # 成的一大片靠面积和边长上限（max_area_px、max_dimension_px）
            # 被滤掉。副作用：黑色物料贴到 ROI 边界约 6 像素以内时，会
            # 和清零区连成一片，整块一起被滤掉。
            working = undist.copy()
            working[:, :x0] = 0
            working[:, x1:] = 0
            working[y1:, :] = 0
            canvas[:, :x0] = (canvas[:, :x0] * 0.35).astype(np.uint8)
            canvas[:, x1:] = (canvas[:, x1:] * 0.35).astype(np.uint8)
            canvas[y1:, :] = (canvas[y1:, :] * 0.35).astype(np.uint8)
            self._draw_regions(canvas)
        # 阈值配置读不出来：不识别，在画面上写一行红字提示，把状态发布成
        # CONFIG_ERROR（结果里不含状态机字段）后直接返回。具体错误信息在
        # 终端里，也存在结果的 error 字段里。
        if self._config_error:
            cv2.putText(canvas, 'HSV CONFIG ERROR - see terminal', (8, 100),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            self._publish(generation, latest={
                'status': 'CONFIG_ERROR', 'materials': [], 'ambiguous': [],
                'target': None, 'track_color': self._color if self.track else None,
                'elapsed_ms': 0.0, 'error': self._config_error,
                'grasp_ready': False, 'generation': generation},
                latest_canvas=canvas, latest_source_ns=source_ns)
            return

        # 找物料，再做跨颜色仲裁。visible 是“这一帧关心的物料”：追踪
        # 模式只留目标色，全检模式是全部。只给它们画轮廓、外接框和标签。
        blobs, ambiguous = resolve_color_overlaps(
            find_material_blobs(working, self._config))
        visible = ([b for b in blobs if b.color_id == self._color]
                   if self.track else blobs)
        annotate_blobs(canvas, visible)
        # 有歧义的色块群（同一个物料被两种颜色同时认领、置信度又打平）
        # 用橙色框加 AMBIGUOUS 字样标出来，不参与追踪。
        for group in ambiguous:
            x, y, w, h = group[0].bbox
            cv2.rectangle(canvas, (x, y), (x + w, y + h), (0, 165, 255), 2)
            cv2.putText(canvas, 'AMBIGUOUS', (x, max(14, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 165, 255), 1)

        # 下面是追踪模式的“选区、选目标”。四个变量：multi=区内是否多
        # 物料，target=选出的目标，report_region=上报区编号，region_counts
        # =每个区里有几个目标色物料（键是区号，0 表示区外）。
        multi = False
        target = None
        report_region = REGION_NONE
        region_counts = {}
        if self.track:
            # 三区选择（优先级 1>2>3）：逐区计数，恰好1个=有效候选，
            # ≥2=歧义区跳过；上报最高优先级有效区；目标全在歧义区→MULTI。
            # 区外物料不产生歧义，仅作为显示/测速对象。
            # 做法：对每个目标色物料问 region_of()——它的质心落在哪个
            # 抓取区（0=都不在），逐区累加。
            for b in visible:
                rid = self.grasp_params.region_of(b.center)
                region_counts[rid] = region_counts.get(rid, 0) + 1
            # valid：恰好有 1 个目标色物料的区，已按优先级排好；取第一个
            # 当上报区。一个有效区都没有、并且有某个区里是 2 个及以上，
            # 才算多物料（multi）——目标全在区外时不算。
            valid = [rid for rid in REGION_PRIORITY
                     if region_counts.get(rid, 0) == 1]
            report_region = valid[0] if valid else REGION_NONE
            multi = bool(visible) and report_region == REGION_NONE and any(
                c >= 2 for rid, c in region_counts.items() if rid)
            # 目标怎么选：
            #   区内多物料——取面积最大的那个，只为在画面上标出位置，
            #     不拿它测速；
            #   有上报区——就取上报区里的那一个；
            #   目标都在区外——取面积最大的那个，用来显示和提供转动证据。
            if multi:
                target = max(visible, key=lambda b: b.area_px) if visible else None
            elif report_region:
                target = next(b for b in visible if
                              self.grasp_params.region_of(b.center) == report_region)
            else:
                target = max(visible, key=lambda b: b.area_px) if visible else None
            # status 只看有没有看到目标色，和目标在不在区里无关。
            status = 'TRACKING' if visible else 'LOST'
        else:
            status = 'DETECTED' if blobs else 'NONE'
        # 在目标质心画一个白色十字；区内多物料时再标一个 MULTI。
        if target is not None:
            center = tuple(round(v) for v in target.center)
            cv2.drawMarker(canvas, center, (255, 255, 255),
                           cv2.MARKER_CROSS, 24, 2)
            if multi:
                cv2.putText(canvas, 'MULTI', (center[0] + 14, center[1] - 14),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
        # 追踪模式：把选好的目标交给转盘运动状态机，得到状态、速度、是否
        # 停稳等（字段见 _judge_result）；然后把上报区高亮成绿色，重画
        # 一次区域框。全检模式下 grasp 是空字典，结果里就没有状态机字段。
        grasp = {}
        if self.track:
            grasp = self._judge_result(target, report_region, multi, source_ns)
            grasp['region_colors'] = _region_colors(blobs, ambiguous, self.grasp_params)
            self._draw_regions(canvas, highlight=grasp.get('region', 0))
        # 画面左侧的统计文字，每项是 (文字, 这一行的 y 坐标)。窗口最上面
        # 两行（y=24 的标题、y=50 的按键提示）是主程序 display_frame 画的，
        # 这里从 y=78 往下排：
        #   六色各几个和歧义群数（R 红 Y 黄 B 蓝 G 绿 K 黑 L 浅蓝；追踪
        #   模式下 visible 只含目标色，所以只有目标色那一项可能不是 0）；
        #   P1/P2/P3：三个抓取区里各有几个目标色物料；
        #   有目标时写 TARGET (centroid)；追踪模式再写 GRASP 状态名和速度。
        counts = {cid: sum(b.color_id == cid for b in visible) for cid in COLOR_NAMES}
        hud = [('R%d Y%d B%d G%d K%d L%d  ambiguous=%d' % (
            *counts.values(), len(ambiguous)), 78)]
        if self.track:
            hud.append(('P1:%d P2:%d P3:%d' % tuple(
                region_counts.get(rid, 0) for rid in REGION_PRIORITY), 104))
        if target is not None:
            hud.append(('TARGET (centroid)', 130))
        if self.track:
            hud.append((f"GRASP {grasp['state_name']}", 154))
            speed = grasp.get('speed_px_s')
            if speed is not None:
                hud.append((f'speed={speed:.1f}px/s', 178))
        for text, y in hud:
            draw_debug_label(canvas, text, (8, y))
        # 组装结果字典：和状态机的字段（grasp 字典）合并后发布。_publish
        # 发现会话代号已经变了（处理这一帧期间切过模式）就返回 False、
        # 结果作废，这时也不计入统计。
        elapsed_ms = (time.monotonic() - started) * 1000
        result = {'status': status, 'materials': visible, 'ambiguous': ambiguous,
                  'target': target, 'track_color': self._color if self.track else None,
                  'elapsed_ms': elapsed_ms, 'error': '', 'generation': generation,
                  'grasp_ready': False, **grasp}
        if not self._publish(generation, latest=result, latest_canvas=canvas,
                             latest_source_ns=source_ns, last_error=''):
            return
        self._stats_count += 1
        self._stats_ms += elapsed_ms
        # 终端统计：每满 5 秒打一行帧率、平均每帧耗时、各色数量、状态和
        # 目标位置。前缀是模式名，方便在日志里找。
        now = time.monotonic()
        if now - self._stats_time >= 5.0:
            center = None if target is None else tuple(round(v, 1) for v in target.center)
            print(f'[{self.mode}] fps={self._stats_count / (now - self._stats_time):.1f} '
                  f'ms={self._stats_ms / self._stats_count:.1f} counts={counts} '
                  f'ambiguous={len(ambiguous)} status={status} centroid={center} '
                  f'grasp={grasp.get("reason", "--")} center={grasp.get("grasp_center")}')
            self._stats_time, self._stats_count, self._stats_ms = now, 0, 0.0

    def _judge_result(self, target, report_region, multi, source_ns):
        """转盘运动状态机（三区版）：测速对象 = 上报区内的物料（区外时
        为最大面积候选，仅提供转动证据）；multi/不可见时无测速对象。

        target：_process 选出的目标（MaterialBlob）或 None；
        report_region：上报区编号，0 表示没有；multi：区内是否多物料；
        source_ns：本帧采集时刻（纳秒）。
        返回：要合并进结果字典的字段——
            grasp_ready   状态是否为 READY（5）
            state         状态编号 0~6
            state_name    状态名（画面上显示）
            reason        和 state_name 相同，用在终端日志里
            region        上报区编号 0~3
            in_region     目标是否在上报区内
            settled       转盘是否已停稳（不看目标在不在区内）。主程序
                          发送线程看到它为 True 才发 0x11
            speed_px_s    本帧速度（px/s）；本帧没有测速对象时为 None
            grasp_center  目标质心 (x, y)，浮点像素；没有目标或区内多
                          物料时为 None
            track_color   本周期追踪的颜色编号
        谁调用：_process，追踪模式每帧一次。"""
        # 先决定“拿谁来测速”（measure）以及它算不算在区内（in_reg）。
        if multi:
            measure, in_reg = None, False
        elif report_region:
            measure, in_reg = target, True
        else:
            # 区外目标也参与测速（提供转动证据）；触边距圈的由判定器剔除
            measure, in_reg = target, False
        # 时间戳从纳秒换成秒交给状态机；它内部用相邻两帧的差算速度。
        state, speed = self._judge.update(source_ns / 1e9, measure, in_reg,
                                          multi)
        return {'grasp_ready': state == STATE_READY,
                'reason': STATE_NAMES[state],
                'state': state, 'state_name': STATE_NAMES[state],
                'speed_px_s': speed if measure is not None else None,
                'grasp_center': (tuple(float(v) for v in target.center)
                                 if target is not None and not multi else None),
                'in_region': bool(in_reg),
                'region': int(report_region),
                'settled': self._judge.settled,
                'track_color': self._color}
