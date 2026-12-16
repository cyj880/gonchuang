#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""物料抓取判定：三抓取区（近端/左远端/右远端）+ 转盘运动状态机。

一、这个文件是干什么的
    只做“判断”，不做图像识别。画面里有哪些物料由 material_color_detect.py
    找出来；本文件负责两件事：
        GraspParams        三个抓取区在画面里的位置和大小，以及判断用的
                           各个门槛（全是可调参数）。
        GraspMotionJudge   转盘运动状态机。它每帧看一眼目标物料的位置，
                           按“先见运动 → 转动确认 → 低速证据 → 停稳
                           （settled）”一步步走，回答“转盘停稳了没有、
                           物料能不能抓”。
    几条设计决定和依据：
        - 三区（2026-11-15 三区扩展，cyqm 三槽位思路移植，用户定案）：
          REGION 1=近端（原单抓取区）、2=左远端、3=右远端，优先级 1>2>3；
          逐区独立判定有效性：区内恰好 1 个目标色物料=有效候选，≥2=歧义
          区跳过；上报取优先级最高的有效区（0x11 REGION 字段，LEN=3）。
          逐区计数在 material_modes.py 里做，本文件只提供区的定义；三区
          扩展时判稳状态机保持不变。
        - 判稳状态机（2026-10-31 修订，cyqm material_pickup_detector 状态
          机移植适配）：停稳判断从"单目标矩心速度门"升级为状态机——固定
          抓取区（画面中心矩形，--grasp-* 可调）+ "先见运动"（开机静止
          必须等转盘转过才允许判停，用户决定）+ 低速证据窗。依据：规则
          《竞赛命题与运行》P4 转盘匀速 6~10 秒/圈（⌀300mm），转动时
          物料 ~126-210px/s（0.5mm/px 折算），HSV 矩心噪声实测 ≤25px/s
          ——moving/near_stop 阈值为折算起点，待实机录像校准。
        - 乙路线（单片机每抓一次就重发一条同色追踪命令；重臂=重新开始
          一个判断周期）：同色重臂只清低速证据/测速基线（soft_rearm），
          保留 motion_confirmed——盘停后重发命令 ≈0.4s 重攒证据即 READY。
        - 与 cyqm 的差异（适配单色追踪 + 部分视野）：cyqm 对盘上全部物料
          取最大匹配速度、抓取区在盘缘不出画；本方案相机只见部分盘、
          物料会出入画，抓取判定只发生在目标位于区内时——区内必偏心，
          单目标速度即可信（盘转矩心必动），无需全场 max；bbox 触及边距
          防护圈的物料视为正在出入画，不参与测速与判定。

二、它在整个程序里的位置
    谁调用它：
        - material_modes.py 的 MaterialModeWorker：进入追踪模式时新建
          GraspMotionJudge；每帧调用 update() 并读 settled；用
          GraspParams.region_of() 判断物料落在哪个抓取区，用 regions()
          把三个区画到画面上。
        - logistics_vision_main.py：按 GraspParams 的字段自动生成
          --grasp-* 命令行参数（默认值只在本文件定义一份）；发送线程
          VisionPublisher 用 STATE_READY 和 result_ttl_s 决定 0x11 帧的
          内容和发不发。
    它调用谁：不调用项目里的其它文件，只用标准库（dataclass、math）。
    算法来源：cyqm 开源 material_pickup_detector.py 的状态机。

三、数据怎么流
    输入（每帧一次，由 MaterialModeWorker._judge_result 传给 update()）：
        - 测速对象：一个物料 MaterialBlob，用到它的质心 center 和外接框
          bbox（左上角 x、y 加宽 w、高 h）。单位都是 640x480 去畸变图像
          的像素 px（去畸变=用相机标定参数把镜头造成的画面弯曲拉直），
          原点在左上角，x 向右，y 向下；
        - 这一帧的时间戳（秒）；
        - 这个物料是否在上报的抓取区内；区内是否有多物料。
    输出：状态编号 0~6 和速度（px/s）。状态编号会原样填进 0x11 帧。
    串口 0x11 帧（AA 55 11 03 STATE COLOR REGION，由
    logistics_vision_main.encode_material_state_frame 编码）：转盘停稳
    （settled）后 10Hz 持续上报——有有效区 STATE=5+REGION 可夹取、
    无有效区 STATE=1/0/6，其余静默。
    STATE 枚举（encode_material_state_frame 使用）：
        0 NOT_VISIBLE   目标色物料不可见
        1 OUT_OF_REGION 可见但不在抓取区
        2 WAITING_MOTION 在区内但本周期未确认转动（禁止 READY）
        3 MOVING        转盘转动中
        4 SETTLING      减速中 / 低速证据积累
        5 READY         在区内低速证据满（可抓取）
        6 MULTI         区内同色多物料（无效，等待下一圈）

四、要调参看哪里
    全部集中在 GraspParams。单位：px 是 640x480 去畸变图像的像素，s 是
    秒，px/s 是每秒移过多少像素。每个字段都有同名命令行参数
    --grasp-<字段名>（字段名里的下划线换成连字符，例如
    --grasp-region2-cx），在这里改默认值或启动时传参数都可以。
        抓取区（中心点 cx、cy，全宽 w、全高 h）：
            region_cx/region_cy/region_w/region_h        近端区（REGION 1）
            region2_cx/region2_cy/region2_w/region2_h    左远端区（REGION 2）
            region3_cx/region3_cy/region3_w/region3_h    右远端区（REGION 3）
            默认值（2026-11-16 现场微调，用户实机调整）：近端 (320,360)
            180x160、左远端 (180,160) 170x160、右远端 (460,160) 170x160；
            运行时可用 --grasp-region*/region2*/region3* 参数覆盖。
            区调大 → 物料更容易算“在区内”，但两个物料同时落进同一区、
            被判成多物料（MULTI）的机会也变大；调小则相反。
        edge_margin_px         边距防护圈宽度（px，默认 20）：物料外接框
                               离画面边缘不足这个距离，就当作正在出入画，
                               不测速。调大 → 画面边缘附近的物料更早被排除。
        moving_speed_px_s      “算在转”的速度门槛（px/s，默认 60）。调低
                               → 更容易确认转动，质心抖动也更容易被当成
                               转动；调高 → 转盘转得慢时可能一直确认不了
                               转动，也就到不了 READY。
        near_stop_speed_px_s   “算慢”的速度门槛（px/s，默认 30），必须
                               小于 moving_speed_px_s。调高 → 更容易判
                               停稳，但还没停稳就放行的风险变大。
        required_moving_frames 连续多少帧超速才确认“转盘转过”（帧，
                               默认 2）。
        required_low_speed_frames  连续多少帧低速才算停稳（帧，默认 5）。
                               调大 → 判停稳更稳、更慢；调小 → 更快，但
                               对短暂的速度起伏更敏感。
        min_frame_interval_s   两帧间隔的下限（秒，默认 0.02）
        max_frame_interval_s   两帧间隔的上限（秒，默认 0.30）。只有间隔
                               落在这之间的两帧才拿来算速度，否则重建
                               测速基线。
        result_ttl_s           结果新鲜期（秒，默认 0.3）。主程序用：源帧
                               距现在超过这么久，就不发 0x11，窗口标题
                               显示 STALE FRAME。本文件的状态机不用它。
    状态机本身没有别的可调数字，各档判断见 GraspMotionJudge.update。

五、相关文件
    material_color_detect.py   找物料，MaterialBlob 的定义
    material_modes.py          每帧调用本文件：选区、测速、画图
    logistics_vision_main.py   0x11 帧编码与发送、--grasp-* 参数
    mode_worker.py             工作线程基类
    tests/test_material_grasp.py   状态机和 0x11 帧的离线回归
    tests/test_material_modes.py   物料模式的离线回归
    cyqm 开源 material_pickup_detector.py   状态机的算法来源
"""

from dataclasses import dataclass
import math

# 画面尺寸（px）。GraspMotionJudge._edge_guarded 用它判断物料外接框有没有
# 碰到画面边缘；material_modes.py 计算识别范围时也用它夹住边界。
IMAGE_W, IMAGE_H = 640, 480

# 状态编号：状态机的输出，也是 0x11 帧里 STATE 字节的值，含义见模块文档
# 字符串的 STATE 枚举。logistics_vision_main.py 只直接用到 STATE_READY。
STATE_NOT_VISIBLE = 0
STATE_OUT_OF_REGION = 1
STATE_WAITING_MOTION = 2
STATE_MOVING = 3
STATE_SETTLING = 4
STATE_READY = 5
STATE_MULTI = 6
# 状态名：下标是状态编号，值是显示在画面和日志里的短名字（下标 2 写作
# WAIT_MOTION）。结果字典里 state_name 和 reason 两个字段用的都是它。
STATE_NAMES = ('NOT_VISIBLE', 'OUT_OF_REGION', 'WAIT_MOTION', 'MOVING',
               'SETTLING', 'READY', 'MULTI')

# 抓取区编号（0x11 REGION 字段；2026-11-15 用户定案）
# REGION_NONE 表示不在任何抓取区；抓取区本身由 GraspParams 定义。
REGION_NONE = 0
REGION_NEAR = 1     # 近端（原单抓取区）
REGION_LEFT = 2     # 左远端
REGION_RIGHT = 3    # 右远端
# 判断“在哪个区”时按这个顺序查，编号小的优先（同一点落在两个区的重叠
# 处时算编号小的那个）。material_modes 选上报区也按这个顺序。
REGION_PRIORITY = (REGION_NEAR, REGION_LEFT, REGION_RIGHT)


@dataclass(frozen=True)
class GraspParams:
    """抓取参数：三个抓取区的位置大小，加上状态机用的各个门槛。

    怎么用：@dataclass 会按下面带类型标注的字段自动生成构造函数，所以
    可以写 GraspParams() 或 GraspParams(region_cx=300.0)；frozen=True
    表示创建之后不能再改字段，要换参数就新建一个。
    单位统一：长度 px（640x480 去畸变图像的像素），时间 s，速度 px/s。
    各字段的含义和调大调小的效果见模块文档字符串的“四、要调参看哪里”。
    谁用它：MaterialModeWorker 每个实例存一份（self.grasp_params）；
    主程序按字段名生成 --grasp-* 命令行参数，发送线程读 result_ttl_s。
    构造时由 __post_init__ 检查取值，不合法会抛 ValueError。"""

    # 近端抓取区（REGION 1；2026-11-16 现场微调：中心 (320,360)，180x160）
    # cx、cy 是区的中心坐标（px，原点在左上角，x 向右、y 向下），w、h 是
    # 区的全宽、全高（px，不是一半）。
    region_cx: float = 320.0
    region_cy: float = 360.0
    region_w: float = 180.0
    region_h: float = 160.0
    # 左远端抓取区（REGION 2；2026-11-16 现场调整，--grasp-region2-* 可覆盖）
    # cx、cy、w、h 的含义和单位同近端区。
    region2_cx: float = 180.0
    region2_cy: float = 160.0
    region2_w: float = 170.0
    region2_h: float = 160.0
    # 右远端抓取区（REGION 3；2026-11-16 现场调整，--grasp-region3-* 可覆盖）
    # cx、cy、w、h 的含义和单位同近端区。
    region3_cx: float = 460.0
    region3_cy: float = 160.0
    region3_w: float = 170.0
    region3_h: float = 160.0
    # 边距防护圈：bbox 触圈的物料视为正在出入画，不参与测速
    # 单位 px；具体怎么算“触圈”见 GraspMotionJudge._edge_guarded。
    edge_margin_px: float = 20.0
    # 运动阈值（px/s）：规则 6~10s/圈折算起点，待实机录像校准
    # moving_speed_px_s：速度不低于它算“在转”；near_stop_speed_px_s：
    # 速度不高于它算“慢”。后者必须小于前者，否则构造时就报错。
    moving_speed_px_s: float = 60.0
    near_stop_speed_px_s: float = 30.0
    # 两个帧数门槛（单位：帧）：连续超速多少帧才确认“转盘转过”；连续
    # 低速多少帧才算停稳。
    required_moving_frames: int = 2
    required_low_speed_frames: int = 5
    # 测速帧间隔有效性门（断流后大间隔会低估速度，必须重建基线）
    # 单位秒。两帧间隔不在 [下限, 上限] 之内就不算速度，见 update()。
    min_frame_interval_s: float = 0.02
    max_frame_interval_s: float = 0.30
    # 连续流源帧新鲜度
    # 单位秒。主程序发送线程和窗口显示用它，本文件的状态机不用。
    result_ttl_s: float = 0.3

    def __post_init__(self):
        """构造时的取值检查：不合法就抛 ValueError，合法什么都不做。

        @dataclass 在自动生成的 __init__ 末尾自动调用它，所以
        GraspParams(...) 这一步就会检查。检查四条：
            所有字段必须是有限（不是 nan/inf）的非负数；
            六个宽高、两个速度门槛、两个帧间隔必须大于 0；
            两个帧数必须是正整数；
            near_stop_speed_px_s 必须小于 moving_speed_px_s（否则“慢”
            和“在转”两个门槛互相矛盾）。"""
        values = vars(self)
        if not all(math.isfinite(v) and v >= 0 for v in values.values()):
            raise ValueError('抓取参数必须为有限非负数')
        for name in ('region_w', 'region_h', 'region2_w', 'region2_h',
                     'region3_w', 'region3_h', 'moving_speed_px_s',
                     'near_stop_speed_px_s', 'min_frame_interval_s',
                     'max_frame_interval_s'):
            if values[name] <= 0:
                raise ValueError(f'{name} 必须为正数')
        for name in ('required_moving_frames', 'required_low_speed_frames'):
            if type(values[name]) is not int or values[name] < 1:
                raise ValueError(f'{name} 必须为正整数')
        if self.near_stop_speed_px_s >= self.moving_speed_px_s:
            raise ValueError('near_stop_speed_px_s 必须小于 moving_speed_px_s')

    def in_region(self, center):
        """点是否在近端抓取区（REGION 1）里面，返回 True/False。

        center：点的坐标 (x, y)，px。边界上的点算在区内。
        注意这个方法只看近端区，不看另外两个区；三区的判断请用
        region_of()。现在只有离线测试调用它，主程序和 material_modes.py
        都不用。"""
        cx, cy = float(center[0]), float(center[1])
        return (abs(cx - self.region_cx) <= self.region_w / 2 and
                abs(cy - self.region_cy) <= self.region_h / 2)

    def regions(self):
        """三个抓取区 (region_id, cx, cy, w, h)，按优先级 1>2>3 排列。

        返回：含三个元组的元组，依次是近端、左远端、右远端。cx、cy 是
        区的中心坐标，w、h 是全宽、全高，单位都是 px（640x480 去畸变
        图像的像素）。
        谁调用：本类的 region_of()；material_modes.py 的
        MaterialModeWorker._draw_regions（把三个区画到画面上）。"""
        return ((REGION_NEAR, self.region_cx, self.region_cy,
                 self.region_w, self.region_h),
                (REGION_LEFT, self.region2_cx, self.region2_cy,
                 self.region2_w, self.region2_h),
                (REGION_RIGHT, self.region3_cx, self.region3_cy,
                 self.region3_w, self.region3_h))

    def region_of(self, center):
        """点所在的抓取区编号（0=不在任何抓取区）。

        center：点的坐标 (x, y)，px，通常传物料的质心。返回 1/2/3 表示
        在近端/左远端/右远端区，返回 REGION_NONE（0）表示都不在。
        同点落在多个区时取优先级较高（编号较小）者。
        谁调用：material_modes.py 的 MaterialModeWorker._process，对每个
        目标色物料调用一次，用来数每个区里有几个物料、选上报区。"""
        cx, cy = float(center[0]), float(center[1])
        for rid, rcx, rcy, rw, rh in self.regions():
            if abs(cx - rcx) <= rw / 2 and abs(cy - rcy) <= rh / 2:
                return rid
        return REGION_NONE


class GraspMotionJudge:
    """转盘运动状态机：先见运动 → 转动确认 → 低速证据 → 停稳。

    怎么用：新建时给一个 GraspParams，之后每帧调用一次 update()，拿回
    (状态, 速度)；随时可以读 settled（是否停稳）和 motion_confirmed。
    内部只记四样东西：
        motion_confirmed   本周期是否已经见过转盘转动（“先见运动”）
        _moving_frames     已经连续超速多少帧
        _low_speed_frames  已经连续低速多少帧（“低速证据”）
        _previous          测速基线：上一帧的时间和目标质心，用来和这
                           一帧相减算速度

    任一异常（丢目标/多物料/超速/间隔无效）清零低速证据与测速基线，
    但 motion_confirmed 保留（cyqm："重建测速基线，保留本周期已转动事实"）。
    出区不清零低速证据——停稳判定与区域无关（settled），READY 仍要求
    目标在区内。

    谁用它：只有 material_modes.py 的 MaterialModeWorker（追踪模式）。"""

    def __init__(self, params):
        """新建状态机。

        params：GraspParams，状态机每次判断都从它读门槛（存成 self.p，
        不复制也不修改）。新建后 motion_confirmed 为 False，各计数清零。
        谁调用：MaterialModeWorker._reset_state——进入追踪模式或换色时
        新建一个，等于把上一周期的记忆全部清掉。"""
        self.p = params
        self.motion_confirmed = False
        self._reset_counters()

    def _reset_counters(self):
        """只清三个计数，不动 motion_confirmed。

        谁调用：__init__、reset()、soft_rearm()，以及 update() 里两帧
        间隔无效的时候。"""
        self._moving_frames = 0
        self._low_speed_frames = 0
        self._previous = None      # {'time','cx','cy'} 测速基线

    def reset(self):
        """全部清零：连 motion_confirmed 也清掉，回到“还没见过转盘转”。

        换色或从别的模式进来时需要这种全清。注意：MaterialModeWorker
        遇到这两种情况的做法是直接新建一个 GraspMotionJudge（效果
        相同），并没有调用这个方法；现在项目里没有代码调用它。"""
        self.motion_confirmed = False
        self._reset_counters()

    def soft_rearm(self):
        """同色重臂（乙路线，2026-11-15）：只清低速证据与测速基线，
        保留 motion_confirmed——盘已停时单片机重发命令后重新攒满低速
        证据（≈0.4s）即可 READY，无需再等"先见运动"；若重发时盘恰在
        转动，速度门照常挡住。换色/进入模式用 reset()（全清）。

        谁调用：MaterialModeWorker._reset_state，条件是追踪模式、追踪的
        颜色没变、并且主程序传来了 preserve_motion=True（主程序
        ModeManager.request_mode 收到和当前同色的追踪命令时才这样传）。
        上面说的“换色/进入模式用 reset()”，MaterialModeWorker 的实际
        做法是新建判定器，效果等同 reset()。"""
        self._reset_counters()

    @property
    def settled(self):
        """本周期停稳判定：已确认转动且低速证据攒满（与区域无关）。

        供持续上报触发：区内停稳=READY（可夹取），区外停稳=抓取区内
        还没有目标物料。

        只读属性（@property 的作用是让它像属性一样访问：写
        judge.settled，不加括号）。返回 True/False。
        谁读它：MaterialModeWorker._judge_result（每帧，写进结果字典的
        settled 字段）；主程序发送线程看到 settled 为 True 才发 0x11。"""
        return self.motion_confirmed and \
            self._low_speed_frames >= self.p.required_low_speed_frames

    @staticmethod
    def _edge_guarded(params, blob):
        """物料的外接框有没有碰到画面四周的“边距防护圈”。

        params：GraspParams（读 edge_margin_px）；blob：MaterialBlob
        （读 bbox=(x, y, w, h)，px）。返回 True 表示正在出入画。
        判断方法：外接框左边离画面左边缘、上边离画面上边缘、右边离
        画面右边缘、下边离画面下边缘，只要有一样不足 edge_margin_px，
        就算碰到（正好等于 edge_margin_px 不算碰到）。
        为什么需要：物料被画面边缘切掉一部分时，质心会跟着被切掉的
        部分跳变，算出的速度不可信，所以不拿它测速。
        @staticmethod 表示这个方法不读状态机自身的状态。
        谁调用：update()，每帧对传入的物料判断一次。"""
        x, y, w, h = blob.bbox
        m = params.edge_margin_px
        return (x < m or y < m or x + w > IMAGE_W - m or
                y + h > IMAGE_H - m)

    def update(self, timestamp, blob, in_region, multi):
        """喂入一帧。blob=测速对象（multi/不可见时 None，边距判断在本类做）；
        in_region=blob 是否位于抓取区。返回 (state, speed)。

        timestamp：这一帧的时间戳，单位秒（单调时钟，只会越来越大）。
        blob：测速对象，一个 MaterialBlob；multi 或目标不可见时传 None。
        in_region：blob 的质心是否在上报的抓取区内（True/False）。
        multi：某个抓取区内是否有两个及以上目标色物料。
        返回 (state, speed)：state 是 0~6 的状态编号（见模块文档字符串
        的 STATE 枚举）；speed 是本帧测到的速度（px/s），本帧没有可用
        的测速数据时为 0.0。
        谁调用：MaterialModeWorker._judge_result，追踪模式每帧一次。
        要按顺序逐帧喂，不要挑帧。"""
        p = self.p
        # 下面按优先级从高到低分几种情况处理，每种都直接 return。
        # 前三种（多物料、目标不可见、正在出入画）都属于“这一帧没法测
        # 速”：清掉低速证据和测速基线，速度按 0.0 返回。motion_confirmed
        # 不动——“转盘转过”这个事实不因为丢几帧而作废。
        if multi:
            self._low_speed_frames = 0
            self._previous = None
            return STATE_MULTI, 0.0
        if blob is None:
            self._low_speed_frames = 0
            self._previous = None
            return STATE_NOT_VISIBLE, 0.0
        if self._edge_guarded(p, blob):
            # 正在出入画：质心受裁剪不连续跳变，测速不可信，只如实报区外
            self._low_speed_frames = 0
            self._previous = None
            return STATE_OUT_OF_REGION, 0.0
        # 到这里说明本帧有一个可信的测速对象。baseline_state 是“还没
        # 确认转动、速度又不够算在转”时返回的状态：在区内是
        # WAITING_MOTION，在区外是 OUT_OF_REGION。
        cx, cy = float(blob.center[0]), float(blob.center[1])
        baseline_state = (STATE_WAITING_MOTION if in_region
                          else STATE_OUT_OF_REGION)
        # 没有测速基线（刚新建，或上一帧被清掉）：本帧只记下时间和质心
        # 当基线，算不出速度，下一帧才能测。
        if self._previous is None:
            self._previous = {'time': timestamp, 'cx': cx, 'cy': cy}
            if self.motion_confirmed:
                return STATE_SETTLING, 0.0   # 速度未明但已确认过转动
            return baseline_state, 0.0
        # 速度 = 位移 ÷ 间隔。只有间隔落在 [min_frame_interval_s,
        # max_frame_interval_s]（秒）之内时这个除法才可信：间隔太小，质心
        # 抖一两个像素就会被除成很高的速度；间隔太大（断流之后恢复），
        # 位移被摊到很长的时间里，速度被低估成“慢”。所以间隔不合法时
        # 不算速度：清计数（motion_confirmed 保留），用本帧重建基线。
        interval = timestamp - self._previous['time']
        if not (p.min_frame_interval_s <= interval <= p.max_frame_interval_s):
            self._reset_counters()
            self._previous = {'time': timestamp, 'cx': cx, 'cy': cy}
            state = STATE_SETTLING if self.motion_confirmed else baseline_state
            return state, 0.0
        # 质心直线距离（px）÷ 间隔（s）= 速度（px/s）。算完立刻把本帧记
        # 成新的基线。后面分四档判断。
        speed = math.hypot(cx - self._previous['cx'],
                           cy - self._previous['cy']) / interval
        self._previous = {'time': timestamp, 'cx': cx, 'cy': cy}
        # 第一档：速度达到“在转”门槛。连续这样的帧数攒够
        # required_moving_frames，就把 motion_confirmed 置为 True。
        if speed >= p.moving_speed_px_s:
            self._moving_frames += 1
            self._low_speed_frames = 0
            if self._moving_frames >= p.required_moving_frames:
                self.motion_confirmed = True
            return STATE_MOVING, speed
        # 第二档：速度不够“在转”，但本周期还没确认过转动。此时不能当成
        # 停稳，两个计数都清零（见下一条注释），返回 baseline_state。
        if not self.motion_confirmed:
            # 初始静止不能视为转动结束，必须先见过运动（cyqm 同款）
            self._moving_frames = 0
            self._low_speed_frames = 0
            return baseline_state, speed
        # 第三档：已确认转动、速度低于“在转”门槛、但目标在区外。速度
        # 不高于 near_stop_speed_px_s 就算一帧低速证据（见下一条注释）。
        if not in_region:
            # 停稳判定与区域无关：区外慢速继续攒低速证据（供"区内还没有
            # 物料"的停稳上报），超速才清零；READY 仍要求目标在区内。
            if speed > p.near_stop_speed_px_s:
                self._low_speed_frames = 0
            else:
                self._low_speed_frames += 1
            return STATE_OUT_OF_REGION, speed
        # 第四档：已确认转动、目标在区内。速度高于 near_stop_speed_px_s
        # 说明还在减速，低速证据清零重来；不高于则证据加一帧，攒满
        # required_low_speed_frames 帧就是 READY，没攒满是 SETTLING。
        if speed > p.near_stop_speed_px_s:
            self._low_speed_frames = 0
            return STATE_SETTLING, speed
        self._low_speed_frames += 1
        if self._low_speed_frames >= p.required_low_speed_frames:
            return STATE_READY, speed
        return STATE_SETTLING, speed
