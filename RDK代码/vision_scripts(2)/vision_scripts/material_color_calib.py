#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
material_color_calib.py —— 物料六色 HSV 现场调阈值工具（无 ROS，cyqm 移植）

【一、这个文件是干什么的】
现场给六种物料颜色（1 红、2 黄、3 蓝、4 绿、5 黑、6 浅蓝）调 HSV 阈值的独立
小工具：打开识别相机，在窗口里用鼠标框选物料，程序按框内像素自动估出这种颜色
的 HSV 范围；也可以用滑条手动微调；最后保存进主程序识别物料用的那份阈值 JSON。
本文件不被主程序 import，单独运行。

先认识几个词：
  HSV    用三个数描述一个像素的颜色。H=色调（是哪种颜色），S=饱和度（颜色
         多浓，0 是灰色），V=明度（多亮）。OpenCV 的 8 位彩色图里 H 取 0~179，
         S、V 取 0~255。
  阈值   每种颜色六个数，固定按这个顺序：(H_LOW, H_HIGH, S_LOW, S_HIGH,
         V_LOW, V_HIGH)。像素的 H、S、V 三个数都落在对应范围内，就算被这种
         颜色“命中”。红色在 H 的 179→0 接缝两侧，所以允许 H_LOW > H_HIGH，
         表示“H_LOW~179 加上 0~H_HIGH”两段（界面上叫 WRAP）。
  去畸变 用相机标定参数把镜头拍弯的边缘拉正。本工具和主程序用的都是 640x480
         的去畸变画面。
  掩膜   和画面同尺寸的黑白图：白色（255）表示这个像素被当前阈值命中，黑色
         表示没有。程序靠它数命中像素、找连成片的命中块。
  BGR    OpenCV 存彩色图的通道顺序：蓝、绿、红。

移植自 cyqm 开源 `颜色标定.py`，适配 640x480 去畸变画面 + 320px 自绘控制栏
（窗口一共 960x480），操作与 cyqm 一致。
滑条是自己画的（不用 cv2.createTrackbar），原因与 cyqm 相同：鼠标框选坐标与
去畸变图像像素一一对应，滑条不占窗口顶部。

文件结构（自上而下）：
  resolve_camera            把 cam1/cam2 按身份认成 /dev/videoN
  CalibrationSession        管“数据”：六色阈值、每色的采样、撤销/清空/恢复预设
  CalibratorWindow          管“界面”：鼠标框选、滑条、把画面和控制栏画成一张图
  parse_args / run / main   命令行参数、主循环、程序入口

【二、怎么运行】（与交接文档 §6.1 一致）
    APP=/home/sunrise/vision_scripts_20261125_2255
    sudo systemctl stop logistics-vision     # 1. 开机自启动服务先停掉；手动启动的
                                             #    主程序用 kill -TERM <pid>。它会抢相机
    cd $APP/vision_scripts && python3 -u material_color_calib.py
                                             # 2. 默认用识别相机 cam1；在窗口里调，
                                             #    s 保存，q 退出
    python3 material_color_calib.py --config ~/xxx.json    # 指定另一份阈值 JSON

  注意：与主程序（logistics_vision_main.py）/其它采集脚本互斥抢相机，运行前先
  停掉占用识别相机的进程（本工具启动时相机打不开会自检提示，并给出查进程的
  pgrep 命令）。从 SSH 启动带窗口的程序，先 export DISPLAY=:0.0。

  命令行参数（见 parse_args）：
    --device  相机。默认 cam1 = 识别主相机；cam2 = 扫码相机。相机按 USB ID 找，
              不写死 /dev/videoN（编号随枚举顺序变化，不可靠）；也可直接写
              /dev/videoN 或 /dev/v4l/by-id/... 路径。启动时终端第一行 [camera]
              会打印实际用的是哪台。
    --config  阈值 JSON 路径，默认 ~/logistics_vision_data/color_model/
              material_color_thresholds.json（主程序识别物料读的就是这一份）。
              文件不存在时先用出厂预设，按 s 才写盘。
    --calib   相机标定 yaml，默认 camera_640x480.yaml（完整路径是 camera_base.py
              的 DEFAULT_CALIB；文件不存在时 camera_base.py 用内嵌的标定）。
  认相机的代码本文件自带一份（见 CAMERA_IDS / resolve_camera），和主程序各管各的。

【三、操作步骤和窗口按键】
  窗口左边 640x480 是画面（正常亮度的原图，不压暗）；右边控制栏自上而下是三行
  状态文字（当前颜色；Samples=采样数/20 和 State=DIRTY（有未保存修改）或
  SAVED；一行状态提示）、六条滑条、一行命中统计、六行帮助文字。窗口常被系统
  放得偏右，滑条右端可能被屏幕截掉，要把窗口往左拖。

  操作步骤：
    1. 按数字键选中要调的颜色。
    2. 在画面里按住鼠标左键，在物料内部拖出一个矩形再松开，这就是一次采样
       （框必须全在物料内部，宽和高都不小于 10 像素）。每采一块，就用该色全部
       样本重算六个阈值，滑条跟着跳到新值（每色最多 20 个样本，可累积
       顶面/侧面/阴影）。
    3. 看画面判断阈值对不对：被当前颜色命中、面积 ≥600 像素²的块，用黑白粗线
       圈出来。Hit 是命中像素总数，Blobs 是这种块的个数（预览只按面积筛，
       不等于主程序最终认出的物料数）。没有圈且 Hit 0px 就是完全没识别到。
    4. 需要时拖右侧滑条手动微调。先采样后微调：再采样会重算阈值，把手调的
       值冲掉。
    5. 按 s 保存（六色一起写入 JSON），按 q 退出。

  逐个按键（字母键不分大小写；按键前用鼠标点一下窗口标题栏让它获得焦点）：
    1~6       选颜色：红/黄/蓝/绿/黑/浅蓝。滑条、描边颜色、标题都切到这一色，
              状态行显示 Selected <编号> <颜色名>。
    左键拖框  在物料内部拖出采样区域，自动统计 HSV 分布重估该色阈值，见上面
              第 2 步。按下左键时画面定格，松开后用定格的那一帧里框内的像素。
              成功时状态行显示 Sample accepted: <块数>/20；框太小显示
              Sample rejected。（只点一下画面也算一个太小的框，同样被拒绝，
              不改阈值。）
    拖右侧滑条  人工微调 H/S/V 六值，状态行显示 <滑条名>=<新值>。按住左键拖；
              点一下也会把值直接改到点击的位置。S_LOW>S_HIGH 或 V_LOW>V_HIGH
              时显示 INVALID，这组值不写入；H_LOW>H_HIGH 显示 WRAP（环绕，
              红色）。
    u         撤销该色最近一块采样并重算；没有采样可撤时显示 No sample to undo。
    c         清空该色采样，阈值回到这一批采样之前的值。
    r         该色恢复出厂预设，采样一并清空。只动当前选中的这一色；r 不是保存。
    s         原子保存 JSON（先写临时文件再整体替换，中断也不会留下半个文件），
              六色一起写入，状态行显示 Saved: <文件名>。保存后识别脚本重启即
              生效（主程序只在第一次进入物料模式时读这份文件）。
    q / ESC   退出。有未保存修改时在终端提示“未保存的HSV修改已放弃”，修改丢掉。
              停本工具用 q 或 kill -TERM <pid>，不要 kill -9。

【四、要调参看哪里】
  窗口布局、滑条位置和最大值：文件顶部常量 WINDOW_NAME 到 SLIDER_Y_POSITIONS；
      文字和滑条的像素坐标在 CalibratorWindow.render。
  采样限制：CalibrationSession 的两个类常量（每色 20 块、每块 50000 像素）；
      框最小 10 像素在 CalibratorWindow._accept_rectangle。
  按键：run 主循环里 waitKey 之后的那串 if/elif。
  出厂预设、自动估阈值的规则、“物料大小”的最小面积、JSON 的格式：都在
      material_color_detect.py，依次是 PRESET_BOUNDS、estimate_hsv_bounds、
      DEFAULT_DETECT_PARAMS['min_area_px']、save_color_config / load_color_config。
  换相机型号：CAMERA_IDS；主程序 logistics_vision_main.py 里那一份要同步改。
  阈值 JSON、相机标定的路径：parse_args 的默认值，以及
      material_color_detect.DEFAULT_CONFIG、camera_base.DEFAULT_CALIB。

【五、相关文件】
  material_color_detect.py   阈值 JSON 的格式、读写和校验，出厂预设，掩膜生成，
                             自动估阈值。本文件 import 它，和主程序共用。
  logistics_vision_main.py   主程序。物料模式读同一份阈值 JSON（参数
                             --material-config）；另有一份 CAMERA_IDS /
                             resolve_camera。
  camera_base.py             Camera（取帧）、Undistorter（去畸变）、DEFAULT_CALIB。
  交接文档 §6.1              本工具的现场操作说明。
"""

import argparse
from copy import deepcopy
from datetime import datetime, timezone
import glob
import math
import os
import re
import signal
import sys

import cv2
import numpy as np

# 下面这些名字都来自 material_color_detect.py（主程序识别物料用的也是这一份）：
#   COLOR_SPECS              {颜色编号: (颜色名, 界面用的 BGR 色)}，1~6 = 红/黄/蓝/绿/黑/浅蓝
#   PRESET_BOUNDS            出厂预设的六色阈值，r 键恢复的就是它
#   DEFAULT_DETECT_PARAMS    主程序的物料过滤参数，这里只用到 min_area_px（最小面积 600 像素²）
#   DEFAULT_CONFIG           阈值 JSON 的默认路径
#   ColorConfigError         配置不合法、采样被拒绝时抛的异常（ValueError 的子类）
#   _mask_from_hsv           按区间列表生成掩膜，主程序识别时也用它
#   estimate_hsv_bounds      一批采样像素 → 六个阈值（自动估阈值的算法在那里）
#   bounds_to_ranges         六个滑条值 → JSON 里的区间列表
#   ranges_to_bounds         JSON 里的区间列表 → 六个滑条值（上面那个的逆运算）
#   build_default_color_config / load_color_config / save_color_config /
#   validate_color_config    配置的 新建 / 读取 / 保存 / 校验
from material_color_detect import (
    COLOR_SPECS,
    ColorConfigError,
    DEFAULT_CONFIG,
    DEFAULT_DETECT_PARAMS,
    PRESET_BOUNDS,
    _mask_from_hsv,
    bounds_to_ranges,
    build_default_color_config,
    estimate_hsv_bounds,
    load_color_config,
    ranges_to_bounds,
    save_color_config,
    validate_color_config,
)

# ---- 窗口和滑条的常量（长度单位都是像素）----
# WINDOW_NAME 是窗口标题。SLIDER_NAMES 是六条滑条的名字，顺序固定为
# H_LOW、H_HIGH、S_LOW、S_HIGH、V_LOW、V_HIGH，本文件里说的“六个值”都按这个
# 顺序。SLIDER_MAXIMA 是每条滑条能拖到的最大值：H 最大 179，S、V 最大 255。
WINDOW_NAME = 'Material HSV Calibrator'
SLIDER_NAMES = ('H_LOW', 'H_HIGH', 'S_LOW', 'S_HIGH', 'V_LOW', 'V_HIGH')
SLIDER_MAXIMA = (179, 179, 255, 255, 255, 255)
# 640x480 画面 + 右侧 320px 控制栏拼成 960x480（画面保持原始坐标不偏移）
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
PANEL_WIDTH = 320
CANVAS_WIDTH = IMAGE_WIDTH + PANEL_WIDTH
# 滑条的横向范围是 SLIDER_X_MIN ~ SLIDER_X_MAX（在控制栏里左右各留 25 像素），
# 鼠标在这个范围里的位置按比例换算成滑条值；SLIDER_Y_POSITIONS 是六条滑条
# 各自的纵向位置，从上到下每条间隔 50 像素。
SLIDER_X_MIN = IMAGE_WIDTH + 25
SLIDER_X_MAX = CANVAS_WIDTH - 25
SLIDER_Y_POSITIONS = (115, 165, 215, 265, 315, 365)

# 相机分工（按 USB ID 认设备，/dev/videoN 编号随枚举顺序变化不可靠）
#   cam1 = HJ USB 2.0 Camera（0c45:636b）——识别主相机，本工具默认用它
#   cam2 = UNIQUESKY_CAR_CAMERA（1bcf:0b09）——扫码相机
# 下面这段和主程序 logistics_vision_main.py 里的那份逻辑相同、各管各的：
# 换相机型号时两处都要改。
CAMERA_IDS = {'cam1': ('0c45', '636b'), 'cam2': ('1bcf', '0b09')}


def _read_text(path):
    """读一个小文本文件并去掉首尾空白；读不到就返回空字符串 ''。

    参数 path：文件路径。这里只用来读 /sys 下面的设备信息文件（index、
    idVendor 等）。文件不存在或没权限时不抛异常，返回 ''，调用方当成“没有”
    处理。resolve_camera 调用。
    """
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


def resolve_camera(spec):
    """把 cam1/cam2 解析成实际设备节点，返回 (路径, 说明)。

    cam1 = HJ（0c45:636b，识别主相机），cam2 = UNIQUESKY（1bcf:0b09，
    扫码相机）；其它写法（如 /dev/video2、/dev/v4l/by-id/...）原样返回。
    找不到时也原样返回，交给 Camera 报错。

    参数 spec：'cam1'、'cam2'，或一个设备路径字符串。
    返回值是二元组：路径用来打开相机；说明只给人看——找到时是
    “<产品名> <厂商ID>:<产品ID>”，没找到时是“未找到（检查是否插好）”，
    spec 本身是路径时说明就是这个路径。
    run 启动时调用，结果打印在终端第一行 [camera] 里。

    做法：遍历 /sys/class/video4linux/video*，只看 index 为 0 的节点（采集
    节点）；从节点的真实路径里取出 USB 端口路径（形如 1-1.4，是真实路径里
    冒号前面那一段），到 /sys/bus/usb/devices/ 下读这个端口的 idVendor 和
    idProduct，和 CAMERA_IDS 里要找的一致，就返回 '/dev/' 加节点名。
    """
    if spec not in CAMERA_IDS:
        return spec, spec
    want_vid, want_pid = CAMERA_IDS[spec]
    for node in sorted(glob.glob('/sys/class/video4linux/video*')):
        if _read_text(node + '/index') != '0':      # 只认采集节点
            continue
        match = re.search(r'/(\d+-\d+(?:\.\d+)*):1\.\d+/video4linux/video\d+$',
                          os.path.realpath(node))
        if match is None:
            continue
        port = match.group(1)
        vid = _read_text('/sys/bus/usb/devices/%s/idVendor' % port)
        pid = _read_text('/sys/bus/usb/devices/%s/idProduct' % port)
        if (vid, pid) == (want_vid, want_pid):
            name = _read_text('/sys/bus/usb/devices/%s/product' % port)
            return '/dev/' + os.path.basename(node), f'{name} {vid}:{pid}'
    return spec, '未找到（检查是否插好）'


class CalibrationSession:
    """不依赖窗口的多颜色采样、撤销、重置和阈值状态（cyqm 原类移植）。

    它只管“数据”，不管画面：手里有一份配置字典 document（就是 JSON 文件的
    内容）、每种颜色的采样列表，以及“有没有没保存的修改”标志 dirty。窗口类
    CalibratorWindow 只通过它的方法改阈值。

    三个反复出现的概念：
      bounds    六个滑条值 (H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW, V_HIGH)。
                JSON 里存的是等价的 ranges：1~2 个 {'lower': [...], 'upper': [...]}
                区间（红色这种 H 跨 0 的颜色要拆成两段）。两边互转用
                material_color_detect 的 bounds_to_ranges 和 ranges_to_bounds。
      sample    一块采样：框选区域里的像素，存成 N 行 3 列的数组，每行是一个
                像素的 H、S、V。
      baseline  某种颜色“这一批采样之前”的 bounds。该色第一块采样加进来时
                记下；采样被撤销光或清空时，用它把阈值还原。

    类属性（两个上限）：
      MAX_SAMPLES_PER_COLOR = 20      每种颜色最多攒多少块采样
      MAX_PIXELS_PER_SAMPLE = 50000   一块采样最多拿多少个像素做统计，超了抽稀
    """

    MAX_SAMPLES_PER_COLOR = 20
    MAX_PIXELS_PER_SAMPLE = 50000

    def __init__(self, document: dict):
        """保存配置的副本，采样和修改标志清零。

        参数 document：六色配置字典，由 load_color_config 或
        build_default_color_config 返回。先校验（格式不对抛 ColorConfigError），
        再深拷贝一份自己留着，之后改阈值不会影响传进来的那个字典。
        run 里创建会话时调用。
        """
        self.document = deepcopy(validate_color_config(document))
        self.samples = {color_id: [] for color_id in COLOR_SPECS}
        self.baseline_bounds = {color_id: None for color_id in COLOR_SPECS}
        self.dirty = False

    def _item(self, color_id: int) -> dict:
        """按颜色编号找到配置里这一色的那一项，返回它的字典（可以直接改）。

        参数 color_id：1~6。找不到抛 ColorConfigError。
        本类其它方法读写某色阈值时，都先经这里拿到 document['colors'] 里的
        对应项。
        """
        for item in self.document['colors']:
            if int(item['color_id']) == int(color_id):
                return item
        raise ColorConfigError(f'未知颜色：{color_id}')

    def bounds(self, color_id: int) -> tuple:
        """读某色当前的六个滑条值，返回 6 元组，顺序同 SLIDER_NAMES。

        参数 color_id：1~6。窗口类同步滑条（_sync_sliders）和记录 baseline 时
        调用。
        """
        return ranges_to_bounds(self._item(color_id)['ranges'])

    def set_bounds(self, color_id: int, bounds) -> None:
        """把某色的阈值写成 bounds（六个滑条值的序列），无返回值。

        参数 color_id：1~6；bounds：H/S/V 六个整数，顺序同 SLIDER_NAMES。
        六个值先转成 ranges（H 超出 0~179、S 或 V 上下限颠倒时会在这里抛
        ColorConfigError）。新值和原来一样就什么都不做，免得白白标上“未保存”；
        不一样才写入并把 dirty 置为 True。
        手动拖滑条、自动重算、还原、恢复预设，最后都走到这里。
        """
        ranges = bounds_to_ranges(bounds)
        if ranges != self._item(color_id)['ranges']:
            self._item(color_id)['ranges'] = ranges
            self.dirty = True

    def _recalculate(self, color_id: int) -> None:
        """用某色现有的全部采样重新估阈值并写入，无返回值。

        参数 color_id：1~6。估法在 material_color_detect.estimate_hsv_bounds，
        大意是：把采样像素的 H、S、V 各自从小到大排好，取 2% 和 98% 两个
        百分位（np.percentile：排在 2%、98% 位置上的值，这样少数特别亮或
        特别暗的像素不会把范围撑得过大），再往外放一点余量（H 两侧各 3，
        S 两侧各 15，V 两侧各 20）。H 是环形的，所以先取环形均值当中心，把
        每个像素的 H 换成相对中心的偏移再取百分位，红色跨 179→0 就不会被
        估成整个环。黑色特殊：H 不限，S、V 的下限为 0，只用它们的上限
        （98 百分位加 20）来约束。
        add_sample 和 undo_sample 调用。
        """
        self.set_bounds(color_id,
                        estimate_hsv_bounds(self.samples[color_id], color_id))

    def add_sample(self, color_id: int, hsv_pixels: np.ndarray) -> None:
        """给某色加一块采样，然后立刻重算该色阈值，无返回值。

        参数 color_id：1~6；hsv_pixels：框内像素的 HSV 值，N 行 3 列的数组
        （每行 H、S、V），由窗口类在鼠标松开时传进来。
        两种情况会拒绝（抛 ColorConfigError，窗口类把原因显示到状态行）：
        该色采样已经有 20 块；像素不足 100 个（10x10 的框正好 100 个像素，
        所以从窗口框选时这一条实际不会触发）。
        像素超过 50000 时不拒绝，改成每隔 step 个取 1 个（step = 像素数 ÷ 50000
        向上取整），控制参与统计的量。
        该色第一块采样加进来时，先把当时的阈值记到 baseline_bounds，撤销和
        清空时靠它还原。
        """
        color_id = int(color_id)
        if len(self.samples[color_id]) >= self.MAX_SAMPLES_PER_COLOR:
            raise ColorConfigError(
                f'每种颜色最多{self.MAX_SAMPLES_PER_COLOR}个样本')
        pixels = np.asarray(hsv_pixels, dtype=np.uint8).reshape(-1, 3)
        if len(pixels) < 100:
            raise ColorConfigError('框选区域太小，有效像素不足100')
        # 像素太多就等间隔抽稀：step 由“像素数 ÷ 上限”向上取整得到，保证留下的
        # 不超过 MAX_PIXELS_PER_SAMPLE
        if len(pixels) > self.MAX_PIXELS_PER_SAMPLE:
            step = int(math.ceil(len(pixels) / self.MAX_PIXELS_PER_SAMPLE))
            pixels = pixels[::step]
        # 这是该色的第一块采样：先把现在的阈值存成 baseline
        if not self.samples[color_id]:
            self.baseline_bounds[color_id] = self.bounds(color_id)
        self.samples[color_id].append(pixels)
        self._recalculate(color_id)

    def undo_sample(self, color_id: int) -> bool:
        """撤销某色最近的一块采样，返回是否真的撤销了。

        参数 color_id：1~6。没有采样可撤时什么也不做，返回 False；撤掉了
        返回 True。撤完还剩采样：用剩下的重算阈值；一块不剩：把阈值还原成
        baseline（这一批采样之前的值），并把 baseline 清掉。
        窗口类的 undo（u 键）调用。
        """
        color_id = int(color_id)
        if not self.samples[color_id]:
            return False
        self.samples[color_id].pop()
        if self.samples[color_id]:
            self._recalculate(color_id)
        else:
            # 最后一块也撤掉了：阈值还原成这一批采样之前的值
            baseline = self.baseline_bounds[color_id]
            if baseline is not None:
                self.set_bounds(color_id, baseline)
            self.baseline_bounds[color_id] = None
        return True

    def clear_samples(self, color_id: int) -> None:
        """清空某色全部采样，阈值还原成采样前的值，无返回值。

        参数 color_id：1~6。有采样时还原成 baseline；没有采样时阈值不动，
        只把 baseline 清掉。
        窗口类的 clear（c 键）调用。
        """
        color_id = int(color_id)
        if self.samples[color_id]:
            baseline = self.baseline_bounds[color_id]
            self.samples[color_id].clear()
            if baseline is not None:
                self.set_bounds(color_id, baseline)
        self.baseline_bounds[color_id] = None

    def reset_to_preset(self, color_id: int) -> None:
        """某色恢复出厂预设，无返回值。

        参数 color_id：1~6。只动这一色：采样和 baseline 清空，阈值写成
        PRESET_BOUNDS 里的值。窗口类的 reset（r 键）调用。
        """
        color_id = int(color_id)
        self.samples[color_id].clear()
        self.baseline_bounds[color_id] = None
        self.set_bounds(color_id, PRESET_BOUNDS[color_id])

    def mark_saved(self) -> None:
        """把“有未保存修改”标志 dirty 清成 False，无返回值。

        无参数。窗口类 save 写文件成功后调用，界面上的 State 随之从 DIRTY
        变回 SAVED。
        """
        self.dirty = False


class CalibratorWindow:
    """把标定会话连接到摄像头窗口、鼠标框选和右侧滑条（cyqm 原类移植）。

    它只管“界面”：记住当前选中的颜色、鼠标拖动的起点和当前点、六条滑条的值
    和一行状态文字；每一帧把画面加上描边、采样框和控制栏，画成一张 960x480
    的图交给 cv2.imshow 显示。真正算阈值、改阈值都交给 self.session
    （CalibrationSession）。

    实例属性（都在 __init__ 里赋初值）：
      selected_color_id   当前选中的颜色编号 1~6，初始为 1（红）
      slider_values       六条滑条当前的值，顺序同 SLIDER_NAMES。它和会话里的
                          阈值不一定相同：拖出 INVALID 组合时不写入会话
      current_frame       最新一帧去畸变画面（640x480 BGR），run 每轮更新
      frozen_frame        鼠标按下框选时定格的那一帧，采样从它上面取像素；
                          没在框选时是 None
      drag_start          正在拖的矩形起点 (x, y)，画面像素坐标；没在拖时是 None
      drag_current        正在拖的矩形当前点，同上
      active_slider_index 正被按住的滑条编号 0~5；没按住时是 None
      sample_rectangles   每色已被接受的采样框 {color_id: [(x1, y1, x2, y2), ...]}，
                          只用来画框，不保存进 JSON
      status_message      状态行的英文提示文字；控制栏第三行只显示前 32 个字符
      hit_pixels          最近一次 render 统计出的命中像素个数
      hit_blobs           最近一次 render 统计出的、面积达标的命中块数
      config_path         阈值 JSON 的路径，save 时往这里写
    """

    def __init__(self, session: CalibrationSession, config_path: str):
        """记住会话和配置路径，界面状态清零。

        参数 session：CalibrationSession；config_path：阈值 JSON 的路径（字符
        串），按 s 时往这里写。滑条初值取 1 号颜色的当前阈值。
        run 里创建窗口对象时调用。
        """
        self.session = session
        self.config_path = config_path
        self.selected_color_id = 1
        self.current_frame = None
        self.frozen_frame = None
        self.drag_start = None
        self.drag_current = None
        self.active_slider_index = None
        self.sample_rectangles = {color_id: [] for color_id in COLOR_SPECS}
        self.status_message = 'Select color 1-6, then drag inside material'
        self.slider_values = self.session.bounds(self.selected_color_id)
        self.hit_pixels = 0
        self.hit_blobs = 0

    # ---- 滑条 ----
    def update_manual_thresholds(self) -> bool:
        """把六条滑条的当前值写进会话，返回这组值是否合法（合法才写）。

        无参数，读 self.slider_values。规则：S 和 V 必须下限 ≤ 上限，否则不写，
        只把状态行改成 INVALID 提示并返回 False；H 允许下限 > 上限（WRAP）。
        拖滑条（_set_slider_from_x）和保存（save）时调用。
        """
        values = tuple(int(value) for value in self.slider_values)
        if not (values[2] <= values[3] and values[4] <= values[5]):
            self.status_message = 'INVALID: S_LOW<=S_HIGH and V_LOW<=V_HIGH'
            return False
        self.session.set_bounds(self.selected_color_id, values)
        return True

    def _slider_index_at(self, x, y):
        """返回鼠标命中的右侧滑条编号，未命中返回 None。

        参数 x、y：鼠标在窗口里的像素坐标。横向落在滑条范围两端再各放宽 12
        像素之内、纵向离某条滑条的中线不超过 22 像素，就算命中那条；编号 0~5
        对应 SLIDER_NAMES 的顺序。鼠标左键按下时 _on_mouse 调用。
        """
        if not SLIDER_X_MIN - 12 <= x <= SLIDER_X_MAX + 12:
            return None
        for index, slider_y in enumerate(SLIDER_Y_POSITIONS):
            if abs(int(y) - slider_y) <= 22:
                return index
        return None

    def _set_slider_from_x(self, slider_index: int, x) -> None:
        """按鼠标的横向位置设置第 slider_index 条滑条的值，无返回值。

        参数 slider_index：0~5；x：鼠标横坐标（像素）。x 先限制在滑条横向
        范围内，再按“离左端多远”的比例换算成 0 到该滑条最大值之间的整数
        （四舍五入）。值合法就写进会话，并把状态行设成“<滑条名>=<新值>”；
        不合法只显示 INVALID。按住滑条期间 _on_mouse 会反复调用。
        """
        x = max(SLIDER_X_MIN, min(SLIDER_X_MAX, int(x)))
        ratio = (x - SLIDER_X_MIN) / (SLIDER_X_MAX - SLIDER_X_MIN)
        maximum = SLIDER_MAXIMA[slider_index]
        values = list(self.slider_values)
        values[slider_index] = int(round(ratio * maximum))
        self.slider_values = tuple(values)
        if self.update_manual_thresholds():
            self.status_message = (
                f'{SLIDER_NAMES[slider_index]}={values[slider_index]}')

    def _sync_sliders(self) -> None:
        """让六条滑条的值回到会话里当前颜色的阈值，无返回值。

        无参数。换颜色、采样被接受、撤销、清空、恢复预设之后都调用：这些操作
        会改会话里的阈值，滑条要跟着变，之前手调的滑条值就这样被冲掉。
        """
        self.slider_values = self.session.bounds(self.selected_color_id)

    # ---- 鼠标框选采样 ----
    def _clamp_point(self, x, y):
        """把鼠标坐标限制在画面范围内并取整，返回 (x, y)。

        参数 x、y：鼠标坐标，可以是小数或越界值。结果保证 0 ≤ x ≤ 639、
        0 ≤ y ≤ 479，采样矩形不会超出画面。_on_mouse 调用。
        """
        return (max(0, min(IMAGE_WIDTH - 1, int(x))),
                max(0, min(IMAGE_HEIGHT - 1, int(y))))

    def _normalised_rectangle(self):
        """把拖动的起点和当前点整理成左上角在前的矩形，返回 (x1, y1, x2, y2)。

        无参数，读 self.drag_start 和 self.drag_current。x1、y1 取两个点里较小的，
        x2、y2 取较大的，所以往哪个方向拖结果都一样；没在拖动时返回 None。
        _on_mouse 在左键松开时调用，render 画正在拖的框时也调用。
        """
        if self.drag_start is None or self.drag_current is None:
            return None
        x1, y1 = self.drag_start
        x2, y2 = self.drag_current
        return min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)

    def _on_mouse(self, event, x, y, _flags, _userdata) -> None:
        """OpenCV 的鼠标回调：区分“拖滑条”和“拖框采样”两种鼠标操作，无返回值。

        参数是 OpenCV 规定的固定四个：event 是事件编号，本函数只用到
        cv2.EVENT_LBUTTONDOWN（左键按下）、cv2.EVENT_MOUSEMOVE（移动）、
        cv2.EVENT_LBUTTONUP（左键松开）；x、y 是鼠标在窗口里的像素坐标，窗口
        里显示的是 960x480 的整张图，所以 x ≥ 640 表示落在右侧控制栏；
        _flags、_userdata 本工具用不到。
        run 启动时用 cv2.setMouseCallback 把它挂到窗口上，之后由 OpenCV 在
        每次鼠标事件发生时调用。

        函数体分两段，先滑条后框选：左键按在滑条上就开始拖滑条，之后的移动
        和松开只改滑条的值，处理完直接 return；不是滑条才往下走框选。
        """
        if event == cv2.EVENT_LBUTTONDOWN:
            slider_index = self._slider_index_at(x, y)
            if slider_index is not None:
                self.active_slider_index = slider_index
                self._set_slider_from_x(slider_index, x)
                return
        # 已经按在某条滑条上：移动和松开都按鼠标当前位置改这条滑条的值，松开
        # 后把 active_slider_index 清回 None。这段时间的鼠标事件不拿来框选
        if self.active_slider_index is not None:
            if event in (cv2.EVENT_MOUSEMOVE, cv2.EVENT_LBUTTONUP):
                self._set_slider_from_x(self.active_slider_index, x)
            if event == cv2.EVENT_LBUTTONUP:
                self.active_slider_index = None
            return
        # 右侧控制栏除滑条以外的区域不参与图像框选
        if x >= IMAGE_WIDTH and self.drag_start is None:
            return
        # 框选的三个动作：左键按下——定格当前画面并记下起点；移动——更新当前
        # 点；左键松开——把矩形交给 _accept_rectangle。松开时无论成败都在
        # finally 里把拖动状态清掉，画面恢复实时
        point = self._clamp_point(x, y)
        if event == cv2.EVENT_LBUTTONDOWN and self.current_frame is not None:
            self.frozen_frame = self.current_frame.copy()
            self.drag_start = point
            self.drag_current = point
        elif event == cv2.EVENT_MOUSEMOVE and self.drag_start is not None:
            self.drag_current = point
        elif event == cv2.EVENT_LBUTTONUP and self.drag_start is not None:
            self.drag_current = point
            rectangle = self._normalised_rectangle()
            try:
                self._accept_rectangle(rectangle)
            except ColorConfigError as error:
                self.status_message = f'Sample rejected: {error}'
            finally:
                self.drag_start = None
                self.drag_current = None
                self.frozen_frame = None

    def _accept_rectangle(self, rectangle) -> None:
        """把拖出来的矩形变成一块采样，无返回值；不合格时抛 ColorConfigError。

        参数 rectangle：_normalised_rectangle 给的 (x1, y1, x2, y2)，画面像素
        坐标。这块矩形区域在图像处理里叫 ROI（感兴趣区域）。要求宽和高都不
        小于 10 像素，否则抛错。
        做法：从定格画面 frozen_frame 上切出这块区域（numpy 切片是 [行, 列]，
        即 [y, x]，右端不包括），整块从 BGR 转成 HSV，拉平成 N 行 3 列交给
        session.add_sample。被接受后：矩形记进 sample_rectangles（只为画框），
        滑条同步成重算后的阈值，状态行显示 Sample accepted: <块数>/20。
        _on_mouse 在左键松开时调用。
        """
        x1, y1, x2, y2 = rectangle
        if x2 - x1 < 10 or y2 - y1 < 10:
            raise ColorConfigError('ROI width and height must be at least 10px')
        roi = self.frozen_frame[y1:y2, x1:x2]
        hsv_pixels = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        self.session.add_sample(self.selected_color_id, hsv_pixels)
        self.sample_rectangles[self.selected_color_id].append(rectangle)
        self._sync_sliders()
        count = len(self.session.samples[self.selected_color_id])
        self.status_message = f'Sample accepted: {count}/20'

    # ---- 按键动作 ----
    def select_color(self, color_id: int) -> None:
        """切换当前颜色：滑条换成这一色的阈值，状态行显示选中了哪一色。

        参数 color_id：1~6。按数字键时 run 调用。之后画面上的描边颜色、
        标题和已接受的采样框显示的都是这一色。
        """
        self.selected_color_id = int(color_id)
        self._sync_sliders()
        name = COLOR_SPECS[self.selected_color_id][0]
        self.status_message = f'Selected {self.selected_color_id} {name}'

    def undo(self) -> None:
        """u 键的动作：撤销当前颜色最近的一块采样，无返回值。

        无参数，只作用于当前选中的颜色。会话里撤销成功后，画面上对应的采样框
        去掉、滑条同步成重算后的阈值，状态行显示 Last sample removed；没有
        采样可撤时显示 No sample to undo。run 调用。
        """
        if self.session.undo_sample(self.selected_color_id):
            self.sample_rectangles[self.selected_color_id].pop()
            self._sync_sliders()
            self.status_message = 'Last sample removed'
        else:
            self.status_message = 'No sample to undo'

    def clear(self) -> None:
        """c 键的动作：清空当前颜色的全部采样，无返回值。

        无参数，只作用于当前选中的颜色。阈值回到这一批采样之前的值，画面上
        该色的采样框一起去掉，状态行显示 Current color samples cleared。
        run 调用。
        """
        self.session.clear_samples(self.selected_color_id)
        self.sample_rectangles[self.selected_color_id].clear()
        self._sync_sliders()
        self.status_message = 'Current color samples cleared'

    def reset(self) -> None:
        """r 键的动作：当前颜色恢复出厂预设，无返回值。

        无参数，只作用于当前选中的颜色。采样和画面上的采样框清空，滑条换成
        预设值，状态行显示 Current color restored to preset。run 调用。
        """
        self.session.reset_to_preset(self.selected_color_id)
        self.sample_rectangles[self.selected_color_id].clear()
        self._sync_sliders()
        self.status_message = 'Current color restored to preset'

    def save(self) -> None:
        """s 键的动作：把六色阈值写进 JSON 文件，无返回值。

        无参数。步骤：先把滑条的值写进会话（滑条处于 INVALID 状态时这里抛
        ColorConfigError，不保存）；在配置里记下保存时间 saved_at_utc（UTC
        时区的 ISO 格式字符串）；调用 material_color_detect 的
        save_color_config 原子写入 self.config_path；最后清掉“未保存”标志。
        写入失败同样抛 ColorConfigError。成功后状态行显示 Saved: <文件名>。
        run 调用，由 run 负责打印结果。
        """
        if not self.update_manual_thresholds():
            raise ColorConfigError('滑条上下限无效，配置尚未保存')
        self.session.document['saved_at_utc'] = datetime.now(
            timezone.utc).isoformat()
        save_color_config(self.config_path, self.session.document)
        self.session.mark_saved()
        self.status_message = f'Saved: {self.config_path.split("/")[-1]}'

    # ---- 渲染 ----
    def _preview_ranges(self) -> list:
        """按滑条当前的值算出预览用的区间列表，无参数。

        返回值是 [{'lower': [...], 'upper': [...]}]，格式和 JSON 里存的一样
        （H 跨 0 的颜色是两段）。滑条处于 INVALID 状态（S 或 V 下限 > 上限）
        时返回空列表 []，表示没有像素命中。render 每帧调用。
        """
        values = self.slider_values
        if not (values[2] <= values[3] and values[4] <= values[5]):
            return []
        return bounds_to_ranges(values)

    def render(self, frame: np.ndarray) -> np.ndarray:
        """把一帧画面加工成要显示的 960x480 整图，返回这张图（BGR）。

        参数 frame：640x480 的 BGR 画面，run 传入——正在拖框时是定格的那一帧，
        否则是最新一帧。传入的 frame 不被修改（叠加内容画在它的拷贝上）。
        run 每帧调用一次，返回值交给 cv2.imshow。

        返回的图分左右两块：
          左边 640x480  原亮度的画面，上面叠三样东西：当前颜色命中块的黑白
                        粗线圈、当前颜色已被接受的采样框、正在拖的框（白色）
          右边 320 宽   控制栏：三行状态文字、六条滑条（名字和值、底色轨道、
                        彩色填充、白色圆点滑块）、一行命中统计、六行帮助文字
        函数体分三段：先算掩膜并在画面上描边，再拼画布，最后画控制栏的文字
        和滑条。
        """
        # 掩膜（mask）：文件开头的词表说过，白色（255）表示这个像素的 H、S、V
        # 三个数都落在阈值内，也就是“命中”。cv2.cvtColor 把 BGR 画面转成 HSV；
        # _mask_from_hsv 按 _preview_ranges 给的区间逐段用 cv2.inRange 判定，
        # 再并成一张。
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = _mask_from_hsv(hsv, self._preview_ranges())
        color = COLOR_SPECS[self.selected_color_id][1]
        # 画面保持原亮度：阈值不对、一点没命中时也看得清物料位置，方便框选；
        # 物料大小的命中块用黑白粗线圈出（黑 4px 打底、白 2px），任何底色上都醒目
        image_output = frame.copy()
        # 轮廓（contour）：连成一片的命中像素的外沿。只取最外层轮廓
        # （RETR_EXTERNAL），再用 cv2.contourArea 算每块轮廓围住的面积，达到
        # 主程序的最小面积门槛 min_area_px（600 像素²）才算一个“物料大小”的
        # 命中块。预览到这里就停了，不做主程序那套开闭运算（先去小噪点、再补
        # 小空洞）和形状过滤，所以 Blobs 的个数不等于主程序最终认出的物料个数。
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        blobs = [c for c in contours
                 if cv2.contourArea(c) >= DEFAULT_DETECT_PARAMS['min_area_px']]
        cv2.drawContours(image_output, blobs, -1, (0, 0, 0), 4)
        cv2.drawContours(image_output, blobs, -1, (255, 255, 255), 2)
        self.hit_pixels = cv2.countNonZero(mask)
        self.hit_blobs = len(blobs)
        # 黑色本身适合做蒙版标签色，却不适合在暗色信息板上画文字和框
        interface_color = ((220, 220, 220)
                           if self.selected_color_id == 5 else color)
        for rectangle in self.sample_rectangles[self.selected_color_id]:
            x1, y1, x2, y2 = rectangle
            cv2.rectangle(image_output, (x1, y1), (x2, y2), interface_color, 2)
        active_rectangle = self._normalised_rectangle()
        if active_rectangle is not None:
            x1, y1, x2, y2 = active_rectangle
            cv2.rectangle(image_output, (x1, y1), (x2, y2), (255, 255, 255), 2)

        name = COLOR_SPECS[self.selected_color_id][0].upper()
        h_low, h_high, s_low, s_high, v_low, v_high = self.slider_values
        hue_text = f'H={h_low}..{h_high}' + (' WRAP' if h_low > h_high else '')
        state = 'DIRTY' if self.session.dirty else 'SAVED'
        # 画布：np.full 造一张 960x480 的深灰色底图，左半边换成刚画好描边的
        # 画面，再在 x=640 处画一条竖线分开画面和控制栏。画面不缩放、不偏移，
        # 所以鼠标在画面里报的坐标就是画面像素坐标。
        canvas = np.full((IMAGE_HEIGHT, CANVAS_WIDTH, 3), (26, 26, 26),
                         dtype=np.uint8)
        canvas[:, :IMAGE_WIDTH] = image_output
        cv2.line(canvas, (IMAGE_WIDTH, 0), (IMAGE_WIDTH, IMAGE_HEIGHT - 1),
                 (90, 90, 90), 2)

        # 标题区（画面 480 高：标题 3 行 + 滑条 6 行 + 帮助 6 行刚好排下）
        # 三行依次是：颜色编号和名字；采样数和是否有未保存修改；状态提示
        # （status_message 只放得下前 32 个字符，太长的英文提示会被截断）
        title_lines = [
            f'Color {self.selected_color_id}: {name}',
            f'Samples={len(self.session.samples[self.selected_color_id])}/20 '
            f'State={state}',
            self.status_message[:32],
        ]
        for index, text in enumerate(title_lines):
            cv2.putText(canvas, text, (IMAGE_WIDTH + 14, 24 + index * 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                        (255, 255, 255) if index else interface_color, 1,
                        cv2.LINE_AA)

        # 六条滑条，每条画三样：上方一行“名字: 值”；一条深灰的底色轨道，再从
        # 左端到当前位置用界面色填充（cv2.rectangle 最后一个参数 -1 表示画
        # 实心矩形）；在当前位置画一个白色实心圆点当滑块。滑块横坐标 knob_x
        # 的算法和 _set_slider_from_x 正好相反：值 ÷ 最大值 × 轨道长度 + 左端。
        for index, (slider_name, value, maximum, slider_y) in enumerate(zip(
                SLIDER_NAMES, self.slider_values, SLIDER_MAXIMA,
                SLIDER_Y_POSITIONS)):
            cv2.putText(canvas, f'{slider_name}: {value}',
                        (SLIDER_X_MIN, slider_y - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1,
                        cv2.LINE_AA)
            cv2.rectangle(canvas, (SLIDER_X_MIN, slider_y - 5),
                          (SLIDER_X_MAX, slider_y + 7), (70, 70, 70), -1)
            knob_x = int(round(SLIDER_X_MIN
                               + value / maximum
                               * (SLIDER_X_MAX - SLIDER_X_MIN)))
            cv2.rectangle(canvas, (SLIDER_X_MIN, slider_y - 5),
                          (knob_x, slider_y + 7), interface_color, -1)
            cv2.circle(canvas, (knob_x, slider_y + 1), 7, (255, 255, 255), -1,
                       cv2.LINE_AA)

        # 命中统计：Hit 为命中像素总数，Blobs 为面积达到主程序最小面积门槛的块数
        hit_text = (f'Hit {self.hit_pixels}px   Blobs>='
                    f"{DEFAULT_DETECT_PARAMS['min_area_px']:.0f}px2: "
                    f'{self.hit_blobs}')
        cv2.putText(canvas, hit_text, (IMAGE_WIDTH + 14, 388),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1,
                    cv2.LINE_AA)

        help_lines = [
            hue_text,
            f'S={s_low}..{s_high}  V={v_low}..{v_high}',
            '1-6: select color',
            'U: undo  C: clear  R: preset',
            'S: save  Q/Esc: quit',
            'Drag mouse inside material to sample',
        ]
        for index, text in enumerate(help_lines):
            cv2.putText(canvas, text, (IMAGE_WIDTH + 14, 400 + index * 13),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (225, 225, 225), 1,
                        cv2.LINE_AA)
        return canvas


def parse_args():
    """解析命令行参数，返回 argparse 的参数对象。

    无参数。返回值里用到三个属性：
      device  字符串。相机：'cam1'（默认，识别主相机）、'cam2'（扫码相机），
              或 /dev/videoN、/dev/v4l/by-id/... 这样的设备路径
      config  字符串。阈值 JSON 路径，默认 DEFAULT_CONFIG
      calib   字符串或 None。相机标定 yaml 路径；None 表示用 camera_base.py 的
              DEFAULT_CALIB（见 run）
    main 启动时调用。
    """
    p = argparse.ArgumentParser(description='物料六色HSV现场标定工具(640x480)')
    p.add_argument('--device', default='cam1',
                   help='cam1 = 识别主相机（默认），cam2 = 扫码相机，按 USB ID '
                        '解析；也可直接写 /dev/videoN 或 /dev/v4l/by-id/... 路径')
    p.add_argument('--config', default=DEFAULT_CONFIG,
                   help='阈值 JSON 路径（默认设备侧数据目录）')
    p.add_argument('--calib', default=None,
                   help='相机标定 yaml（默认 camera_640x480.yaml）')
    return p.parse_args()


def run(args) -> int:
    """标定工具的主流程：开相机 → 读配置 → 建窗口 → 循环显示画面、处理按键。

    参数 args：parse_args 返回的参数对象，用到 device、calib、config 三个属性。
    返回退出码：0 正常退出；1 相机打不开，或相机实际分辨率不是 640x480。
    main 调用。相机和窗口在主循环的 try/finally 里关闭，主循环期间被
    kill -TERM 打断也会执行到 finally。
    """
    # 相机延迟导入 + 占用自检：主程序在跑时给出明确提示而不是裸报错
    from camera_base import Camera, Undistorter, DEFAULT_CALIB
    # 第 1 步：按 --device 找到相机，以 640x480、30 帧/秒打开（Camera 来自
    # camera_base.py，参数依次是设备、宽、高、帧率）。打不开时多半是被主程序
    # 占了：打印提示后返回 1
    device, desc = resolve_camera(args.device)
    print(f'[camera] 相机 {args.device} -> {device}（{desc}）')
    try:
        cam = Camera(device, IMAGE_WIDTH, IMAGE_HEIGHT, 30)
    except (RuntimeError, cv2.error, OSError) as error:
        print(f'错误：{error}')
        print('提示：相机打不开。先停掉主程序/其它采集脚本：')
        print('       pgrep -af "logistics_vision_main|ring_hough"')
        print('     上一行若显示“未找到”，说明相机没插好或没被系统认出')
        return 1
    # 第 2 步：核对相机实际给的分辨率。框选坐标、去畸变查表都按 640x480 算，
    # 尺寸不对整套像素坐标就对不上，所以直接关相机、返回 1
    if (cam.real_w, cam.real_h) != (IMAGE_WIDTH, IMAGE_HEIGHT):
        print(f'错误：摄像头实际分辨率 {cam.real_w}x{cam.real_h} '
              f'≠ {IMAGE_WIDTH}x{IMAGE_HEIGHT}，请检查相机模式')
        cam.close()
        return 1
    # 第 3 步：建去畸变器 Undistorter。标定 yaml 优先用 --calib 给的，没给就用
    # camera_base.DEFAULT_CALIB；它在启动时按画面尺寸算好映射表，之后每帧只要
    # remap 一次
    und = Undistorter(args.calib or DEFAULT_CALIB, (cam.real_w, cam.real_h))

    # 第 4 步：读阈值配置。文件已存在就加载并校验（格式不对会抛 ColorConfigError，
    # 由 main 打印后以退出码 1 结束）；不存在就用出厂预设起一份，按 s 保存时才
    # 真正写盘
    config_path = os.path.expanduser(str(args.config))
    if os.path.isfile(config_path):
        document = load_color_config(config_path)
    else:
        print(f'[hint] 配置不存在，用出厂预设创建: {config_path}')
        document = build_default_color_config()
    # 第 5 步：建会话（管数据）和窗口对象（管界面）。cv2.namedWindow 建一个
    # 不能用鼠标拉伸的窗口（WINDOW_AUTOSIZE，大小跟着显示的图走）；
    # setMouseCallback 把 interface._on_mouse 登记成这个窗口的鼠标回调
    session = CalibrationSession(document)
    interface = CalibratorWindow(session, config_path)
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW_NAME, interface._on_mouse)
    print('标定工具按键：1-6 选色；物料内左键拖框采样；u 撤销 c 清空 r 预设；'
          's 保存；q 退出')

    # 第 6 步：主循环。每一轮做四件事：取一帧新画面并去畸变（没有新帧就沿用
    # 上一帧）→ 交给 interface.render 画成整图 → imshow 显示并等 1 毫秒取按键
    # → 按键分发。last_frame 存最近一帧去畸变画面，窗口类通过 current_frame
    # 拿到它；cam.read() 没有新帧时返回 None
    last_frame = None
    try:
        while True:
            frame = cam.read()
            if frame is not None:
                last_frame = und.remap(frame)
            # 一帧都还没拿到（刚启动，或相机连续读帧失败、正在自动重开）：窗口
            # 还是空的，这时只认小写 q 和 ESC
            if last_frame is None:
                if cv2.waitKey(10) & 0xFF in (ord('q'), 27):
                    break
                continue
            interface.current_frame = last_frame
            # 正在拖框时显示鼠标按下那一刻定格的画面，其余时间显示最新一帧
            displayed = (interface.frozen_frame
                         if interface.frozen_frame is not None
                         else last_frame)
            cv2.imshow(WINDOW_NAME, interface.render(displayed))
            # 取按键：waitKey(1) 等待 1 毫秒，有键按下返回键码，没有返回 -1；
            # & 0xFF 只取低 8 位。27 是 ESC 的键码，ord('q') 是字母 q 的键码
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), ord('Q'), 27):
                if session.dirty:
                    print('未保存的HSV修改已放弃')
                break
            # 下面按按键分发：数字键选色（key - ord('0') 把键码换成 1~6 的数字），
            # u 撤销、c 清空、r 恢复预设、s 保存。各个键的含义见文件开头的说明
            if ord('1') <= key <= ord('6'):
                interface.select_color(key - ord('0'))
            elif key in (ord('u'), ord('U')):
                interface.undo()
            elif key in (ord('c'), ord('C')):
                interface.clear()
            elif key in (ord('r'), ord('R')):
                interface.reset()
            elif key in (ord('s'), ord('S')):
                try:
                    interface.save()
                    print(f'颜色配置已保存：{interface.config_path}')
                except ColorConfigError as error:
                    interface.status_message = f'Save failed: {error}'
                    print(f'保存失败：{error}')
    finally:
        cam.close()
        cv2.destroyAllWindows()
    return 0


def main() -> int:
    """程序入口：解析参数，装信号处理，调用 run 并返回它的退出码。

    无参数。返回值：正常情况下就是 run 的退出码；run 当中抛出
    KeyboardInterrupt（Ctrl+C）时打印提示并返回 0；读配置出错
    （ColorConfigError）时打印错误并返回 1。
    文件末尾 `if __name__ == '__main__'` 处调用。
    """
    args = parse_args()
    # SIGTERM/SIGINT 转 SystemExit：保证 run 的 finally 执行 cam.close()，
    # 防止强杀把 UVC 相机留在 streaming 状态导致僵死
    # 具体做法：两种信号都改成执行 sys.exit(0)。它抛出的 SystemExit 不是
    # Exception 的子类，不会被下面的 except 接住，会一路穿过 run 的 finally
    # （关相机）后结束进程，退出码为 0。装好处理器之后 Ctrl+C 也走这条路，所以
    # 下面的 KeyboardInterrupt 分支只是兜底。
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda s, f: sys.exit(0))
    try:
        return run(args)
    except KeyboardInterrupt:
        print('\n已停止HSV标定工具')
        return 0
    except ColorConfigError as error:
        print(f'错误：{error}')
        return 1


# 只有直接运行本文件（python3 material_color_calib.py）时才执行；被别的文件
# import 时不会执行，也不会开窗口。
if __name__ == '__main__':
    raise SystemExit(main())
