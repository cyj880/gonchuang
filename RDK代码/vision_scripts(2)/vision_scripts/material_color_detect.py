#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
material_color_detect.py —— 物料六色 HSV 阈值识别库（无 ROS，照 cyqm 移植）

一、这个文件是干什么的
    给一张 640x480 的彩色图，找出图里的红、黄、蓝、绿、黑、浅蓝六种
    物料，每个物料报告颜色编号、位置（质心）、大小和置信度。
    做法（阈值识别），分三步：
        1. 把图从 BGR 转成 HSV。HSV 是描述颜色的另一种方式：H 是色调
           （哪种颜色）、S 是饱和度（多鲜艳）、V 是明度（多亮）。按颜色
           筛像素时用它，比直接比 BGR 更不怕亮度变化。OpenCV 里 H 取
           0~179，S、V 取 0~255。
        2. 每种颜色做一次阈值判断，得到一张“掩膜”：和原图同宽高的单
           通道图，属于这种颜色的像素记 255（白），其余记 0（黑）。
        3. 在每张掩膜里找出一团团白色区域的外边界（轮廓），滤掉太小、
           太细长、形状不像实心物料的，剩下的每一块就是一个物料。
    方案来源：cyqm 开源 `颜色标定.py`（配置/掩膜/估阈值）+
    `material_pickup_detector.py`（分割过滤管线），适配 640x480。
    颜色编号与串口协议一致：
        1 red  2 yellow  3 blue  4 green  5 black  6 light_blue

二、它在整个程序里的位置
    谁调用它：
        - material_modes.py（MaterialModeWorker，主程序的物料模式）：
          每帧调用 find_material_blobs() 找物料，用 annotate_blobs()、
          draw_debug_label() 画标注；第一次进入物料模式时用
          load_color_config() 读一次阈值文件。
        - logistics_vision_main.py（主程序）：拿 DEFAULT_CONFIG 当
          --material-config 的默认值，拿 COLOR_NAMES 检查 --track-color
          是否在 1~6，用 draw_debug_label() 画窗口顶部的标题行。
        - material_color_calib.py（现场调阈值的工具，单独运行）：用本
          文件的配置读写、滑条值与区间的互相换算、估阈值、掩膜生成。
        - 本文件自己也能单独运行（离线单图 / 摄像头实时），用法见下。
    它调用谁：只用 OpenCV（cv2）和 numpy，不调用项目里的其它文件；
    只有单独运行、走摄像头时才导入 camera_base（相机和去畸变）。

三、数据怎么流
    识别管线（find_material_blobs）：
        BGR → 单次 HSV 转换 → 六色 inRange（Hue 环绕自动拆双区间）
        → 开(3)闭(7)椭圆核 → RETR_EXTERNAL 轮廓
        → 面积/最短边/长宽比/solidity/extent 五重过滤 → MaterialBlob 列表
    （inRange=逐像素判断三个通道是否都落在区间内；开=开运算、闭=闭
    运算，括号里是核边长 px；RETR_EXTERNAL=只取最外层轮廓。各步的
    解释见 find_material_blobs。）
    输入：BGR 三通道图像。主程序传进来的是去畸变之后的图；追踪模式下
        抓取范围以外的像素已被清零。
    输出：MaterialBlob 的列表，按（颜色编号，质心 x，质心 y）排序。
    注意：blob 的矩质心即物料追踪/抓取判定的位置输出（去畸变图像像素）。
    阈值配置 JSON（save/load，本库与 material_color_calib.py 共用一份）：
        默认 ~/logistics_vision_data/color_model/material_color_thresholds.json
        现场调阈值用 material_color_calib.py，保存后本脚本重启即生效
        （主程序只在第一次进入物料模式时读一次配置，之后一直用内存
        里那份，所以要重启主程序）。
    用法：
        # 库方式（logistics_vision_main.py 的 material 模式直接 import）：
        import material_color_detect as mcd
        blobs = mcd.find_material_blobs(frame, config)

        # 独立调试：
        python3 material_color_detect.py --image test.png    # 离线单图
        python3 material_color_detect.py                     # 摄像头实时（先停主程序）

四、要调参看哪里
    （1）六色阈值：不在代码里，在阈值 JSON 文件里（路径见上）。每种
        颜色 1~2 个区间，每个区间是 H、S、V 三个通道各自的下限和上限。
        现场用 material_color_calib.py 调（操作见交接文档“现场调颜色
        阈值”一节），不要手改代码。PRESET_BOUNDS 是出厂预设，只在
        配置文件不存在（标定工具新建时）或按 R 恢复出厂时用到。
    （2）DEFAULT_DETECT_PARAMS：找物料时的形状过滤参数，都是 640x480
        全分辨率下的像素值，默认值如下：
        processing_scale    处理缩放，1.0=不缩放。调小（如 0.5）先把图
                            缩小再识别，耗时下降，画面细节也跟着减少
        min_area_px         色块面积下限（px²，600）。调大 → 小噪点连同
                            小物料一起被滤掉
        max_area_px         色块面积上限（px²，15000）。调小 → 成片的
                            误检被滤掉，但粘在一起的几个物料会被整块滤掉
        min_dimension_px    外接框最短边下限（px，12）
        max_dimension_px    外接框最长边上限（px，140）
        max_aspect_ratio    长宽比上限（长边÷短边，2.35）
        min_solidity        solidity 下限（轮廓面积÷凸包面积，0~1，0.55）
        min_extent          extent 下限（轮廓面积÷外接框面积，0~1，0.28）
        open_kernel_px      开运算核边长（px，3）。调大 → 更大的碎块也
                            会被抹掉
        close_kernel_px     闭运算核边长（px，7）。调大 → 更大的洞和缝
                            隙会被补上，相邻物料容易被连成一块
        这些参数没有命令行开关：要改就改这里的默认值，或者在调用
        find_material_blobs() 时按名字传关键字参数临时覆盖。单独运行
        本文件时可以用 --scale 改处理缩放。
    （3）COLOR_DETECT_PARAM_OVERRIDES：按颜色覆盖上面某几项，目前
        只有黑色（5）放宽了 min_solidity 和 min_extent。

五、相关文件
    material_color_calib.py   现场调阈值工具（读写同一份 JSON）
    material_modes.py         主程序里调用本文件的物料模式工作线程
    material_grasp.py         用本文件输出的质心判断停稳和抓取区
    logistics_vision_main.py  主程序
    camera_base.py            Camera、Undistorter、DEFAULT_CALIB，
                              只有本文件单独跑摄像头时才用到
    tests/test_material_grasp.py、tests/test_material_modes.py  离线回归
"""

import argparse
import json
import math
import os
import signal
import sys
import tempfile
import time
from dataclasses import dataclass, field
from typing import Iterable

import cv2
import numpy as np

# 阈值配置文件的默认路径（~ 会展开成用户主目录）。主程序的 --material-config
# 和标定工具的 --config 默认都指向它；文件里存的是六种颜色各自的 HSV 区间。
DEFAULT_CONFIG = os.path.expanduser(
    '~/logistics_vision_data/color_model/material_color_thresholds.json')

# 颜色编号与 BGR 显示色（BGR 只用于画框和文字，与阈值无关）
COLOR_SPECS = {
    1: ('red', (0, 0, 255)),
    2: ('yellow', (0, 255, 255)),
    3: ('blue', (255, 0, 0)),
    4: ('green', (0, 255, 0)),
    5: ('black', (80, 80, 80)),
    6: ('light_blue', (255, 255, 0)),
}
# 颜色编号 → 颜色英文名。主程序用它检查 --track-color 是否在 1~6；
# material_modes.py 用它逐色统计画面上的物料数。
COLOR_NAMES = {cid: name for cid, (name, _) in COLOR_SPECS.items()}

# 出厂预设（cyqm 2026-09-01 六件物料矫正画面实测值，HSV 与分辨率无关，
# 可直接迁移作起点；R 键恢复 / 配置缺失时构造默认配置）
# 每个元组是六个“滑条值”，顺序为
# (H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW, V_HIGH)，即三个通道的下限和上限。
# H_LOW > H_HIGH 表示色调范围跨过红色的两端（179 和 0 相接），见
# bounds_to_ranges。谁用它：build_default_color_config，以及标定工具按 R。
PRESET_BOUNDS = {
    1: (172, 8, 150, 255, 90, 255),      # 红：Hue 跨 179→0 边界（WRAP）
    2: (20, 32, 170, 255, 120, 255),
    3: (104, 116, 160, 255, 80, 230),
    4: (63, 78, 110, 255, 80, 220),
    5: (0, 179, 0, 130, 0, 60),          # 黑：全 Hue，只约束 S/V 亮度
    6: (94, 104, 130, 255, 100, 255),
}

# 分割过滤参数：cyqm 1280x720 → 640x480 换算（面积×0.333、线性×0.667）
# 各项的含义、单位和调大调小的效果见模块文档字符串“四、要调参看哪里”。
# 面积单位 px²、长度单位 px，都是 640x480 全分辨率下的值；缩放处理时
# find_material_blobs 会把测到的面积、长度先换算回全分辨率再和它们比较。
DEFAULT_DETECT_PARAMS = dict(
    processing_scale=1.0,
    min_area_px=600.0,          # cyqm 450，×0.333 应为 150，这里取 600
    max_area_px=15000.0,        # cyqm 26000×0.333（放宽到 15000）
    min_dimension_px=12.0,      # cyqm 18×0.667
    max_dimension_px=140.0,     # cyqm 210×0.667
    max_aspect_ratio=2.35,
    min_solidity=0.55,
    min_extent=0.28,
    open_kernel_px=3,           # cyqm 5×0.667
    close_kernel_px=7,          # cyqm 11×0.667
)

# 按颜色覆盖过滤参数（2026-11-17 补光灯重标时新增）：
# 黑色杯体带镜面高光条与暗侧，凸度/extent 天然低于彩色物料（实拍
# solidity 0.43~0.54），统一 0.55/0.28 门槛会把黑杯整体拒掉——
# 按颜色放宽。注意：material_modes.py 里没有针对黑色误检的额外过滤，
# 放宽后黑色仍可能出现误检。
# 用法：键是颜色编号，值是要覆盖的参数；find_material_blobs 逐色合并。
COLOR_DETECT_PARAM_OVERRIDES = {
    5: dict(min_solidity=0.30, min_extent=0.22),
}


class ColorConfigError(ValueError):
    """颜色配置或用户采样不满足要求。

    本文件里所有“配置不对”的情况都抛它：JSON 读不出来、格式不对、区间
    越界、采样像素太少等。它继承自 ValueError。
    谁捕获它：material_modes.py 的 MaterialModeWorker._reset_state（读
    配置失败时把画面标成 CONFIG_ERROR，并在终端打印）；标定工具的
    main()；本文件的 main()。"""


def _require(condition, message):
    """条件不成立就抛 ColorConfigError(message)，成立则什么都不做。

    把各处的检查统一成同一种异常，调用方只需要捕获 ColorConfigError。
    本文件里各个校验函数都用它。"""
    if not condition:
        raise ColorConfigError(message)


# ---------------------------------------------------------------------------
# 滑条值 ↔ inRange 区间（Hue 是 0~179 的圆环，支持环绕）
#
# “滑条值”是标定工具窗口里六个滑条的位置，也就是 H、S、V 三个通道各自
# 的下限和上限；“区间”是 JSON 文件里存的格式。下面两个函数在这两种
# 写法之间互相换算。
# ---------------------------------------------------------------------------
def bounds_to_ranges(bounds: Iterable[int]) -> list:
    """六个滑条值 (H_LOW,H_HIGH,S_LOW,S_HIGH,V_LOW,V_HIGH) → 1~2 个 inRange 区间。

    H_LOW > H_HIGH 时范围跨越红色的 179→0 边界，拆成
    ``0..H_HIGH`` 与 ``H_LOW..179`` 两段（S/V 相同）。

    bounds：六个整数。H 的两个值都要在 0~179，S、V 的在 0~255，且下限
    不大于上限；不满足抛 ColorConfigError。
    返回：列表，每个元素是 {'lower': [H, S, V], 'upper': [H, S, V]}，
    表示“三个通道都落在下限和上限之间”的像素算命中。
    谁调用：build_default_color_config（出厂预设 → 区间）、
    validate_color_config（和 ranges_to_bounds 来回换算一遍，检查文件
    里的双区间是不是合法的环绕写法）、标定工具（滑条一动就重新生成
    区间，用来出掩膜预览和保存）。"""
    values = tuple(int(value) for value in bounds)
    _require(len(values) == 6, 'HSV滑条值必须正好包含6个整数')
    h_low, h_high, s_low, s_high, v_low, v_high = values
    _require(0 <= h_low <= 179 and 0 <= h_high <= 179, 'Hue必须位于0~179')
    _require(0 <= s_low <= s_high <= 255, 'S上下限无效')
    _require(0 <= v_low <= v_high <= 255, 'V上下限无效')
    if h_low <= h_high:
        return [{'lower': [h_low, s_low, v_low],
                 'upper': [h_high, s_high, v_high]}]
    return [{'lower': [0, s_low, v_low], 'upper': [h_high, s_high, v_high]},
            {'lower': [h_low, s_low, v_low], 'upper': [179, s_high, v_high]}]


def ranges_to_bounds(ranges: list) -> tuple:
    """配置区间恢复为滑条值，严格拒绝无法表达的组合（双区间必须合法环绕）。

    ranges：1 或 2 个区间，格式同 bounds_to_ranges 的返回值。
    返回：六个滑条值组成的元组 (H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW,
    V_HIGH)。格式不对，或者双区间不是“合法环绕”，抛 ColorConfigError。
    “合法环绕”：两个区间必须是 [0..a] 和 [b..179]（b > a，分居红色
    边界两侧、互不重叠），并且 S、V 的上下限完全相同——否则六个滑条
    值表达不了这个范围。
    谁调用：validate_color_config（校验文件内容）、标定工具（把文件里
    的区间显示到滑条上）。"""
    _require(isinstance(ranges, list) and 1 <= len(ranges) <= 2,
             '每种颜色必须包含1或2个HSV区间')

    def triplet(hsv_range, key):
        """取出 hsv_range[key]（key 是 'lower' 或 'upper'）的三个整数。
        字段缺失、不是三个数、转不成整数，都抛 ColorConfigError。"""
        try:
            values = tuple(int(value) for value in hsv_range[key])
        except (KeyError, TypeError, ValueError) as error:
            raise ColorConfigError('HSV区间字段格式无效') from error
        _require(len(values) == 3, 'HSV上下限必须正好包含3个整数')
        return values

    if len(ranges) == 1:
        lower = triplet(ranges[0], 'lower')
        upper = triplet(ranges[0], 'upper')
        return (lower[0], upper[0], lower[1], upper[1], lower[2], upper[2])

    low_hue_part, high_hue_part = ranges
    first_lower = triplet(low_hue_part, 'lower')
    first_upper = triplet(low_hue_part, 'upper')
    second_lower = triplet(high_hue_part, 'lower')
    second_upper = triplet(high_hue_part, 'upper')
    _require(first_lower[0] == 0 and second_upper[0] == 179,
             '双HSV区间必须表示跨越Hue边界的范围')
    _require(second_lower[0] > first_upper[0],
             '双HSV区间必须在Hue边界两侧且不能互相重叠')
    _require(first_lower[1:] == second_lower[1:]
             and first_upper[1:] == second_upper[1:],
             '跨Hue边界的两个区间必须使用相同S/V范围')
    return (second_lower[0], first_upper[0],
            first_lower[1], first_upper[1],
            first_lower[2], first_upper[2])


# ---------------------------------------------------------------------------
# 配置构造 / 校验 / 加载 / 原子保存
# ---------------------------------------------------------------------------
def build_default_color_config() -> dict:
    """用出厂预设构造一份全新配置（配置文件缺失时的兜底）。

    返回：和阈值 JSON 文件同样结构的字典：
    {'format_version': 1, 'color_space': 'OpenCV_HSV', 'colors': [...]}。
    colors 里六种颜色各一项，每项有 color_id、name、display_bgr 和
    ranges（由 PRESET_BOUNDS 经 bounds_to_ranges 生成）。
    谁调用：标定工具启动时发现配置文件不存在，就用它新建一份（按 s
    保存时才写文件）；离线测试也用它造配置。主程序不会自动回退到
    出厂预设——配置文件读不到时显示 CONFIG_ERROR。"""
    colors = []
    for color_id, (name, display_bgr) in COLOR_SPECS.items():
        colors.append({'color_id': color_id, 'name': name,
                       'display_bgr': list(display_bgr),
                       'ranges': bounds_to_ranges(PRESET_BOUNDS[color_id])})
    return {'format_version': 1, 'color_space': 'OpenCV_HSV', 'colors': colors}


def validate_color_config(document: dict) -> dict:
    """校验公共配置格式（与分辨率无关），返回原字典供调用方继续使用。

    document：load_color_config 读出来的字典，或程序里拼出来的配置。
    检查内容：根节点是字典；format_version 为 1；color_space 为
    'OpenCV_HSV'；colors 正好 6 项、颜色编号 1~6 齐全不重复；每一项
    的 name 和 COLOR_SPECS 一致、display_bgr 是三个 0~255 的数；
    ranges 能通过 ranges_to_bounds（双区间必须是合法的 Hue 环绕）；
    每个区间的上下限各三个数，且 0 ≤ 下限 ≤ 上限 ≤ (179, 255, 255)。
    任何一项不满足都抛 ColorConfigError；其它类型的异常会被统一包装
    成“颜色配置字段格式无效”。
    谁调用：load_color_config、save_color_config、make_color_mask、
    make_all_color_masks、find_material_blobs（所以每帧识别前都会把
    配置整体校验一遍），以及标定工具。"""
    try:
        _require(isinstance(document, dict), '颜色配置根节点必须是对象')
        _require(int(document['format_version']) == 1, '不支持的颜色配置版本')
        _require(document['color_space'] == 'OpenCV_HSV',
                 '颜色空间必须为OpenCV_HSV')
        colors = document['colors']
        _require(isinstance(colors, list) and len(colors) == 6,
                 '颜色配置必须正好包含6种颜色')
        ids = {int(item['color_id']) for item in colors}
        _require(ids == set(COLOR_SPECS), '六色编号不完整或重复')
        for item in colors:
            color_id = int(item['color_id'])
            expected_name = COLOR_SPECS[color_id][0]
            _require(item['name'] == expected_name,
                     f'颜色{color_id}名称必须为{expected_name}')
            display_bgr = item['display_bgr']
            _require(len(display_bgr) == 3 and all(
                0 <= int(value) <= 255 for value in display_bgr),
                f'{expected_name}显示颜色无效')
            # ranges_to_bounds 同时验证双区间是否是合法的 Hue 环绕
            bounds = ranges_to_bounds(item['ranges'])
            bounds_to_ranges(bounds)
            for hsv_range in item['ranges']:
                lower = tuple(int(value) for value in hsv_range['lower'])
                upper = tuple(int(value) for value in hsv_range['upper'])
                _require(len(lower) == 3 and len(upper) == 3,
                         f'{expected_name} HSV区间长度无效')
                limits = (179, 255, 255)
                _require(all(0 <= lower[index] <= upper[index] <= limits[index]
                             for index in range(3)),
                         f'{expected_name} HSV区间越界')
    except (IndexError, KeyError, TypeError, ValueError) as error:
        if isinstance(error, ColorConfigError):
            raise
        raise ColorConfigError('颜色配置字段格式无效') from error
    return document


def load_color_config(path) -> dict:
    """读取并校验一份六色 HSV JSON 配置。

    path：JSON 文件路径，~ 会展开成用户主目录。
    返回：配置字典（结构见 build_default_color_config）。
    文件打不开、不是合法 JSON、内容校验不过，都抛 ColorConfigError。
    谁调用：material_modes.py 的 MaterialModeWorker._reset_state（物料
    模式第一次激活时读一次；读失败后下次重新进入模式会再试）、本文件
    的 run_image 和 run_camera、标定工具启动时。"""
    resolved = os.path.abspath(os.path.expanduser(str(path)))
    try:
        with open(resolved, encoding='utf-8') as fh:
            document = json.load(fh)
    except OSError as error:
        raise ColorConfigError(f'无法读取颜色配置：{resolved}: {error}') from error
    except json.JSONDecodeError as error:
        raise ColorConfigError(f'颜色配置不是有效JSON：{resolved}') from error
    return validate_color_config(document)


def save_color_config(path, document: dict) -> None:
    """原子保存配置（tempfile + fsync + replace），避免中断留下半个文件。

    path：目标 JSON 路径（所在目录必须已经存在，否则抛
    ColorConfigError）；document：要保存的配置字典，保存前会先整体
    校验一遍，不合法不会写文件。
    “原子”的做法：先写在同一个目录里的一个临时文件，并刷到磁盘
    （fsync），再用 os.replace 一步换成正式文件名。中途断电或出错时，
    正式文件要么还是旧的完整内容，要么已经是新的完整内容，不会是写
    了一半的；出错时临时文件会被删掉。
    谁调用：只有标定工具（窗口里按 s 保存）。"""
    validate_color_config(document)
    resolved = os.path.abspath(os.path.expanduser(str(path)))
    _require(os.path.isdir(os.path.dirname(resolved)),
             f'配置目录不存在：{os.path.dirname(resolved)}')
    temporary_name = None
    try:
        with tempfile.NamedTemporaryFile(
                mode='w', encoding='utf-8', dir=os.path.dirname(resolved),
                prefix=f'.{os.path.basename(resolved)}.', suffix='.tmp',
                delete=False) as temporary:
            temporary_name = temporary.name
            json.dump(document, temporary, ensure_ascii=False, indent=2)
            temporary.write('\n')
            temporary.flush()
            os.fsync(temporary.fileno())
        # NamedTemporaryFile 默认 0600，统一改为普通配置权限供其他进程读取
        os.chmod(temporary_name, 0o644)
        os.replace(temporary_name, resolved)
    except OSError as error:
        if temporary_name is not None:
            try:
                os.unlink(temporary_name)
            except OSError:
                pass
        raise ColorConfigError(f'无法保存颜色配置：{resolved}: {error}') from error


def _find_color(document: dict, color) -> dict:
    """在配置里按颜色找出对应的那一项。

    document：配置字典；color：颜色英文名（字符串，如 'red'）或颜色
    编号（整数 1~6）。
    返回：document['colors'] 里对应的那一项（字典）。一个都找不到或
    匹配到多个，都抛 ColorConfigError（'未知颜色：…'）。
    谁调用：本文件的 make_color_mask。"""
    if isinstance(color, str):
        matches = [item for item in document['colors'] if item['name'] == color]
    else:
        matches = [item for item in document['colors']
                   if int(item['color_id']) == int(color)]
    if len(matches) != 1:
        raise ColorConfigError(f'未知颜色：{color}')
    return matches[0]


# ---------------------------------------------------------------------------
# 掩膜生成（识别与调参工具共用）
# ---------------------------------------------------------------------------
def _mask_from_hsv(hsv: np.ndarray, ranges: list) -> np.ndarray:
    """对已经转成 HSV 的图，按 1~2 个区间生成一种颜色的掩膜。

    hsv：cv2.cvtColor(frame, cv2.COLOR_BGR2HSV) 的结果（三通道）。
    ranges：区间列表，格式见 bounds_to_ranges；空列表返回全 0 的掩膜。
    返回：单通道 uint8 图，和 hsv 同宽高。三个通道都落在某个区间的
    [lower, upper] 之内的像素为 255，其余为 0。
    做法：cv2.inRange 负责一个区间的逐像素比较，多个区间的结果用
    “或”合并——跨红色边界的颜色有两段区间。
    谁调用：make_color_mask、make_all_color_masks，以及标定工具（窗口
    里滑条一动，就用当前区间出掩膜预览）。"""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hsv_range in ranges:
        lower = np.asarray(hsv_range['lower'], dtype=np.uint8)
        upper = np.asarray(hsv_range['upper'], dtype=np.uint8)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
    return mask


def make_color_mask(frame: np.ndarray, color, config: dict) -> np.ndarray:
    """使用公共配置从 BGR 图像生成指定颜色的单通道掩膜（蒙版）。

    frame：BGR 三通道图像；color：颜色英文名或编号；config：配置字典
    （会先校验）。返回：单通道 uint8 掩膜，命中 255，其余 0。
    谁调用：目前主程序、标定工具和测试都没有调用它，留作“只看某一种
    颜色”的接口。实时识别六色请用 make_all_color_masks，只做一次
    HSV 转换。"""
    validate_color_config(config)
    _require(frame is not None and frame.ndim == 3 and frame.shape[2] == 3,
             '颜色识别要求BGR三通道图像')
    item = _find_color(config, color)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return _mask_from_hsv(hsv, item['ranges'])


def make_all_color_masks(frame: np.ndarray, config: dict) -> dict:
    """只做一次 BGR→HSV 转换并生成全部六色掩膜（蒙版），返回 {color_id: mask}。

    frame：BGR 三通道图像；config：配置字典（会先校验）。
    返回：字典，键是颜色编号 1~6，值是该颜色的单通道掩膜。
    实时识别同时处理六色时必须用本接口，避免六次整图转换的开销。
    谁调用：find_material_blobs（每帧一次）、本文件的 run_image 和
    run_camera。"""
    validate_color_config(config)
    _require(frame is not None and frame.ndim == 3 and frame.shape[2] == 3,
             '颜色识别要求BGR三通道图像')
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return {int(item['color_id']): _mask_from_hsv(hsv, item['ranges'])
            for item in config['colors']}


# ---------------------------------------------------------------------------
# 采样自动估阈值（调参工具的"框选重估"核心）
# ---------------------------------------------------------------------------
def estimate_hsv_bounds(sample_arrays: Iterable[np.ndarray],
                        color_id: int) -> tuple:
    """根据同色多个 ROI 的 HSV 像素稳健估计六个滑条值。

    Hue 用圆形均值展开到均值附近再取 2%/98% 百分位 ±3（红色环绕不会被
    扩成全环）；S ±15、V ±20；黑色特殊：Hue 不稳定无分类意义，全 Hue
    开放，只用 S/V 的 98 分位 +20 约束亮度。

    sample_arrays：同一种颜色的若干块采样。ROI = 框选出来的那块区域。
        每块是 HSV 像素数组（N×3，或能拉平成 N×3 的图像块）；空数组
        会被跳过。所有采样加起来至少要有 100 个像素。
    color_id：颜色编号 1~6；黑色（5）走单独的分支。
    返回：六个滑条值 (H_LOW, H_HIGH, S_LOW, S_HIGH, V_LOW, V_HIGH)。
    “稳健”指不看最大值和最小值，而看 2% 和 98% 分位数（把最极端的
    各 2% 像素当噪声丢掉），再往外放宽一点（放宽多少见上）。
    样本不够抛 ColorConfigError。
    谁调用：标定工具——每采一块（或撤销一块）之后，用该色剩下的全部
    采样重新调用它算阈值。主程序不用它。"""
    # 把所有采样块拉平成一个大数组（每行一个像素的 H、S、V），转成
    # float64 方便做统计。
    arrays = [np.asarray(item, dtype=np.float64).reshape(-1, 3)
              for item in sample_arrays if np.asarray(item).size]
    _require(bool(arrays), '没有可用于统计的HSV样本')
    values = np.concatenate(arrays, axis=0)
    _require(len(values) >= 100, '有效HSV样本至少需要100个像素')

    saturation = values[:, 1]
    value = values[:, 2]
    # 黑色：不看 H（全开 0~179）；S、V 取 98 分位再放宽 20 作为上限，
    # 下限取 0。
    if int(color_id) == 5:
        s_high = min(255, int(math.ceil(np.percentile(saturation, 98))) + 20)
        v_high = min(255, int(math.ceil(np.percentile(value, 98))) + 20)
        return (0, 179, 0, s_high, 0, v_high)

    # 彩色：色相在 0~179 上首尾相接，是一个圆环，直接算算术平均会出错
    # （例如 175 和 5 的平均应落在 0 那一侧，而不是 90）。做法：把每个 H
    # 当成圆周上的角度，用 sin、cos 的平均值求出“中心色相” center_hue。
    hue = values[:, 0]
    angles = hue * (2.0 * math.pi / 180.0)
    mean_angle = math.atan2(np.mean(np.sin(angles)), np.mean(np.cos(angles)))
    center_hue = (mean_angle * 180.0 / (2.0 * math.pi)) % 180.0
    # delta：每个像素的 H 相对 center_hue 的偏移，折到 -90~+90 之间，这样
    # 跨红色边界的颜色也能连续地取分位数。取 2% 和 98% 分位数，各向外
    # 放宽 3；算出来的范围如果已经覆盖几乎整个色相环（≥179），就干脆
    # 全开 (0, 179)。
    delta = ((hue - center_hue + 90.0) % 180.0) - 90.0
    h_low_unwrapped = math.floor(np.percentile(delta, 2)) + center_hue - 3
    h_high_unwrapped = math.ceil(np.percentile(delta, 98)) + center_hue + 3
    if h_high_unwrapped - h_low_unwrapped >= 179.0:
        h_low, h_high = 0, 179
    else:
        h_low = int(math.floor(h_low_unwrapped)) % 180
        h_high = int(math.ceil(h_high_unwrapped)) % 180

    # S 取 2%/98% 分位数各放宽 15，V 各放宽 20，并夹在 0~255 以内。
    s_low = max(0, int(math.floor(np.percentile(saturation, 2))) - 15)
    s_high = min(255, int(math.ceil(np.percentile(saturation, 98))) + 15)
    v_low = max(0, int(math.floor(np.percentile(value, 2))) - 20)
    v_high = min(255, int(math.ceil(np.percentile(value, 98))) + 20)
    return (h_low, h_high, s_low, s_high, v_low, v_high)


# ---------------------------------------------------------------------------
# 分割过滤管线（cyqm material_pickup_detector._find_regions 移植）
# ---------------------------------------------------------------------------
@dataclass
class MaterialBlob:
    """一个通过五重过滤的物料色块。矩质心即追踪/抓取判定的位置输出。

    @dataclass 按下面带类型标注的字段自动生成构造函数。坐标都是去畸变
    图像的像素，原点在左上角，x 向右，y 向下。各字段：
        color_id    颜色编号 1~6
        name        颜色英文名
        center      质心 (cx, cy)，浮点数。“矩质心”指用轮廓的“矩”
                    （cv2.moments 把轮廓的像素分布汇总成的几个数）算
                    出来的中心，可以理解为轮廓所有点的平均位置
        area_px     轮廓面积（px²）
        confidence  置信度 0~1，越大越像物料，算法见 find_material_blobs
        bbox        外接框 (x, y, w, h)：把轮廓正好框住的正立矩形，
                    左上角坐标加宽、高，都是整数
        contour     轮廓本身（整数点数组），只用来往画面上画；手工构造
                    的 blob 可以不给（默认 None）
    谁生成它：find_material_blobs。谁用它：material_modes.py（选目标、
    判断在哪个抓取区）、material_grasp.py 的状态机（用 center 测速、
    用 bbox 判断是否贴着画面边缘）。"""
    color_id: int
    name: str
    center: tuple                 # (cx, cy) 轮廓矩质心（全图坐标）
    area_px: float
    confidence: float
    bbox: tuple                   # (x, y, w, h)
    contour: np.ndarray = field(repr=False, default=None)


def _odd_kernel(full_size: int, scale: float) -> int:
    """把形态学核的边长按处理缩放换算，并保证结果是奇数（至少为 1）。

    full_size：全分辨率下的核边长（px）；scale：处理缩放。
    做法：先取 round(full_size × scale)，小于 1 就取 1；结果是偶数就
    加 1 变成奇数（奇数边长的核只有一个中心像素）。
    谁调用：find_material_blobs，分别换算开运算核和闭运算核。"""
    value = max(1, int(round(full_size * scale)))
    return value if value % 2 else value + 1


def find_material_blobs(frame: np.ndarray, config: dict,
                        **param_overrides) -> list:
    """六色阈值分割 → 形态学 → 轮廓五重过滤 → MaterialBlob 列表。

    过滤（cyqm 原逻辑，参数默认值见 DEFAULT_DETECT_PARAMS，可按名覆盖）：
    面积窗、最短/最长边、长宽比、凸包 solidity、extent（轮廓面积/外接矩形）。
    置信度 = 0.55×solidity + 0.45×min(1, extent/0.75)。
    返回按 (color_id, 质心x, 质心y) 排序的列表。

    frame：BGR 三通道图像（主程序传的是去畸变后的 640x480 图）。
    config：颜色阈值配置字典（load_color_config 的返回值）。
    **param_overrides：可选。按名字临时覆盖 DEFAULT_DETECT_PARAMS 里的
        任何一项，例如 find_material_blobs(frame, config,
        processing_scale=0.5)；不会改动全局默认值。
    返回：MaterialBlob 的列表，可能为空。同一种颜色有两个物料时两个
        都在列表里，不做去重。
    谁调用：material_modes.py 的 MaterialModeWorker._process（每帧）、
    本文件的 run_image 和 run_camera。"""
    # 参数：先拷一份全局默认值，再用调用方传进来的同名参数覆盖。
    params = dict(DEFAULT_DETECT_PARAMS)
    params.update(param_overrides)
    validate_color_config(config)
    _require(frame is not None and frame.ndim == 3 and frame.shape[2] == 3,
             '颜色识别要求BGR三通道图像')
    # 处理缩放。小于 1 时先把图缩小再做后面所有步骤（省时间）；算出来
    # 的面积、长度、质心最后都会换算回全分辨率，调用方不用管缩放。
    scale = float(params['processing_scale'])
    if scale < 1.0:
        working = cv2.resize(frame, None, fx=scale, fy=scale,
                             interpolation=cv2.INTER_AREA)
    else:
        working = frame
    # 只做一次 HSV 转换，得到六张掩膜（掩膜：与原图同宽高的单通道图，
    # 命中该颜色的像素为 255，其余为 0）。
    masks = make_all_color_masks(working, config)
    # 形态学核：开闭运算用到的一个小“窗口”，这里用椭圆核（窗口形状是
    # 圆的近似），边长跟着缩放换算。
    #   开运算 = 先腐蚀（白色区域向内缩）再膨胀（向外扩），抹掉比核还
    #   小的白色碎点；
    #   闭运算 = 先膨胀再腐蚀，补上比核还小的黑色小洞、把挨得很近的碎块
    #   连成一片。核调得越大，抹掉和补上的东西越大。
    open_size = _odd_kernel(int(params['open_kernel_px']), scale)
    close_size = _odd_kernel(int(params['close_kernel_px']), scale)
    open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                            (open_size, open_size))
    close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                             (close_size, close_size))

    blobs = []
    scale_area = scale * scale
    for color_id, raw_mask in masks.items():
        # 按颜色覆盖过滤参数（黑色放宽 solidity/extent，见上方常量说明）
        color_params = dict(params)
        color_params.update(COLOR_DETECT_PARAM_OVERRIDES.get(int(color_id), {}))
        # 先开运算去碎点，再闭运算补洞，然后找轮廓。
        # 轮廓：掩膜上每一块白色区域的外边界点列。RETR_EXTERNAL 表示只
        # 要最外层（色块内部的洞不单独当成轮廓）；CHAIN_APPROX_SIMPLE
        # 把直线段上的多余点压缩掉，省内存。
        mask = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, open_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            # 下面逐个轮廓做五重过滤，任何一关不过就 continue 丢掉。
            # working_area 是缩小后图上的面积，area 是换算回全分辨率的
            # 面积（px²）。
            working_area = float(cv2.contourArea(contour))
            area = working_area / scale_area
            # ① 面积窗：面积要在 [min_area_px, max_area_px]（px²）之内。
            if not (float(color_params['min_area_px']) <= area
                    <= float(color_params['max_area_px'])):
                continue
            # 外接框（bbox）：把轮廓正好框住的正立矩形，(bx, by) 是左上角，
            # bw、bh 是宽、高。full_width、full_height 是换算回全分辨率的
            # 宽、高（px）。
            bx, by, bw, bh = cv2.boundingRect(contour)
            full_width, full_height = bw / scale, bh / scale
            # ② 最短边不能小于 min_dimension_px；③ 最长边不能大于
            # max_dimension_px（都是 px）。
            if (min(full_width, full_height)
                    < float(color_params['min_dimension_px'])
                    or max(full_width, full_height)
                    > float(color_params['max_dimension_px'])):
                continue
            # ④ 长宽比 = 长边 ÷ 短边，不能大于 max_aspect_ratio。
            aspect = max(full_width, full_height) / max(
                1.0, min(full_width, full_height))
            if aspect > float(color_params['max_aspect_ratio']):
                continue
            # 凸包：像用一根橡皮筋套在轮廓外面，得到的最小凸多边形。
            #   solidity = 轮廓面积 ÷ 凸包面积：实心的圆接近 1，有缺口、
            #   凹进去的形状明显小于 1。
            #   extent = 轮廓面积 ÷ 外接框面积：外接框被填得有多满。
            # ⑤ 这两个比值不能低于各自的门槛，用来丢掉形状不像实心物料
            # 的色块。两个都是“面积÷面积”，和处理缩放无关。
            hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
            if hull_area <= 0.0:
                continue
            solidity = working_area / hull_area
            extent = working_area / max(1.0, float(bw * bh))
            if (solidity < float(color_params['min_solidity'])
                    or extent < float(color_params['min_extent'])):
                continue
            # 算质心：m00 是轮廓的面积（零阶矩），m10/m00、m01/m00 就是
            # 质心的 x、y（缩小后图上的坐标，再除以 scale 换算回全分辨率）。
            # 面积近似为 0 的轮廓跳过（相除没有意义）。
            moments = cv2.moments(contour)
            if abs(moments['m00']) < 1e-6:
                continue
            center = (float(moments['m10'] / moments['m00']) / scale,
                      float(moments['m01'] / moments['m00']) / scale)
            # 置信度 0~1：形状越实、外接框填得越满，分越高。material_modes
            # 的 resolve_color_overlaps 用它在“同一个物料被两种颜色同时
            # 识别到”时挑出赢家。
            confidence = max(0.0, min(
                1.0, 0.55 * solidity + 0.45 * min(1.0, extent / 0.75)))
            # 五关都过了：外接框、轮廓换算回全分辨率后存进结果。contour
            # 取整成整数点列，只用来往画面上画。
            blobs.append(MaterialBlob(
                color_id=int(color_id), name=COLOR_NAMES[int(color_id)],
                center=center, area_px=area, confidence=confidence,
                bbox=(int(round(bx / scale)), int(round(by / scale)),
                      int(round(full_width)), int(round(full_height))),
                contour=np.rint(contour.astype(np.float32) / scale)
                .astype(np.int32)))
    # 排序让输出顺序稳定：先按颜色编号，同一颜色再按质心从左到右、
    # 从上到下。
    blobs.sort(key=lambda item: (item.color_id, item.center[0],
                                 item.center[1]))
    return blobs


def draw_debug_label(canvas, text, origin, color=(255, 255, 255), scale=0.48):
    """ASCII调试文字加深色底，在浅色场地上也能辨认。

    canvas：要画的 BGR 图，直接在它上面改，不会复制。
    text：要画的字，只能是 ASCII（字母、数字、常用符号）——cv2.putText
        画不了中文。
    origin：(x, y)，文字左下角的位置（cv2.putText 的基准点是左下角，
        不是左上角），单位 px。
    color：文字颜色，BGR 三元组，默认白色。
    scale：字号缩放，默认 0.48。
    没有返回值。深色底块会按文字的大小自动画在文字后面。
    谁调用：annotate_blobs（物料标签）、material_modes.py（画面左侧的
        统计文字）、主程序 display_frame（窗口标题行和按键提示）。"""
    width, height = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0]
    x, y = origin
    cv2.rectangle(canvas, (x, y - height - 2), (x + width + 2, y + 3),
                  (25, 25, 25), -1)
    cv2.putText(canvas, text, origin, cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, 1, cv2.LINE_AA)


def annotate_blobs(canvas: np.ndarray, blobs: list) -> np.ndarray:
    """在 BGR 画布上画色块轮廓/外接框/标签（标签一律 ASCII，cv2.putText 限制）。

    canvas：BGR 图，直接在上面画；blobs：MaterialBlob 的列表。
    每个物料画三样：轮廓（粗线）、外接框（细线）、两行标签——第一行是
    “编号:颜色名”，第二行是“面积 置信度”。线的颜色用 COLOR_SPECS 里
    该颜色的 BGR 显示色。
    返回：传入的同一个 canvas（方便连着写），没有新建图像。
    谁调用：material_modes.py 的 MaterialModeWorker._process（只画当前
    关心的物料）、本文件的 run_image 和 run_camera。"""
    for blob in blobs:
        color = COLOR_SPECS[blob.color_id][1]
        if blob.contour is not None:
            cv2.drawContours(canvas, [blob.contour], -1, color, 2)
        x, y, w, h = blob.bbox
        cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 1)
        # blue/black不再共用bl缩写；两行显示避免面积/分数挤在颜色名后面。
        labels = (f'{blob.color_id}:{blob.name}',
                  f'{int(blob.area_px)}px2 {blob.confidence:.2f}')
        for row, label in enumerate(labels):
            text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX,
                                         0.4, 1)[0][0]
            # 标签放在物料框的上方；太靠上或太靠右出画面时，夹回画面内。
            org = (max(0, min(x, canvas.shape[1] - text_width - 2)),
                   max(12, y - 22) + row * 15)
            # 黑色的显示色太暗，标签文字改用浅灰，否则在暗背景上看不见。
            text_color = (200, 200, 200) if blob.color_id == 5 else color
            draw_debug_label(canvas, label, org, text_color, 0.4)
    return canvas


def render_mask_preview(frame: np.ndarray, masks: dict) -> np.ndarray:
    """掩膜预览：命中像素平铺为该色显示色，其余压到 25% 亮度。

    frame：原 BGR 图；masks：make_all_color_masks 返回的 {color_id: mask}。
    返回：一张新的图（不改动 frame）——没被任何颜色命中的像素变暗，
    命中的像素直接涂成该颜色的显示色。用来一眼看出阈值选中了哪些
    像素。几种颜色的掩膜在同一个像素上都命中时，后处理的颜色会盖住
    先处理的。
    谁调用：run_image，以及 run_camera（按 m 切换显示时）。"""
    preview = (frame.astype(np.float32) * 0.25).astype(np.uint8)
    for color_id, mask in masks.items():
        preview[mask > 0] = COLOR_SPECS[color_id][1]
    return preview


# ---------------------------------------------------------------------------
# 独立调试入口（离线单图 / 实时摄像头）
#
# 下面四个函数只在把本文件当脚本直接运行时才会用到（见文件末尾的
# if __name__ == '__main__'）。主程序 import 本文件时不会执行它们。
# ---------------------------------------------------------------------------
def run_image(args):
    """离线模式：读一张图片，识别物料，把标注结果另存成一张图片。

    args：命令行参数（parse_args 的返回值），用到 args.config（阈值
    JSON 路径）、args.image（要识别的图片路径）、args.scale（处理缩放）。
    做的事：在终端打印每个物料的颜色、面积、置信度、质心、外接框，以及
    六色各找到几个；在当前工作目录写一张 material_color_result.png
    （以掩膜预览为底图，上面再画物料标注）。这张结果图没有去畸变。
    返回：0 成功；1 图片读不出来（终端会提示）。
    谁调用：main()，在命令行给了 --image 时。"""
    config = load_color_config(args.config)
    frame = cv2.imread(args.image)
    if frame is None:
        print(f'无法读取图片: {args.image}')
        return 1
    blobs = find_material_blobs(frame, config, processing_scale=args.scale)
    counts = {cid: 0 for cid in COLOR_SPECS}
    for blob in blobs:
        counts[blob.color_id] += 1
        print(f'  {blob.name:<10s} area={blob.area_px:7.0f}px² '
              f'conf={blob.confidence:.2f} center=({blob.center[0]:.0f},'
              f'{blob.center[1]:.0f}) bbox={blob.bbox}')
    print(f'共 {len(blobs)} 个色块: '
          + ' '.join(f'{COLOR_NAMES[cid]}={counts[cid]}'
                     for cid in COLOR_SPECS))
    # 结果图：掩膜预览当底图（没命中的像素压暗），再画出物料轮廓和标签。
    masks = make_all_color_masks(frame, config)
    canvas = render_mask_preview(frame, masks)
    annotate_blobs(canvas, blobs)
    cv2.imwrite('material_color_result.png', canvas)
    print('标注图已保存: material_color_result.png')
    return 0


def run_camera(args):
    """实时模式：打开摄像头，逐帧识别，并在窗口里显示。

    args：命令行参数，用到 args.device（相机设备节点）、args.calib
    （标定 yaml 路径，None 表示用 camera_base.DEFAULT_CALIB）、
    args.config（阈值 JSON 路径）、args.scale（处理缩放）。
    窗口按键：q 或 ESC 退出；m 切换掩膜预览；s 截图（存到当前工作
    目录，文件名 mat_snapshot_时间.png）。
    画面左上角三行字：帧率和耗时、六色各几个（R 红 Y 黄 B 蓝 G 绿
    K 黑 L 浅蓝）、按键提示。终端每 5 秒打一行 [MAT PERF] 统计。
    返回：没有返回值。
    注意：它和主程序、标定工具用的是同一台识别相机，同一时间只能有
    一个程序打开，所以要先停掉占着相机的程序。另外必须走正常退出
    路径（q 或 Ctrl+C），让 finally 里的 cam.close() 执行到——相机被
    强杀会卡死。
    谁调用：main()，在命令行没给 --image 时。"""
    # 相机模块延迟导入：库被主程序 import 时不引入采集依赖
    from camera_base import Camera, Undistorter, DEFAULT_CALIB
    # 相机按 640x480、30 帧/秒打开；去畸变器按相机实际生效的分辨率建立。
    cam = Camera(args.device, 640, 480, 30)
    und = Undistorter(args.calib or DEFAULT_CALIB, (cam.real_w, cam.real_h))
    config = load_color_config(args.config)
    print(f'[mat] 阈值配置: {args.config}')

    window = 'Material Color Detect'
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    print('[hint] q 退出，m 切换掩膜预览，s 截图')
    fps, last_t = 0.0, None
    total_ms = 0.0
    show_mask = False
    last_canvas = None
    stats_t, stats_count = None, 0
    try:
        while True:
            frame = cam.read()
            if frame is not None:
                t0 = cv2.getTickCount()
                undist = und.remap(frame)
                blobs = find_material_blobs(undist, config,
                                            processing_scale=args.scale)
                ms = (cv2.getTickCount() - t0) / cv2.getTickFrequency() * 1000
                # 耗时和帧率都做指数平滑（新值占 0.1、历史累计占 0.9），
                # 显示的数字不会逐帧乱跳。
                total_ms = 0.9 * total_ms + 0.1 * ms if last_t else ms
                now = time.monotonic()
                if last_t is not None:
                    dt = now - last_t
                    fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
                last_t = now

                # 平时显示去畸变后的原图；按 m 之后显示掩膜预览。两种都
                # 会再画上物料轮廓和标签。
                masks = make_all_color_masks(undist, config)
                canvas = render_mask_preview(undist, masks) if show_mask \
                    else undist.copy()
                annotate_blobs(canvas, blobs)
                counts = {cid: 0 for cid in COLOR_SPECS}
                for blob in blobs:
                    counts[blob.color_id] += 1
                hud1 = (f'FPS {fps:.1f} total {total_ms:.1f}ms '
                        f'blobs {len(blobs)}')
                hud2 = 'R%d Y%d B%d G%d K%d L%d' % tuple(
                    counts[cid] for cid in sorted(counts))
                hud3 = 'q quit  m mask-preview  s snapshot'
                # 三行字各画两遍：先粗的黑色描边，再细的黄字，任何底色上
                # 都看得清。
                for i, line in enumerate((hud1, hud2, hud3)):
                    y = 20 + i * 20
                    cv2.putText(canvas, line, (8, y),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3,
                                cv2.LINE_AA)
                    cv2.putText(canvas, line, (8, y),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                (0, 255, 255), 1, cv2.LINE_AA)
                last_canvas = canvas

                # 每 5 秒往终端打一行统计。
                stats_count += 1
                if stats_t is None:
                    stats_t = now
                elif now - stats_t >= 5.0:
                    print(f'[MAT PERF] fps={fps:.1f} ms={total_ms:.1f} '
                          + ' '.join(f'{COLOR_NAMES[cid]}={counts[cid]}'
                                     for cid in sorted(counts)))
                    stats_t, stats_count = now, 0

            if last_canvas is not None:
                cv2.imshow(window, last_canvas)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('m'):
                show_mask = not show_mask
                print(f'[hint] 掩膜预览 {"开启" if show_mask else "关闭"}')
            elif key == ord('s') and last_canvas is not None:
                name = time.strftime('mat_snapshot_%Y%m%d_%H%M%S.png')
                cv2.imwrite(name, last_canvas)
                print(f'[hint] 截图已保存: {name}')
    finally:
        cam.close()
        cv2.destroyAllWindows()


def parse_args():
    """本文件单独运行时的命令行参数（主程序不经过这里）。

    返回：argparse.Namespace。各参数：
        --image   离线测试的单张图。给了就走 run_image，不给走摄像头
        --config  阈值 JSON 路径，默认 DEFAULT_CONFIG
        --device  相机设备节点，默认 /dev/video0。注意：/dev/videoN 的
                  编号在相机重新插拔或重启后可能变化，打开的不是想要
                  的相机时，先用 ls -l /dev/v4l/by-id/ 查清当前编号，
                  再用 --device 指定
        --calib   相机标定 yaml，默认 None（run_camera 里再改用
                  camera_base.DEFAULT_CALIB）
        --scale   处理缩放，默认 1.0；0.5 可提速，实测慢时再用
    谁调用：main()。"""
    p = argparse.ArgumentParser(
        description='物料六色 HSV 阈值识别（cyqm 方案移植，640x480）')
    p.add_argument('--image', default=None, help='离线测试单张图')
    p.add_argument('--config', default=DEFAULT_CONFIG, help='阈值 JSON 路径')
    p.add_argument('--device', default='/dev/video0')
    p.add_argument('--calib', default=None,
                   help='相机标定 yaml（默认 camera_640x480.yaml）')
    p.add_argument('--scale', type=float, default=1.0,
                   help='处理缩放（0.5 可提速，实测慢时再用）')
    return p.parse_args()


def main():
    """本文件单独运行的入口：解析参数，转去离线模式或实时模式。

    返回：0 正常结束；1 配置出错或图片读不出来（终端会打印原因）。
    谁调用：文件末尾的 raise SystemExit(main())，也就是在命令行执行
    python3 material_color_detect.py 的时候。"""
    args = parse_args()
    # SIGTERM/SIGINT 转 SystemExit：保证 run_camera 的 finally 执行
    # cam.close()——被强杀时 UVC 相机会停在 streaming 状态导致僵死
    # （须重载 uvcvideo 驱动，与 ring_hough_standalone 同款保护）
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda s, f: sys.exit(0))
    try:
        if args.image:
            return run_image(args)
        run_camera(args)
        return 0
    except KeyboardInterrupt:
        print('\n已停止')
        return 0
    except ColorConfigError as error:
        print(f'错误：{error}')
        return 1


# 只有直接运行本文件（python3 material_color_detect.py）时才执行 main()；
# 被别的程序 import 时这个条件为假，不会打开摄像头。
if __name__ == '__main__':
    raise SystemExit(main())
