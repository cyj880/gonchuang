#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
camera_base.py —— 相机采集（Camera）和去畸变（Undistorter）两个公共类。

① 这个文件是干什么的
    给主程序和各个独立工具提供两个和识别算法无关的基础类：
      Camera       打开相机，在后台线程里不停读帧，外面随时能拿到“最新的一帧”；
                   连续读帧失败时释放设备，主程序可接管重连。
      Undistorter  去畸变：镜头拍出来的直线在画面边缘是弯的，这个类按标定参数
                   把画面“掰直”。标定表只算一次，每帧只做一次查表重采样
                   （remap，实测约 5 毫秒）；所有识别都建立在去畸变之后的画面上。

② 它在整个程序里的位置
    主程序 logistics_vision_main.py 的 FrameDispatcher 用 Camera 开两台相机，
    各模式的 worker 用 Undistorter 去畸变。独立工具（独立圆环脚本
    ring_hough_standalone.py、录像工具 record_video.py、颜色标定工具
    material_color_calib.py）也 import 它。

③ 数据怎么流
    输入：相机设备节点（例如 /dev/video0。实际由主程序按 USB ID 解析出来，
    不要在代码里写死编号）、分辨率、帧率。
    输出：Camera.read() 返回一帧 BGR 彩色图（OpenCV 的 numpy 数组，
    640x480x3，每个通道 0~255）；没有新帧返回 None。Undistorter.remap()
    返回同样大小的去畸变图。

④ 要调参看哪里
    - 分辨率、帧率：Camera 构造函数的参数（主程序里固定 640x480@30）。
    - 标定：换相机或改分辨率后要重新标定，把标定文件放到下面的
      DEFAULT_CALIB 路径；文件不存在或损坏时自动用文件里的内嵌标定。
    - 读帧失败多久重开：_read_loop() 里的 50（连续失败 50 次，约 1 秒）。
    - C100 相机实测的注意事项见下面“C100 实测要点”。

⑤ 相关文件
    logistics_vision_main.py（resolve_camera 按 USB ID 找相机节点）。

来源：从 ~/logistics_ws/ring_hough_standalone.py 原样提取的两个类，行为不变。

C100 实测要点（沿用 ring_hough_standalone 的结论）：
    - set 顺序必须 FOURCC → WIDTH → HEIGHT → FPS；
    - MJPG 640x480 只有 30fps 一档，请求其它格式/帧率会僵死固件（须物理重插）；
    - 被强杀后相机卡死且重开无效：
      sudo modprobe -r uvcvideo && sudo modprobe uvcvideo 重载驱动。

用法：
    from camera_base import Camera, Undistorter, DEFAULT_CALIB
    cam = Camera('/dev/video0', 640, 480, 30)
    und = Undistorter(DEFAULT_CALIB, (cam.real_w, cam.real_h))
    frame = cam.read()          # 无新帧返回 None
    undist = und.remap(frame)   # 尺寸与标定不符时原样跳过（警告一次）
"""

import os
import threading
import time

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# 内嵌兜底标定（与 ~/logistics_vision_data/calibration/camera_640x480.yaml
# 即 c100_v7 完全一致，yaml 读取失败时使用）
#
# K 是相机内参（3x3 矩阵）：对角线上的 314.24、313.08 是焦距 fx、fy（单位
#   像素），320.43、241.52 是主点 cx、cy（光心在画面里的位置，接近画面中心）。
# D 是畸变系数 (k1, k2, p1, p2, k3)：描述画面边缘“弯”的程度。
# ---------------------------------------------------------------------------
FALLBACK_K = np.array(
    [[314.240644445762463, 0.0, 320.43482606113088],
     [0.0, 313.07831940288361, 241.51945297353271],
     [0.0, 0.0, 1.0]], dtype=np.float64)
FALLBACK_D = np.array([0.090434649497838485, -0.12048307090013888,
                       -0.0014616467467961872, 9.6284293522321047e-05,
                       0.035588081010554162], dtype=np.float64)

# 标定文件的位置。重新标定后把 yaml 放到这里就自动生效（主程序 --calib 可改）
DEFAULT_CALIB = '/home/sunrise/logistics_vision_data/calibration/camera_640x480.yaml'


# ---------------------------------------------------------------------------
# 摄像头：V4L2 + MJPG + 640x480@30，后台线程只留最新帧
# ---------------------------------------------------------------------------
class Camera:
    """一台相机的采集器：后台线程不停读帧，只保留最新的一帧。

    用法：cam = Camera(设备节点, 宽, 高, 帧率)；之后随时 cam.read()。
    read() 是“取走”：一帧只能被取到一次，没有新帧返回 None。
    采集线程是 daemon 线程，程序退出时自动结束；想提前关掉用 close()。

    连续读帧失败 50 次后释放相机。独立工具默认重开原路径，主程序设置
    auto_reopen=False，由分发线程重新发现设备。

    构造后可以直接读的属性：real_w、real_h、real_fps、real_fourcc，是相机
    实际生效的分辨率、帧率、像素格式（相机不一定支持你请求的值）。"""

    def __init__(self, device, width, height, fps, *, auto_reopen=True,
                 validate_open=None):
        """device：设备节点路径（如 /dev/video0）；width、height：分辨率；
        fps：帧率。validate_open 在打开设备后、启动采集前校验设备路径。"""
        self._settings = (width, height, fps)
        self._auto_reopen = auto_reopen
        self._validate_open = validate_open
        self._open(device, *self._settings)
        self._lock = threading.Lock()
        self._frame = None            # 最新一帧和实际采集时间
        self._stop_evt = threading.Event()
        self._fail_count = 0
        self._released = False
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _open(self, device, width, height, fps):
        """打开相机并设置格式。

        set 的顺序不能变（FOURCC → WIDTH → HEIGHT → FPS），这是 C100 相机
        实测可行的顺序。设置完把“实际生效的值”回读出来存到 real_* 属性：
        相机不一定支持请求的格式，以回读的为准。"""
        self.device = device
        cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise RuntimeError(f'无法打开摄像头 {device}')
            fourcc = cv2.VideoWriter_fourcc(*'MJPG')
            cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            # 回读实际生效值（照搬 camera_capture_node.py 的做法）
            self.real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            self.real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            self.real_fps = cap.get(cv2.CAP_PROP_FPS)
            fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
            self.real_fourcc = ''.join(chr((fourcc_int >> (8 * i)) & 0xFF)
                                       for i in range(4))
            if self._validate_open is not None:
                self._validate_open(device)
        except Exception:
            cap.release()
            raise
        self.cap = cap
        print(f'[camera] {device} 实际生效: {self.real_w}x{self.real_h}@'
              f'{self.real_fps:.0f} fourcc={self.real_fourcc}')
        if (self.real_w, self.real_h) != (width, height):
            print(f'[camera][警告] 实际分辨率与请求的 {width}x{height} 不一致，'
                  f'请以实际分辨率重新标定！')

    def _read_loop(self):
        """采集最新帧，连续失败到 50 次时释放设备。"""
        # 读取、重开、最终释放都在采集线程中串行执行。
        try:
            while not self._stop_evt.is_set():
                try:
                    ok, frame = self.cap.read()
                except (cv2.error, OSError):
                    ok, frame = False, None
                if not ok or frame is None:
                    self._fail_count += 1
                    if self._fail_count >= 50:
                        with self._lock:
                            self._frame = None
                        if not self._auto_reopen:
                            print('[camera][警告] 连续读帧失败，交由分发线程重新识别设备')
                            return
                        print('[camera][警告] 连续读帧失败，尝试重新打开设备')
                        self.cap.release()
                        if self._stop_evt.wait(0.3):
                            return
                        try:
                            self._open(self.device, *self._settings)
                        except RuntimeError:
                            pass
                        self._fail_count = 0
                    self._stop_evt.wait(0.02)
                    continue
                self._fail_count = 0
                with self._lock:
                    # 存这一帧和它的采集时刻（纳秒）：后面判断“结果是不是过期
                    # 了”用的就是这个时刻
                    self._frame = frame, time.monotonic_ns()
        finally:
            self.cap.release()
            self._released = True

    def read_sample(self):
        """取走最新的一帧，返回 (帧, 采集时刻纳秒)；没有新帧返回 (None, 0)。"""
        with self._lock:
            sample, self._frame = self._frame, None
        return (None, 0) if sample is None else sample

    def read(self):
        """取走最新帧；无新帧返回 None。"""
        return self.read_sample()[0]

    @property
    def needs_reopen(self):
        """采集线程已退出，分发线程可以关闭本实例并重新发现设备。"""
        return not self._thread.is_alive()

    def close(self):
        """停掉采集线程并释放相机。返回是否真的释放成功（线程已结束且已关）。"""
        self._stop_evt.set()
        self._thread.join(timeout=0.2)
        return not self._thread.is_alive() and self._released


# ---------------------------------------------------------------------------
# 去畸变：预计算 map，每帧仅 remap
# ---------------------------------------------------------------------------
class Undistorter:
    """去畸变器：按标定参数把画面掰直。

    背景一句话：镜头（尤其是广角）拍出来的直线在画面边缘是弯的，这叫畸变。
    标定就是测出这台相机“弯”的规律，用两组数描述：
        K（相机内参，3x3 矩阵）：焦距 fx、fy（单位像素）和主点 cx、cy
            （光心在画面里的位置）。640x480 下 fx≈314、主点≈(320, 241)。
        D（畸变系数，5 个数）：(k1, k2, p1, p2, k3)，描述径向和切向的弯曲。
    它们的来源是标定文件（yaml，路径见 DEFAULT_CALIB），文件里要有
    camera_matrix 和 distortion_coefficients 两项；没有文件就用本文件里的
    内嵌数值（c100_v7 那次标定的结果）。

    速度：initUndistortRectifyMap 把“输出画面的每个像素该到原图的哪里去取”
    提前算成两张查找表（map_x、map_y），之后每帧只做一次 cv2.remap 查表
    重采样，实测约 5 毫秒。标定只算一次，不要每帧重算。

    用法：und = Undistorter(标定路径, (宽, 高))；frame = und.remap(frame)。
    帧的尺寸和标定尺寸不一样时用不了这张查找表，remap() 会原样返回并警告
    一次——所以改了相机分辨率就必须重新标定，否则等于没去畸变。"""

    def __init__(self, calib_path, size):
        """calib_path：标定 yaml 的路径；size：(宽, 高)，要和实际帧一致。"""
        K, D, source = self._load(calib_path)
        # 内嵌标定明确来自640x480；外部文件若未声明尺寸则不批准自动夹取。
        self.calibration_size = (640, 480) if source.startswith('内嵌') else None
        if self.calibration_size is None:
            fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
            try:
                self.calibration_size = (int(fs.getNode('image_width').real()),
                                         int(fs.getNode('image_height').real()))
            finally:
                fs.release()
        # alpha=0：把校正后没有有效像素的黑边裁掉（画面稍微放大一点），
        # 输出和输入同尺寸
        self.new_K, _ = cv2.getOptimalNewCameraMatrix(K, D, size, 0, size)
        # CV_16SC2：查找表用 16 位整数存，比浮点快；这一步只在构造时做一次
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            K, D, None, self.new_K, size, cv2.CV_16SC2)
        self.size = size
        self.source = source
        self._size_warned = False
        print(f'[undistort] 标定来源: {source}')
        print(f'[undistort] K={np.round(K, 2).tolist()} '
              f'D={np.round(D, 6).tolist()}')

    @staticmethod
    def _load(calib_path):
        """读标定文件，返回 (K, D, 来源说明)。文件不存在、读不出来、K 不是
        3x3，都回退到内嵌标定。"""
        if calib_path and os.path.isfile(calib_path):
            try:
                fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
                K = fs.getNode('camera_matrix').mat()
                D = fs.getNode('distortion_coefficients').mat()
                fs.release()
                if K is not None and D is not None and K.shape == (3, 3):
                    return K, D.ravel()[:5], calib_path
            except Exception as exc:            # yaml 损坏等，回退内嵌值
                print(f'[undistort][警告] 读取 {calib_path} 失败: {exc}')
        else:
            print(f'[undistort][警告] 标定文件不存在: {calib_path}，使用内嵌标定')
        return FALLBACK_K.copy(), FALLBACK_D.copy(), '内嵌兜底标定(c100_v7)'

    def remap(self, frame):
        """对一帧做去畸变（彩色图、灰度图都行），返回和输入同尺寸的新图。"""
        # 帧尺寸与标定尺寸不符时无法使用预计算 map，原样跳过（只警告一次）
        if (frame.shape[1], frame.shape[0]) != self.size:
            if not self._size_warned:
                self._size_warned = True
                print(f'[undistort][警告] 帧 {frame.shape[1]}x{frame.shape[0]} '
                      f'≠ 标定尺寸 {self.size[0]}x{self.size[1]}，跳过去畸变')
            return frame
        return cv2.remap(frame, self.map_x, self.map_y, cv2.INTER_LINEAR)
