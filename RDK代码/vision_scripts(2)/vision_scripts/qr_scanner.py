#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""qr_scanner.py —— qr 模式（串口模式号 0x06）专用扫码工作线程。

① 这个文件是干什么的
    在扫码相机的画面里找二维码、解出里面的文字，判断它是不是合法的
    “任务码”，再判定“这次算不算新扫到一次”。任务码就是二维码里存的
    内容：四组三位数用加号连起来，例如 156+123+516+231，每个数字只能是
    1~6。
    文件里只有两样东西：函数 parse_task_qr()（查任务码的写法）和类
    QrScanner（一个后台线程，接口和其它模式的工作线程 ModeWorker 对齐：
    start_mode/stop_mode/close/submit/lock/latest/latest_canvas/generation/
    last_error）。本文件不开相机、不碰串口，这两件事都在主程序里。

② 它在整个程序里的位置
    谁调用它（都在主程序 logistics_vision_main.py 里）：
      - ModeManager：进入 qr 模式时调 start_mode()，切走时调 stop_mode()
        ——随模式切换启停：进入 qr 模式开始扫码，切走立即停止并清缓存；
        程序退出时调 close()；
      - FrameDispatcher.run()：只把扫码相机的画面交给本模块的 submit()；
      - VisionPublisher._publish_qr()：读取首个确认的任务码，组帧发给 STM32；
      - display_frame()：取 latest_canvas 显示到窗口，取 latest 显示标题。
    它调用谁：只用 OpenCV（cv2）、numpy、正则表达式（re）和线程库
    （threading）；装了 pyzbar 就优先用 pyzbar 解码。
    相机为什么要由主程序切：扫码用 --qr-device 指定的相机（默认 cam2 =
    UNIQUESKY），识别模式用 --device（默认 cam1 = HJ，识别主相机）。两台
    相机共用一条 USB 2.0 总线，同时取流会因带宽不足失败，所以扫码/预览
    期间让识别相机暂停，退出后恢复。FrameDispatcher 开关两路相机，并只把
    扫码相机的画面交给本模块。

③ 数据怎么流
    输入：submit(frame, source_ns)。frame 是扫码相机的一帧彩色图，640x480，
    BGR 格式（OpenCV 的存法：每个像素按蓝、绿、红三个 0~255 的数）；
    source_ns 是这一帧的采集时刻，单位纳秒。
    处理：submit() 只把最新一帧放进“信箱”（self._frame）并画一张预览
    图；真正的解码在本类自己的线程 run() 里做，永远只解最新的一帧，
    不排队。
    输出（外面先拿 self.lock 再读）：
      - latest：字典，键 status / digits / text / generation。status 只有
        IDLE（没在扫码）、SCANNING（扫码中）、SENT（刚扫到一次）三种；
        digits 是 12 位数字串（如 '156123516231'），text 是码里的原文。
      - first_task：主程序启用单次扫码时保留首个确认码，直到进程退出。
      - scan_id：每发生一次“扫码事件”加一，用于记录和测试。
      - latest_canvas：叠好绿框和提示文字的预览图。
      - last_error / error_count：解码出错的记录。
    扫码语义：
      - 主程序启用 single_result，确认首码后只更新预览，等待结果发出；
      - 独立使用时可以继续扫码。同一个码一直摆在画面里只算一次，
        另一个码或离开画面超过 RELOCK_GAP_S（1s）的同一码算新的一次；
      - 画面上用绿框标出二维码位置（检测到后 0.6s 内保持，避免闪烁）。
    为什么解码和预览要分开——性能（2026-11-25 本机实测）：
    cv2.QRCodeDetector.detectAndDecode 在 640x480 上约 150 ms/帧，“灰度 +
    CLAHE + 2 倍放大”的补救路径约 1000 ms（CLAHE 是一种分块增强对比度
    的算法，见 _decode_zoom）。所以这里做了两件事：
      1. 取流/预览与本线程上的解码分离，预览始终按相机帧率走，不会因为
         解码慢而卡住窗口；
      2. 放大补救默认关闭（--qr-zoom 才开），且最多每 3 秒一次。
    装了 pyzbar（sudo apt install python3-pyzbar libzbar0）会自动优先
    使用，解码约 10~20 ms；没装则退回 OpenCV，功能不受影响。

④ 要调参看哪里
    命令行参数（在主程序 parse_args() 里定义）：
      --qr-confirm N   同一个码连续解出 N 次才算一次扫码，默认 1（解出
                       即算）。调大不容易误发，但扫到后要多等几次解码。
      --qr-zoom        打开放大 2 倍的补救检测，默认关；本机约 1 秒一次。
      --qr-device      扫码相机，默认 cam2。
      --qr-repeat N    同一个任务码额外重发 N 次，默认 0（主程序里用）。
    本文件的常量（名字带 _S 的单位是秒）：
      TASK_QR              任务码的正则表达式，改“什么算合法任务码”看这里。
      RELOCK_GAP_S         同一个码离开画面多久再出现算新的一次，默认 1.0。
      BOX_HOLD_S           绿框在画面上保持的时间，默认 0.6。
      ZOOM_MIN_INTERVAL_S  两次放大补救的最小间隔，默认 3.0。

⑤ 相关文件
    logistics_vision_main.py：FrameDispatcher（送帧）、ModeManager（启停）、
        VisionPublisher._publish_qr（发 0x19）、encode_task_qr（用同一个
        TASK_QR 再校验一遍并编码成串口帧）。
    mode_worker.py：其它模式工作线程的基类，本类的接口和它对齐。
    camera_base.py：Camera（取帧）。
    tools/test_qr_scanner.py、tools/verify_protocol_modes.py：离线自检，
        用 feed_text() 直接喂文字来测扫码事件的判定。
    交接文档 §5（0x19 帧格式）、§6（常用命令）。
"""

import re
import threading
import time

import cv2
import numpy as np

# 任务码就是二维码里存的内容。按规则（见交接文档 §7）它是四组三位数：
# 第一批颜色顺序、第一批放置环号、第二批颜色顺序、第二批放置环号；本
# 文件只查写法，不查每一组的含义。
# 下面的正则表达式（一种描述“文字长什么样”的式子）只认两种写法：
#   [1-6]{12}                         12 位连写，如 156123516231
#   [1-6]{3}(?:\s*\+\s*[1-6]{3}){3}   一组三位数，后面再跟三组“+ 三位数”；
#                                     加号两边可以有空白，也可以没有
# 写法里的 (?: …) 表示这组括号只用来分组。合不合法由 parse_task_qr 用
# fullmatch（整段匹配）来判，所以混在网址或别的内容里的数字不算。
# 任务码：四组三位，每组只允许 1~6；两种写法——带加号（允许空白）或 12 位连写
TASK_QR = re.compile(r'(?:[1-6]{12}|[1-6]{3}(?:\s*\+\s*[1-6]{3}){3})')
# 下面三个常量的单位都是秒（名字结尾的 _S 就是“秒”）。
# ZOOM_MIN_INTERVAL_S：放大补救一次约 1 秒（见模块文档字符串），解码
#   线程被它占住期间不能解新帧，所以即使开了 --qr-zoom，也限制最多 3 秒
#   做一次。调小 → 小码更容易被补救解出，但正常解码被拖慢。
# RELOCK_GAP_S：调小 → 同一个码更快被算成“新的一次”而重发；调大 → 要
#   离开画面更久才算新的一次。
# BOX_HOLD_S：调大 → 绿框更稳定，但码已经拿走后框还会多留一会儿。
ZOOM_MIN_INTERVAL_S = 3.0      # 放大补救最小间隔（仅 --qr-zoom 打开时）
RELOCK_GAP_S = 1.0             # 同码离开画面超过这么久再出现 = 新的一次扫码
BOX_HOLD_S = 0.6               # 检测框保持时间（帧率 30fps 但解码只有 ~6Hz）

# 可选依赖 pyzbar（条码/二维码识别库 zbar 的 Python 封装）。装了，_pyzbar
# 就有值，decode() 走它；没装时 import 会抛异常，这里接住并记成 None，
# decode() 就退回 OpenCV。
try:                            # 可选加速：pyzbar 解码比 OpenCV 快一个量级
    from pyzbar import pyzbar as _pyzbar
except Exception:               # noqa: BLE001 没装就退回 OpenCV
    _pyzbar = None


def parse_task_qr(text):
    """合法则返回 12 位数字串（如 '156123516231'），否则 None。

    整段匹配：不从 URL/混杂内容里抠数字，也不接受含 0、7~9 或缺段/多段的码。
    两种合法写法：带加号（156+123+516+231，加号两边允许空白）或 12 位连写
    （156123516231）；返回的都是去掉加号和空白之后的 12 位数字串。

    参数：text —— 二维码解出来的文字（str）。首尾空白会先去掉；None 或
        空串直接判不合法。
    返回：12 位数字串（str），或者 None。
    谁调用：本文件 QrScanner._consider()；主程序 encode_task_qr() 用同一个
        正则 TASK_QR 自己再校验一遍；tools/test_qr_scanner.py 直接调它自检。
    """
    if not text:
        return None
    text = text.strip()
    if TASK_QR.fullmatch(text) is None:
        return None
    return ''.join(re.findall(r'[1-6]', text))


class QrScanner(threading.Thread):
    """异步解码最新扫码帧；相机由 FrameDispatcher 独占切换。

    它是一个后台线程（threading.Thread 的子类）。线程只做一件事：等信箱
    里有帧，取走最新的一帧解码，把结果登记到 self.latest。相机什么时候
    开、什么时候关都在主程序的 FrameDispatcher 里，本类不参与。
    线程是 daemon 线程：主程序退出时它跟着结束，不会拖住退出。

    外面会调到的方法（和其它模式的 ModeWorker 同名同义）：
        start_mode(**options)  进入 qr 模式：代次加一、清状态、开始收帧。
        stop_mode()            退出 qr 模式：代次再加一、清状态、不再收帧。
        submit(frame, ns)      FrameDispatcher 每来一帧调一次。
        close()                程序退出时关线程。
        feed_text(text, now)   不用相机，直接喂一段文字，自测用。
    外面会来读的属性（读之前先拿 self.lock）：
        latest          结果字典：status / digits / text / generation。
        scan_id         扫码事件计数，发送线程按它认出“新的一次”。
        latest_canvas   预览图（最新一帧 + 绿框 + 提示文字）。
        last_error      最近一次解码出错的信息，'' 表示没有。
    三个容易混的计数：
        generation（代次）  哪一回会话。每次 start_mode / stop_mode 加一，
                        上一回会话留下的帧和结果，代次对不上就丢弃；
        scan_id             第几次扫码事件，只增不减，发送线程用它去重；
        _hits               当前这个码已经连续解出几次，用来实现 --qr-confirm。

    谁创建它：主程序 main() 里 QrScanner(confirm=args.qr_confirm,
    zoom=args.qr_zoom)，随后马上 start() 起线程。线程起来后一直在跑，
    进入/退出 qr 模式只改状态，不重启线程。"""

    def __init__(self, confirm=1, zoom=False, *, single_result=False):
        """建一个扫码线程（只建对象和属性；线程要另外调 start() 才启动）。

        参数：confirm —— 同一个码要连续解出几次才算一次扫码，对应命令行
                  --qr-confirm，默认 1（解出即算）；小于 1 按 1 算。
              zoom —— 是否打开“放大 2 倍”补救检测，对应 --qr-zoom，
                  默认关。
        谁调用：主程序 main()；离线自检脚本也可以只建对象、不起线程，
        用 feed_text() 测扫码事件的判定。"""
        super().__init__(daemon=True, name='qr-decode')
        # ---- 构造参数 ----
        # confirm：同一个码连续解出几次才算一次扫码（--qr-confirm），最小 1。
        # zoom：是否打开放大补救（--qr-zoom）。
        self.confirm = max(1, int(confirm))
        self.zoom = bool(zoom)
        self._single_result = single_result
        self._first_task = None
        # ---- 对外的结果和状态（外面读之前先拿 self.lock）----
        # lock 是线程锁：同一时刻只让一个线程进到持锁的那段代码里，免得
        # 一个线程写到一半被另一个读走。
        self.lock = threading.Lock()
        # generation 是代次：每次 start_mode / stop_mode 加一，用来识别
        # “这是不是同一回会话”。
        self.generation = 0
        self.scan_id = 0              # 每发生一次“扫码事件” +1（发送侧按它去重）
        # latest 是对外的结果，generation 一项记的是它是哪一回会话的结果。
        self.latest = {'status': 'IDLE', 'digits': '', 'text': '',
                       'generation': 0}
        # latest_canvas 是预览图；last_error / error_count 记录解码出错。
        self.latest_canvas = None
        self.last_error = ''
        self.error_count = 0
        # ---- 解码工具 ----
        # backend 只是记录现在用的是哪个解码库（'pyzbar' 或 'opencv'）。
        # _detector 是 OpenCV 的二维码检测器；_clahe 只给放大补救用。
        self.backend = 'pyzbar' if _pyzbar is not None else 'opencv'
        self._detector = cv2.QRCodeDetector()
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        # ---- 会话内部状态（名字以 _ 开头，外面不要直接改）----
        # _active：现在是不是在 qr 模式里；只有 True 时才收帧、解码。
        # _result_text：最近一次扫码事件的原文。
        # _candidate / _hits：正在连续确认的那个码，和它已经连续解出的次数。
        self._active = False
        self._result_text = ''
        self._candidate = ''
        self._hits = 0
        self._last_digits = ''         # 上一次扫码事件的任务码
        self._seen_t = 0.0             # 上一次在画面里看到它的时刻
        self._frame = None             # 最新帧（取流线程写，解码线程只读）
        self._points = None            # 最近一次检测到的四边形（画框用）
        # _points_t：最近一次检测到二维码的时刻（秒），配合 BOX_HOLD_S 用。
        self._points_t = 0.0
        # ---- 计时和统计 ----
        # _last_zoom_t：上一次做放大补救的时刻（秒）；_decode_ms、_decodes
        # 是最近一次解码的耗时（毫秒）和累计解码次数，只是统计用，主程序
        # 不读它们。
        self._last_zoom_t = 0.0
        self._decode_ms = 0.0
        self._decodes = 0
        # ---- 线程同步 ----
        # Event（事件）是线程间的一个开关：一个线程 set() 把它打开，另一个
        # 在 wait() 上等的线程就被放行。_stop_evt 打开 = 该退出了；
        # _frame_ready 打开 = 信箱里有新帧了。
        # _mode_since_ns：进入 qr 模式的时刻（纳秒），比它早采到的帧不要。
        # _closed：close() 调过之后为 True，不再收帧。
        self._stop_evt = threading.Event()
        self._frame_ready = threading.Event()
        self._mode_since_ns = 0
        self._closed = False

    # ---- ModeWorker 兼容接口 ----
    def start_mode(self, **options):
        """进入 qr 模式：代次加一，把上一回的状态清干净，开始收帧解码。

        options 这个形参只是为了和其它模式的 start_mode(**options) 接口
        一致，本类不使用它。
        做了什么：记下进入时刻 _mode_since_ns（比它早采到的帧一律不要）；
        latest 置为 SCANNING；候选码、连续计数、绿框、结果全部清空。
        谁调用：主程序 ModeManager._activate()——收到串口 0x10 模式 06、
        在窗口按 6 或 s 进入扫码、或上电初始模式就是 qr 时，最终都走到
        这里。"""
        with self.lock:
            self.generation += 1
            self._mode_since_ns = time.monotonic_ns()
            self._frame = None
            self._active = True
            self._result_text = ''
            self._candidate = ''
            self._hits = 0
            self._last_digits = ''
            self._seen_t = 0.0
            self._points = None
            self._points_t = 0.0
            self.latest = {'status': 'SCANNING', 'digits': '', 'text': '',
                           'generation': self.generation}
            self.latest_canvas = None
            self.last_error = ''
        print('[qr] 进入扫码模式')

    def stop_mode(self):
        """退出 qr 模式：代次再加一、清空状态，latest 置回 IDLE。

        之后再 submit() 只画预览、不解码；信箱里留着的帧被丢掉；正在
        解码的那一帧因为代次对不上，结果也不会被采用。
        谁调用：主程序 ModeManager.request_mode() 切到别的模式时；本类
        close() 的第一步也调它。"""
        with self.lock:
            self.generation += 1
            self._frame = None
            self._active = False
            self._result_text = ''
            self._candidate = ''
            self._hits = 0
            self._last_digits = ''
            self._seen_t = 0.0
            self._points = None
            self._points_t = 0.0
            self.latest = {'status': 'IDLE', 'digits': '', 'text': '',
                           'generation': self.generation}
            self.latest_canvas = None
        print('[qr] 退出扫码模式，缓存已清')

    def submit(self, frame, source_ns):
        """只接收扫码相机的帧；预览可以出画面，但不解码。

        做两件事：把这一帧放进信箱等解码线程来取；画一张预览图。
        参数：frame —— 扫码相机的一帧彩色图（BGR，640x480）；
              source_ns —— 这一帧的采集时刻，纳秒。
        返回：无。
        谁调用：主程序 FrameDispatcher.run()，相机每出一帧调一次（约
        30 帧/秒），在 FrameDispatcher 线程里执行——所以这里不能做慢的
        事情，解码放在本类自己的线程里。
        什么时候才放进信箱：正在 qr 模式中（_active 为 True），而且这一帧
        是进入模式之后采的（source_ns 大于 _mode_since_ns）。否则只画预览。
        按 j 键预览扫码相机但不扫码时，走的就是“只画预览”这条路。
        信箱里永远只有最新一帧：上一帧还没被解走就被新帧覆盖，所以解码
        慢了不会积压。"""
        with self.lock:
            if (self._active and not self._closed and source_ns > self._mode_since_ns
                    and self._first_task is None):
                self._frame = frame
                self._frame_ready.set()
        # 不管在不在 qr 模式，都画一张预览图（按 j 预览时靠它出画面）。
        self._draw(frame)

    def close(self):
        """程序退出时调用：先按“退出模式”处理，再叫醒解码线程并等它结束。

        最多等 2 秒（join 的超时时间）；线程是 daemon 线程，等不到也不
        影响主程序退出。
        谁调用：主程序 main() 退出时的收尾（对每个模式的工作线程都调一次）。"""
        self.stop_mode()
        self._closed = True
        self._stop_evt.set()
        self._frame_ready.set()
        if self.is_alive():
            self.join(timeout=2.0)

    # ---- 识别 ----
    def decode(self, frame):
        """解码，返回 (text, points)；points 为 Nx2 浮点数组或 None。

        参数：frame —— 一帧彩色图（BGR）。
        返回：text —— 码里的文字（str），没解到就是 ''；
              points —— 二维码四个角点在画面里的像素坐标 (x, y)，N 是角点
              数（二维码是 4），没检测到就是 None。
        装了 pyzbar 走 _decode_pyzbar()，否则走 OpenCV 的 QRCodeDetector。
        OpenCV 这条路会把结果里混进来的空字符和首尾空白去掉。
        谁调用：本类 run() 每帧一次；tools/test_qr_scanner.py 也直接调。"""
        if _pyzbar is not None:
            return self._decode_pyzbar(frame)
        text, points, _ = self._detector.detectAndDecode(frame)
        text = text.strip('\x00').strip() if text else ''
        return text, points

    def _decode_pyzbar(self, frame):
        """用 pyzbar 解码：返回第一个有内容的二维码的 (text, points)。

        zbar 这条路先把图转成灰度图（每个像素一个亮度值，而不是 BGR 三个
        值）再交给它；只找二维码这一种码（symbols 限定 QRCODE）。解出的
        字节按 UTF-8 转成文字并去掉首尾空白；角点从 polygon（多边形）取，
        整理成 (1, N, 2) 的数组，即 N 个点的 (x, y)，二维码的 N 是 4。
        zbar 抛异常时按“没扫到”处理，返回 ('', None)，不让解码线程退出。
        参数：frame —— 一帧彩色图（BGR）或灰度图。
        谁调用：decode()，仅在装了 pyzbar 时。"""
        gray = frame if frame.ndim == 2 else cv2.cvtColor(
            frame, cv2.COLOR_BGR2GRAY)
        try:
            found = _pyzbar.decode(gray, symbols=[_pyzbar.ZBarSymbol.QRCODE])
        except Exception:            # noqa: BLE001 zbar 抛错按“没扫到”处理
            return '', None
        for sym in found:
            text = sym.data.decode('utf-8', 'ignore').strip()
            if not text:
                continue
            pts = np.array([[p.x, p.y] for p in sym.polygon], np.float32)
            return text, pts.reshape(1, -1, 2)
        return '', None

    def _decode_zoom(self, frame):
        """补救检测：灰度 + CLAHE + 2 倍放大，坐标除回原尺度。

        用在普通解码没结果、而且 --qr-zoom 打开的时候。思路：码太小、太暗
        或对比度不够时，先把图变清楚、变大，再交给 OpenCV 解。
        步骤：① 转灰度；② CLAHE（限制对比度自适应直方图均衡：把图分成
        小块分别增强对比度，同时限制增强幅度以免放大噪声），参数在
        __init__ 里（clipLimit=2.0，8x8 小块）；③ 双线性插值放大 2 倍
        （INTER_LINEAR：新像素由周围四个原像素按距离加权算出）；④ 解码后
        把角点坐标除以 2，换算回原图的像素坐标。
        代价：本机一次约 1 秒（见模块文档字符串），所以默认关闭，开了也
        最多每 ZOOM_MIN_INTERVAL_S 秒一次。
        参数：frame —— 一帧彩色图（BGR）。返回值和 decode() 相同。
        谁调用：run()。"""
        gray = self._clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        big = cv2.resize(gray, None, fx=2.0, fy=2.0,
                         interpolation=cv2.INTER_LINEAR)
        text, points, _ = self._detector.detectAndDecode(big)
        text = text.strip('\x00').strip() if text else ''
        if text and points is not None:
            pts = np.asarray(points, dtype=np.float32).reshape(-1, 2) / 2.0
            points = pts.reshape(1, -1, 2)
        return text, points

    def feed_text(self, text, now=None):
        """自测入口：走与线程完全相同的校验/事件判定路径。

        参数：text —— 一段文字，当作“从画面里解出来的码”；
              now —— 这一次的时刻（秒，time.monotonic() 的读数），不传就
              用当前时刻。自测时传固定的数，就能不等真实时间地测“离开
              画面超过 1 秒算新的一次”。
        返回：True 表示算一次新的扫码事件，False 表示不算。
        谁调用：tools/test_qr_scanner.py 和 tools/verify_protocol_modes.py；
        正常运行时没人调（线程走的是 run() → _consider）。"""
        return self._consider(text, now=now)

    @property
    def first_task(self):
        """单次扫码模式确认的首码，保留到进程结束。"""
        with self.lock:
            return self._first_task

    def _consider(self, text, now=None, generation=None):
        """登记一次扫码事件；同一个码不离画面不重复算，返回是否新的一次。

        判定规则（2026-11-25 用户确认“扫码一次发一次”）：
            - 与上一次的码不同 → 新事件；
            - 同一个码，上一次看到它已超过 RELOCK_GAP_S（说明中间离开过）
              → 新事件；
            - 否则（一直摆在画面里）→ 不重复算。

        参数：text —— 这一帧解出来的文字；now —— 这一次的时刻（秒），
            同 feed_text()；generation —— 调用方记下的代次，和当前代次不
            一致（说明中途切换过模式）就不算。
        返回：True = 新的一次扫码事件（此时 scan_id 加一、latest 写成
            SENT）；False = 不算。
        谁调用：run()（每帧解出文字后）、feed_text()（自测）。
        """
        if not text:
            return False
        # 空文字、或者不是合法任务码：直接不算，也不动下面的连续计数（所以
        # 中间夹着没解出来的帧，不会打断“连续 N 次”的计数）。
        digits = parse_task_qr(text)
        if digits is None:
            return False
        now = time.monotonic() if now is None else now
        with self.lock:
            # 不在 qr 模式、或解码中途切换过模式（代次变了）：不算。
            if not self._active or (generation is not None and generation != self.generation):
                return False
            if self._first_task is not None:
                return False
            # 连续计数：和上一个合法码相同就加一，换码就从 1 重新数；没凑够
            # confirm 次先不算。
            if digits == self._candidate:
                self._hits += 1
            else:
                self._candidate, self._hits = digits, 1
            if self._hits < self.confirm:
                return False
            # 是不是新的一次，按文档字符串里的规则判断。_seen_t 只在确认
            # 扫到时才更新，所以同一个码只要一直被解出来，间隔就一直很小，
            # 不会被重复算成新的一次。
            fresh = (digits != self._last_digits or
                     now - self._seen_t > RELOCK_GAP_S)
            self._last_digits = digits
            self._seen_t = now
            if not fresh:
                return False
            self._result_text = text.strip()
            if self._single_result:
                self._first_task = digits
            self.scan_id += 1
            self.latest = {'status': 'SENT', 'digits': digits,
                           'text': self._result_text,
                           'generation': self.generation}
        # 走到这里就是确认“新扫到一次”。终端里会看到这一行打印。
        print(f'[qr] 扫到任务码: {digits}（原文 {self._result_text!r}）')
        return True

    def run(self):
        """只解码最新帧，并在提交前确认会话没有切换。

        这是线程主体，外面调 start() 之后由新线程反复执行，直到 close()。
        每一轮：等信箱有帧 → 取走最新的一帧并记下当时的代次 → 解码 →
        （没结果且开了 --qr-zoom）补救检测 → 代次没变才登记结果。
        参数：无（数据从 self._frame 取）。返回：无（线程主体不返回）。
        谁调用：threading.Thread 的启动机制，新线程一开始就调它。"""
        while not self._stop_evt.is_set():
            # 等到 submit() 放入新帧（_frame_ready 被 set()）才往下走；
            # close() 会把 _stop_evt 和 _frame_ready 都打开，把这里叫醒。
            self._frame_ready.wait()
            if self._stop_evt.is_set():
                break
            with self.lock:
                # 一次只取一帧，并记下取帧时的代次；把开关关掉，下次有新帧
                # 时 submit() 会再打开。
                self._frame_ready.clear()
                frame, self._frame = self._frame, None
                generation = self.generation
            if frame is None:
                continue
            # t0 是计时起点（秒）。下面解码；没解到文字、开了 --qr-zoom、
            # 且距上次补救满 ZOOM_MIN_INTERVAL_S 秒，才做一次放大补救。
            t0 = time.perf_counter()
            try:
                text, points = self.decode(frame)
                if not text and self.zoom and t0 - self._last_zoom_t >= ZOOM_MIN_INTERVAL_S:
                    self._last_zoom_t = t0
                    text, points = self._decode_zoom(frame)
            # 解码出错只记一笔（错误数加一；错误信息和上次不同才打印），
            # 线程不退出；解码期间切换过模式（代次变了）就不记。
            except (cv2.error, UnicodeError) as exc:
                with self.lock:
                    if self._active and generation == self.generation:
                        self.error_count += 1
                        if self.last_error != str(exc):
                            print(f'[qr][警告] 本帧解码失败: {exc}')
                        self.last_error = str(exc)
                continue
            # 解码没有抛异常：先记一下耗时，再登记绿框的位置和时刻。如果
            # 解码期间切换过模式（代次对不上，或者已经不在 qr 模式），这
            # 一帧的结果就丢弃。
            self._decode_ms = (time.perf_counter() - t0) * 1000.0
            self._decodes += 1
            with self.lock:
                if not self._active or generation != self.generation:
                    continue
                self.last_error = ''
                self._points = points
                if points is not None:
                    self._points_t = time.monotonic()
            # 解出了文字才去判定“算不算新扫到一次”（里面会再校验是不是
            # 合法任务码）。
            if text:
                self._consider(text, generation=generation)

    def _draw(self, frame):
        """画预览：二维码位置画绿框（保持 0.6s，避免 6Hz 解码导致闪烁）。

        在 frame 的副本上画，不动原图。画的东西：
          ① 绿色四边形框住二维码，框上方写最近一次扫到的 12 位数字（还
             没扫到就写 QR）；
          ② 左上角的提示文字：不在 qr 模式（按 j 预览）时写
             PREVIEW SCAN CAM (j: back)；
          ③ 画好的图存进 latest_canvas，给主程序的窗口显示。
        为什么框要“保持”：用 OpenCV 解码时每秒只解得完约 6 次，而预览
        每秒 30 帧；不保持的话绿框会一闪一闪。最后一次检测到二维码之后
        的 BOX_HOLD_S（0.6 秒）内继续画。
        参数：frame —— 刚 submit() 进来的那一帧。返回：无。
        谁调用：submit()，每帧一次，在 FrameDispatcher 线程里执行。"""
        # copy()：在副本上画，原图留给解码线程用。now 是当前时刻（秒）。
        canvas = frame.copy()
        now = time.monotonic()
        # 拿锁读状态。box 是最近 BOX_HOLD_S 秒内检测到的四边形；超时了就是
        # None，不画框。
        with self.lock:
            status = self.latest.get('status', '')
            digits = self.latest.get('digits', '')
            active = self._active
            box = self._points if now - self._points_t < BOX_HOLD_S else None
        # 要画框：把四个角点连成闭合的绿色四边形。pts 是角点坐标，转成整数
        # （画图函数要整数像素）；polylines 的 True 表示首尾相连（闭合），
        # 线宽 3 像素。颜色是 BGR 顺序（蓝、绿、红各 0~255），(0, 255, 0)
        # 是纯绿。
        if box is not None:
            pts = np.asarray(box, dtype=np.int32).reshape(-1, 2)
            cv2.polylines(canvas, [pts], True, (0, 255, 0), 3)
            # (x, y) 是框左上角的坐标。文字画两遍：先粗的黑色（线宽 3）、
            # 再细的绿色（线宽 1），等于给字加了一圈黑边，亮背景、暗背景上
            # 都看得清。位置在框上方 8 像素，且离画面顶部至少 18 像素（再高
            # 字会被截掉）。
            x, y = int(pts[:, 0].min()), int(pts[:, 1].min())
            cv2.putText(canvas, digits or 'QR', (x, max(18, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3,
                        cv2.LINE_AA)
            cv2.putText(canvas, digits or 'QR', (x, max(18, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1,
                        cv2.LINE_AA)
        # 提示文字：不在 qr 模式（按 j 预览）时写 PREVIEW SCAN CAM (j: back)，
        # 浅灰色；status 为 'NO CAMERA' 时写 QR: no camera，红色——这个状态
        # 值目前本文件和主程序都没有地方写入，这个分支现在走不到。扫描中
        # 不画，标题 MODE=qr SCANNING / SENT 由主程序 display_frame() 统一
        # 画，免得重叠。
        if not active:
            line, color = 'PREVIEW SCAN CAM  (j: back)', (220, 220, 220)
        elif status == 'NO CAMERA':
            line, color = 'QR: no camera', (0, 0, 255)
        else:
            line = None                # 扫描中：标题由主窗口统一画，避免重叠
        # 同样是黑边加彩色字，画在左上角 (8, 24)。
        if line:
            cv2.putText(canvas, line, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, line, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        color, 1, cv2.LINE_AA)
        # 存进 latest_canvas：这里拿锁写，读的一方（主程序 display_frame）
        # 也拿锁读。
        with self.lock:
            self.latest_canvas = canvas
