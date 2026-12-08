#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mode_worker.py —— 各种模式的工作线程基类（ModeWorker）。

① 这个文件是干什么的
    每种识别模式（圆环、码垛、转盘、物料……）都有自己的工作线程，它们都继承
    这里唯一的类 ModeWorker。基类不管具体的识别算法，只负责三件所有模式都
    一样的事：
      - 最新帧信箱：相机线程把最新一帧放进信箱就返回，不等处理；信箱里永远
        只有一帧，处理不过来时旧帧直接被新帧覆盖（不排队，延迟不会越积越多）；
      - 会话隔离（generation，下面叫“代次”）：每次进入或退出这个模式，代次
        加一。上一回留在信箱里的帧、算到一半的结果，代次对不上就丢掉，不会
        漏进新会话；
      - 线程内复位：每次刚进入模式，在工作线程里调一次 _reset_state()，把
        跟踪器、滤波器这类“有记忆”的状态清零。

② 它在整个程序里的位置
    主程序 logistics_vision_main.py 里每种模式的 worker 都是它的子类。帧由
    主程序里的 FrameDispatcher 调 submit() 送进来；结果用 _publish() 交出去，
    显示线程和发送线程再各自来取。

③ 数据怎么流
    输入：submit(frame, source_ns) 的一帧图像和它的采集时间戳（纳秒）。
    输出：子类在 _process() 里通过 _publish(**输出) 写到自己的属性上
    （比如 latest_sites、latest_canvas），外面拿着 self.lock 读。

④ 要调参看哪里
    这个文件没有需要调的参数。想改“处理不过来时怎么办”“切换模式时旧结果
    怎么丢”，看 submit() 和 _publish()。

⑤ 相关文件
    logistics_vision_main.py（FrameDispatcher、各模式的 worker、显示和发送）。
    新加一种模式的步骤见工程根目录的《视觉代码指南.md》。
"""

import threading


class ModeWorker:
    """一种模式的工作线程。子类必须实现下面三个方法，基类的线程会来调它们。

    子类要实现的三个方法：
        _reset_state(**options)
            进入模式后、处理第一帧之前调一次（在工作线程里），用来新建
            跟踪器、清滤波器状态。options 是 start_mode() 传进来的参数。
        _process(frame, source_ns, generation)
            处理一帧。算完用 self._publish(generation, ...) 把结果交出去。
        _clear_output()
            把输出清空（切模式、出错时都会调）。先调
            super()._clear_output()，再清子类自己的字段。

    外面会用到的方法：
        start_mode(**options)   进入这个模式：代次加一、清输出、开始收帧。
        stop_mode()             退出这个模式：代次再加一、清输出、不再收帧。
        submit(frame, ns)       相机线程投一帧（只有激活时才收）。
        close()                 程序退出时关掉线程。

    读结果要拿着 self.lock：输出属性只在持锁时写，读的时候也要持锁，避免
    读到写了一半的结果。"""

    def __init__(self, name):
        """name 是线程名，出错日志的前缀也用它（例如 ring-worker）。"""
        self.name = name
        self._cond = threading.Condition()
        self.lock = threading.Lock()
        self._pending = None
        self._active = False
        self._closed = False
        self._options = {}
        self.generation = 0
        self.latest_canvas = None
        self.latest_source_ns = 0
        self.error_count = 0
        self.last_error = ''

    def _start_worker(self):
        """起后台线程。子类的 __init__ 最后一步调它（先把自己的字段都建好）。"""
        # 子类全部字段初始化完成后再起线程。
        self._thread = threading.Thread(target=self._run, name=self.name,
                                        daemon=True)
        self._thread.start()

    def start_mode(self, **options):
        """进入模式。代次加一，旧会话的结果从此一律作废；options 会原样传给
        下一次 _reset_state()。"""
        with self._cond:
            self.generation += 1
            self._active = True
            self._options = dict(options)
            self._pending = None
            with self.lock:
                self._clear_output()
                self.last_error = ''

    def stop_mode(self):
        """退出模式。代次再加一、信箱清空；之后 _publish 一律拒收，直到下次
        start_mode()。"""
        with self._cond:
            self.generation += 1
            self._active = False
            self._pending = None
            with self.lock:
                self._clear_output()

    def submit(self, frame, source_ns):
        """投一帧。信箱里只留最新的一帧：上一帧还没处理就被这一帧覆盖，所以
        处理慢了不会越积越多，只会降低处理帧率。"""
        with self._cond:
            if self._active and not self._closed:
                self._pending = (self.generation, self._options,
                                 source_ns, frame)
                self._cond.notify()

    def _clear_output(self):
        """调用方持有输出锁；只清输出，不触碰算法状态（算法状态由
        _reset_state() 在工作线程里清）。"""
        self.latest_canvas = None
        self.latest_source_ns = 0

    def _publish(self, generation, **output):
        """交出一次处理结果：每个 key=value 都会变成 worker 的同名属性。
        代次和当前不一致、或模式已退出，就什么都不写——这是会话隔离的落点，
        上一回算到一半的结果不会漏进新会话。返回是否真的写入了。"""
        # 与 start/stop 使用相同锁序，校验与提交不可被切换打断。
        with self._cond:
            if (not self._active or self._closed or
                    generation != self.generation):
                return False
            with self.lock:
                for key, value in output.items():
                    setattr(self, key, value)
            return True

    def _run(self):
        """线程主体：等到有帧就取走处理。刚进入模式（代次变了）先复位状态；
        处理时抛了异常不让线程死掉——记下错误、清输出，下一帧来时先复位
        再处理。"""
        last_generation = None
        while True:
            with self._cond:
                self._cond.wait_for(lambda: self._closed or
                                    self._pending is not None)
                if self._closed:
                    return
                item, self._pending = self._pending, None
            generation, options, source_ns, frame = item
            try:
                if generation != last_generation:
                    self._reset_state(**options)
                    last_generation = generation
                self._process(frame, source_ns, generation)
            except Exception as exc:
                # 中断的检测不能保留上一段连续停稳/跟踪证据；下帧在本线程复位。
                last_generation = None
                with self._cond:
                    if generation != self.generation or not self._active:
                        continue
                    with self.lock:
                        self._clear_output()
                        self.error_count += 1
                        if self.last_error != str(exc):
                            print(f'[{self.name}][错误] {exc}')
                        self.last_error = str(exc)

    def close(self):
        """程序退出时调用：唤醒线程并等它结束。"""
        with self._cond:
            self._closed = True
            self._active = False
            self._pending = None
            self._cond.notify()
        self._thread.join()
