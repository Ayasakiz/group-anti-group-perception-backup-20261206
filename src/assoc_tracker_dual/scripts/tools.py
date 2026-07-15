import cv2
import threading
import collections
import os
from datetime import datetime

# ==========================================
# 1. AsyncVideoWriter (异步视频写入器)
# ==========================================
class AsyncVideoWriter:
    """
    异步视频写入器：push() 立即返回，后台线程完成实际编码写入
    - 首帧时自适应分辨率初始化 VideoWriter（mp4v 编码）
    - 队列满时丢弃最旧帧，防止内存无限增长
    - 析构/释放时等待队列排空后再关闭文件
    """
    def __init__(self, path_prefix, fps, max_queue=120):
        self.fps = fps
        self.max_queue_size = max_queue
        self.output_path = self._make_path(path_prefix)
        output_dir = os.path.dirname(self.output_path)
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        
        self.running = True
        self.writer_opened = False
        self.writer = None
        self.released = False
        
        # 使用 deque 结合 Condition 实现线程安全的有界队列
        self.queue = collections.deque()
        self.cond = threading.Condition()
        
        self.worker_thread = threading.Thread(target=self._worker_loop, daemon=False)
        self.worker_thread.start()

    def __del__(self):
        self.release()

    def release(self):
        """安全关闭写入器，等待剩余帧写入完毕"""
        if self.released:
            return
        self.released = True

        with self.cond:
            self.running = False
            self.cond.notify_all()
            
        if self.worker_thread.is_alive():
            self.worker_thread.join()
            
        if self.writer is not None and self.writer.isOpened():
            self.writer.release()
            self.writer_opened = False

    def push(self, frame):
        """
        非阻塞压帧。
        注意：Python中传参是引用，如果调用方后续会修改 frame，请传入 frame.copy()
        """
        with self.cond:
            if not self.running or self.released:
                return
            # 队列满时丢弃最旧帧
            if len(self.queue) >= self.max_queue_size:
                self.queue.popleft()
            self.queue.append(frame)
            self.cond.notify()

    def is_opened(self):
        return self.writer_opened

    def get_output_path(self):
        return self.output_path

    def pending_frames(self):
        with self.cond:
            return len(self.queue)

    def _init_writer(self, frame):
        h, w = frame.shape[:2]
        is_color = len(frame.shape) == 3
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        self.writer = cv2.VideoWriter(self.output_path, fourcc, self.fps, (w, h), is_color)
        if self.writer.isOpened():
            self.writer_opened = True
            return True
        return False

    def _worker_loop(self):
        initialized = False
        while True:
            with self.cond:
                # 等待队列有数据，或者收到退出信号
                while len(self.queue) == 0 and self.running:
                    self.cond.wait()
                
                # 如果收到退出信号且队列已排空，则结束线程
                if len(self.queue) == 0 and not self.running:
                    break
                
                frame = self.queue.popleft()

            # 首帧初始化
            if not initialized:
                if not self._init_writer(frame):
                    continue
                initialized = True

            self.writer.write(frame)

    @staticmethod
    def _make_path(prefix):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return f"{prefix}_{timestamp}.mp4"


# ==========================================
# 2. Logger (通用文件日志器)
# ==========================================
class Logger:
    """
    通用文件日志器：每行自动添加时间戳前缀 [YYYY-MM-DD HH:MM:SS.mmm]
    - 每隔 flush_interval 行自动 flush 一次
    - 线程不安全，由调用方保证单线程访问
    """
    def __init__(self, path_prefix, flush_interval=30):
        self.flush_interval = flush_interval
        self.line_count = 0
        
        # 文件名使用安全的时间格式
        file_timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_path = f"{path_prefix}_{file_timestamp}.log"
        output_dir = os.path.dirname(self.log_path)
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        
        self.file = open(self.log_path, 'w', encoding='utf-8')

    def __del__(self):
        self.close()

    def close(self):
        if self.file and not self.file.closed:
            self.file.flush()
            self.file.close()

    def is_open(self):
        return self.file is not None and not self.file.closed

    def log(self, msg):
        """写入一行，自动在行首添加时间戳"""
        if not self.is_open():
            return
            
        self.file.write(f"{self._timestamp()} {msg}\n")
        
        self.line_count += 1
        if self.line_count % self.flush_interval == 0:
            self.file.flush()

    def logf(self, fmt, *args):
        """
        类似 C++ printf 风格的写入。
        用法: logger.logf("FPS: %.2f, Count: %d", fps, count)
        在 Python 中，建议直接用 log(f"FPS: {fps:.2f}")，保留此函数是为了接口兼容
        """
        if not self.is_open():
            return
        if args:
            self.log(fmt % args)
        else:
            self.log(fmt)

    def flush(self):
        if self.is_open():
            self.file.flush()

    @staticmethod
    def _timestamp():
        """返回 [YYYY-MM-DD HH:MM:SS.mmm] 格式的时间字符串"""
        now = datetime.now()
        # 提取毫秒的前三位作为 mmm
        ms = now.microsecond // 1000
        return now.strftime(f"[%Y-%m-%d %H:%M:%S.{ms:03d}]")


# ==========================================
# 3. Counter (通用增量均值计数器)
# ==========================================
class Counter:
    """
    通用增量均值计数器：不存储历史数据，O(1) 空间
    利用 Welford 在线算法保持数值稳定
    """
    def __init__(self):
        self._latest = 0.0
        self._mean = 0.0
        self._count = 0

    def push(self, val):
        """压入一个新值，更新 latest 与 running average"""
        self._latest = float(val)
        self._count += 1
        # Welford online 算法: mean += (val - mean) / n
        self._mean += (self._latest - self._mean) / self._count

    @property
    def latest(self):
        return self._latest

    @property
    def average(self):
        return self._mean

    @property
    def count(self):
        return self._count

    def empty(self):
        return self._count == 0

    def reset(self):
        self._latest = 0.0
        self._mean = 0.0
        self._count = 0
