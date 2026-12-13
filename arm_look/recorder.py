"""按时间顺序追加 JSONL 运行记录。"""
import json
import os
import threading
import time

_JSON = lambda o: json.dumps(o, ensure_ascii=False, sort_keys=False)  # noqa: E731


def ts():
    return time.strftime('%H:%M:%S')


class Recorder(object):
    """单文件 JSONL 追加写入；每行一个对象，写完立即 flush。

    主循环 / 状态轮询 / 牵手文件桥 / ROS 回调会同时写，所以写操作加锁，
    避免两行粘在一起或时间戳与内容错位。
    """

    def __init__(self, path):
        d = os.path.dirname(os.path.abspath(path))
        if d and not os.path.isdir(d):
            os.makedirs(d)
        self.path = path
        self.f = open(path, 'a', encoding='utf-8')
        self.n = 0
        self._lock = threading.Lock()

    def write(self, obj):
        obj.setdefault('t_wall', round(time.time(), 3))
        obj.setdefault('t_mono', round(time.monotonic(), 4))
        obj.setdefault('ts', ts())
        line = _JSON(obj) + '\n'
        with self._lock:
            self.f.write(line)
            self.f.flush()
            self.n += 1

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass
