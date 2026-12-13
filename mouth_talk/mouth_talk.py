#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mouth_talk.py —— 毛眉奇说话时，嘴巴循环张开↔闭合；说完闭上停住。

为什么这样设计
--------------
毛眉奇的 agent 和音频都在**机器人主控**上，X5 只是通过网络共享 ROS2 话题：
  * X5 声卡 /proc/asound/card*/pcm*p 说话全程 closed —— 读声卡判断说话【不可行】
  * /interaction/tts_status (aimdk_msgs/msg/TtsStatus) 话题活着，但 X5 的
    q1-sdk-v1.1.8.0 **没有这个消息定义**，ros2 topic echo 报 type invalid。
解决办法：自建一个只含 TtsStatus 的消息 overlay（/home/sunrise/tts_msgs_ws，
不覆盖原 SDK），用 raw=True 订阅拿原始 CDR 字节，再解出"正在说话"。

因为 TtsStatus 的真实字段尚未确认，本程序默认 **learn 模式：只记录、不动舵机**。
采样确认字段后，用 --active 打开真正驱动。这样不会在映射没确认时乱动嘴。

嘴部舵机（已实测的通道与行程，来自 servo_web.py / curious_look.sh）
    通道 13「嘴巴开合」  闭=135  开=85  单程 220ms（首帧 160）  限位 (40,135)
    下发: POST http://127.0.0.1:8080/api/servo {"id":13,"angle":A,"duration":MS}

眉毛情绪（--brows）：说话期间随机做 5 个平和表情之一，说完回中性 100
    通道 7=左外眉 6=左内眉 19=右外眉 23=右内眉（外眉小=抬高，内眉大=抬高）
    5 个预设：温和 / 好奇 / 思考 / 明亮 / 轻挑（左右各一次）
    外眉一律 ≤100（只抬不压）→ 做不出「双外眉压低 + 双内眉抬高」的愤怒态

用法
    ./start.sh                      # learn 模式：只记录 TTS 字节，不动嘴
    ./start.sh --active             # 正式：说话就动嘴
    ./start.sh --active --brows     # 正式 + 说话时随机眉毛情绪
    ./start.sh --demo 4             # 物理自检：嘴开合 4 次（会动舵机！）
    ./start.sh --brow-demo 1        # 眉毛自检：5 个预设各做 1 轮（会动舵机！）
    ./start.sh --no-ros             # 不订阅 ROS，只保留 HTTP 手动控制
    curl -X POST 127.0.0.1:8083/mouth -d '{"on":true}'   # 手动开
    curl -X POST 127.0.0.1:8083/brow  -d '{"id":2}'      # 预览第 2 个眉毛动作
    curl -X POST 127.0.0.1:8083/brows -d '{"on":false}'  # 临时关掉眉毛
    curl 127.0.0.1:8083/status

注意：curious_look.sh / idle_face.sh 也会动通道 13 和四个眉毛通道。
      本程序扫 /proc 发现它们在跑就让路（BROW_YIELD），也可用 --busy-file 显式互斥。
"""
from __future__ import annotations

import argparse
import atexit
import json
import os
import random
import struct
import sys
import threading
import time
import signal
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SERVO_HOST = "127.0.0.1"
SERVO_PORT = 8080
SERVO_API = "http://%s:%d/api/servo" % (SERVO_HOST, SERVO_PORT)
MOUTH_CH = 13
MOUTH_OPEN = 85
MOUTH_CLOSE = 135
MOUTH_LIMIT = (40, 135)
STEP_MS = 220          # 单程时长。原 300（照抄 curious_look）一个开合 600ms，
                       # 跟不上说话语速，看着像"延迟高"，改 220 → 440ms 一轮
FIRST_MS = 160         # 每句第一帧更快，让"开口"这个动作立刻可见
HTTP_PORT = 8083
TTS_TOPIC = "/interaction/tts_status"

# ---------------------------------------------------------------- 眉毛情绪
# 通道语义（curious_look.sh / servo_web.py 互证）：
#   7=左外眉 G   6=左内眉 F   19=右外眉 S   23=右内眉 W
#   外眉：角度小=抬高；内眉：角度大=抬高；四个都中性=100
BROW_NEUTRAL = 100
BROW_LIMITS = {7: (30, 170), 6: (50, 140), 19: (30, 170), 23: (50, 140)}
BROW_OUTER = (7, 19)
BROW_INNER = (6, 23)
BROW_MS = 360             # 单程毫秒：最大行程 45°/360ms ≈ 125°/s，低于舵机 ~167°/s
BROW_BACK_MS = 300        # 回中性单程
BROW_GAP = (0.9, 2.0)     # 两次挑眉之间的随机间隔（秒）
BROW_HOLD = (0.35, 0.70)  # 挑到位后的保持时间（秒）
BROW_INNER_MAX = 130      # 内眉不超过 130（满行程 140 太夸张）
# 愤怒态 = 双外眉压低 + 双内眉抬高（参考代码 G:150 F:130 S:150 W:130）。
# 下面 5 个预设的外眉一律 ≤100（只抬不压），从角度上就做不出怒态。
BROW_PRESETS = [
    {"cn": "温和", "phases": [{7: 80, 6: 110, 19: 80, 23: 110}]},
    {"cn": "好奇", "phases": [{7: 55, 6: 105, 19: 95, 23: 115}]},
    {"cn": "思考", "phases": [{7: 100, 6: 122, 19: 100, 23: 122}]},
    {"cn": "明亮", "phases": [{7: 62, 6: 126, 19: 62, 23: 126}]},
    {"cn": "轻挑", "phases": [{7: 68, 6: 112, 19: 100, 23: 100},
                              {7: 100, 6: 100, 19: 68, 23: 112}]},
]
BROW_NEUTRAL_PHASE = {7: BROW_NEUTRAL, 6: BROW_NEUTRAL,
                      19: BROW_NEUTRAL, 23: BROW_NEUTRAL}
# 这两个脚本自己直接写串口、而且会动眉毛；它们在跑时眉毛让路（不抢通道）
FACE_SCRIPTS = ("curious_look.sh", "idle_face.sh")


def brow_calm(phases):
    """平和校验：限位内 + 外眉只抬不压 + 内眉不过分抬高。"""
    for ph in phases:
        for ch, ang in ph.items():
            if ch not in BROW_LIMITS:
                return False
            lo, hi = BROW_LIMITS[ch]
            if not lo <= ang <= hi:
                return False
            if ch in BROW_OUTER and ang > BROW_NEUTRAL:
                return False
            if ch in BROW_INNER and ang > BROW_INNER_MAX:
                return False
    return True


def face_scripts_running():
    """扫 /proc 判断好奇段/待机表情是否在跑（纯读文件，不起子进程）。"""
    try:
        pids = os.listdir("/proc")
    except Exception:
        return False
    for pid in pids:
        if not pid.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % pid, "rb") as f:
                cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "replace")
        except Exception:
            continue
        if any(s in cmd for s in FACE_SCRIPTS):
            return True
    return False


def log(msg):
    print("%s %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


# ---------------------------------------------------------------- 嘴部引擎
class Mouth:
    """只在 speaking 为真时循环开合；停下时确保闭嘴。

    延迟预算（"对话时不动嘴 / 延迟高" 的四个来源，逐条消掉）：
      1. 竞态：旧版每句起一个线程，上一句收尾线程还活着时新的 state=2
         被 `is_alive()` 丢弃 —— 整句不动。→ 常驻单线程，只读标志。
      2. 信号轮询：旧版 request() 只记期望，等 control_loop 0.1s 轮询
         才落地。→ request(True) 立即置位，控制线程只管关断。
      3. 动作太慢：旧版 300+300=600ms 一个开合，跟不上语速。
         → 首帧 first_ms(160) 抢出来，后续 step_ms(220)。
      4. 每次 POST 新建 TCP：实测单次 8~86ms 抖动。→ 持久连接 keep-alive。
    并且埋点可验证：MOUTH_FIRST lag=xxms 是「收到 state=2 → 第一条舵机
    指令成功」的真实耗时，SERVO_SLOW 报慢指令，MOUTH_YIELD 报让行。
    """

    def __init__(self, enabled=True, busy_file=None,
                 watchdog_s=25.0, grace_s=1.5,
                 step_ms=None, first_ms=None, api_timeout=0.8,
                 start_delay=0.0):
        self.enabled = enabled
        self.busy_file = busy_file
        self.watchdog_s = watchdog_s
        self.grace_s = grace_s
        self.step_ms = STEP_MS if step_ms is None else int(step_ms)
        self.first_ms = FIRST_MS if first_ms is None else int(first_ms)
        self.api_timeout = float(api_timeout)
        self.start_delay = max(0.0, float(start_delay))
        self._speaking = False
        self._lock = threading.Lock()
        self._cycles = 0
        self._thread = None
        self._stop = threading.Event()
        self._want = False        # 期望状态（来自 TTS 信号或 HTTP）
        self._want_t = 0.0        # 期望状态最后一次变化的时刻
        self._last_on = 0.0       # 最后一次收到"在说话"的时刻
        self._on_t = 0.0          # 本轮开始说话的时刻（量首帧延迟用）
        self._delay_until = 0.0   # --start-delay：信号早于发声时往后挪
        self._http = None         # 持久连接，省掉每次握手
        self._yielding = False
        # 运行指标（/status 可读，用来判断"到底慢在哪"）
        self._lag_ms = None
        self._srv_n = 0
        self._srv_sum = 0.0
        self._srv_max = 0.0
        self._yields = 0
        self._errs = 0

    # -- 信号入口 --
    def request(self, on: bool):
        """开始说话立即生效；结束说话交给 grace 防抖，避免句间抖动。"""
        now = time.time()
        on = bool(on)
        if on != self._want:
            self._want_t = now
        self._want = on
        if on:
            self._last_on = now
            if not self.speaking:
                self._on_t = now
                self._delay_until = (now + self.start_delay
                                     if self.start_delay > 0 else 0.0)
            self.set_speaking(True, why="(signal)")

    def control_loop(self):
        """常驻控制：只负责 grace 关断 + 看门狗（开启已在 request 里即时做）。"""
        while True:
            now = time.time()
            if self._want:
                self.set_speaking(True, why="(signal)")
            elif self.speaking and now - self._want_t >= self.grace_s:
                self.set_speaking(False, why="(grace)")
            if self.speaking and now - self._last_on > self.watchdog_s:
                log("WATCHDOG %.0fs 无说话信号，强制闭嘴" % self.watchdog_s)
                self._want = False
                self.set_speaking(False, why="(watchdog)")
            time.sleep(0.05)

    # -- 对外状态 --
    def set_speaking(self, on: bool, why=""):
        with self._lock:
            if on == self._speaking:
                return
            self._speaking = on
        log("SPEAKING=%s %s" % (on, why))

    @property
    def speaking(self):
        with self._lock:
            return self._speaking

    def _busy(self):
        return bool(self.busy_file) and os.path.exists(self.busy_file)

    def stats(self):
        return {
            "cycles": self._cycles,
            "last_start_lag_ms": (round(self._lag_ms, 1)
                                  if self._lag_ms is not None else None),
            "servo_ms_avg": (round(self._srv_sum / self._srv_n, 1)
                             if self._srv_n else None),
            "servo_ms_max": round(self._srv_max, 1) if self._srv_n else None,
            "servo_calls": self._srv_n,
            "servo_errors": self._errs,
            "busy_yields": self._yields,
            "yielding": self._yielding,
            "step_ms": self.step_ms,
            "first_ms": self.first_ms,
        }

    def _send(self, angle, ms=None):
        """POST /api/servo，持久连接 + 失败重连一次。"""
        ms = self.step_ms if ms is None else int(ms)
        lo, hi = MOUTH_LIMIT
        angle = max(lo, min(hi, int(angle)))
        body = json.dumps({"id": MOUTH_CH, "angle": angle,
                           "duration": ms}).encode()
        for attempt in (0, 1):
            try:
                if self._http is None:
                    self._http = http.client.HTTPConnection(
                        SERVO_HOST, SERVO_PORT, timeout=self.api_timeout)
                self._http.request("POST", "/api/servo", body=body,
                                   headers={"Content-Type": "application/json"})
                r = self._http.getresponse()
                r.read()
                return
            except Exception:
                try:
                    if self._http is not None:
                        self._http.close()
                except Exception:
                    pass
                self._http = None
                if attempt:
                    raise

    def start(self):
        """启动常驻动画线程（只启动一次，消除句间竞态）。"""
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        was_on = False
        opened = False           # 本轮是否已出过第一帧（决定用 first_ms）
        while True:
            on = self.speaking and self.enabled
            if on and self._busy():
                if not self._yielding:
                    self._yielding = True
                    self._yields += 1
                    log("MOUTH_YIELD busy=%s 让行（好奇段占用嘴）" % self.busy_file)
                on = False
            elif self._yielding:
                self._yielding = False
                log("MOUTH_RESUME 让行结束")

            if on and self._delay_until and time.time() < self._delay_until:
                time.sleep(0.01)
                continue

            if on:
                was_on = True
                for angle in (MOUTH_OPEN, MOUTH_CLOSE):
                    if not (self.speaking and self.enabled) or self._busy():
                        break
                    ms = self.step_ms if opened else self.first_ms
                    t0 = time.time()
                    try:
                        self._send(angle, ms)
                    except Exception as e:
                        self._errs += 1
                        log("SERVO_ERR %s" % e)
                        time.sleep(0.2)      # 不退出线程，等恢复
                        break
                    dt = (time.time() - t0) * 1000.0
                    self._srv_n += 1
                    self._srv_sum += dt
                    self._srv_max = max(self._srv_max, dt)
                    if dt > 120:
                        log("SERVO_SLOW %.0fms（舵机服务被占用？）" % dt)
                    if not opened:
                        opened = True
                        if self._on_t:
                            self._lag_ms = (time.time() - self._on_t) * 1000.0
                            log("MOUTH_FIRST lag=%.0fms servo=%.0fms"
                                % (self._lag_ms, dt))
                    self._cycles += 1
                    time.sleep(ms / 1000.0)
            else:
                if was_on:
                    was_on = False
                    opened = False
                    if self.enabled:
                        try:
                            self._send(MOUTH_CLOSE, self.step_ms)
                        except Exception as e:
                            log("CLOSE_ERR %s" % e)
                    log("MOUTH_STOP cycles=%d" % self._cycles)
                time.sleep(0.02)     # 空闲轮询 20ms → 起始延迟 ≤20ms

    def demo(self, n):
        log("DEMO %d cycles (会动舵机)" % n)
        for _ in range(n):
            self._send(MOUTH_OPEN, self.step_ms)
            time.sleep(self.step_ms / 1000.0)
            self._send(MOUTH_CLOSE, self.step_ms)
            time.sleep(self.step_ms / 1000.0)
        log("DEMO_DONE")


# ---------------------------------------------------------------- 眉毛引擎
class ServoLink:
    """眉毛专用的一条 keep-alive 连接。

    不复用 Mouth._send：http.client 的连接不是线程安全的，眉毛线程与嘴部
    线程必须各用一条。嘴部那段已在真机验证过，这里一个字不改。
    """

    def __init__(self, timeout=0.8):
        self.timeout = float(timeout)
        self._http = None

    def post(self, sid, angle, ms):
        lo, hi = BROW_LIMITS.get(sid, (0, 180))
        angle = max(lo, min(hi, int(angle)))
        body = json.dumps({"id": int(sid), "angle": angle,
                           "duration": int(ms)}).encode()
        for attempt in (0, 1):
            try:
                if self._http is None:
                    self._http = http.client.HTTPConnection(
                        SERVO_HOST, SERVO_PORT, timeout=self.timeout)
                self._http.request("POST", "/api/servo", body=body,
                                   headers={"Content-Type": "application/json"})
                r = self._http.getresponse()
                r.read()
                return
            except Exception:
                try:
                    if self._http is not None:
                        self._http.close()
                except Exception:
                    pass
                self._http = None
                if attempt:
                    raise

    def close(self):
        try:
            if self._http is not None:
                self._http.close()
        except Exception:
            pass
        self._http = None


class Brows:
    """说话期间随机做 5 个平和眉毛动作之一，说完回中性 100。

    与嘴部的关系：只读 mouth.speaking，不改嘴部任何状态；两条独立 HTTP
    连接、四个独立通道（7/6/19/23），servo_web 内部有锁，帧不会互相截断。
    """

    def __init__(self, mouth, enabled=False, busy_file=None,
                 ms=BROW_MS, back_ms=BROW_BACK_MS,
                 gap=BROW_GAP, hold=BROW_HOLD, api_timeout=0.8, rng=None):
        self.mouth = mouth
        self.enabled = bool(enabled)
        self.busy_file = busy_file
        self.ms = int(ms)
        self.back_ms = int(back_ms)
        self.gap = tuple(gap)
        self.hold = tuple(hold)
        self.presets = [p for p in BROW_PRESETS if brow_calm(p["phases"])]
        self._rng = rng or random.Random()
        self._link = ServoLink(api_timeout)
        self._last = -1
        self._last_name = None
        self._moves = 0
        self._errs = 0
        self._moved = False    # 是否真发过舵机帧（决定退出时要不要复位）
        self._reset_deferred = False   # 收尾复位被让路挡住，待补
        self._yields = 0
        self._yielding = False
        self._stop = threading.Event()
        self._thread = None
        self._play_lock = threading.Lock()   # 手动预览与自动循环互斥

    # -- 状态 --
    def _busy(self):
        if self.busy_file and os.path.exists(self.busy_file):
            return True
        return face_scripts_running()

    def _active(self):
        return bool(self.enabled and self.mouth.speaking and not self._busy())

    def stats(self):
        return {
            "brows_enabled": self.enabled,
            "brow_moves": self._moves,
            "brow_last": self._last_name,
            "brow_errors": self._errs,
            "brow_yields": self._yields,
            "brow_ms": self.ms,
            "brow_presets": [p["cn"] for p in self.presets],
        }

    # -- 下发 --
    def _apply(self, phase, ms):
        for ch, ang in phase.items():
            try:
                self._link.post(ch, ang, ms)
            except Exception as e:
                self._errs += 1
                log("BROW_ERR ch%d %s" % (ch, e))
                return False
        self._moved = True
        return True

    def _nap(self, dt):
        """可中断等待：停服务 / 说完 / 别的表情脚本抢通道，都立刻返回。"""
        end = time.time() + max(0.0, dt)
        while True:
            left = end - time.time()
            if left <= 0:
                return True
            if self._stop.is_set() or not self._active():
                return False
            time.sleep(min(0.05, left))

    def _pick(self):
        """随机挑一个，且不重复上一次（5 个预设均匀轮到）。"""
        n = len(self.presets)
        if n == 0:
            return None
        if n == 1:
            i = 0
        else:
            i = self._rng.randrange(n - 1)
            if i >= self._last:
                i += 1
        self._last = i
        return self.presets[i]

    # -- 常驻线程 --
    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        was_on = False
        while not self._stop.is_set():
            if self.enabled and self.mouth.speaking and self._busy():
                if not self._yielding:
                    self._yielding = True
                    self._yields += 1
                    log("BROW_YIELD 别的表情脚本在跑，眉毛让路")
            elif self._yielding:
                self._yielding = False
                log("BROW_RESUME 让路结束")

            if self._active() and self._play_lock.acquire(False):
                try:
                    was_on = True
                    preset = self._pick()
                    if preset is None:
                        self._stop.wait(0.5)
                        continue
                    complete = True
                    for ph in preset["phases"]:
                        if not self._active():
                            complete = False
                            break
                        if not self._apply(ph, self.ms):
                            complete = False
                            break
                        if not self._nap(self.ms / 1000.0
                                         + self._rng.uniform(*self.hold)):
                            complete = False
                            break
                    self._moves += 1
                    self._last_name = preset["cn"]
                    log("BROW %s%s" % (preset["cn"],
                                       "" if complete else " (中断)"))
                    # 每个动作做完就回中性；让路中或发帧失败则保留 was_on，
                    # 交给收尾分支等通道空下来再补，绝不跟表情脚本抢串口
                    if not self._busy() and self._apply(
                            BROW_NEUTRAL_PHASE, self.back_ms):
                        was_on = False
                        self._reset_deferred = False
                        # 立刻记，别等后面的随机间隔睡完才打（否则日志滞后 1~2s）
                        log("BROW_RESET 回中性 moves=%d" % self._moves)
                    self._nap(self.back_ms / 1000.0
                              + self._rng.uniform(*self.gap))
                finally:
                    self._play_lock.release()
            else:
                # 说完/关掉：回中性。别的表情脚本正在写串口时先不抢，等它结束再复位
                if was_on:
                    if not self._busy():
                        ok = self._apply(BROW_NEUTRAL_PHASE, self.back_ms)
                        if ok:
                            was_on = False
                        log("BROW_RESET 说完回中性 moves=%d ok=%s"
                            % (self._moves, ok))
                    else:
                        # 只记一次，避免刷屏；was_on 保持 True，让路结束后补复位
                        if not self._reset_deferred:
                            self._reset_deferred = True
                            log("BROW_RESET_WAIT 表情脚本占用，稍后回中性")
                elif self._reset_deferred:
                    self._reset_deferred = False
                self._stop.wait(0.05)

    # -- 手动 / 自检 --
    def neutral(self):
        self._apply(BROW_NEUTRAL_PHASE, self.back_ms)

    def play(self, index=None, name=None):
        """手动预览一个预设（HTTP /brow）。不给参数就随机挑一个。"""
        if self._busy():
            return False, "别的表情脚本在跑（curious_look/idle_face），稍后再试"
        p = None
        if name:
            for x in self.presets:
                if x["cn"] == name:
                    p = x
                    break
        elif index is not None:
            try:
                i = int(index)
            except Exception:
                i = -1
            if 1 <= i <= len(self.presets):
                p = self.presets[i - 1]
        else:
            p = self._pick()
        if p is None:
            return False, "没有这个预设（id 1..%d 或 name）" % len(self.presets)
        if not self._play_lock.acquire(True, 3.0):
            return False, "眉毛正在动，稍后再试"
        try:
            for ph in p["phases"]:
                self._apply(ph, self.ms)
                time.sleep(self.ms / 1000.0 + 0.35)
            self._apply(BROW_NEUTRAL_PHASE, self.back_ms)
            time.sleep(self.back_ms / 1000.0)
            self._moves += 1
            self._last_name = p["cn"]
            log("BROW_MANUAL %s" % p["cn"])
            return True, p["cn"]
        finally:
            self._play_lock.release()

    def demo(self, rounds=1):
        log("BROW_DEMO %d 轮 × %d 个预设（会动舵机）"
            % (rounds, len(self.presets)))
        for _ in range(max(1, int(rounds))):
            for p in self.presets:
                log("BROW_DEMO %s" % p["cn"])
                for ph in p["phases"]:
                    self._apply(ph, self.ms)
                    time.sleep(self.ms / 1000.0 + 0.45)
                self._apply(BROW_NEUTRAL_PHASE, self.back_ms)
                time.sleep(self.back_ms / 1000.0 + 0.25)
        self._apply(BROW_NEUTRAL_PHASE, self.back_ms)
        log("BROW_DEMO_DONE 已回中性")

    def stop(self):
        """停服务/退出：眉毛必须回中性，不能停在挑眉位。"""
        self._stop.set()
        if self._moved:        # learn 模式从没动过舵机，退出也不许发帧
            self._apply(BROW_NEUTRAL_PHASE, self.back_ms)
        self._link.close()


# ------------------------------------------------------- CDR 原始字节解析
def parse_cdr(buf: bytes):
    """在不知道 .msg 字段的情况下，抽出可疑的字符串与标量。

    CDR: 前 4 字节封装头，data[1]==1 表示小端。
    字符串是 uint32 长度 + 内容(含结尾 NUL)。这里扫描所有 plausible 位置。
    """
    if len(buf) < 8:
        return {"strings": [], "ints": [], "raw": buf.hex()}
    endian = "<" if buf[1] == 1 else ">"
    body = buf[4:]
    strings, ints = [], []
    i = 0
    while i + 4 <= len(body):
        (n,) = struct.unpack_from(endian + "I", body, i)
        if 2 <= n <= 1024 and i + 4 + n <= len(body):
            chunk = body[i + 4:i + 4 + n]
            if chunk[-1:] == b"\x00":
                try:
                    s = chunk[:-1].decode("utf-8")
                except UnicodeDecodeError:
                    s = None
                if s and all(c.isprintable() for c in s):
                    strings.append({"off": i, "text": s})
                    i += 4 + n
                    i = (i + 3) & ~3      # CDR 4 字节对齐
                    continue
        i += 4
    for off in range(0, len(body) - 3, 4):
        (v,) = struct.unpack_from(endian + "I", body, off)
        if v <= 0xFFFF:
            ints.append({"off": off, "val": v})
    return {"strings": strings, "ints": ints, "len": len(buf),
            "raw": buf.hex()}


def parse_tts(buf: bytes):
    """按实测布局解 TtsStatus（原始 CDR，小端）。

    实测 84 字节样本布局（去掉 4 字节封装头后的 body 偏移）：
        0  u32 = 1            固定
        4  u32 = 0
        8  u32 = 0
        12 u32 = 字符串长度 n（含结尾 NUL）
        16 …                  请求 ID，如 interaction_slave_nlg__xxxx
        16+n  uint8 = state   ← 关键字段
    实测规律：同一 ID 先 state=2，约 3.5~4.5s 后 state=4，
    即「开始播报 → 播报结束」。所以 2 视为在说话，4 视为结束。
    注意：字符串变长，state 的偏移必须按 n 算，不能写死 63。
    """
    if len(buf) < 20:
        return None
    endian = "<" if buf[1] == 1 else ">"
    body = buf[4:]
    try:
        (n,) = struct.unpack_from(endian + "I", body, 12)
        if not (1 <= n <= len(body) - 16):
            return None
        sid = body[16:16 + n - 1].decode("utf-8", "replace")
        p = 16 + n
        if p >= len(body):
            return None
        return {"id": sid, "state": body[p], "len": len(buf)}
    except Exception:
        return None


class TtsWatcher(threading.Thread):
    """订阅 /interaction/tts_status（raw），learn 模式只记录。"""

    def __init__(self, mouth, active=False, heuristic=False, learn_log=None,
                 speak_states=(2, 3)):
        super().__init__(daemon=True)
        self.mouth = mouth
        self.active = active
        self.heuristic = heuristic
        self.learn_log = learn_log
        self.speak_states = tuple(speak_states)
        self.samples = 0
        self.last = None
        self.last_state = None

    def run(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                                   DurabilityPolicy, HistoryPolicy)
            from aimdk_msgs.msg import TtsStatus
        except Exception as e:
            log("ROS_UNAVAILABLE %s (需 source tts_msgs_ws overlay)" % e)
            return

        rclpy.init()
        node = Node("mouth_talk")
        q = QoSProfile(depth=10,
                       reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        node.create_subscription(TtsStatus, TTS_TOPIC, self._cb, q, raw=True)
        log("ROS_SUB_OK %s active=%s mode=%s speak_states=%s"
            % (TTS_TOPIC, self.active,
               "heuristic" if self.heuristic else "state", self.speak_states))
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass          # 已 shutdown 过，忽略，避免退出时刷 traceback

    def _cb(self, data):
        buf = bytes(data)
        tts = parse_tts(buf)
        self.samples += 1
        if tts:
            self.last_state = tts["state"]
            self.last = tts
            if tts["state"] != getattr(self, "_prev_state", None):
                log("TTS state=%d id=…%s len=%d"
                    % (tts["state"], tts["id"][-8:], tts["len"]))
                self._prev_state = tts["state"]
        if self.learn_log:
            try:
                with open(self.learn_log, "a", encoding="utf-8") as f:
                    f.write(json.dumps({"t": time.time(), **(tts or {}),
                                        "raw": buf.hex()},
                                       ensure_ascii=False) + "\n")
            except Exception:
                pass
        if not self.active or tts is None:
            return
        if self.heuristic:
            # 兜底：文本非空即视为在说。实测文本是请求 ID、永远非空，
            # 所以这条路会一直动嘴，只在解不出 state 时才用。
            info = parse_cdr(buf)
            self.mouth.request(any(s["text"].strip() for s in info["strings"]))
        else:
            self.mouth.request(tts["state"] in self.speak_states)


# ---------------------------------------------------------------- HTTP
def make_handler(mouth, watcher, brows=None):
    class H(BaseHTTPRequestHandler):
        def _send(self, code, obj):
            b = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path.startswith("/status"):
                self._send(200, {
                    "speaking": mouth.speaking,
                    "enabled": mouth.enabled,
                    "tts_samples": watcher.samples if watcher else 0,
                    "last_tts": watcher.last if watcher else None,
                    **mouth.stats(),
                    **(brows.stats() if brows else {}),
                })
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0) or 0)
            try:
                payload = json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                payload = {}
            if self.path.startswith("/mouth"):
                mouth.request(bool(payload.get("on")))
                self._send(200, {"speaking": mouth.speaking})
            elif self.path.startswith("/brows"):
                if brows is None:
                    self._send(404, {"error": "brows unavailable"})
                    return
                brows.enabled = bool(payload.get("on"))
                if not brows.enabled:
                    brows.neutral()
                self._send(200, brows.stats())
            elif self.path.startswith("/brow"):
                if brows is None:
                    self._send(404, {"error": "brows unavailable"})
                    return
                ok, info = brows.play(index=payload.get("id"),
                                      name=payload.get("name"))
                if ok:
                    self._send(200, {"ok": True, "brow": info})
                else:
                    self._send(409, {"ok": False, "error": info})
            else:
                self._send(404, {"error": "not found"})

        def log_message(self, *a):
            pass
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--active", action="store_true",
                    help="真正驱动舵机（默认 learn：只记录不动嘴）")
    ap.add_argument("--heuristic", action="store_true",
                    help="改用文本启发式（不推荐：实测文本是请求ID、恒非空）")
    ap.add_argument("--states", default="2,3",
                    help="视为『正在说话』的 state 值，逗号分隔（实测 2=开始 4=结束）")
    ap.add_argument("--grace", type=float, default=0.4,
                    help="收到结束信号后延迟多少秒闭嘴，防抖")
    ap.add_argument("--watchdog", type=float, default=25.0,
                    help="超过多少秒没收到说话信号就强制闭嘴")
    ap.add_argument("--no-ros", action="store_true", help="不订阅 ROS")
    ap.add_argument("--demo", type=int, default=0, help="开合 N 次自检后退出")
    ap.add_argument("--port", type=int, default=HTTP_PORT)
    ap.add_argument("--busy-file", default=None,
                    help="该文件存在时暂停动嘴（与 curious_look 互斥）")
    ap.add_argument("--learn-log", default="/home/sunrise/mouth_talk_learn.jsonl")
    ap.add_argument("--step", type=int, default=STEP_MS,
                    help="开合单程毫秒（越小嘴动越快，默认 220）")
    ap.add_argument("--first-ms", type=int, default=FIRST_MS,
                    help="每句第一帧毫秒（默认 160，抢出开口动作）")
    ap.add_argument("--api-timeout", type=float, default=0.8,
                    help="舵机 HTTP 超时秒；超时不卡死动画，下一轮重试")
    ap.add_argument("--start-delay", type=float, default=0.0,
                    help="收到 state=2 后推迟多少秒才动嘴。仅在实测发现"
                         "嘴比声音早时才调（默认 0，不引入额外延迟）")
    ap.add_argument("--brows", action="store_true",
                    help="说话时随机做 5 个平和眉毛动作（默认关，需配合 --active）")
    ap.add_argument("--brow-ms", type=int, default=BROW_MS,
                    help="眉毛单程毫秒（默认 360，越大越柔和）")
    ap.add_argument("--brow-gap", default="%.1f,%.1f" % BROW_GAP,
                    help="两次挑眉的随机间隔秒区间（默认 0.9,2.0）")
    ap.add_argument("--brow-demo", type=int, default=0,
                    help="眉毛物理自检：5 个预设各做 N 轮后回中性并退出")
    a = ap.parse_args()

    mouth = Mouth(enabled=a.active or a.demo > 0, busy_file=a.busy_file,
                  watchdog_s=a.watchdog, grace_s=a.grace,
                  step_ms=a.step, first_ms=a.first_ms,
                  api_timeout=a.api_timeout, start_delay=a.start_delay)
    mouth.start()          # 常驻动画线程（必须显式启动，否则永远不动嘴）
    # 常驻控制线程：grace 防抖 + 看门狗，保证任何情况下最终闭嘴
    threading.Thread(target=mouth.control_loop, daemon=True).start()

    # 眉毛情绪：只在真驱动（--active / --brow-demo）下生效，learn 模式不动舵机
    try:
        gap = tuple(float(x) for x in a.brow_gap.split(","))
        if len(gap) != 2 or not (0.1 <= gap[0] <= gap[1] <= 10.0):
            raise ValueError(a.brow_gap)
    except Exception:
        log("BROW_GAP_BAD %s 改用默认 %.1f,%.1f" % (a.brow_gap, *BROW_GAP))
        gap = BROW_GAP
    brows_on = bool(a.brows and (a.active or a.brow_demo > 0))
    if a.brows and not brows_on:
        log("BROW_OFF learn 模式（没有 --active）不动眉毛")
    brows = Brows(mouth, enabled=brows_on, busy_file=a.busy_file,
                  ms=a.brow_ms, gap=gap)
    if brows_on:
        brows.start()

    def _shutdown(*_):
        """SIGTERM / 退出时也要闭嘴 + 眉毛回中性，不能停在张开/挑眉位。"""
        try:
            mouth.request(False)
            mouth.set_speaking(False)
        except Exception:
            pass
        try:
            brows.stop()
        except Exception:
            pass

    def _sigterm(*_):
        """systemd 停服务：先闭嘴，再硬退出。

        不能用 sys.exit()：rclpy 的 spin 线程还在跑，C++ 层析构会
        `terminate called without an active exception` 直接崩。
        实测过，所以这里闭嘴后 os._exit，DDS 由对端超时回收。
        """
        _shutdown()
        time.sleep(0.45)          # 等闭嘴指令真的发出去
        log("SIGTERM 已闭嘴，退出")
        os._exit(0)

    atexit.register(_shutdown)
    signal.signal(signal.SIGTERM, _sigterm)
    signal.signal(signal.SIGINT, _sigterm)

    if a.brow_demo > 0:
        brows.demo(a.brow_demo)
        return 0

    if a.demo > 0:
        mouth.demo(a.demo)
        return 0

    watcher = None
    if not a.no_ros:
        states = tuple(int(x) for x in a.states.split(",") if x.strip())
        watcher = TtsWatcher(mouth, active=a.active, heuristic=a.heuristic,
                             learn_log=a.learn_log, speak_states=states)
        watcher.start()

    log("MOUTH_TALK_START active=%s ros=%s port=%d ch=%d open=%d close=%d "
        "step=%dms first=%dms grace=%.2fs brows=%s brow_ms=%d gap=%.1f-%.1f"
        % (a.active, not a.no_ros, a.port, MOUTH_CH,
           MOUTH_OPEN, MOUTH_CLOSE, mouth.step_ms, mouth.first_ms, a.grace,
           brows.enabled, brows.ms, gap[0], gap[1]))
    if not a.active:
        log("LEARN_MODE 只记录 TTS 字节，不动舵机。确认字段后加 --active")

    srv = ThreadingHTTPServer(("0.0.0.0", a.port),
                              make_handler(mouth, watcher, brows))
    try:
        srv.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        mouth.request(False)
        mouth.set_speaking(False)      # 退出必闭嘴
        brows.stop()                   # 退出眉毛必回中性
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())