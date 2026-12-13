# -*- coding: utf-8 -*-
"""只读采集：joint-web / mouth_talk /（可选）Q1 动作候选 → JSONL。

硬约束（与正式表情服务分离）：

* 只读 HTTP：``GET /api/joints``、``GET /status``；
* 不打开串口、不写 ``/dev/ttyS1``；
* 不启动/停止/重启任何现有服务，不调用 ``servo-web`` 动作接口；
* 不发布 ROS 话题；``--ros`` 只做只读订阅；
* 不记录语音内容与连接凭据（只取 speaking/enabled/tts_samples 三个字段）。

用法::

    python3 arm_look/collect.py --out run_20261213.jsonl --duration 120
    python3 arm_look/collect.py --out run.jsonl --ros          # 额外订阅动作候选
    python3 arm_look/collect.py --out run.jsonl --ros-get-mc-action   # 只读轮询 GetMcAction
    python3 arm_look/collect.py --out run.jsonl --duration 0   # 0=一直采到 Ctrl-C

``--ros-get-mc-action`` 只读轮询 ``/aimdk_5Fmsgs/srv/GetMcAction``（``req.request =
CommonRequest()``），把 ``status.value`` / ``current_action.value`` / ``action_desc``
写进 ``kind=action`` 记录；它**不接入**动作屏蔽，只作为候选信号取证。

记录格式（主程序 ``--record`` 与本工具共用）：帧是 ``kind=frame``，牵手证据是
``kind=hold`` / ``kind=hold_release``（带 ``seq`` 来源序号）。回放只读这两类原始
事件，``frame`` 里的 ``hold.confirmed`` / ``decision`` 是判定结果，不参与识别。

采集时在终端逐行输入人工标记（**只用于事后评分，不作为识别输入**）::

    scene static                开始/切换场景
    expect none                 该场景期望：none / left / right
    hold left                   人工标记：此刻真的牵的是左手
    release                     人工标记：松手
    note 正常摆臂 30 度          备注

回放与评分：``python3 arm_look/replay.py run_20261213.jsonl``
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import guard  # noqa: E402

JOINTS_URL = 'http://127.0.0.1:8082/api/joints'
SPEECH_URL = 'http://127.0.0.1:8083/status'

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


def fetch_joints(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        d = json.loads(r.read())
    deg = {j['name']: j['deg'] for j in d.get('joints', [])}
    return deg, d.get('age_s'), d.get('frames', 0)


def fetch_status(url, timeout=0.3):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


class MarkerReader(threading.Thread):
    """stdin 人工标记 → JSONL marker 行。只记录，不参与识别。"""

    def __init__(self, recorder, stop_event, log=print):
        threading.Thread.__init__(self, daemon=True)
        self.recorder = recorder
        self.stop_event = stop_event
        self._log = log
        self.scene = None
        self.expect = None

    def _emit(self, event, value=None, **kw):
        m = {'kind': 'marker', 'event': event, 'value': value}
        m.update(kw)
        self.recorder.write(m)

    def handle(self, line):
        parts = line.strip().split(None, 1)
        if not parts:
            return
        cmd = parts[0].lower()
        rest = parts[1].strip() if len(parts) > 1 else ''
        if cmd == 'scene':
            self.scene = rest or 'scene'
            self._emit('scene', self.scene, expect=self.expect)
        elif cmd == 'expect':
            self.expect = rest if rest in ('left', 'right', 'none') else None
            self._emit('expect', self.expect, scene=self.scene)
        elif cmd in ('hold', 'hand'):
            self._emit('hold_mark', rest or None, scene=self.scene)
        elif cmd in ('release', 'letgo'):
            self._emit('release_mark', None, scene=self.scene)
        elif cmd == 'note':
            self._emit('note', rest or None, scene=self.scene)
        elif cmd in ('q', 'quit', 'exit'):
            self.stop_event.set()
        else:
            self._log('[collect] 未知标记: %r（scene/expect/hold/release/note）'
                      % line.strip())

    def run(self):
        while not self.stop_event.is_set():
            try:
                line = sys.stdin.readline()
            except Exception:
                return
            if not line:
                return
            try:
                self.handle(line)
            except Exception as e:
                self._log('[collect] 标记失败: %s' % e)


# --------------------------------------------------------------- ROS 候选
def _extract_action_fields(obj):
    """防御式提取动作候选字段，字段名以现场核实为准。

    同时适用于两种结构：

    * 话题 ``/aima/mc/common/state``（历史类型 ``aimdk_msgs/msg/McCommonState``），
      消息里有 ``info``；
    * 服务 ``/aimdk_5Fmsgs/srv/GetMcAction`` 的响应，本身就是 ``info``。

    字段：``current_action.value`` / ``action_desc`` / ``status.value`` /
    ``source``（实际可能不存在，取不到就是 None，不猜）。

    ``action_desc`` 两种位置都认：嵌在 ``current_action`` 里，或直接在 ``info``
    顶层（服务响应）。``0`` 是合法动作编号，与"字段缺失"严格区分。
    """
    def g(obj, *names):
        for n in names:
            v = getattr(obj, n, None)
            if v is not None:
                return v
        return None

    info = g(obj, 'info') or obj
    cur = g(info, 'current_action')
    value = g(cur, 'value', 'id', 'action_id') if cur is not None else None
    if value is not None and hasattr(value, 'value'):
        value = value.value
    desc = g(cur, 'action_desc', 'desc') if cur is not None else None
    if desc is None:
        desc = g(info, 'action_desc', 'desc')
    status = g(info, 'status', 'state')
    if status is not None and hasattr(status, 'value'):
        status = status.value
    source = g(info, 'source', 'source_type')
    if source is not None and hasattr(source, 'value'):
        source = source.value
    return value, desc, status, source


class RosCandidateSpy(threading.Thread):
    """只读订阅动作候选话题；rclpy/消息类型不可用就记录不可用并退出。"""

    def __init__(self, recorder, stop_event, topic='/aima/mc/common/state',
                 log=print):
        threading.Thread.__init__(self, daemon=True)
        self.recorder = recorder
        self.stop_event = stop_event
        self.topic = topic
        self._log = log
        self.available = False
        self.reason = ''
        self.node = None

    def run(self):
        try:
            import rclpy
            from rclpy.node import Node
        except Exception as e:
            self.reason = 'rclpy_unavailable: %s' % e
            self.recorder.write({'kind': 'signal', 'name': 'action_candidate',
                                 'available': False, 'reason': self.reason,
                                 'topic': self.topic})
            self._log('[collect] ROS 候选不可用：%s' % self.reason)
            return
        msg_type = None
        for mod, name in (('aimdk_msgs.msg', 'McCommonState'),
                          ('aimdk_msgs.msg', 'CommonState'),
                          ('aima_msgs.msg', 'McCommonState')):
            try:
                mod_obj = __import__(mod, fromlist=[name])
                msg_type = getattr(mod_obj, name)
                self.reason = '%s.%s' % (mod, name)
                break
            except Exception:
                continue
        if msg_type is None:
            self.reason = 'message_type_unavailable'
            self.recorder.write({'kind': 'signal', 'name': 'action_candidate',
                                 'available': False, 'reason': self.reason,
                                 'topic': self.topic})
            self._log('[collect] 找不到 McCommonState 消息类型，动作候选不可用')
            return
        try:
            rclpy.init(args=None)
            node = Node('arm_look_collect_spy')
            self.node = node

            def cb(msg):
                value, desc, status, source = _extract_action_fields(msg)
                self.recorder.write({
                    'kind': 'action', 'action_id': value, 'desc': desc,
                    'status': status, 'source': source, 'topic': self.topic,
                })

            node.create_subscription(msg_type, self.topic, cb, 10)
            self.available = True
            self.recorder.write({'kind': 'signal', 'name': 'action_candidate',
                                 'available': True, 'reason': self.reason,
                                 'topic': self.topic})
            self._log('[collect] 订阅 %s (%s) 只读' % (self.topic, self.reason))
            while not self.stop_event.is_set():
                rclpy.spin_once(node, timeout_sec=0.2)
        except Exception as e:
            self.reason = 'ros_error: %s' % e
            self.recorder.write({'kind': 'signal', 'name': 'action_candidate',
                                 'available': False, 'reason': self.reason,
                                 'topic': self.topic})
            self._log('[collect] ROS 订阅失败：%s' % e)


class RosMcActionProbe(threading.Thread):
    """只读轮询 ``GetMcAction`` 服务（不切模式、不下发动作）。

    板端 SDK 已验证的结构：``GetMcAction.Request().request = CommonRequest()``，
    响应 ``info.current_action.value`` / ``info.action_desc`` / ``info.status.value``。
    本类只记录观察到的字段，**不**回写到 ActionGate——动作起止语义未核实前
    不把候选信号当成屏蔽依据。字段缺失时记 ``available=false``。
    """

    def __init__(self, recorder, stop_event,
                 service='/aimdk_5Fmsgs/srv/GetMcAction', period=1.0,
                 timeout=1.0, log=print):
        threading.Thread.__init__(self, daemon=True)
        self.recorder = recorder
        self.stop_event = stop_event
        self.service = service
        self.period = max(0.1, float(period))
        self.timeout = max(0.1, float(timeout))
        self._log = log
        self.available = False
        self.reason = ''

    def _signal(self, ok, reason):
        self.available = ok
        self.reason = reason
        self.recorder.write({'kind': 'signal', 'name': 'mc_action_service',
                             'available': bool(ok), 'reason': reason,
                             'service': self.service})
        self._log('[collect] %s %s' % (
            self.service, '可用' if ok else '不可用：%s' % reason))

    def run(self):
        try:
            import rclpy
            from rclpy.node import Node
            from aimdk_msgs.srv import GetMcAction
        except Exception as e:
            self._signal(False, 'import_failed: %s' % e)
            return
        try:
            from aimdk_msgs.msg import CommonRequest
        except Exception:
            CommonRequest = None
        node = None
        try:
            rclpy.init(args=None)
            node = Node('arm_look_collect_mcaction')
            cli = node.create_client(GetMcAction, self.service)
            if not cli.wait_for_service(timeout_sec=2.0):
                self._signal(False, 'service_unavailable')
                return
            self._signal(True, 'ok')
            while not self.stop_event.is_set():
                req = GetMcAction.Request()
                if CommonRequest is not None:
                    try:
                        req.request = CommonRequest()
                        req.request.header.stamp = (
                            node.get_clock().now().to_msg())
                    except Exception:
                        pass
                fut = cli.call_async(req)
                deadline = time.monotonic() + self.timeout
                while not fut.done() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                if not fut.done():
                    self.recorder.write({
                        'kind': 'action', 'via': 'service',
                        'available': False, 'reason': 'timeout',
                        'service': self.service})
                    self.stop_event.wait(self.period)
                    continue
                try:
                    resp = fut.result()
                except Exception as e:
                    self.recorder.write({
                        'kind': 'action', 'via': 'service',
                        'available': False, 'reason': 'call_failed: %s' % e,
                        'service': self.service})
                    self.stop_event.wait(self.period)
                    continue
                value, desc, status, source = _extract_action_fields(resp)
                known = value in guard.KNOWN_ACTIONS if value is not None else False
                self.recorder.write({
                    'kind': 'action', 'via': 'service', 'available': True,
                    'action_id': value, 'desc': desc, 'status': status,
                    'source': source, 'known_action': bool(known),
                    'service': self.service,
                    'note': '候选信号，未接入屏蔽',
                })
                self.stop_event.wait(self.period)
        except Exception as e:
            self._signal(False, 'ros_error: %s' % e)
        finally:
            try:
                if node is not None:
                    node.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass


def main(argv=None):
    p = argparse.ArgumentParser(description='arm_look 只读采集（不动作）')
    p.add_argument('--out', required=True, help='输出 JSONL 路径（追加写）')
    p.add_argument('--duration', type=float, default=60.0,
                   help='采集秒数，0=一直采到 Ctrl-C')
    p.add_argument('--rate', type=float, default=10.0, help='关节轮询 Hz')
    p.add_argument('--joints-url', default=JOINTS_URL)
    p.add_argument('--speech-url', default=SPEECH_URL)
    p.add_argument('--status-interval', type=float, default=0.25)
    p.add_argument('--status-timeout', type=float, default=0.3)
    p.add_argument('--ros', action='store_true',
                   help='额外只读订阅 /aima/mc/common/state 动作候选')
    p.add_argument('--ros-topic', default='/aima/mc/common/state')
    p.add_argument('--ros-get-mc-action', action='store_true',
                   help='额外只读轮询 GetMcAction 服务（不切模式、不下发动作）')
    p.add_argument('--mc-action-service',
                   default='/aimdk_5Fmsgs/srv/GetMcAction')
    p.add_argument('--mc-poll', type=float, default=1.0,
                   help='GetMcAction 轮询间隔（秒）')
    p.add_argument('--hold-file', default=None,
                   help='牵手证据桥（只读）：每行 left/right/release 或'
                        ' {"side":"left","seq":3,"t":墙钟秒}')
    p.add_argument('--hold-max-age', type=float, default=0.6,
                   help='来源时间比本地老多少秒算历史/积压')
    p.add_argument('--hold-clock-skew', type=float, default=1.0,
                   help='来源时钟最多可超前本地多少秒（与 arm_look 实时一致）')
    p.add_argument('--speech-min-samples', type=int, default=1,
                   help='tts_samples 低于该值按未知处理（采零样本场景用 0）')
    p.add_argument('--expect', choices=['left', 'right', 'none'], default=None,
                   help='开场场景的期望判定（也可采集时用 expect 改）')
    p.add_argument('--scene', default='scene1', help='开场场景名')
    p.add_argument('--threshold', type=float, default=15.0)
    p.add_argument('--sustain', type=float, default=0.4)
    p.add_argument('--rearm', type=float, default=8.0)
    p.add_argument('--rearm-hold', type=float, default=1.5)
    p.add_argument('--cooldown', type=float, default=3.0)
    a = p.parse_args(argv)

    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, lambda s, f: stop.set())
        except (ValueError, OSError):
            pass

    rec = Recorder(a.out)

    def record_hold_event(kind, side, t, seq=None, **extra):
        """原始牵手事件（含松手）落盘：回放只认这些，不认判定结果。

        ``t_mono`` 到达 / ``t_sample`` 判定采样 / ``t_src`` 来源墙钟，三者分开存。
        """
        arrive = extra.get('t_arrive')
        ev = {'kind': kind, 'side': side, 'seq': seq,
              'source': extra.get('source'),
              'verified': extra.get('verified'),
              't_mono': round(float(t if arrive is None else arrive), 4),
              't_sample': round(float(t), 4)}
        if extra.get('t_src') is not None:
            try:
                ev['t_src'] = round(float(extra['t_src']), 4)
            except (TypeError, ValueError):
                pass
        rec.write(ev)

    def record_hold_skip(kind, side, seq, reason, detail):
        rec.write({'kind': 'hold_skip', 'event_kind': kind, 'side': side,
                   'seq': seq, 'reason': reason, 'detail': detail})

    speech = guard.SpeechGate(min_tts_samples=a.speech_min_samples)
    actions = guard.ActionGate()
    handhold = guard.HandHoldTracker(on_event=record_hold_event)
    common = dict(threshold=a.threshold, sustain=a.sustain, rearm=a.rearm,
                  cooldown=a.cooldown, rearm_hold=a.rearm_hold)
    det_strict = guard.LiftDetector(mode='strict', speech=speech,
                                    actions=actions, handhold=handhold,
                                    log=lambda m: rec.write(
                                        {'kind': 'log', 'msg': m}),
                                    **common)
    det_compat = guard.LiftDetector(mode='compat', speech=speech,
                                    actions=actions,
                                    log=lambda m: None, **common)

    markers = MarkerReader(rec, stop)
    markers.scene = a.scene
    markers.expect = a.expect
    rec.write({'kind': 'marker', 'event': 'scene', 'value': a.scene,
               'expect': a.expect, 'manual': True})
    markers.start()

    if a.ros:
        spy = RosCandidateSpy(rec, stop, a.ros_topic)
        spy.start()

    if a.ros_get_mc_action:
        probe = RosMcActionProbe(rec, stop, a.mc_action_service,
                                 a.mc_poll)
        probe.start()

    holder = None
    if a.hold_file:
        import arm_look  # 复用只读文件桥（不启动动作、不碰串口）
        holder = arm_look.HoldFileWatcher(
            a.hold_file, handhold,
            max_age=a.hold_max_age, max_clock_skew=a.hold_clock_skew,
            on_skip=record_hold_skip,
            log=lambda m: rec.write({'kind': 'log', 'msg': m}))
        holder.start()

    rec.write({'kind': 'meta', 'tool': 'arm_look/collect.py',
               'joints_url': a.joints_url, 'speech_url': a.speech_url,
               'ros': bool(a.ros),
               'ros_get_mc_action': bool(a.ros_get_mc_action),
               'mc_action_service': (a.mc_action_service
                                     if a.ros_get_mc_action else None),
               'hold_file': a.hold_file,
               'rate': a.rate,
               # 运行配置：回放按这份还原（采集器始终采样语音）
               'mode': 'both',
               'speech_gate': True,
               'speech_min_samples': a.speech_min_samples,
               'params': common,
               'hold_params': {'min_samples': handhold.min_samples,
                               'window': handhold.window,
                               'max_sample_age': handhold.max_sample_age,
                               'release_grace': handhold.release_grace,
                               'max_age': a.hold_max_age,
                               'clock_skew': a.hold_clock_skew},
               'note': '只读采集；人工标记仅用于事后评分；回放只认 kind=hold/'
                       'hold_release 原始事件'})

    poller = threading.Thread(
        target=_status_loop, args=(a.speech_url, speech, a.status_interval,
                                   a.status_timeout, stop), daemon=True)
    poller.start()

    t0 = time.monotonic()
    period = 1.0 / max(1.0, a.rate)
    fails = 0
    print('[collect] 写入 %s；Ctrl-C 结束。可用标记：scene/expect/hold/release/note/q'
          % os.path.abspath(a.out))
    while not stop.is_set():
        if a.duration and time.monotonic() - t0 >= a.duration:
            break
        try:
            deg, age, frames = fetch_joints(a.joints_url)
            fails = 0
        except Exception as e:
            fails += 1
            if fails in (1, 20):
                print('[collect] JOINTS_FAIL %s' % e)
            det_strict.interrupt('fetch_fail')
            det_compat.interrupt('fetch_fail')
            stop.wait(0.5)
            continue
        now = time.monotonic()
        s = det_strict.feed(deg, age, now, frames=frames)
        c = det_compat.feed(deg, age, now, frames=frames)
        rec.write({
            'kind': 'frame', 'frames': frames, 'age_s': age,
            'deg': {k: v for k, v in deg.items()
                    if 'shoulder' in k or 'elbow' in k},
            'speech': {'speaking': speech.speaking, 'enabled': speech.enabled,
                       'tts_samples': speech.tts_samples,
                       'reason': speech.reason},
            'action': {'phase': actions.phase, 'id': actions.action_id,
                       'source': actions.source},
            'hold': {'state': {'left': handhold.state('left', now),
                               'right': handhold.state('right', now)},
                     'confirmed': handhold.confirmed(now),
                     'source_connected': handhold.src_connected,
                     'note': 'decision_only_not_input'},
            'decision': {'strict': s, 'compat': c, 'reason': det_strict.reason,
                         'armed': det_strict.armed,
                         'locked': det_strict._locked,
                         'dev': det_strict.snapshot(deg).get('dev')},
        })
        stop.wait(period)

    stop.set()
    rec.write({'kind': 'meta', 'event': 'stop', 'frames_written': rec.n,
               'strict_stats': det_strict.snapshot()['stats'],
               'compat_stats': det_compat.snapshot()['stats']})
    print('[collect] 结束，共 %d 行 → %s' % (rec.n, os.path.abspath(a.out)))
    rec.close()
    return 0


def _status_loop(url, gate, interval, timeout, stop):
    while not stop.is_set():
        try:
            st = fetch_status(url, timeout)
        except Exception:
            st = None
        gate.sample(st, time.monotonic())
        stop.wait(interval)


if __name__ == '__main__':
    sys.exit(main())
