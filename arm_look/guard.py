# -*- coding: utf-8 -*-
"""arm_look 第一阶段触发守卫：纯逻辑，无 I/O，可离线回放与测试。

四层判断（全部可用 JSONL 帧序列重放）：

1. ``FrameGate``       只放行新鲜、连续、互不相同的关节帧；相同帧、
                       帧号回退、断流、关键关节缺失或非有限值一律不推进计时。
2. ``SpeechGate``      说话期间屏蔽；说完后要求该侧先稳定回位才接受新的抬手；
                       状态接口超时/未启用/无有效样本一律记为未知。
3. ``ActionGate``      已知自主动作（招手 3001、挥手 3004、讲话 3012–3014）
                       开始/进行/结束/来源未知四态；收到回执不解锁。
4. ``HandHoldTracker`` 外部牵手证据。严格模式只认它；单帧样本不算持续牵手，
                       双侧冲突算不明，短暂丢样本不算松手。

``LiftDetector`` 两种模式共用 ``feed(deg, age_s, now, frames)`` 接口：

* ``mode='compat'`` 只靠角度 + 屏蔽（旧算法：两侧最大偏差决定候选与解锁），
  仍可能被自主动作或摆臂误触发，**仅供回归对照，不要当正式方案**。
* ``mode='strict'`` 每侧独立计时，整次互动只锁一侧；必须同时满足
  「同侧角度候选持续」+「新鲜连续的牵手证据」才触发一次。

本模块不 import rclpy、不打开串口、不发起任何 HTTP 请求。
"""
from __future__ import annotations

import math
import statistics
import time

SIDE_JOINTS = {
    'left': ('left_shoulder_pitch_joint', 'left_shoulder_roll_joint'),
    'right': ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint'),
}
REQUIRED_JOINTS = tuple(j for side in ('left', 'right')
                        for j in SIDE_JOINTS[side])
OBS_JOINTS = REQUIRED_JOINTS + (
    'left_shoulder_yaw_joint', 'right_shoulder_yaw_joint',
    'left_elbow_pitch_joint', 'right_elbow_pitch_joint',
)
# 自然下垂门槛（2026-12-06 收紧）：实测真下垂 roll≈13°/pitch≈1°/yaw≈0.5°；
# 旧 30° 门槛曾被"被扶着微抬"的手臂（roll 27.9°/pitch 22.2°）骗过，污染基线。
NATURAL_ROLL = 20.0
NATURAL_YAW = 10.0
NATURAL_PITCH = 15.0

# 已在 DDC 工作区核对的自主动作编号（Q1 预设动作，见 docs/09_舵机协议.md 与
# joint-web 的记录）。3012–3014 是说话伴随动作。
KNOWN_ACTIONS = {
    3001: 'wave_hello',
    3004: 'wave',
    3012: 'talk_3012',
    3013: 'talk_3013',
    3014: 'talk_3014',
}


def _finite(v):
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def natural_pose(deg):
    """手臂自然下垂才允许校准，避免把抬起的姿势当成基准。"""
    for side in ('left', 'right'):
        for axis, lim in (('roll', NATURAL_ROLL), ('yaw', NATURAL_YAW),
                          ('pitch', NATURAL_PITCH)):
            n = '%s_shoulder_%s_joint' % (side, axis)
            if n in deg and abs(deg[n]) > lim:
                return False
    return True


class Verdict(object):
    """帧校验结果。interrupt=True 表示该帧打断了连续计时。"""

    __slots__ = ('ok', 'reason', 'interrupt')

    def __init__(self, ok, reason='ok', interrupt=False):
        self.ok = ok
        self.reason = reason
        self.interrupt = interrupt

    def __repr__(self):
        return 'Verdict(ok=%r, reason=%r, interrupt=%r)' % (
            self.ok, self.reason, self.interrupt)


class FrameGate(object):
    """关节帧新鲜度与连续性闸门。

    - ``frames`` 相同 → ``duplicate_frame``（关节没有真的更新，不推进计时）
    - ``frames`` 回退 → ``frame_reset``（关节服务重启/重连）
    - 两次放行间隔 > ``max_gap`` → ``gap``（断流，不能把断流算进持续计时）
    - ``age_s`` 缺失或 > ``max_age`` → ``stale_age``
    - 关键关节缺失 / NaN / inf → ``missing_joint`` / ``non_finite``
    - ``frames`` 允许跳号（正常轮询会丢帧），只要求严格递增。
    """

    def __init__(self, max_age=1.0, max_gap=0.6, required=REQUIRED_JOINTS):
        self.max_age = float(max_age)
        self.max_gap = float(max_gap)
        self.required = tuple(required)
        self.last_frames = None
        self.last_ok_t = None
        self.counts = {'ok': 0, 'duplicate': 0, 'reset': 0, 'gap': 0,
                       'stale': 0, 'bad': 0}

    def reset(self):
        self.last_frames = None
        self.last_ok_t = None

    def check(self, deg, age_s, frames, now):
        if not deg:
            self.counts['bad'] += 1
            return Verdict(False, 'no_data', True)
        missing = [n for n in self.required if n not in deg]
        if missing:
            self.counts['bad'] += 1
            return Verdict(False, 'missing_joint:%s' % ','.join(missing), True)
        bad = [n for n in self.required if not _finite(deg[n])]
        if bad:
            self.counts['bad'] += 1
            return Verdict(False, 'non_finite:%s' % ','.join(bad), True)
        if age_s is None or not _finite(age_s) or float(age_s) > self.max_age:
            self.counts['stale'] += 1
            return Verdict(False, 'stale_age', True)
        if frames is not None:
            try:
                frames = int(frames)
            except (TypeError, ValueError):
                self.counts['bad'] += 1
                return Verdict(False, 'bad_frames', True)
            if self.last_frames is not None:
                if frames == self.last_frames:
                    self.counts['duplicate'] += 1
                    return Verdict(False, 'duplicate_frame', True)
                if frames < self.last_frames:
                    self.last_frames = frames
                    self.last_ok_t = None
                    self.counts['reset'] += 1
                    return Verdict(False, 'frame_reset', True)
            self.last_frames = frames
        if self.last_ok_t is not None and now - self.last_ok_t > self.max_gap:
            self.last_ok_t = now
            self.counts['gap'] += 1
            return Verdict(False, 'gap', True)
        self.last_ok_t = now
        self.counts['ok'] += 1
        return Verdict(True, 'ok', False)


class SpeechGate(object):
    """说话状态门：只读 ``GET /status`` 的 speaking/enabled/tts_samples。

    ``sample(None)`` 表示请求失败/超时；``enabled=False`` 或字段非法同样记为
    未知。未知时默认按"可能正在说话"处理（阻断），因为本阶段宁可漏触。
    """

    def __init__(self, max_age=1.0, block_on_unknown=True, min_tts_samples=1):
        self.max_age = float(max_age)
        self.block_on_unknown = bool(block_on_unknown)
        self.min_tts_samples = max(0, int(min_tts_samples))
        self.speaking = None      # True / False / None(未知)
        self.enabled = None
        self.tts_samples = 0
        self.updated_at = None
        self.reason = 'no_sample'
        self.transitions = 0
        self.restarts = 0         # tts_samples 计数器回退次数（服务重启）
        self._peak_samples = 0

    def sample(self, status, now):
        """status: dict 或 None（None=取不到）。

        ``tts_samples`` 是判断"服务到底有没有正常工作"的依据：
        ``enabled=true, speaking=false, tts_samples=0`` 说明还没收到过任何
        有效语音样本（刚启动/刚重启/接口异常），一律按未知处理并阻断，
        不能当成"安静"。
        """
        if status is None:
            self.speaking = None
            self.reason = 'status_unavailable'
            self.updated_at = now
            return
        if not isinstance(status, dict):
            self.speaking = None
            self.reason = 'status_invalid'
            self.updated_at = now
            return
        en = status.get('enabled')
        self.enabled = en if isinstance(en, bool) else None
        try:
            n = int(status.get('tts_samples'))
        except (TypeError, ValueError):
            n = None
        if n is None or n < 0:
            self.speaking = None
            self.reason = 'tts_samples_invalid'
            self.updated_at = now
            return
        if n < self.tts_samples:
            # 计数器回退 = 服务重启过：样本证据不再可信
            self.restarts += 1
        self.tts_samples = n
        self._peak_samples = max(self._peak_samples, n)
        if self.enabled is False:
            self.speaking = None
            self.reason = 'service_disabled'
            self.updated_at = now
            return
        sp = status.get('speaking')
        if not isinstance(sp, bool):
            self.speaking = None
            self.reason = 'speaking_field_invalid'
            self.updated_at = now
            return
        if self.tts_samples < self.min_tts_samples:
            # 未收到有效语音样本：既不能证明在说话，也不能证明安静
            self.speaking = None
            self.reason = 'no_tts_samples'
            self.updated_at = now
            return
        if sp != self.speaking:
            self.transitions += 1
        self.speaking = sp
        self.reason = 'speaking' if sp else 'silent'
        self.updated_at = now

    def known(self, now=None):
        if self.speaking is None:
            return False
        if (now is not None and self.updated_at is not None
                and now - self.updated_at > self.max_age):
            return False
        return True

    def blocked(self, now=None):
        if self.known(now):
            return bool(self.speaking)
        return bool(self.block_on_unknown)


class ActionGate(object):
    """已知自主动作门。

    接口故意做成"可被任意来源驱动"：动作发起端不在本仓库，现场若拿不到事件，
    就只保留适配接口（``source`` 记 ``unknown``），并在报告里列为未接通。

    四态：``idle`` / ``active`` / ``release_pending`` / ``unknown``。
    收到请求回执（``ack``）**不会**解除屏蔽——回执只代表指令被接收，不代表动作做完。
    """

    STATUS_END = ('idle', 'end', 'ended', 'done', 'finished', 'complete',
                  'completed', 'stop', 'stopped')
    STATUS_ACTIVE = ('active', 'running', 'executing', 'start', 'started',
                     'playing')

    def __init__(self, known=None, release_hold=1.5):
        self.known = dict(known or KNOWN_ACTIONS)
        self.release_hold = float(release_hold)
        self.phase = 'idle'
        self.action_id = None
        self.action_name = None
        self.source = None          # 'event' / 'ros' / 'unknown'
        self.src_connected = False
        self.started_at = None
        self.ended_at = None
        self.last_ack = None
        self.counts = {'active': 0, 'ack_ignored': 0, 'unknown_source': 0}

    # -- 事件式入口（推荐给动作发起端直接调用） --
    def start(self, action_id=None, source='event', now=0.0):
        self.phase = 'active'
        self.action_id = action_id
        self.action_name = self.known.get(action_id, str(action_id))
        self.source = source
        self.started_at = now
        self.ended_at = None
        if source == 'event':
            self.src_connected = True
        if source == 'unknown':
            self.counts['unknown_source'] += 1
        self.counts['active'] += 1

    def running(self, action_id=None, source='event', now=0.0):
        if self.phase != 'active':
            self.start(action_id, source, now)

    def end(self, action_id=None, source='event', now=0.0):
        if self.phase == 'active':
            self.phase = 'release_pending'
            self.ended_at = now

    def ack(self, action_id=None, now=0.0):
        """请求回执：只记录，绝不当成动作结束。"""
        self.last_ack = (action_id, now)
        self.counts['ack_ignored'] += 1

    def mark_released(self):
        if self.phase == 'release_pending':
            self.phase = 'idle'
            self.action_id = None
            self.action_name = None
            self.ended_at = None

    # -- 轮询式入口（/aima/mc/common/state 或 GetMcAction） --
    def from_status(self, action_id=None, status=None, source='ros', now=0.0):
        """按状态串/数值推进。字段语义未核实前只接受明确的 active/end。"""
        self.source = source
        if isinstance(status, (int, float)) and not isinstance(status, bool):
            status = str(status)
        s = (status or '').strip().lower()
        if s in self.STATUS_ACTIVE:
            self.running(action_id, source, now)
        elif s in self.STATUS_END:
            self.end(action_id, source, now)
        else:
            # 未知状态：保守地保持当前屏蔽，不清除
            self.phase = 'unknown' if self.phase == 'idle' else self.phase

    def blocked(self):
        return self.phase in ('active', 'release_pending', 'unknown')


class HandHoldTracker(object):
    """外部"实际牵手"证据，三态：``held`` / ``released`` / ``unknown``。

    ``update(side, now, seq=..., valid=True, t_src=..., t_arrive=...)``
        有效握手样本。``now`` 是**判定使用的采样时刻**（到达时间减样本年龄），
        新鲜度按它算；``t_arrive`` 是实际读到该行的时刻（只用于落盘）。``seq``
        严格递增、时间戳严格前进才算新样本；同时给了来源时间和序号时**两者都
        要验新**（同一采样时刻的重复上报不能拼成持续牵手）。旧样本不能用新的
        肩角帧"续命"。本地单调时间与来源墙钟**分开校验**，所以只带序号的
        松手不会被当成乱序。

    ``release(side=None, now=...)``
        明确的松手事件（``holding:false`` / ``release``）。松手锁存到该侧出现
        新的握手样本为止，并**清掉该侧的旧样本**：松手前后不能拼计数。

    ``invalidate(side=None, now=...)``
        来源明确说"此刻数据无效"（``valid:false``）：撤销确认、清样本，但
        **不算松手**——它只把该侧变成 ``unknown``，锁定状态不会被它解开。

    ``state(side, now)``
        * ``held``    ：``release_grace`` 内还有该侧新鲜样本（短暂丢样本仍是牵住）；
        * ``released``：见到过比握手更新的松手事件；
        * ``unknown`` ：既没有新鲜样本也没有松手事件，或最近一次是"失效"。
          **未知不等于松手**——锁定期间遇到 unknown 必须保持锁定。

    ``confirmed(now)``：状态为 ``held``、窗口内同侧样本 ≥ ``min_samples``、
    且没有对侧样本才返回该侧；单帧、双侧冲突、过期一律 None。
    """

    HELD = 'held'
    RELEASED = 'released'
    UNKNOWN = 'unknown'

    def __init__(self, min_samples=3, window=0.8, max_sample_age=0.6,
                 release_grace=1.5, on_event=None):
        self.min_samples = int(min_samples)
        self.window = float(window)
        self.max_sample_age = float(max_sample_age)
        self.release_grace = float(release_grace)
        self.samples = []          # [(t, side)]
        self.last_seq = None
        self.last_time = {'left': None, 'right': None}   # 本地单调（判定时刻）
        self.last_src_time = {'left': None, 'right': None}  # 来源墙钟
        self.last_seen = {'left': None, 'right': None}
        self.released_at = {'left': None, 'right': None}
        self.last_release_seen = {'left': None, 'right': None}
        self.invalidated_at = {'left': None, 'right': None}
        self.src_connected = False
        self._on_event = on_event
        self.counts = {'accepted': 0, 'rejected': 0, 'conflicts': 0,
                       'releases': 0, 'resets': 0, 'invalidated': 0}

    # -- 记录用回调：把原始证据事件原样交给采集器（不参与判定） --
    def _emit(self, kind, side, now, seq=None, t_arrive=None, **extra):
        if self._on_event is None:
            return
        try:
            self._on_event(kind=kind, side=side, t=now, seq=seq,
                           t_arrive=t_arrive, **extra)
        except Exception:
            pass

    def _seq_ok(self, seq, now, t_src=None, sides=('left', 'right')):
        """本地时刻/来源墙钟各自严格前进 + 序号严格递增。

        两类时间刻度不同（单调秒 vs Unix 秒），**必须分开比**：松手带 ``seq``
        不带 ``t`` 时只用本地时刻，不会被上一轮来源时间误判成乱序。
        时间按侧分别记：同一时刻左右各上报一条是合法的（两侧冲突需要两边
        都有样本）；同一侧同一时刻的重复上报不算持续牵手。
        """
        try:
            ts = float(now)
        except (TypeError, ValueError):
            return False
        for s in sides:
            lt = self.last_time.get(s)
            if lt is not None and ts <= lt:
                return False
        src = None
        if t_src is not None:
            try:
                src = float(t_src)
            except (TypeError, ValueError):
                return False
            for s in sides:
                ls = self.last_src_time.get(s)
                if ls is not None and src <= ls:
                    return False
        if seq is not None:
            try:
                seq = int(seq)
            except (TypeError, ValueError):
                return False
            if self.last_seq is not None and seq <= self.last_seq:
                return False
            self.last_seq = seq
        for s in sides:
            self.last_time[s] = ts
            if src is not None:
                self.last_src_time[s] = src
        return True

    def update(self, side, now, seq=None, valid=True, source='event',
               t_src=None, t_arrive=None):
        if not valid or side not in ('left', 'right'):
            return self.invalidate(side if side in ('left', 'right') else None,
                                   now=now, seq=seq, source=source,
                                   t_src=t_src, t_arrive=t_arrive)
        if not self._seq_ok(seq, now, t_src, (side,)):
            self.counts['rejected'] += 1
            return False
        if source in ('event', 'file', 'ros'):
            self.src_connected = True
        self.samples.append((now, side))
        self.samples = [s for s in self.samples if now - s[0] <= self.window]
        self.last_seen[side] = now
        # released_at / invalidated_at 保留为"最后一次明确事件"的历史：
        # 新样本时间更晚就算 held，两个事件之间的瞬间仍然按事件本身算。
        self.counts['accepted'] += 1
        self._emit('hold', side, now, seq, source=source, t_src=t_src,
                   t_arrive=t_arrive)
        return True

    def release(self, side=None, now=0.0, seq=None, source='event',
                verified=True, t_src=None, t_arrive=None):
        """明确的"已松手"。side=None 表示两侧都松开。"""
        sides = ('left', 'right') if side not in ('left', 'right') else (side,)
        if not self._seq_ok(seq, now, t_src, sides):
            self.counts['rejected'] += 1
            return False
        # 松手后该侧从 0 重新计数：松手前后的样本不得拼接
        self.samples = [s for s in self.samples if s[1] not in sides]
        for s in sides:
            self.released_at[s] = now
            self.last_release_seen[s] = now
        if source in ('event', 'file', 'ros'):
            self.src_connected = True
        self.counts['releases'] += 1
        self._emit('hold_release',
                   side if side in ('left', 'right') else None,
                   now, seq, source=source, verified=bool(verified),
                   t_src=t_src, t_arrive=t_arrive)
        return True

    def invalidate(self, side=None, now=0.0, seq=None, source='event',
                   t_src=None, t_arrive=None):
        """数据失效：撤销该侧确认，但**不是**松手、不解锁。"""
        sides = ('left', 'right') if side not in ('left', 'right') else (side,)
        if not self._seq_ok(seq, now, t_src, sides):
            self.counts['rejected'] += 1
            return False
        self.samples = [s for s in self.samples if s[1] not in sides]
        for s in sides:
            self.invalidated_at[s] = now
        self.counts['invalidated'] += 1
        self._emit('hold_invalid',
                   side if side in ('left', 'right') else None,
                   now, seq, source=source, t_src=t_src, t_arrive=t_arrive)
        return True

    def state(self, side, now):
        seen = self.last_seen.get(side)
        rel = self.released_at.get(side)
        inv = self.invalidated_at.get(side)
        newest = [t for t in (seen, rel, inv) if t is not None]
        if not newest:
            return self.UNKNOWN
        top = max(newest)
        if inv is not None and inv >= top:
            return self.UNKNOWN        # 失效晚于一切：未知，不解锁
        if rel is not None and rel >= top:
            return self.RELEASED
        if now - seen <= self.release_grace:
            return self.HELD
        return self.UNKNOWN

    def confirmed(self, now):
        fresh = [s for s in self.samples if now - s[0] <= self.max_sample_age]
        if not fresh:
            return None
        sides = set(s[1] for s in fresh)
        if len(sides) != 1:
            self.counts['conflicts'] += 1
            return None
        if len(fresh) < self.min_samples:
            return None
        side = fresh[-1][1]
        return side if self.state(side, now) == self.HELD else None

    def still_held(self, side, now):
        """短暂丢样本不算松手：grace 内见过该侧就仍算牵着。"""
        return self.state(side, now) == self.HELD

    def clear(self):
        self.samples = []

    def reset_source(self):
        """证据源重建（文件被截断/进程重启）：清序号与已见样本。

        锁定状态不在这里解除——检测器仍要求明确松手才解锁。
        """
        self.samples = []
        self.last_seq = None
        self.last_time = {'left': None, 'right': None}
        self.last_src_time = {'left': None, 'right': None}
        self.last_seen = {'left': None, 'right': None}
        self.released_at = {'left': None, 'right': None}
        self.last_release_seen = {'left': None, 'right': None}
        self.invalidated_at = {'left': None, 'right': None}
        self.counts['resets'] += 1


class LiftDetector(object):
    """抬手检测器。

    compat 模式保留 d9cf039 的算法（两侧最大偏差决定候选与解锁），用于回归
    对照；strict 模式按侧独立计时并要求新鲜连续的牵手证据。
    """

    def __init__(self, threshold=15.0, sustain=0.4, rearm=8.0,
                 cooldown=3.0, calib_s=2.0, recalib_after=30.0,
                 rearm_hold=1.5, mode='compat', max_age=1.0, max_gap=0.6,
                 speech=None, actions=None, handhold=None, log=None,
                 release_hold=None):
        self.threshold = float(threshold)
        self.sustain = float(sustain)
        self.rearm = float(rearm)
        self.cooldown = float(cooldown)
        self.calib_s = float(calib_s)
        self.recalib_after = float(recalib_after)
        self.rearm_hold = float(rearm_hold)
        self.release_hold = float(release_hold if release_hold is not None
                                  else rearm_hold)
        self.mode = mode
        self.speech = speech
        self.actions = actions
        self.handhold = handhold
        self._log = log or (lambda msg: print(msg, flush=True))
        self.gate = FrameGate(max_age=max_age, max_gap=max_gap)

        self.baseline = None
        self._samples = []
        self._calib_t0 = None
        self._wait_logged = -1e9

        self._above_since = None
        self._above_side = None
        self._back_since = None
        self._disarmed_since = None
        self._done_at = -1e9
        self.armed = True
        self.last_trigger = -1e9
        self._locked = None
        self._cand_since = {'left': None, 'right': None}
        self._low_since = {'left': None, 'right': None}
        self._pending_release = {'left': False, 'right': False}
        self._action_sides = set()
        self._prev_speech = False
        self._prev_action = False
        self._last_deg = None
        self._last_skip_log = -1e9
        self.reason = 'init'
        self.stats = {
            'triggers': {'left': 0, 'right': 0},
            'rejected_frames': 0,
            'interrupts': 0,
            'blocked_speech': 0,
            'blocked_action': 0,
            'strict_no_evidence': 0,
            'strict_other_side': 0,
            'speech_missed': 0,
            'ambiguous_sides': 0,
            'rearm': 0,
            'recalib': 0,
            'lock_hold_held': 0,
            'lock_hold_unknown': 0,
            'release_pending_skips': 0,
        }

    # ------------------------------------------------------------------ util
    def _logmsg(self, msg):
        try:
            self._log(msg)
        except Exception:
            pass

    def deviations(self, deg):
        out = {}
        for side, names in SIDE_JOINTS.items():
            vals = [abs(deg[n] - self.baseline[n])
                    for n in names if n in deg and n in self.baseline]
            out[side] = max(vals) if vals else 0.0
        return out

    def _clear_candidates(self):
        self._above_since = None
        self._above_side = None
        self._cand_since = {'left': None, 'right': None}

    def _interrupt(self, reason):
        """断流/重复帧/坏帧：清掉所有连续计时，不改变锁定与基线。"""
        self.stats['rejected_frames'] += 1
        self._clear_candidates()
        self._back_since = None
        self._low_since = {'left': None, 'right': None}
        self._samples = []
        self._calib_t0 = None
        self.reason = 'interrupt:' + reason
        self.stats['interrupts'] += 1

    def notify_done(self, now):
        """动作线程结束：静默期与回位计时都从这里重新开始。"""
        self._done_at = now
        self._back_since = None
        self._clear_candidates()
        self._low_since = {'left': None, 'right': None}
        self._action_sides = set()
        # 动作结束时手可能还举着：两侧都要先稳定回位，才接受下一轮
        self._pending_release = {'left': True, 'right': True}

    def interrupt(self, reason='external'):
        """外部断流（如关节 HTTP 请求失败）：清连续计时，不动锁定与基线。"""
        self._interrupt(reason)

    # --------------------------------------------------------------- 校准
    def _try_calibrate(self, deg, now):
        if not natural_pose(deg):
            self._calib_t0 = None
            self._samples = []
            if now - self._wait_logged >= 5.0:
                self._wait_logged = now
                self._logmsg('WAIT_NATURAL_POSE (arms down to calibrate)')
            return None
        if self._calib_t0 is None:
            self._calib_t0 = now
        self._samples.append(deg)
        if now - self._calib_t0 >= self.calib_s and len(self._samples) >= 5:
            keys = set.intersection(*[set(d) for d in self._samples])
            self.baseline = {
                k: statistics.median(d[k] for d in self._samples)
                for k in keys}
            self._logmsg('CALIBRATED baseline=%s' % (
                {k: round(v, 1) for k, v in self.baseline.items()
                 if 'shoulder' in k},))
        return None

    # --------------------------------------------------------------- 屏蔽
    def _sync_speech(self, now):
        if self.speech is None:
            return
        # 按"是否屏蔽"而不是"是否在说话"跟踪：说话→未知→安静 的变化都要
        # 清候选并要求重新回位；否则状态一恢复就可能把讲话期间举着的手补播。
        blocked = bool(self.speech.blocked(now))
        if blocked == self._prev_speech:
            return
        self._prev_speech = blocked
        self._clear_candidates()
        self._pending_release = {'left': True, 'right': True}
        if blocked:
            self._logmsg('SPEECH_BLOCK_ON reason=%s candidates cleared'
                         % getattr(self.speech, 'reason', 'n/a'))
        else:
            self._logmsg('SPEECH_OFF hold-release-pending (need rearm)')

    def _sync_action(self, now, dev):
        if self.actions is None:
            return
        act = bool(self.actions.blocked())
        if act and self.actions.phase == 'active' and dev:
            # 记住动作期间抬起过的侧，动作结束要它们逐个稳定回位
            for side in ('left', 'right'):
                if dev[side] > self.rearm:
                    self._action_sides.add(side)
        if act != self._prev_action:
            self._clear_candidates()
            self._pending_release = {'left': True, 'right': True}
            if act:
                self._logmsg('ACTION_ON phase=%s id=%s candidates cleared'
                             % (self.actions.phase, self.actions.action_id))
            else:
                self._logmsg('ACTION_OFF hold-release-pending (need rearm)')
            self._prev_action = act
        if self.actions.phase == 'release_pending' and dev:
            need = self._action_sides or set()
            ok = all(self._low_since[s] is not None
                     and now - self._low_since[s] >= self.release_hold
                     for s in need)
            if ok and not self._pending_release['left'] \
                    and not self._pending_release['right']:
                self.actions.mark_released()
                self._action_sides = set()
                self._logmsg('ACTION_RELEASED (arms back to rest)')

    def _block_reason(self, now):
        if self.speech is not None and self.speech.blocked(now):
            self.stats['blocked_speech'] += 1
            # 讲话期间确有可信牵手信号：单独统计漏触，且不补播
            if self.handhold is not None and self.handhold.confirmed(now):
                self.stats['speech_missed'] += 1
            return 'speech' if self.speech.known(now) else 'speech_unknown'
        if self.actions is not None and self.actions.blocked():
            self.stats['blocked_action'] += 1
            return 'action:%s' % self.actions.phase
        return None

    # --------------------------------------------------------------- 回位
    def _update_low(self, dev, now):
        for side in ('left', 'right'):
            if dev[side] < self.rearm:
                if self._low_since[side] is None:
                    self._low_since[side] = now
            else:
                self._low_since[side] = None
        for side in ('left', 'right'):
            if self._pending_release[side]:
                since = self._low_since[side]
                if since is not None and now - since >= self.release_hold:
                    self._pending_release[side] = False
                    self._logmsg('RELEASE_OK %s (hand down, accept next lift)'
                                 % side)

    def _try_release(self, dev, now):
        """锁定态下的解锁判断。"""
        if self.mode == 'strict':
            side = self._locked
            if side is None:
                return
            if self._pending_release[side]:
                return
            since = self._low_since[side]
            if since is None or now - since < self.rearm_hold:
                return
            if self.handhold is not None:
                st = self.handhold.state(side, now)
                if st != HandHoldTracker.RELEASED:
                    # held / unknown 都不能当松手：未知期间保持锁定且不补播
                    self.stats['lock_hold_' + st] += 1
                    self.reason = 'locked_hold_%s' % st
                    return
            self._locked = None
            self.armed = True
            self._disarmed_since = None
            self._back_since = None
            self.stats['rearm'] += 1
            self._logmsg('REARMED %s (hand back, held %.1fs)' % (side, self.rearm_hold))
            return

        # compat：沿用旧算法，两侧最大偏差低于 rearm 才算回位
        if max(dev.values()) < self.rearm:
            if self._back_since is None:
                self._back_since = now
            elif now - self._back_since >= self.rearm_hold:
                self.armed = True
                self._locked = None
                self._above_since = None
                self._above_side = None
                self._disarmed_since = None
                self._back_since = None
                self.stats['rearm'] += 1
                self._logmsg('REARMED (hand back, held %.1fs)' % self.rearm_hold)
                return
        else:
            self._back_since = None
        # 脏基线自愈：迟迟回不到基线附近、但姿势已是自然下垂 → 重采基线
        if (self._disarmed_since is not None
                and self._back_since is None
                and now - self._disarmed_since >= self.recalib_after
                and natural_pose(self._last_deg or {})):
            self._logmsg('RECALIB (baseline stale, arms natural)')
            self.baseline = None
            self._samples = []
            self._calib_t0 = None
            self._disarmed_since = None
            self._above_since = None
            self._above_side = None
            self._back_since = None
            self._low_since = {'left': None, 'right': None}
            self.armed = True
            self._locked = None
            self.stats['recalib'] += 1

    # --------------------------------------------------------------- 触发
    def _trigger(self, side, dev, now):
        self.armed = False
        self._locked = side
        self._disarmed_since = now
        self._back_since = None
        self.last_trigger = now
        self._clear_candidates()
        self.stats['triggers'][side] += 1
        self.reason = 'trigger:%s' % side
        self._logmsg('TRIGGER %s dev=%.1f deg mode=%s'
                     % (side, dev.get(side, 0.0), self.mode))
        return side

    def _compat_trigger(self, dev, now):
        side = max(dev, key=dev.get)
        if dev[side] <= self.threshold:
            self._clear_candidates()
            self.reason = 'below_threshold'
            return None
        if self._pending_release[side]:
            # 讲话/动作刚结束但该侧还没稳定回位：不得补播（旧版漏了这个判断，
            # 会出现"说完话立刻转头"）。另一侧的 pending 不影响本侧。
            self._above_since = None
            self._above_side = None
            self.stats['release_pending_skips'] += 1
            self.reason = 'release_pending:%s' % side
            return None
        if self._above_side != side or self._above_since is None:
            self._above_side = side
            self._above_since = now
            self.reason = 'candidate:%s' % side
        elif now - self._above_since >= self.sustain:
            return self._trigger(side, dev, now)
        return None

    def _strict_trigger(self, dev, now):
        ev = self.handhold.confirmed(now) if self.handhold is not None else None
        if ev is None:
            # 没有可靠证据：保持静默，但角度候选继续计时——证据一到就能用
            # 已经观察到的持续时长，不必再等一个 sustain。帧新鲜度由 FrameGate 保证。
            for side in ('left', 'right'):
                if dev[side] > self.threshold:
                    if self._cand_since[side] is None:
                        self._cand_since[side] = now
                else:
                    self._cand_since[side] = None
            self.stats['strict_no_evidence'] += 1
            self.reason = 'strict_no_hold_evidence'
            if self.handhold is not None and self.handhold.last_seq is not None:
                other = [s for s in ('left', 'right')
                         if dev[s] > self.threshold]
                if other:
                    self.stats['strict_other_side'] += 1
            if now - self._last_skip_log >= 5.0:
                self._last_skip_log = now
                self._logmsg('STRICT_SKIP no fresh hold evidence '
                             'dev=(L%.1f,R%.1f) speech=%s action=%s'
                             % (dev['left'], dev['right'],
                                getattr(self.speech, 'reason', 'n/a'),
                                getattr(self.actions, 'phase', 'n/a')))
            return None
        side = ev
        if self._pending_release[side]:
            self._cand_since[side] = None
            self.reason = 'release_pending:%s' % side
            return None
        if dev[side] <= self.threshold:
            self._cand_since[side] = None
            self.reason = 'below_threshold:%s' % side
            return None
        if self._cand_since[side] is None:
            self._cand_since[side] = now
            self.reason = 'candidate:%s' % side
            return None
        if now - self._cand_since[side] >= self.sustain:
            # 双侧同时超阈且证据只在一侧：证据侧优先，但记录一次不明计数
            other = 'right' if side == 'left' else 'left'
            if dev[other] > self.threshold:
                self.stats['ambiguous_sides'] += 1
            return self._trigger(side, dev, now)
        self.reason = 'sustain:%s' % side
        return None

    # ----------------------------------------------------------------- feed
    def feed(self, deg, age_s, now, frames=None):
        v = self.gate.check(deg, age_s, frames, now)
        if not v.ok:
            if v.interrupt:
                self._interrupt(v.reason)
            else:
                self.reason = v.reason
                self.stats['rejected_frames'] += 1
            return None

        self._last_deg = deg
        self._sync_speech(now)

        if self.baseline is None:
            return self._try_calibrate(deg, now)

        dev = self.deviations(deg)
        self._sync_action(now, dev)
        self._update_low(dev, now)

        if not self.armed or self._locked is not None:
            self._try_release(dev, now)
            return None

        block = self._block_reason(now)
        if block:
            self._clear_candidates()
            self.reason = 'blocked:' + block
            return None

        quiet_until = max(self.last_trigger, self._done_at) + self.cooldown
        if now < quiet_until:
            self._clear_candidates()
            self.reason = 'cooldown'
            return None

        if self.mode == 'strict':
            return self._strict_trigger(dev, now)
        return self._compat_trigger(dev, now)

    # ------------------------------------------------------------ 观测接口
    def snapshot(self, deg=None, now=None):
        """给采集/日志用的只读快照。"""
        out = {
            'mode': self.mode,
            'armed': self.armed,
            'locked': self._locked,
            'baseline_ready': self.baseline is not None,
            'reason': self.reason,
            'pending_release': dict(self._pending_release),
            'candidate_since': dict(self._cand_since),
            'stats': {k: (dict(v) if isinstance(v, dict) else v)
                      for k, v in self.stats.items()},
        }
        if self.baseline is not None and deg:
            out['dev'] = {k: round(v, 2) for k, v in self.deviations(deg).items()}
        return out


def now_mono():
    return time.monotonic()
