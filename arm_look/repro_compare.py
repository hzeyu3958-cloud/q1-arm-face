# -*- coding: utf-8 -*-
"""复现复验清单里的 4 个误触发场景 + 3 个回放缺陷（离屏、可对任意版本跑）。

同一个脚本跑两遍就能得到「修正前后」对照::

    # 修正前（2552fee）
    git archive --format=tar -o old.tar 2552fee && mkdir old && tar -xf old.tar -C old
    python3 old/arm_look/repro_compare.py --pkg old

    # 修正后（当前工作区）
    python3 arm_look/repro_compare.py

每个场景只做一件事：喂同样的帧、同样的信号，打印结果。脚本自己不做判断，
输出里的 ``triggers`` / ``unlock`` / ``replay`` 就是现场会看到的行为。

不连板子、不碰串口、不写仓库以外的文件（临时 JSONL 落在系统临时目录）。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile

STEP = 0.1
WALL0 = 1765000000.0
SILENT = {'speaking': False, 'enabled': True, 'tts_samples': 20}
SPEAKING = {'speaking': True, 'enabled': True, 'tts_samples': 20}
NO_TTS = {'speaking': False, 'enabled': True, 'tts_samples': 0}


def pose(roll_l=13.0, pitch_l=1.0, roll_r=-13.0, pitch_r=-1.0, yaw=0.5):
    return {
        'left_shoulder_roll_joint': roll_l,
        'left_shoulder_pitch_joint': pitch_l,
        'left_shoulder_yaw_joint': yaw,
        'right_shoulder_roll_joint': roll_r,
        'right_shoulder_pitch_joint': pitch_r,
        'right_shoulder_yaw_joint': yaw,
    }


REST = pose()
PULL_L = pose(roll_l=47.0, pitch_l=20.0)
PULL_R = pose(roll_r=-47.0, pitch_r=-20.0)


class World(object):
    """把某个版本的 arm_look 模块装进来。"""

    def __init__(self, root):
        pkg = os.path.join(root, 'arm_look')
        if not os.path.isdir(pkg):
            pkg = root
        sys.path.insert(0, pkg)
        import guard
        import replay
        self.guard, self.replay = guard, replay
        # 三态 state() 是本次修正新加的；没有它就走旧口径
        self.new = hasattr(guard.HandHoldTracker, 'state')
        try:
            import arm_look as arm
        except ImportError:
            arm = None
        self.arm = arm

    def watcher(self, path, tracker):
        if self.new:
            W = self.arm.HoldFileWatcher
            return W(path, tracker, max_age=0.6, max_clock_skew=5.0)
        return self.arm.HoldFileWatcher(path, tracker)

    def poll(self, w, t, wall):
        if self.new:
            return w.poll_once(now=t, wall=wall)
        return w.poll_once()


class Rig(object):
    """一拍一拍喂帧：语音样本 + 牵手文件轮询 + 关节点。"""

    def __init__(self, w, mode='strict'):
        g = w.guard
        self.w = w
        if not w.new and w.arm is not None:
            # 旧版 watcher 用的是真实 time.monotonic()；为了让场景可重复，
            # 把它接到虚拟时钟上（不影响被测逻辑）。
            w.arm.time = _Clock(self)
        self.speech = g.SpeechGate()
        self.actions = g.ActionGate()
        self.hold = g.HandHoldTracker()
        self.det = g.LiftDetector(mode=mode, speech=self.speech,
                                  actions=self.actions, handhold=self.hold,
                                  log=lambda m: None)
        self.t = 0.0
        self.wall = WALL0
        self.frames = 0
        self.sides = []

    def step(self, p, watcher=None, speech=SILENT, append=None):
        self.speech.sample(speech, self.t)
        if append:
            write(self.w, watcher.path, append, self.wall)
        if watcher is not None:
            self.w.poll(watcher, self.t, self.wall)
        self.frames += 1
        side = self.det.feed(p, 0.05, self.t, frames=self.frames)
        if side:
            self.sides.append((round(self.t, 2), side))
        self.t = round(self.t + STEP, 6)
        self.wall += STEP
        return side

    def run(self, p, n=1, **kw):
        for _ in range(n):
            self.step(p, **kw)


class _Clock(object):
    def __init__(self, rig):
        self._rig = rig

    def monotonic(self):
        return self._rig.t

    def time(self):
        return self._rig.wall

    def sleep(self, _s):
        return None


def write(w, path, objs, wall):
    with open(path, 'a', encoding='utf-8') as f:
        for o in objs:
            d = dict(o)
            d.setdefault('t', round(wall, 3))
            f.write(json.dumps(d, ensure_ascii=False) + '\n')


# ---------------------------------------------------------------- 场景 1
def s1_history(w, tmp):
    """文件晚出现，里面是 4 秒前的旧左牵记录。"""
    path = os.path.join(tmp, 's1.jsonl')
    r = Rig(w)
    wt = w.watcher(path, r.hold)
    r.run(REST, 30)
    r.run(PULL_L, 15, watcher=wt)            # 3.0–4.5s 举肩，但文件还不存在
    write(w, path, [{'side': 'left', 'seq': i + 1, 't': 0.1 + i * 0.1}
                    for i in range(3)], r.wall)
    r.run(PULL_L, 12, watcher=wt)
    return {'triggers': [s for _, s in r.sides],
            'watcher_stats': getattr(wt, 'stats', 'no-stats(旧版)')}


# ---------------------------------------------------------------- 场景 2
def s2_signal_loss(w, tmp):
    """牵住→触发→表情结束→信号停发+肩膀回位→再抬：不得再触发。"""
    path = os.path.join(tmp, 's2.jsonl')
    open(path, 'w').close()
    r = Rig(w)
    wt = w.watcher(path, r.hold)
    r.run(REST, 30, watcher=wt)
    seq = 0
    for _ in range(35):                      # 3.0–6.5s 一直牵住
        seq += 1
        r.step(PULL_L, watcher=wt, append=[{'side': 'left', 'seq': seq}])
    first = [s for _, s in r.sides]
    r.det.notify_done(r.t)                   # 表情做完
    r.run(PULL_L, 20, watcher=wt)            # 证据停发，肩还举着
    r.run(REST, 40, watcher=wt)              # 肩回位 4s
    unlocked = r.det._locked is None
    for _ in range(25):                      # 信号恢复 + 再抬
        seq += 1
        r.step(PULL_L, watcher=wt, append=[{'side': 'left', 'seq': seq}])
    return {'first_look': first,
            'unlocked_without_release': unlocked,
            'triggers': [s for _, s in r.sides]}


# ---------------------------------------------------------------- 场景 3
def s3_compat_pending(w, tmp):
    """compat 模式：讲话结束、肩还举着，不得立刻补一次。"""
    r = Rig(w, mode='compat')
    r.run(REST, 30)
    r.run(PULL_L, 20, speech=SPEAKING)       # 讲话期间举肩
    during = [s for _, s in r.sides]
    r.run(PULL_L, 15, speech=SILENT)         # 话音落地，肩仍举着 1.5s
    return {'triggers_while_speaking': during,
            'triggers_after_speech': [s for _, s in r.sides]}


# ---------------------------------------------------------------- 场景 4
def s4_no_tts_samples(w, tmp):
    """tts_samples=0 不能说成「安静」。"""
    r = Rig(w, mode='compat')
    r.run(REST, 30, speech=NO_TTS)
    r.run(PULL_L, 12, speech=NO_TTS)
    return {'speech_reason': r.speech.reason,
            'blocked': bool(r.speech.blocked(r.t)),
            'triggers': [s for _, s in r.sides]}


# ---------------------------------------------------------------- 场景 5
def _frame(i, t, deg, hold=None):
    return {'kind': 'frame', 't_mono': WALL0 + t, 'frames': i + 1,
            'age_s': 0.05, 'deg': deg, 'speech': SILENT,
            'hold': hold or {}, 'decision': {}}


def s5_replay_legacy(w, tmp):
    """旧 --record 写出的文件没有 kind=frame。"""
    path = os.path.join(tmp, 's5.jsonl')
    with open(path, 'w', encoding='utf-8') as f:
        for i in range(40):
            deg = REST if i < 20 else PULL_L
            rec = _frame(i, i * STEP, deg)
            rec.pop('kind')                  # 2552fee 的 --record 就是这样
            f.write(json.dumps(rec) + '\n')
    try:
        out = w.replay.replay(path, 'strict', {})
        totals = out[1]
        return {'result': 'ok(静默通过)', 'frames': totals.get('frames'),
                'scenes': totals.get('scenes')}
    except Exception as e:                   # noqa: BLE001
        return {'result': '明确报错', 'error': '%s: %s'
                % (type(e).__name__, e)}


def s6_replay_decision_as_input(w, tmp):
    """只有判定结果 frame.hold.confirmed，没有原始牵手事件。"""
    path = os.path.join(tmp, 's6.jsonl')
    with open(path, 'w', encoding='utf-8') as f:
        for i in range(60):
            deg = REST if i < 30 else PULL_L
            hold = {'confirmed': 'left'}     # 采集时的判定结果，不是信号
            f.write(json.dumps(_frame(i, i * STEP, deg, hold)) + '\n')
    try:
        out = w.replay.replay(path, 'strict', {})
    except Exception as e:                   # noqa: BLE001
        return {'result': '明确报错', 'error': '%s: %s'
                % (type(e).__name__, e)}
    totals = out[1]
    return {'result': 'ok', 'triggers': totals.get('triggers'),
            'hold_input': totals.get('hold_input', 'no-field(旧版)'),
            'scoring': totals.get('scoring', 'no-field(旧版)')}


def s7_replay_empty(w, tmp):
    """空文件。"""
    path = os.path.join(tmp, 's7.jsonl')
    open(path, 'w').close()
    try:
        out = w.replay.replay(path, 'strict', {})
        totals = out[1]
        return {'result': 'ok(静默通过)', 'scenes': totals.get('scenes'),
                'triggers': totals.get('triggers')}
    except Exception as e:                   # noqa: BLE001
        return {'result': '明确报错', 'error': '%s: %s'
                % (type(e).__name__, e)}


def s8_interval_scoring(w, tmp):
    """两次牵手，第二次没反应：要能算漏触发，延迟从牵住时刻起算。"""
    path = os.path.join(tmp, 's8.jsonl')
    recs = []
    i = 0
    for k in range(0, 121):                  # 12s，10Hz
        t = k * STEP
        deg = PULL_L if 4.0 <= t < 5.0 else REST
        recs.append(_frame(i, t, deg))
        i += 1
    recs.append({'kind': 'marker', 't_mono': WALL0, 'event': 'scene',
                 'value': 'A', 'expect': 'left'})
    recs.append({'kind': 'marker', 't_mono': WALL0 + 4.0, 'event': 'hold_mark',
                 'value': 'left'})
    recs.append({'kind': 'marker', 't_mono': WALL0 + 5.0,
                 'event': 'release_mark', 'value': 'left'})
    recs.append({'kind': 'marker', 't_mono': WALL0 + 6.0, 'event': 'hold_mark',
                 'value': 'left'})
    recs.append({'kind': 'marker', 't_mono': WALL0 + 7.0,
                 'event': 'release_mark', 'value': 'left'})
    recs.append({'kind': 'hold', 't_mono': WALL0 + 4.0, 'side': 'left',
                 'seq': 1})
    recs.append({'kind': 'hold_release', 't_mono': WALL0 + 5.0,
                 'side': 'left', 'seq': 2})
    recs.append({'kind': 'hold', 't_mono': WALL0 + 6.0, 'side': 'left',
                 'seq': 3})
    recs.append({'kind': 'hold_release', 't_mono': WALL0 + 7.0,
                 'side': 'left', 'seq': 4})
    recs.sort(key=lambda r: r['t_mono'])
    with open(path, 'w', encoding='utf-8') as f:
        for r in recs:
            f.write(json.dumps(r) + '\n')
    try:
        # 用 compat（纯角度）跑，两版都能触发，差别只在评分口径
        out = w.replay.replay(path, 'compat', {})
    except Exception as e:                   # noqa: BLE001
        return {'result': '明确报错', 'error': '%s: %s'
                % (type(e).__name__, e)}
    totals = out[1]
    rows = out[0]
    lat = [iv['latency_s'] for iv in out[4]] if len(out) > 4 else None
    return {'scoring': totals.get('scoring'),
            'triggers': totals.get('triggers'),
            'missed_holds': totals.get('missed_holds', 'no-field(旧版)'),
            'hold_latencies_s': lat,
            'scene_latencies_s': [r['latency_s'] for r in rows]}


def s9_observe_during_look(w, tmp):
    """表情执行期间是否继续观测。旧版整段 busy 就跳过 feed。"""
    if not w.new:
        # 复刻 2552fee arm_look.py:399 ``if not busy.is_set(): feed + record``
        r = Rig(w, mode='compat')
        r.run(REST, 30)
        r.run(PULL_L, 8)                     # 抬起并派发一次
        fed, i = 0, 0
        for _ in range(30):                  # 表情执行 3s，肩继续举着
            busy = True                      # 动作线程在跑
            i += 1
            if not busy:                     # ← 旧版就是这里挡住了 feed
                r.det.feed(PULL_L, 0.05, r.t, frames=100 + i)
                fed += 1
            r.t = round(r.t + STEP, 6)
            r.wall += STEP
        return {'frames_fed_during_look': fed,
                'triggers': [s for _, s in r.sides]}
    # 新版：Session 在 busy 期间照常 feed + 落盘，只是不派发
    sess_mod = getattr(w.arm, 'Session', None)
    if sess_mod is None:
        return {'error': '没有 Session'}
    r = Rig(w, mode='compat')
    rec_path = os.path.join(tmp, 's9.jsonl')
    f = open(rec_path, 'w', encoding='utf-8')

    class Rec(object):
        def write(self, obj):
            f.write(json.dumps(obj) + '\n')

    sess = sess_mod(r.det, speech=r.speech, actions=r.actions,
                    handhold=r.hold, recorder=Rec(), log=lambda m: None,
                    clock=lambda: r.t)
    cnt = [0]

    def feed(p):
        cnt[0] += 1
        r.t = round(r.t + STEP, 6)
        r.speech.sample(SILENT, r.t)         # 主循环里的语音采样线程
        return sess.handle_frame(p, 0.05, cnt[0])

    for _ in range(30):                      # 3s 校准
        feed(REST)
    for _ in range(8):                       # 抬起，派发一次
        feed(PULL_L)
    fed = 0
    for _ in range(20):                      # 表情执行中：先回位 2s
        feed(REST)
        fed += 1
    for _ in range(20):                      # 再抬一次：判定得出，但不补播
        feed(PULL_L)
        fed += 1
    sess.finish()
    after = feed(PULL_L)                     # 结束后不补播
    f.flush()
    n = sum(1 for _ in open(rec_path, encoding='utf-8'))
    f.close()
    return {'frames_fed_during_look': fed,
            'suppressed_triggers': sess.stats['suppressed'],
            'dispatched': sess.stats['dispatched'],
            'replayed_after_finish': after is not None,
            'recorded_lines': n}


SCENARIOS = [
    ('1 历史积压当新证据', s1_history),
    ('2 信号消失当松手', s2_signal_loss),
    ('3 compat 忽略待回位', s3_compat_pending),
    ('4 tts_samples=0 当安静', s4_no_tts_samples),
    ('5 旧 --record 缺 kind', s5_replay_legacy),
    ('6 判定结果当输入', s6_replay_decision_as_input),
    ('7 空文件', s7_replay_empty),
    ('8 按牵手区间评分', s8_interval_scoring),
    ('9 表情期间持续观测', s9_observe_during_look),
]


def main(argv=None):
    p = argparse.ArgumentParser(description='复验清单场景复现（离线）')
    p.add_argument('--pkg', default=os.path.dirname(os.path.abspath(__file__)),
                   help='含 arm_look/ 的版本目录')
    p.add_argument('--only', default=None, help='只跑名字里含该片段的场景')
    p.add_argument('--json', default=None)
    a = p.parse_args(argv)
    w = World(os.path.abspath(a.pkg))
    tmp = tempfile.mkdtemp(prefix='repro_')
    print('版本目录：%s' % os.path.abspath(a.pkg))
    print('口径：%s版本（三态 state() %s）'
          % ('新' if w.new else '旧', '有' if w.new else '无'))
    out = {}
    for name, fn in SCENARIOS:
        if a.only and a.only not in name:
            continue
        try:
            res = fn(w, tmp)
        except Exception as e:               # noqa: BLE001
            res = {'error': '%s: %s' % (type(e).__name__, e)}
        out[name] = res
        print('%-24s %s' % (name, json.dumps(res, ensure_ascii=False)))
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump({'pkg': os.path.abspath(a.pkg), 'new': w.new,
                       'results': out}, f, ensure_ascii=False, indent=2)
        print('已写入 %s' % os.path.abspath(a.json))
    return 0


if __name__ == '__main__':
    sys.exit(main())
