# -*- coding: utf-8 -*-
"""第三轮复验（清单 1e6d036）的「修复前后」对照脚本。

同一份脚本可以对任意版本跑：``--pkg`` 指向一个导出的旧版本目录即可。

    git archive --format=tar -o old.tar 1e6d036
    mkdir old && tar -xf old.tar -C old
    python3 arm_look/repro_round3.py --pkg old     # 修正前
    python3 arm_look/repro_round3.py               # 修正后

每个场景只打印一行结论；差异出现在哪一处，看行尾的 before/after 对比。
全部离线：不连板子、不碰串口、不执行动作脚本。
"""
from __future__ import print_function

import argparse
import json
import os
import sys
import tempfile
import time
from types import SimpleNamespace

STEP = 0.1
SILENT = {'speaking': False, 'enabled': True, 'tts_samples': 20}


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
    """一个版本的全部模块。"""

    def __init__(self, root):
        pkg = os.path.join(root, 'arm_look')
        if not os.path.isdir(pkg):
            pkg = root
        if pkg not in sys.path:
            sys.path.insert(0, pkg)
        import guard
        import replay
        import arm_look
        import collect
        self.guard = guard
        self.replay = replay
        self.arm = arm_look
        self.collect = collect
        self.new = hasattr(guard.HandHoldTracker, 'invalidate')

    def watcher(self, path, tracker):
        # 时钟容差按各自版本的正式默认值（旧 5s / 新 1s）
        skew = 1.0 if self.new else 5.0
        return self.arm.HoldFileWatcher(path, tracker, max_age=0.6,
                                        max_clock_skew=skew)


class Rig(object):
    """一帧一帧喂，记录触发。"""

    def __init__(self, w, mode='strict'):
        g = w.guard
        self.w = w
        self.speech = g.SpeechGate()
        self.actions = g.ActionGate()
        self.hold = g.HandHoldTracker()
        self.det = g.LiftDetector(mode=mode, speech=self.speech,
                                  actions=self.actions,
                                  handhold=self.hold, log=lambda m: None)
        self.t = 0.0
        self.wall = 1765000000.0
        self.frames = 0
        self.sides = []

    def step(self, p, watcher=None, append=None, speech=SILENT):
        if speech is not None:
            self.speech.sample(speech, self.t)
        if append and watcher is not None:
            with open(watcher.path, 'a', encoding='utf-8') as f:
                for obj in append:
                    o = dict(obj)
                    o.setdefault('t', round(self.wall, 3))
                    f.write(json.dumps(o, ensure_ascii=False) + '\n')
        if watcher is not None:
            watcher.poll_once(now=self.t, wall=self.wall)
        self.frames += 1
        side = self.det.feed(p, 0.05, self.t, frames=self.frames)
        if side:
            self.sides.append(side)
        self.t = round(self.t + STEP, 6)
        self.wall += STEP

    def run(self, p, n=1, **kw):
        for _ in range(n):
            self.step(p, **kw)


# ------------------------------------------------------------------ 场景
def s1_main_dispatch(w):
    """P0：从 main() 进入，左、右各能否真的调用到动作入口。"""
    app = w.arm
    calls, errors = [], []
    st = {'frame': -1, 'sess': None}

    class EndOfFrames(BaseException):
        pass

    def clock():
        return st['frame'] / 10.0

    session_type = app.Session

    def capture(*a, **k):
        k.setdefault('clock', clock)
        st['sess'] = session_type(*a, **k)
        return st['sess']

    class Thread(object):
        def __init__(self, target=None, args=(), daemon=None, **kw):
            self._target, self._args = target, args

        def start(self):
            try:
                self._target(*self._args)
            except BaseException as e:                  # noqa: BLE001
                errors.append('%s: %s' % (type(e).__name__, e))

        def join(self, timeout=None):
            return None

        def is_alive(self):
            return False

    def fetch(_url):
        st['frame'] += 1
        f = st['frame']
        if f >= 130:
            raise EndOfFrames()
        sess = st['sess']
        if f == 50:
            sess.handhold.release('left', clock(), seq=f)
        if 30 <= f < 50 or f >= 100:
            side = 'left' if f < 50 else 'right'
            sess.handhold.update(side, clock(), seq=f)
            return (PULL_L if side == 'left' else PULL_R), 0.05, f + 1
        return REST, 0.05, f + 1

    saved = {k: getattr(app, k) for k in
             ('Session', 'fetch_joints', 'run_look', 'threading', 'time', 'signal')}
    app.Session = capture
    app.fetch_joints = fetch
    app.run_look = lambda side, *a, **k: calls.append(side) or True
    app.threading = SimpleNamespace(Thread=Thread)
    app.time = SimpleNamespace(monotonic=clock, sleep=lambda s: None,
                               strftime=time.strftime)
    app.signal = SimpleNamespace(signal=lambda *a: None, SIGINT=2, SIGTERM=15)
    try:
        try:
            app.main(['--dry-run', '--no-speech-gate'])
        except EndOfFrames:
            pass
    finally:
        for k, v in saved.items():           # 后面的场景还要用真模块
            setattr(app, k, v)
    sess = st['sess']
    return 'run_look=%s busy=%s suppressed=%s errors=%s' % (
        calls, getattr(sess, 'busy', None), getattr(sess, 'suppressed', None),
        errors[:1])


def s2_valid_false(w):
    """valid:false 是失效还是松手：之后同侧再抬会不会又转一次。"""
    r = Rig(w)
    r.run(REST, 30)
    seq = 0
    for _ in range(35):
        seq += 1
        r.hold.update('left', r.t, seq=seq)
        r.step(PULL_L)
    first = len(r.sides)
    r.det.notify_done(r.t)
    seq += 1
    r.hold.update('left', r.t, seq=seq, valid=False)
    state = r.hold.state('left', r.t)
    r.run(REST, 40)
    for _ in range(30):
        seq += 1
        r.hold.update('left', r.t, seq=seq)
        r.step(PULL_L)
    return '首次%d次, 失效后 state=%s, 再抬后共%d次' % (first, state, len(r.sides))


def s3_release_split(w):
    """松手前后不得拼计数：3.0/3.1 牵、3.2 松、3.3 一条。"""
    h = w.guard.HandHoldTracker(min_samples=3)
    h.update('left', 3.0, seq=1)
    h.update('left', 3.1, seq=2)
    h.release('left', 3.2, seq=3)
    h.update('left', 3.3, seq=4)
    return 'confirmed(3.3)=%s samples=%d' % (h.confirmed(3.3), len(h.samples))


def s4_future_stamp(w):
    """来源时间超前 2 秒：样本被拒还是延长有效期后触发。"""
    r = Rig(w)
    path = os.path.join(TMP, 'hold_s4.jsonl')
    open(path, 'w').close()
    wt = w.watcher(path, r.hold)
    r.run(REST, 30, watcher=wt)
    for i in range(3):
        r.step(PULL_L, watcher=wt,
               append=[{'side': 'left', 'seq': i + 1, 't': r.wall + 2.0}])
    r.run(PULL_L, 30, watcher=wt)
    return '触发%d次 skew=%d accepted=%d' % (
        len(r.sides), wt.stats['skew'], r.hold.counts['accepted'])


def s5_same_stamp(w):
    """同一来源时刻连写 seq=1,2,3。"""
    h = w.guard.HandHoldTracker(min_samples=3)
    h.update('left', 1.0, seq=1)
    h.update('left', 1.0, seq=2)
    h.update('left', 1.0, seq=3)
    return 'confirmed(1.0)=%s samples=%d rejected=%d' % (
        h.confirmed(1.0), len(h.samples), h.counts['rejected'])


def s6_bad_event_type(w):
    """event 不是字符串：抛异常还是计 bad 跳过。"""
    h = w.guard.HandHoldTracker()
    wt = w.watcher(os.path.join(TMP, 'hold_s6.jsonl'), h)
    try:
        got = wt._parse('{"event": 5, "side": "left"}')
        return '返回 %s, bad=%d' % (got, wt.stats['bad'])
    except AttributeError as e:
        return 'AttributeError: %s' % e


def _write(name, rows):
    p = os.path.join(TMP, name)
    with open(p, 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    return p


def _frame(t, p, frames, speech=SILENT):
    return {'kind': 'frame', 't_mono': t, 'frames': frames, 'age_s': 0.05,
            'deg': p, 'speech': dict(speech), 'decision': {}}


def s7_expect_none(w):
    """expect none 场景里的误报信号 + 抬肩：判 ok 还是计误触。"""
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 'rest', 'expect': 'none'}]
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    rows.append({'kind': 'marker', 't_mono': t, 'event': 'scene',
                 'value': 'false_hold', 'expect': 'none'})
    for i in range(30):
        rows.append({'kind': 'hold', 't_mono': t, 'side': 'left', 'seq': i + 1})
        rows.append(_frame(t, PULL_L, 100 + i))
        t = round(t + STEP, 6)
    path = _write('replay_s7.jsonl', rows)
    scenes, totals, _, _, holds = w.replay.replay(path, 'strict')
    return '触发%d 误触%d 漏触%d 区间来源=%s holds=%d' % (
        totals['triggers'], totals['false_triggers'], totals['missed_holds'],
        totals['interval_source'], len(holds))


def s8_dup_source_stamp(w):
    """回放：三条样本 t_src 相同、t_mono 递增，能不能凑成持续牵手。"""
    rows = []
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    hold_t0 = t
    for i in range(30):
        rows.append(_frame(t, PULL_L, 100 + i))
        t = round(t + STEP, 6)
    for i in range(3):
        rows.append({'kind': 'hold', 't_mono': round(hold_t0 + i * STEP, 6),
                     't_src': round(hold_t0, 6), 'side': 'left', 'seq': i + 1})
    path = _write('replay_s8.jsonl', rows)
    _, totals, _, _, _ = w.replay.replay(path, 'strict')
    return '触发%d 次' % totals['triggers']


def s9_no_speech_gate_record(w):
    """--no-speech-gate 的录制（meta 里 speech_gate=false）回放能否一致。"""
    rows = [{'kind': 'meta', 't_mono': 0.0, 'mode': 'strict',
             'speech_gate': False,
             'params': {'threshold': 15.0, 'sustain': 0.4, 'rearm': 8.0,
                        'rearm_hold': 1.5, 'cooldown': 3.0, 'max_age': 1.0,
                        'max_gap': 0.6},
             'hold_params': {'min_samples': 3, 'window': 0.8,
                             'max_sample_age': 0.6, 'release_grace': 1.5}}]
    unknown = {'speaking': None, 'enabled': None, 'tts_samples': 0}
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1, speech=unknown))
        t = round(t + STEP, 6)
    for i in range(30):
        rows.append({'kind': 'hold', 't_mono': t, 'side': 'left', 'seq': i + 1})
        rows.append(_frame(t, PULL_L, 100 + i, speech=unknown))
        t = round(t + STEP, 6)
    path = _write('replay_s9.jsonl', rows)
    _, totals, _, _, _ = w.replay.replay(path, 'strict')
    return '触发%d 次' % totals['triggers']


def s10_action_desc(w):
    """info.action_desc 在顶层（服务响应）能否读到。"""
    info = SimpleNamespace(current_action=SimpleNamespace(value=0),
                           action_desc='wave',
                           status=SimpleNamespace(value=100),
                           source='app')
    return '提取=%s' % (w.collect._extract_action_fields(info),)


SCENARIOS = [
    ('1 主程序真实派发（P0）', s1_main_dispatch),
    ('2 valid:false 是否当松手', s2_valid_false),
    ('3 松手后能否拼计数', s3_release_split),
    ('4 超前 2 秒的来源时间', s4_future_stamp),
    ('5 同一来源时刻多条样本', s5_same_stamp),
    ('6 event 不是字符串', s6_bad_event_type),
    ('7 expect none 场景误报', s7_expect_none),
    ('8 回放重复来源时间', s8_dup_source_stamp),
    ('9 关语音门控的录制回放', s9_no_speech_gate_record),
    ('10 action_desc 顶层字段', s10_action_desc),
]

TMP = tempfile.mkdtemp(prefix='repro_round3_')


def main(argv=None):
    p = argparse.ArgumentParser(description='第三轮修复前后对照（离线）')
    p.add_argument('--pkg', default=None, help='要测试的版本根目录')
    p.add_argument('--only', default=None, help='只跑名字含该串的场景')
    p.add_argument('--json', default=None, help='把结果写成 JSON')
    a = p.parse_args(argv)

    global TMP
    if not os.path.isdir(TMP):
        os.makedirs(TMP)
    w = World(a.pkg or os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    print('== 口径：%s（%s）=='
          % ('新（本仓库）' if w.new else '旧（导出快照）',
             a.pkg or '默认目录'))
    out = {}
    for name, fn in SCENARIOS:
        if a.only and a.only not in name:
            continue
        try:
            res = fn(w)
        except Exception as e:                          # noqa: BLE001
            res = '%s: %s' % (type(e).__name__, e)
        out[name] = res
        print('  %-24s %s' % (name, res), flush=True)
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
    return 0


if __name__ == '__main__':
    sys.exit(main())
