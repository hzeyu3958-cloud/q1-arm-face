# -*- coding: utf-8 -*-
"""第一阶段复验修正的回归用例（复验清单 2552fee）。

覆盖四类问题：

1. 牵手文件的历史/积压数据被当成新证据（会立刻误转头）；
2. 信号消失被当成松手（没有明确松手事件就解锁、又触发一次）；
3. 兼容模式忽略「等该侧回位」标记（说完话立刻转头）；
4. ``tts_samples=0`` 被当成安静（服务刚启动也能触发）。

以及回放侧：判定结果被当输入、``--record`` 缺 ``kind=frame``、只按场景评分、
表情执行期间停止观测。

全部离线：不连板子、不碰串口、不执行动作脚本。
"""
import json
import os

import pytest

import arm_look
import collect
import guard
import replay

STEP = 0.1
SILENT = {'speaking': False, 'enabled': True, 'tts_samples': 20}
SPEAKING = {'speaking': True, 'enabled': True, 'tts_samples': 20}
WALL0 = 1765000000.0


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
PULL_L = pose(roll_l=47.0, pitch_l=20.0)          # 左肩偏 34°
PULL_R = pose(roll_r=-47.0, pitch_r=-20.0)        # 右肩偏 34°


def append_jsonl(path, obj, wall=None, stamp=True):
    o = dict(obj)
    if stamp and 't' not in o and wall is not None:
        o['t'] = round(wall, 3)
    with open(path, 'a', encoding='utf-8') as f:
        f.write(json.dumps(o, ensure_ascii=False) + '\n')


class Rig(object):
    """一拍一拍喂帧；可选地在每拍前追加牵手文件行并轮询它。"""

    def __init__(self, mode='strict', hold_kw=None, speech=True, **kw):
        self.speech = guard.SpeechGate() if speech else None
        self.actions = guard.ActionGate()
        self.hold = guard.HandHoldTracker(**(hold_kw or {}))
        self.det = guard.LiftDetector(mode=mode, speech=self.speech,
                                      actions=self.actions,
                                      handhold=self.hold,
                                      log=lambda m: None, **kw)
        self.t = 0.0
        self.wall = WALL0
        self.frames = 0
        self.triggers = []

    def step(self, p, watcher=None, append=None, speech=SILENT, age=0.05):
        if speech is not None and self.speech is not None:
            self.speech.sample(speech, self.t)
        if append and watcher is not None:
            for obj in append:
                append_jsonl(watcher.path, obj, self.wall)
        if watcher is not None:
            watcher.poll_once(now=self.t, wall=self.wall)
        self.frames += 1
        side = self.det.feed(p, age, self.t, frames=self.frames)
        if side:
            self.triggers.append((round(self.t, 2), side))
        self.t = round(self.t + STEP, 6)
        self.wall += STEP
        return side

    def run(self, p, n=1, **kw):
        for _ in range(n):
            self.step(p, **kw)

    @property
    def sides(self):
        return [s for _, s in self.triggers]


def make_watcher(tmp_path, rig, name='hold.jsonl'):
    from arm_look import HoldFileWatcher
    return HoldFileWatcher(str(tmp_path / name), rig.hold)


# ---------------------------------------------------------------- 1. 历史积压
@pytest.mark.parametrize('side,pull,other', [
    ('left', PULL_L, PULL_R), ('right', PULL_R, PULL_L)])
def test_hold_file_history_is_not_new_evidence(tmp_path, side, pull, other):
    """文件晚出现，里面的旧样本不得立刻变成牵手证据；新样本到达后仍能触发。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    r.run(REST, 30)                      # 0–3s 校准，文件还不存在
    r.run(pull, 15, watcher=w)           # 3.0–4.5s 举肩，但没有任何证据
    assert r.sides == [], '没有证据时不得触发'
    # 4.5s 文件才出现，里面是三条 4 秒前的旧记录
    for i in range(3):
        append_jsonl(w.path, {'side': side, 'seq': i + 1},
                     r.wall - 4.4 + i * 0.1)
    r.step(pull, watcher=w)
    assert r.sides == [], '历史/积压数据不得产生新牵手'
    assert w.stats['skipped_history'] >= 1
    # 新的有效样本到达后，仍应在该侧触发 1 次
    for i in range(15):
        r.step(pull, watcher=w, append=[{'side': side, 'seq': 100 + i}])
    assert r.sides == [side], '新鲜连续证据到达后应触发 1 次'


def test_hold_file_small_source_times_are_history(tmp_path):
    """复验清单原样：文件晚出现，内有 t=0.1/0.2/0.3 秒的旧左牵记录。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    r.run(REST, 30)                      # 0–3s 校准，文件还不存在
    r.run(PULL_L, 15, watcher=w)         # 3.0–4.5s 举肩，无任何证据
    for i, ts in enumerate((0.1, 0.2, 0.3)):
        append_jsonl(w.path, {'side': 'left', 'seq': i + 1, 't': ts})
    r.step(PULL_L, watcher=w)
    assert r.sides == [], '来源时间很旧的记录不得触发'
    assert w.stats['skipped_history'] >= 1


def test_hold_file_rejects_stale_skew_and_out_of_order(tmp_path):
    r = Rig()
    w = make_watcher(tmp_path, r)
    open(w.path, 'w').close()            # 先建空文件，后续只追加
    r.run(REST, 30, watcher=w)           # 第一次轮询就看到空文件，offset=0
    for i in range(30):                  # 每拍一个新序号
        r.step(PULL_L, watcher=w, append=[{'side': 'left', 'seq': i + 1}])
    assert r.sides == ['left']
    n_before = r.hold.counts['accepted']
    # 过期（4s 前的来源时间）、时钟超前、序号回退 都应被丢弃
    r.step(PULL_L, watcher=w, append=[
        {'side': 'left', 'seq': 99, 't': r.wall - 4.0},
        {'side': 'left', 'seq': 98, 't': r.wall + 60.0},
        {'side': 'left', 'seq': 5},
        {'side': 'left', 'seq': 6},
    ])
    assert r.hold.counts['accepted'] == n_before, '过期/超前/乱序样本不得计入'
    assert w.stats['stale'] >= 1 and w.stats['skew'] >= 1


# ---------------------------------------------------------------- 2. 三态
@pytest.mark.parametrize('side,pull', [('left', PULL_L), ('right', PULL_R)])
def test_hold_unknown_does_not_unlock(tmp_path, side, pull):
    """信号消失 + 肩膀回位 不等于松手：不得在未知期解锁后再触发一次。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    r.run(REST, 30)
    seq = 0
    target = [{'side': side, 'seq': seq}]
    for i in range(35):                  # 3.0–6.5s 牵住并触发
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side], '有效证据应触发一次'

    r.det.notify_done(r.t)               # 5.6s 表情做完
    r.run(pull, 30, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side], '牵住期间不得重复'

    r.run(REST, 40, watcher=w)           # 来源停发 + 肩膀回位 4s
    assert r.hold.state(side, r.t) == guard.HandHoldTracker.UNKNOWN
    assert r.det._locked == side, '未知状态不得解锁'

    for i in range(20):                  # 同侧信号恢复并再次抬肩
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side], '没有明确松手，同侧再抬不得再触发'

    # 明确松手 + 回位 → 允许下一次
    r.run(REST, 20, watcher=w)
    seq += 1
    r.step(REST, watcher=w,
           append=[{'event': 'release', 'side': side, 'seq': seq}])
    r.run(REST, 20, watcher=w)
    assert r.det.armed and r.det._locked is None, '明确松手+回位应解锁'
    for i in range(30):
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side, side], '确认松手后允许下一次（正例）'


def test_hold_state_tristate_unit():
    h = guard.HandHoldTracker(min_samples=3, window=0.8, release_grace=1.5)
    assert h.state('left', 0.0) == guard.HandHoldTracker.UNKNOWN
    for i in range(3):
        h.update('left', i * 0.1, seq=i + 1)
    assert h.state('left', 0.3) == guard.HandHoldTracker.HELD
    assert h.confirmed(0.3) == 'left'
    # grace 内短暂丢样本仍算牵住
    assert h.state('left', 1.7) == guard.HandHoldTracker.HELD
    # 超过 grace 只能是未知，不能自动变成 released
    assert h.state('left', 2.5) == guard.HandHoldTracker.UNKNOWN
    h.release('left', 2.6, seq=99)
    assert h.state('left', 2.7) == guard.HandHoldTracker.RELEASED
    assert h.confirmed(2.7) is None
    h.update('left', 2.8, seq=100)
    assert h.state('left', 2.9) == guard.HandHoldTracker.HELD


# ---------------------------------------------------------------- 3. 等回位
def test_compat_waits_for_pending_release():
    """兼容模式：讲话结束、手还举着 → 不得补播；回位后新一轮可触发。"""
    r = Rig(mode='compat')
    r.run(REST, 30)
    r.run(PULL_L, 20, speech=SPEAKING)   # 讲 2s，手举着
    assert r.sides == [], '讲话期间不得触发'
    r.run(PULL_L, 5)                     # 刚说完，手还没放下
    assert r.sides == [], '说完立刻不得补播'
    r.run(PULL_L, 30)
    assert r.sides == [], '一直举着就始终等回位'
    r.run(REST, 20)
    r.run(PULL_L, 30)
    assert r.sides == ['left'], '稳定回位之后允许新一轮'


def test_pending_release_is_per_side():
    """另一侧没回位不应阻止已回位的一侧重新检测。"""
    r = Rig(mode='compat')
    r.run(REST, 30)
    r.run(PULL_R, 20, speech=SPEAKING)   # 讲话时右手举着
    r.run(PULL_R, 25)                    # 说完仍举着右手
    r.run(REST, 20)                      # 右手放下
    r.run(PULL_L, 30)                    # 抬左手
    assert r.sides == ['left'], '左手已回位，应能独立触发'


def test_strict_action_end_requires_release():
    """严格模式：动作结束不算松手，仍要求明确 release。"""
    r = Rig()
    for i in range(30):
        r.step(REST)
    r.actions.start(3004, source='event', now=r.t)
    for i in range(30):
        r.hold.update('left', r.t, seq=i + 1)
        r.step(PULL_L)
    assert r.sides == [], '已知动作遮挡期间不得触发'
    r.actions.end(3004, source='event', now=r.t)
    r.det.notify_done(r.t)
    for i in range(20):
        r.step(REST)
    assert r.det._locked is None, '未触发过就不存在锁定'
    # 动作结束后仍然要求证据 + 回位；这里手已放下，松手无需额外事件
    for i in range(30):
        r.hold.update('left', r.t, seq=100 + i)
        r.step(PULL_L)
    assert r.sides == ['left']


# ---------------------------------------------------------------- 4. 零样本
def test_speech_zero_samples_is_unknown(tmp_path):
    """enabled=true, speaking=false, tts_samples=0 不是安静，是未知。"""
    r = Rig()
    r.run(REST, 30)
    zero = {'speaking': False, 'enabled': True, 'tts_samples': 0}
    for i in range(40):
        r.hold.update('left', r.t, seq=i + 1)
        r.step(PULL_L, speech=zero)
    assert r.sides == [], '零样本必须阻断'
    assert 'speech_unknown' in r.det.reason
    assert r.det.speech.reason == 'no_tts_samples'


def test_speech_restart_and_recovery():
    s = guard.SpeechGate()
    s.sample({'speaking': False, 'enabled': True, 'tts_samples': 20}, 0.0)
    assert not s.blocked(0.1) and s.reason == 'silent'
    s.sample({'speaking': False, 'enabled': True, 'tts_samples': 0}, 0.2)
    assert s.blocked(0.3) and s.reason == 'no_tts_samples'
    assert s.restarts == 1, '计数器回退应记为服务重启'
    s.sample({'speaking': False, 'enabled': True, 'tts_samples': 4}, 0.4)
    assert not s.blocked(0.5), '重新拿到样本后恢复'


# ---------------------------------------------------------------- 5. 回放输入
def _frame(t, p, frames, speech=None, confirmed=None, decision=None):
    return {'kind': 'frame', 't_mono': t, 'frames': frames, 'age_s': 0.04,
            'deg': p, 'speech': dict(speech or SILENT),
            'hold': {'confirmed': confirmed,
                     'source_connected': confirmed is not None,
                     'note': 'decision_only_not_input'},
            'action': {'phase': 'idle', 'id': None, 'source': None},
            'decision': decision or {}}


def _write(path, rows):
    with open(str(path), 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')


def test_replay_ignores_decisions_as_input(tmp_path):
    """帧里的 hold.confirmed / decision 是判定结果，不能当输入。"""
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 's', 'expect': 'left'}]
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    for i in range(30):
        rows.append(_frame(t, PULL_L, 100 + i, confirmed='left',
                           decision={'side': 'left', 'reason': 'trigger:left'}))
        t = round(t + STEP, 6)
    p = str(tmp_path / 'decision.jsonl')
    _write(p, rows)
    _, totals, _, _, _ = replay.replay(p, 'strict')
    assert totals['triggers'] == 0, '判定结果不得回灌成牵手输入'
    assert totals['hold_input'] == 'none'

    # 同样的帧 + 真正的原始事件 → 触发 1 次
    rows = [r for r in rows if r.get('kind') == 'frame']
    t = 0.0
    extra = []
    for i, r in enumerate(rows):
        if i >= 30:
            extra.append({'kind': 'hold', 't_mono': r['t_mono'],
                          'side': 'left', 'seq': i})
    _write(p, extra + rows)
    _, totals, _, _, _ = replay.replay(p, 'strict')
    assert totals['triggers'] == 1
    assert totals['hold_input'] == 'raw_events'


def test_replay_rejects_empty_and_unknown(tmp_path):
    empty = tmp_path / 'empty.jsonl'
    empty.write_text('', encoding='utf-8')
    with pytest.raises(replay.ReplayError):
        replay.replay(str(empty))

    other = tmp_path / 'other.jsonl'
    _write(other, [{'kind': 'summary', 'value': 1}])
    with pytest.raises(replay.ReplayError):
        replay.replay(str(other))

    broken = tmp_path / 'broken.jsonl'
    broken.write_text('{"kind": "frame", "deg": {}\n', encoding='utf-8')
    with pytest.raises(replay.ReplayError):
        replay.replay(str(broken))

    no_frame = tmp_path / 'noframe.jsonl'
    _write(no_frame, [{'kind': 'hold', 't_mono': 0.0, 'side': 'left'}])
    with pytest.raises(replay.ReplayError):
        replay.replay(str(no_frame))


def test_replay_scores_each_hold_interval(tmp_path):
    """第 1 秒误转，第 3 秒才牵、第 6 秒松开且无反应 → 1 误 + 1 漏。"""
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 's', 'expect': 'left'}]
    t = 0.0
    for i in range(80):                  # 0–8s
        p = PULL_L if (21 <= i < 29) else REST   # 2.1–2.8s 自主抬肩
        rows.append(_frame(t, p, i + 1))
        t = round(t + STEP, 6)
    rows.append({'kind': 'marker', 't_mono': 3.0, 'event': 'hold_mark',
                 'value': 'left'})
    rows.append({'kind': 'marker', 't_mono': 6.0, 'event': 'release_mark'})
    p = str(tmp_path / 'score.jsonl')
    _write(p, rows)
    # 用兼容模式复现"第 1 秒误转"（严格模式没有证据本来就不会转）
    _, totals, _, _, holds = replay.replay(p, 'compat')
    assert totals['hold_intervals'] == 1
    assert totals['false_triggers'] == 1, '牵手之前的触发必须算误触'
    assert totals['missed_holds'] == 1, '牵了却没反应必须算漏触'
    assert holds[0]['verdict'] == 'missed' and holds[0]['latency_s'] is None


def test_replay_latency_from_hold_start(tmp_path):
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 's', 'expect': 'left'}]
    rows.append({'kind': 'marker', 't_mono': 3.0, 'event': 'hold_mark',
                 'value': 'left'})
    rows.append({'kind': 'marker', 't_mono': 7.0, 'event': 'release_mark'})
    t = 0.0
    for i in range(80):
        p = PULL_L if i >= 31 else REST   # 3.1s 起抬肩
        if i >= 30:
            rows.append({'kind': 'hold', 't_mono': round(t, 4),
                         'side': 'left', 'seq': i})
        rows.append(_frame(t, p, i + 1))
        t = round(t + STEP, 6)
    p = str(tmp_path / 'lat.jsonl')
    _write(p, rows)
    _, totals, _, _, holds = replay.replay(p, 'strict')
    assert totals['triggers'] == 1
    assert holds[0]['verdict'] == 'ok'
    assert 0.0 <= holds[0]['latency_s'] <= 1.0, '延迟从牵住时刻算'


# ---------------------------------------------------------------- 6. 记录通路
def test_arm_look_record_writes_kind_frame(tmp_path, monkeypatch):
    """主程序 --record 必须写 kind=frame，且能被回放读到。"""
    out = str(tmp_path / 'rec.jsonl')
    calls = {'n': 0}

    def fake_fetch(url, timeout=2):
        calls['n'] += 1
        if calls['n'] > 60:
            raise SystemExit(0)
        return (REST, 0.04, calls['n'])

    monkeypatch.setattr(arm_look, 'fetch_joints', fake_fetch)
    monkeypatch.setattr('time.sleep', lambda s: None)
    with pytest.raises(SystemExit):
        arm_look.main(['--record', out, '--no-speech-gate',
                       '--joints-url', 'http://127.0.0.1:1/x'])
    rows, totals, _, _, _ = replay.replay(out, 'strict')
    assert totals['frames'] == 60, '--record 每帧都要落盘'
    assert totals['hold_input'] == 'none'


def test_collect_record_replays(tmp_path, monkeypatch):
    out = str(tmp_path / 'col.jsonl')
    n = {'i': 0}

    def fake_fetch(url, timeout=2.0):
        n['i'] += 1
        return (REST, 0.04, n['i'])

    monkeypatch.setattr(collect, 'fetch_joints', fake_fetch)
    rc = collect.main(['--out', out, '--duration', '0.4', '--rate', '50',
                       '--joints-url', 'http://127.0.0.1:1/j',
                       '--speech-url', 'http://127.0.0.1:1/s'])
    assert rc == 0
    _, totals, _, _, _ = replay.replay(out, 'strict')
    assert totals['frames'] > 2, '采集工具也必须写 kind=frame'
    assert totals['hold_input'] == 'none'


# ---------------------------------------------------------------- 7. 持续观测
def test_session_keeps_observing_during_look(tmp_path):
    det = guard.LiftDetector(mode='compat', speech=None, actions=None,
                             handhold=None, log=lambda m: None)
    rec = collect.Recorder(str(tmp_path / 'sess.jsonl'))
    sess = arm_look.Session(det, recorder=rec)
    for i in range(30):                  # 校准
        sess.handle_frame(REST, 0.04, i + 1, now=i * STEP)
    sess.busy = True                     # 模拟表情执行中
    t = 30 * STEP
    for i in range(30):
        sess.handle_frame(PULL_L, 0.04, 31 + i, now=t)
        t += STEP
    assert sess.looks == [], '表情执行中不得派发'
    assert sess.stats['suppressed'] >= 1, '期间判定出的触发要单独计数'
    assert sess.stats['frames'] == 60, '表情执行期间必须继续观测'
    blocks = [json.loads(l) for l in open(rec.path, encoding='utf-8')]
    assert sum(1 for b in blocks if b.get('kind') == 'frame') == 60

    sess.finish(t)
    for i in range(5):                   # 结束后不得补播
        sess.handle_frame(PULL_L, 0.04, 61 + i, now=t + i * STEP)
    assert sess.looks == [], '不排队、不补播'
    rec.close()


# ---------------------------------------------------------------- 8. 动作字段
class _V(object):
    def __init__(self, value):
        self.value = value


class _Cur(object):
    def __init__(self, value, desc):
        self.value = _V(value)
        self.action_desc = desc


class _Info(object):
    def __init__(self, value, desc, status, source=None):
        self.current_action = _Cur(value, desc)
        self.status = _V(status)
        self.action_desc = desc
        if source is not None:
            self.source = source


class _Resp(object):
    def __init__(self, info):
        self.info = info


def test_mc_action_field_extraction():
    resp = _Resp(_Info(3004, 'BIPED_WAVE', 100, 'app'))
    assert collect._extract_action_fields(resp) == (3004, 'BIPED_WAVE',
                                                    100, 'app')
    # 只给 info（话题消息没有外层 info 时也成立）
    assert collect._extract_action_fields(_Info(3012, 'TALK', 100)) == (
        3012, 'TALK', 100, None)
    # 字段缺失一律 None，不猜
    assert collect._extract_action_fields(object()) == (None, None, None, None)
