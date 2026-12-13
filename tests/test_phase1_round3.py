# -*- coding: utf-8 -*-
"""第一阶段第三轮复验（清单 1e6d036）的回归用例。

覆盖：

A. 主程序派发（P0）：``main → Session → 工作线程 → run_look → finish`` 全链路，
   动作成功/返回失败/抛异常三种情况都要释放忙碌状态。
B. 证据语义（P1）：``valid:false`` 是失效不是松手、松手后独立重新计数、
   超前时间戳拒绝且不延长有效期、同刻重复上报不凑样本、坏行跳过不猜。
C. 回放可用性（P1）：评分只认人工标注、按到达顺序喂入、还原运行配置、
   ``action_desc`` 解析。

全部离线：不连板子、不碰串口、不执行动作脚本。
"""
import json
import os
import threading
import time
from types import SimpleNamespace

import pytest

import arm_look as app
import collect
import guard
import replay
from test_phase1_fix import (REST, PULL_L, PULL_R, SILENT, STEP, Rig,
                             append_jsonl, make_watcher)

HOLD = guard.HandHoldTracker


# ================================================================ A. 主程序
def _run_main(monkeypatch, run_look, frames_total=130):
    """从 main() 进入，跑完整个派发链路；返回 (calls, errors, session)。"""
    class EndOfFrames(BaseException):
        pass

    calls, errors, workers = [], [], []
    state = {'frame': -1, 'session': None}
    session_type = app.Session

    def clock():
        return state['frame'] / 10.0

    def capture_session(*args, **kwargs):
        state['session'] = session_type(*args, clock=clock, **kwargs)
        return state['session']

    def make_thread(*args, **kwargs):
        worker = threading.Thread(*args, **kwargs)
        workers.append(worker)
        return worker

    def advance(_seconds):
        while workers:
            worker = workers.pop()
            worker.join(timeout=2)
            assert not worker.is_alive()

    def fetch(_url):
        state['frame'] += 1
        frame = state['frame']
        if frame >= frames_total:
            raise EndOfFrames()
        sess = state['session']
        if frame == 50:
            sess.handhold.release('left', clock(), seq=frame)
        if 30 <= frame < 50 or frame >= 100:
            side = 'left' if frame < 50 else 'right'
            sess.handhold.update(side, clock(), seq=frame)
            pose = PULL_L if side == 'left' else PULL_R
        else:
            pose = REST
        return pose, 0.05, frame + 1

    monkeypatch.setattr(app, 'Session', capture_session)
    monkeypatch.setattr(app, 'fetch_joints', fetch)
    monkeypatch.setattr(app, 'run_look', run_look)
    monkeypatch.setattr(app, 'threading', SimpleNamespace(Thread=make_thread))
    monkeypatch.setattr(threading, 'excepthook',
                        lambda e: errors.append(repr(e.exc_value)))
    monkeypatch.setattr(app, 'time', SimpleNamespace(
        monotonic=clock, sleep=advance, strftime=time.strftime))
    monkeypatch.setattr(app.signal, 'signal', lambda *a: None)
    with pytest.raises(EndOfFrames):
        app.main(['--dry-run', '--no-speech-gate'])
    return calls, errors, state['session']


@pytest.mark.parametrize('how', ['raise', 'false'])
def test_main_releases_busy_when_look_fails(monkeypatch, capsys, how):
    """动作抛异常或返回失败：错误可见、忙碌释放、冷却后仍能接下一次。"""
    def run_look(side, *a, **k):
        if side == 'left':
            if how == 'raise':
                raise RuntimeError('boom')
            return False
        return True

    calls, errors, sess = _run_main(monkeypatch, run_look)
    out = capsys.readouterr().out
    assert errors == [], '线程里不得抛未捕获异常'
    assert (sess.det.stats['triggers'] == {'left': 1, 'right': 1}), \
        '动作失败不能吃掉后续合法请求'
    assert sess.busy is False and sess.suppressed == []
    assert 'left' in out and ('LOOK_FAILED' in out or 'LOOK_NOT_OK' in out), \
        '失败必须在日志里看得见'


# ================================================================ B. 证据语义
@pytest.mark.parametrize('side,pull', [('left', PULL_L), ('right', PULL_R)])
def test_invalid_is_unknown_not_release(tmp_path, side, pull):
    """valid:false → 未知：撤销确认、保留锁定；恢复同侧也不得再转一次。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    open(w.path, 'w').close()
    r.run(REST, 30, watcher=w)
    seq = 0
    for _ in range(35):
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side]

    r.det.notify_done(r.t)                       # 动作做完
    seq += 1
    r.step(pull, watcher=w, append=[{'side': side, 'valid': False, 'seq': seq}])
    assert r.hold.state(side, r.t) == HOLD.UNKNOWN
    assert r.hold.counts['invalidated'] == 1
    assert r.hold.counts['releases'] == 0, '失效不得记成松手'
    assert r.det._locked == side, '失效不得解锁'

    r.run(REST, 40, watcher=w)                   # 回位 4 秒
    for _ in range(20):                          # 同侧信号恢复并再次抬肩
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side], '失效+恢复不等于松手+再牵，不能再转一次'

    # 正例：真正的松手事件之后，新一轮仍可触发
    r.run(REST, 20, watcher=w)
    seq += 1
    r.step(REST, watcher=w,
           append=[{'side': side, 'holding': False, 'seq': seq}])
    r.run(REST, 20, watcher=w)
    for _ in range(30):
        seq += 1
        r.step(pull, watcher=w, append=[{'side': side, 'seq': seq}])
    assert r.sides == [side, side], '确认松手后允许下一次'


def test_invalid_direct_call_matches_file():
    """直接调 update(valid=False) 与文件里的 valid:false 同一语义。"""
    h = guard.HandHoldTracker()
    for i in range(3):
        h.update('left', i * 0.1, seq=i + 1)
    assert h.confirmed(0.2) == 'left'
    h.update('left', 0.3, seq=4, valid=False)
    assert h.state('left', 0.35) == HOLD.UNKNOWN
    assert h.confirmed(0.35) is None
    assert h.counts['releases'] == 0
    for i in range(3):
        h.update('left', 0.4 + i * 0.1, seq=5 + i)
    assert h.state('left', 0.6) == HOLD.HELD


def test_release_discards_old_samples_per_side():
    """松手前后不得拼计数；双侧松手清两侧。"""
    h = guard.HandHoldTracker(min_samples=3)
    h.update('left', 3.0, seq=1)
    h.update('left', 3.1, seq=2)
    h.release('left', 3.2, seq=3)
    h.update('left', 3.3, seq=4)
    assert h.confirmed(3.3) is None, '3.0/3.1 的旧样本不得参与'
    assert len(h.samples) == 1
    h.update('left', 3.4, seq=5)
    h.update('left', 3.5, seq=6)
    assert h.confirmed(3.5) == 'left'

    h2 = guard.HandHoldTracker(min_samples=2)
    h2.update('left', 1.0, seq=1)
    h2.update('right', 1.1, seq=2)
    h2.release(None, 1.2, seq=3)
    assert h2.samples == []
    assert h2.confirmed(1.2) is None


def test_hold_file_release_then_new_series(tmp_path):
    """文件走一遍：release 之后单条新样本不够，续上才确认。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    open(w.path, 'w').close()
    r.run(REST, 30, watcher=w)
    seq = 0
    for _ in range(2):
        seq += 1
        r.step(PULL_L, watcher=w, append=[{'side': 'left', 'seq': seq}])
    seq += 1
    r.step(PULL_L, watcher=w,
           append=[{'event': 'release', 'side': 'left', 'seq': seq}])
    seq += 1
    r.step(PULL_L, watcher=w, append=[{'side': 'left', 'seq': seq}])
    assert len(r.hold.samples) == 1, '松手清掉了之前的样本'
    assert r.hold.confirmed(r.t) is None
    assert r.sides == []


def test_future_source_time_rejected_and_not_extended(tmp_path):
    """来源时间超前 2 秒：拒绝；断流后不得因为负帧龄而延长有效期。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    open(w.path, 'w').close()
    r.run(REST, 30, watcher=w)
    for i in range(3):
        r.step(PULL_L, watcher=w,
               append=[{'side': 'left', 'seq': i + 1, 't': r.wall + 2.0}])
    assert r.hold.counts['accepted'] == 0, '明显超前的时间戳不得进样本'
    assert w.stats['skew'] >= 1
    r.run(PULL_L, 10, watcher=w)                 # 静默 1 秒
    assert r.sides == [], '断流后自主抬肩必须 0 次'
    for i in range(30):                          # 正常对时的新样本仍能触发
        r.step(PULL_L, watcher=w, append=[{'side': 'left', 'seq': 100 + i}])
    assert r.sides == ['left']

    # 容差内的轻微超前：按到达时间记，不延长有效期
    r2 = Rig()
    w2 = make_watcher(tmp_path, r2, name='hold2.jsonl')
    open(w2.path, 'w').close()
    r2.run(REST, 30, watcher=w2)
    r2.step(PULL_L, watcher=w2,
            append=[{'side': 'left', 'seq': 1, 't': r2.wall + 0.5}])
    assert r2.hold.last_seen['left'] is not None
    assert r2.hold.last_seen['left'] <= r2.t, '超前样本不得延长有效期'


def test_same_source_time_does_not_accumulate():
    """同一来源时刻连写 seq=1,2,3 不能凑成持续牵手；时间倒退一并拒绝。"""
    h = guard.HandHoldTracker(min_samples=3)
    assert h.update('left', 1.0, seq=1, t_src=1.0)
    assert not h.update('left', 1.0, seq=2, t_src=1.0), '同刻重复不得计入'
    assert h.update('left', 1.1, seq=3, t_src=1.1)
    assert not h.update('left', 1.2, seq=4, t_src=1.0), '来源时间倒退不得计入'
    assert h.update('left', 1.2, seq=5, t_src=1.2)
    assert h.counts['rejected'] == 2
    assert h.confirmed(1.2) == 'left', '正常递增序列仍要能确认'


def test_bad_event_lines_are_counted_and_skipped(tmp_path):
    """event 不是字符串、side 不是 left/right、未知事件名：计 bad 跳过。"""
    r = Rig()
    w = make_watcher(tmp_path, r)
    open(w.path, 'w').close()
    r.run(REST, 30, watcher=w)
    for i in range(30):
        r.step(PULL_L, watcher=w, append=[{'side': 'left', 'seq': i + 1}])
    assert r.sides == ['left']
    r.det.notify_done(r.t)
    r.run(REST, 20, watcher=w)

    bad0 = w.stats['bad']
    r.step(REST, watcher=w, append=[
        {'event': 5, 'side': 'left'},            # 事件名类型错
        {'event': ['release'], 'side': 'left'},  # 事件名类型错
        {'side': 5, 'seq': 900},                 # side 类型错
        {'event': 'wave', 'side': 'left', 'seq': 901},   # 未知事件名
    ])
    assert w.stats['bad'] == bad0 + 4, '四行都应计入 bad'
    assert r.hold.state('left', r.t) != HOLD.RELEASED, '坏行不得被当成松手'
    assert r.hold.state('right', r.t) == HOLD.UNKNOWN

    r.step(REST, watcher=w, append=[{'side': 'right', 'seq': 902}])
    assert r.hold.state('right', r.t) == HOLD.HELD, '后续合法记录照常生效'


# ================================================================ C. 回放
def _frame(t, p, frames, speech=SILENT):
    return {'kind': 'frame', 't_mono': t, 'frames': frames, 'age_s': 0.05,
            'deg': p, 'speech': dict(speech),
            'decision': {}}


def _write(tmp_path, rows, name='run.jsonl'):
    p = os.path.join(str(tmp_path), name)
    with open(p, 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    return p


def test_replay_does_not_trust_source_events_as_truth(tmp_path):
    """expect none 场景里的误报信号 + 抬肩：必须计误触，不能判 ok。"""
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 'rest', 'expect': 'none'}]
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    rows.append({'kind': 'marker', 't_mono': t, 'event': 'scene',
                 'value': 'false_hold', 'expect': 'none'})
    for i in range(30):
        rows.append({'kind': 'hold', 't_mono': t, 'side': 'left',
                     'seq': i + 1})
        rows.append(_frame(t, PULL_L, 100 + i))
        t = round(t + STEP, 6)
    p = _write(tmp_path, rows)

    scenes, totals, _, _, holds = replay.replay(p, 'strict')
    assert totals['triggers'] == 1
    assert totals['scored'] is True
    assert totals['scoring'] == 'scene_expect'
    assert holds == [], '证据源事件不能当评分区间'
    assert totals['false_triggers'] == 1, '误转必须计误触'
    assert totals['missed_holds'] == 0
    by = {s['scene']: s for s in scenes}
    assert by['false_hold']['false_trigger'] == 1
    assert totals['false_trigger_scenes'] == 1
    assert totals['false_triggers'] == sum(s['false_trigger'] for s in scenes)


def test_replay_never_uses_not_yet_arrived_evidence(tmp_path):
    """样本晚 0.5s 才到：实时 0 次，回放也必须 0 次。"""
    rows = []
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    hold_t0 = t
    for i in range(6):                       # 举 0.6s（过 sustain）
        rows.append(_frame(t, PULL_L, 100 + i))
        t = round(t + STEP, 6)
    for i in range(24):                      # 之后回位
        rows.append(_frame(t, REST, 200 + i))
        t = round(t + STEP, 6)
    for i in range(12):                      # 来源时间在抬肩期间，晚 0.5s 到达
        rows.append({'kind': 'hold', 't_mono': round(hold_t0 + i * 0.05 + 0.5, 6),
                     't_src': round(hold_t0 + i * 0.05, 6),
                     'side': 'left', 'seq': i + 1})
    late = _write(tmp_path, rows, 'late.jsonl')
    _, tot, _, _, _ = replay.replay(late, 'strict')
    assert tot['triggers'] == 0, '还没到达的证据不得提前使用'

    on_time = []
    for r in rows:                           # 对照：同一信号改成按时到达
        r2 = dict(r)
        if r2.get('kind') == 'hold':
            r2['t_mono'] = r2['t_src']
        on_time.append(r2)
    p2 = _write(tmp_path, on_time, 'ontime.jsonl')
    _, tot2, _, _, _ = replay.replay(p2, 'strict')
    assert tot2['triggers'] == 1, '按时到达的证据必须能触发'


def test_replay_restores_run_config(tmp_path):
    """meta 里的运行配置要还原；被命令行覆盖或缺字段都要标出来。"""
    cfg_params = {'threshold': 15.0, 'sustain': 0.4, 'rearm': 8.0,
                  'rearm_hold': 1.5, 'cooldown': 3.0, 'max_age': 1.0,
                  'max_gap': 0.6}
    rows = [{'kind': 'meta', 't_mono': 0.0, 'mode': 'strict',
             'speech_gate': False, 'params': dict(cfg_params),
             'hold_params': {'min_samples': 3, 'window': 0.8,
                             'max_sample_age': 0.6, 'release_grace': 1.5}}]
    unknown_speech = {'speaking': None, 'enabled': None, 'tts_samples': 0}
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1, speech=unknown_speech))
        t = round(t + STEP, 6)
    for i in range(30):
        rows.append({'kind': 'hold', 't_mono': t, 'side': 'left',
                     'seq': i + 1})
        rows.append(_frame(t, PULL_L, 100 + i, speech=unknown_speech))
        t = round(t + STEP, 6)
    p = _write(tmp_path, rows)

    _, tot, _, _, _ = replay.replay(p, 'strict')
    assert tot['config']['has_meta'] is True
    assert tot['config']['missing'] == []
    assert tot['triggers'] == 1, 'speech_gate=false 的录制必须能原样重算'

    _, tot2, _, _, _ = replay.replay(p, 'strict', {'threshold': 60.0})
    assert 'threshold' in tot2['config']['overridden']
    assert tot2['triggers'] == 0, '覆盖后的参数必须真的生效'

    old = [r for r in rows if r.get('kind') != 'meta']
    _, tot3, _, _, _ = replay.replay(_write(tmp_path, old, 'old.jsonl'),
                                     'strict')
    assert tot3['config']['has_meta'] is False
    assert tot3['triggers'] == 0, '语音状态未知默认阻断（旧记录不可信）'


def test_collect_extracts_action_desc_from_info():
    """info.action_desc 在顶层时也要读到；0 与缺失严格区分。"""
    info = SimpleNamespace(current_action=SimpleNamespace(value=0),
                           action_desc='wave',
                           status=SimpleNamespace(value=100),
                           source='app')
    assert collect._extract_action_fields(info) == (0, 'wave', 100, 'app')

    nested = SimpleNamespace(info=SimpleNamespace(
        current_action=SimpleNamespace(value=3004, action_desc='hello'),
        status=SimpleNamespace(value=100), source='app'))
    assert collect._extract_action_fields(nested) == (3004, 'hello', 100, 'app')

    assert collect._extract_action_fields(SimpleNamespace()) == (
        None, None, None, None)
