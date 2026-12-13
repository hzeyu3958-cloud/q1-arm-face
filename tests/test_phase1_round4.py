# -*- coding: utf-8 -*-
"""第四轮复验（清单 d7d479a）补充用例。

附录 `test_phase1_file_edges.py` 覆盖了主路径；这里补它没有明说、但清单
要求「另测」的边界：

1. 失效与显式松手同时出现 → 失效优先，不解锁；
2. 非法侧别不得被放大成「两侧松手」；
3. `holding` / `valid` 必须是 JSON 布尔（0 / "false" / null 都是坏的）；
4. collect.py 的 `--record` 路径同样分开记录到达时间 / 采样时刻 / 来源时间；
5. 回放的倒序与重复样本校验与实时一致，且不被延迟到达续命；
6. 检测 / 派发 / 抑制 / 执行四层分开统计，纯采集文件标为未知。

全部离线：不连板子、不碰串口、不执行动作脚本。
"""
import json
import time
from types import SimpleNamespace

import pytest

import arm_look
import collect
import guard
import replay
from test_phase1_fix import REST, PULL_L, PULL_R, WALL0, append_jsonl


def _watcher(tmp_path, name='hold.jsonl'):
    """建一个已「跳过历史」的只读文件桥 + 它的 tracker。"""
    tr = guard.HandHoldTracker()
    w = arm_look.HoldFileWatcher(str(tmp_path / name), tr)
    (tmp_path / name).touch()
    w.poll_once(now=0.0, wall=WALL0)
    return w, tr


def _feed(w, tr, rows, t0=1.0, wall0=WALL0 + 1.0, step=0.1):
    """逐行追加并轮询（到达时间与来源时间各走各的）。"""
    t, wall = t0, wall0
    for obj in rows:
        append_jsonl(w.path, obj, wall)
        w.poll_once(now=t, wall=wall)
        t = round(t + step, 6)
        wall += step
    return t


# ------------------------------------------------------- 1. 失效优先与坏侧别
@pytest.mark.parametrize('side', ['left', 'right'])
def test_invalid_wins_over_release(tmp_path, side):
    """valid:false 与 holding:false 同现：按失效处理（未知），不是松手。"""
    w, tr = _watcher(tmp_path)
    _feed(w, tr, [{'side': side, 'seq': 1},
                  {'side': side, 'seq': 2},
                  {'side': side, 'seq': 3}])
    assert tr.confirmed(1.3) == side
    _feed(w, tr, [{'side': side, 'seq': 10, 'valid': False,
                   'holding': False}], t0=2.0, wall0=WALL0 + 2.0)
    assert tr.counts['invalidated'] == 1
    assert tr.counts['releases'] == 0, 'valid:false 不得被当成松手'
    assert tr.state(side, 2.1) == tr.UNKNOWN
    assert tr.confirmed(2.1) is None


def test_bad_side_does_not_release_both(tmp_path):
    """写了 side 但写错：整行坏，不能退化成「两侧都松手」。"""
    w, tr = _watcher(tmp_path)
    _feed(w, tr, [{'side': 'left', 'seq': 1},
                  {'side': 'left', 'seq': 2},
                  {'side': 'left', 'seq': 3},
                  {'side': 'right', 'seq': 4},
                  {'side': 'right', 'seq': 5},
                  {'side': 'right', 'seq': 6}])
    bad0 = w.stats['bad']
    w.poll_once(now=2.0, wall=WALL0 + 2.0)   # 无新内容
    append_jsonl(w.path, {'event': 'release', 'side': 'center', 'seq': 7},
                 WALL0 + 2.0)
    w.poll_once(now=2.1, wall=WALL0 + 2.1)
    assert w.stats['bad'] == bad0 + 1
    assert tr.counts['releases'] == 0
    assert tr.state('left', 2.2) == tr.HELD
    assert tr.state('right', 2.2) == tr.HELD


# ------------------------------------------------------- 2. 布尔字段严格
@pytest.mark.parametrize('bad', [0, 1, 'false', 'true', None, '', []])
def test_holding_and_valid_must_be_json_bool(tmp_path, bad):
    """数字/字符串/空值都不是 JSON 布尔：整行记 bad，绝不当成牵手或松手。"""
    w, tr = _watcher(tmp_path)
    bad0 = w.stats['bad']
    append_jsonl(w.path, {'side': 'left', 'seq': 1, 'holding': bad}, WALL0 + 1.0)
    append_jsonl(w.path, {'side': 'left', 'seq': 2, 'valid': bad}, WALL0 + 1.1)
    w.poll_once(now=1.0, wall=WALL0 + 1.0)
    assert w.stats['bad'] == bad0 + 2
    assert tr.samples == [] and tr.counts['accepted'] == 0
    assert tr.counts['releases'] == 0 and tr.counts['invalidated'] == 0


def test_real_bool_still_works(tmp_path):
    """严格校验不能误伤正常布尔值。"""
    w, tr = _watcher(tmp_path)
    _feed(w, tr, [{'side': 'left', 'seq': i, 'holding': True}
                  for i in range(1, 4)])
    assert tr.confirmed(1.2) == 'left'
    _feed(w, tr, [{'side': 'left', 'seq': 9, 'holding': False}],
          t0=2.0, wall0=WALL0 + 2.0)
    assert tr.counts['releases'] == 1
    assert tr.state('left', 2.1) == tr.RELEASED


# ------------------------------------------------------- 3. collect 记录三分
def test_collect_record_keeps_arrival_and_sample_time(tmp_path, monkeypatch):
    """collect.py 的 --record 路径：到达 3.6/3.7/3.8、采样 3.1/3.2/3.3、回放 0 次。"""
    class EndOfFrames(BaseException):
        pass

    src = tmp_path / 'hold.jsonl'
    out = tmp_path / 'collect.jsonl'
    src.touch()
    state = {'frame': -1}
    watchers, recs = [], []

    def clock():
        return state['frame'] / 10.0

    def fetch(_url):
        state['frame'] += 1
        f = state['frame']
        if f >= 45:
            raise EndOfFrames()
        wall = WALL0 + clock()
        if 36 <= f <= 38:
            append_jsonl(str(src), {'side': 'left', 'seq': f}, wall - 0.5)
        if watchers:
            watchers[0].poll_once(now=clock(), wall=wall)
        return (PULL_L if 30 <= f <= 35 else REST), 0.05, f + 1

    def status_fail(*_a, **_kw):
        raise OSError('no mouth_talk in test')

    fake_time = SimpleNamespace(monotonic=clock, time=lambda: WALL0 + clock(),
                                sleep=lambda _s: None, strftime=time.strftime)
    real_recorder = collect.Recorder

    def new_recorder(*a, **kw):
        recs.append(real_recorder(*a, **kw))
        return recs[-1]

    monkeypatch.setattr(collect, 'time', fake_time)
    monkeypatch.setattr(collect, 'fetch_joints', fetch)
    monkeypatch.setattr(collect, 'fetch_status', status_fail)
    monkeypatch.setattr(collect, 'Recorder', new_recorder)
    monkeypatch.setattr(collect.MarkerReader, 'start', lambda self: None)
    monkeypatch.setattr(arm_look.HoldFileWatcher, 'start',
                        lambda w: watchers.append(w))
    with pytest.raises(EndOfFrames):
        collect.main(['--out', str(out), '--duration', '120',
                      '--hold-file', str(src)])
    if recs:
        recs[0].close()

    rows = [json.loads(line) for line
            in out.read_text(encoding='utf-8').splitlines() if line.strip()]
    holds = [r for r in rows if r['kind'] == 'hold']
    assert len(holds) == 3
    assert [round(r['t_mono'], 3) for r in holds] == [3.6, 3.7, 3.8]
    assert [round(r['t_sample'], 3) for r in holds] == [3.1, 3.2, 3.3]
    assert all('t_src' in r for r in holds), 'collect 也必须写来源时间'
    totals = replay.replay(str(out))[1]
    assert totals['triggers'] == 0, '延迟到达不能被回放提前使用'
    assert totals['dispatch']['unknown'] is True, '纯采集文件不声称派发'


# ------------------------------------------------------- 4. 回放与实时一致
def _frames(n_rest, n_pull, step=0.1):
    rows, t = [], 0.0
    for i in range(n_rest + n_pull):
        deg = REST if i < n_rest else PULL_L
        rows.append({'kind': 'frame', 'frames': i + 1, 'age_s': 0.05,
                     'deg': dict(deg), 't_mono': round(t, 4),
                     'speech': {'speaking': False, 'enabled': True,
                                'tts_samples': 20}})
        t += step
    return rows


def _meta():
    return {'kind': 'meta', 'mode': 'strict', 'speech_gate': False,
            'params': {'threshold': 15.0, 'sustain': 0.4}, 'hold_params': {}}


def _write(path, rows):
    with open(path, 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r) + '\n')


def test_replay_rejects_duplicate_source_time_like_realtime(tmp_path):
    """三条同来源时间的上报在回放里也只能算一条 → 不触发。"""
    path = tmp_path / 'dup.jsonl'
    rows = [_meta()] + _frames(30, 20)
    for i in range(3):
        rows.append({'kind': 'hold', 'side': 'left', 'seq': i + 1,
                     't_mono': round(3.1 + 0.1 * i, 4),
                     't_sample': 3.1, 't_src': 3.1})
    _write(path, rows)
    totals = replay.replay(str(path))[1]
    assert totals['triggers'] == 0


def test_replay_accepts_advancing_evidence(tmp_path):
    """正常推进的同一组证据（正例）在回放里按时触发同一方向。"""
    path = tmp_path / 'ok.jsonl'
    rows = [_meta()] + _frames(30, 20)
    for i in range(3):
        rows.append({'kind': 'hold', 'side': 'left', 'seq': i + 1,
                     't_mono': round(3.1 + 0.1 * i, 4),
                     't_sample': round(3.1 + 0.1 * i, 4),
                     't_src': round(3.1 + 0.1 * i, 4)})
    _write(path, rows)
    totals = replay.replay(str(path))[1]
    assert totals['triggers'] == 1


def test_replay_ignores_sample_time_of_late_arrivals(tmp_path):
    """样本年龄 0.5s、延迟 0.5s 才到：按采样时刻算新鲜度 → 不凑够三帧。"""
    path = tmp_path / 'late.jsonl'
    rows = [_meta()] + _frames(30, 20)
    for i in range(3):
        rows.append({'kind': 'hold', 'side': 'left', 'seq': i + 1,
                     't_mono': round(3.6 + 0.1 * i, 4),
                     't_sample': round(3.1 + 0.1 * i, 4),
                     't_src': round(3.1 + 0.1 * i, 4)})
    _write(path, rows)
    assert replay.replay(str(path))[1]['triggers'] == 0


# ------------------------------------------------------- 5. 四层分开统计
def _dispatch_rows():
    return [
        {'kind': 'dispatch', 'side': 'left', 't_mono': 3.4},
        {'kind': 'suppress', 'side': 'right', 't_mono': 7.2},
        {'kind': 'action_result', 'side': 'left', 'ok': True, 't_mono': 9.0},
        {'kind': 'action_result', 'side': 'right', 'ok': False, 't_mono': 8.0},
    ]


def test_replay_separates_detection_dispatch_and_result(tmp_path):
    path = tmp_path / 'act.jsonl'
    _write(path, [_meta()] + _frames(5, 5) + _dispatch_rows())
    totals = replay.replay(str(path))[1]
    d = totals['dispatch']
    assert d['recorded'] is True and d['unknown'] is False
    assert (d['dispatched'], d['suppressed']) == (1, 1)
    assert (d['action_ok'], d['action_failed']) == (1, 1)
    assert d['detected'] == totals['triggers']


def test_pure_collect_file_is_unknown_not_passed(tmp_path):
    path = tmp_path / 'pure.jsonl'
    _write(path, [_meta()] + _frames(5, 5))
    totals = replay.replay(str(path))[1]
    d = totals['dispatch']
    assert d['unknown'] is True and d['recorded'] is False
    assert d['dispatched'] == 0 and d['suppressed'] == 0
