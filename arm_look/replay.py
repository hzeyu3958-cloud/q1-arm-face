# -*- coding: utf-8 -*-
"""回放采集到的 JSONL，离线重算判定并按「真实牵手区间」评分。

不需要 ROS、不需要板子、不碰串口：只读 JSONL，跑 ``guard.LiftDetector``。

用法::

    python3 arm_look/replay.py run_20261213.jsonl
    python3 arm_look/replay.py run.jsonl --mode compat       # 看旧算法残余误触发
    python3 arm_look/replay.py run.jsonl --show              # 逐帧判定明细
    python3 arm_look/replay.py run.jsonl --json out.json     # 机器可读统计

输入口径（**判定结果不能当输入**）：

* 帧：``{"kind":"frame","frames":N,"age_s":...,"deg":{...},"speech":{...}}``；
* 牵手证据：``{"kind":"hold","side":"left","seq":N}`` /
  ``{"kind":"hold_release","side":"left","seq":N}`` —— 这是**信号源原始事件**，
  不是 ``frame.hold.confirmed``（后者是判定结果，回放一律不读）；
* 人工标记：``{"kind":"marker","event":"scene|expect|hold_mark|release_mark"}``。

评分口径（每次牵手单独统计）：

* 误触发：落在任何牵手区间之外的触发；
* 漏触发：一次牵手区间里没有任何触发；
* 方向错误：区间内首次触发的侧与标记不符；
* 重复触发：同一区间内触发 ≥ 2 次；
* 触发延迟：首次触发时刻 - 该次牵手的开始时刻。

牵手区间优先用人工标记（``hold_mark`` / ``release_mark``）；没有标记时用
证据源原始事件（``kind=hold`` / ``hold_release``）合并出来，并在 ``source``
里注明。**人工标签只用于评分，不参与识别**；回放里没有任何"标签 → 判定"的通路。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import guard  # noqa: E402

# 松手后这么久内的触发仍算对该次牵手的迟到响应（动作链路本身要拉脚本）。
RELEASE_SLACK = 0.5
# 相邻同侧证据样本间隔小于此值，视为同一次牵手。
HOLD_JOIN_GAP = 0.6

SUPPORTED = ('frame', 'hold', 'hold_release', 'marker', 'meta', 'log',
             'action', 'signal', 'hold_skip')


class ReplayError(Exception):
    """输入文件为空、格式不支持或没有帧。"""


class HoldInterval(object):
    def __init__(self, side, t_start, t_end=None, source='marker'):
        self.side = side
        self.t_start = float(t_start)
        self.t_end = float(t_start if t_end is None else t_end)
        self.source = source
        self.triggers = []      # [(t, side)]
        self.verdict = None
        self.latency_s = None

    @property
    def duration(self):
        return max(0.0, self.t_end - self.t_start)

    def score(self):
        sides = [s for _, s in self.triggers]
        if not self.triggers:
            self.verdict = 'missed'
        else:
            self.latency_s = round(self.triggers[0][0] - self.t_start, 3)
            if sides[0] != self.side:
                self.verdict = 'wrong_side'
            elif len(sides) > 1:
                self.verdict = 'repeated'
            else:
                self.verdict = 'ok'
        return {'side': self.side, 'start': round(self.t_start, 3),
                'end': round(self.t_end, 3),
                'seconds': round(self.duration, 2),
                'source': self.source,
                'triggers': len(sides), 'trigger_sides': sides,
                'latency_s': self.latency_s, 'verdict': self.verdict}


class Scene(object):
    def __init__(self, name, expect, t):
        self.name = name
        self.expect = expect
        self.t0 = t
        self.t_end = None
        self.frames = 0
        self.triggers = []      # [(t, side, frames)]

    def close(self, t):
        self.t_end = t

    @property
    def duration(self):
        end = self.t_end if self.t_end is not None else self.t0
        return max(0.0, end - self.t0)

    def score_legacy(self):
        """没有牵手区间时的回退口径：只看人工声明的场景期望。"""
        sides = [s for _, s, _ in self.triggers]
        out = {'scene': self.name, 'expect': self.expect,
               'seconds': round(self.duration, 2), 'frames': self.frames,
               'triggers': len(sides), 'sides': sides,
               'false_trigger': 0, 'missed': 0, 'wrong_side': 0,
               'repeated': 0, 'latency_s': None}
        if sides:
            out['latency_s'] = round(self.triggers[0][0] - self.t0, 3)
        if self.expect == 'none' and sides:
            out['false_trigger'] = len(sides)
        if self.expect in ('left', 'right'):
            if not sides:
                out['missed'] = 1
            else:
                if sides[0] != self.expect:
                    out['wrong_side'] = 1
                if len(sides) > 1:
                    out['repeated'] = 1
        return out


def _read_all(path):
    if not os.path.isfile(path):
        raise ReplayError('找不到文件：%s' % path)
    recs = []
    with open(path, 'r', encoding='utf-8') as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except ValueError:
                raise ReplayError('第 %d 行不是合法 JSON：%s'
                                  % (lineno, line[:120]))
            if isinstance(obj, dict):
                recs.append(obj)
    if not recs:
        raise ReplayError('文件是空的：%s' % path)
    kinds = set(r.get('kind') for r in recs)
    if not (kinds & set(SUPPORTED)):
        raise ReplayError('没有可识别的记录（kind 不在 %s 内）：%s'
                          % ('/'.join(SUPPORTED), path))
    if 'frame' not in kinds:
        raise ReplayError('没有 kind=frame 记录，无法回放判定：%s' % path)
    return recs


def build(mode, params):
    speech = guard.SpeechGate()
    actions = guard.ActionGate()
    handhold = guard.HandHoldTracker() if mode == 'strict' else None
    det = guard.LiftDetector(mode=mode, speech=speech, actions=actions,
                             handhold=handhold, log=lambda m: None, **params)
    return det, speech, actions, handhold


def _order(recs, base):
    """按单调时间排序；时间相同保持文件顺序。"""
    out = []
    for i, r in enumerate(recs):
        t = r.get('t_mono')
        try:
            t = float(t) - base
        except (TypeError, ValueError):
            t = 0.0
        out.append((t, i, r))
    out.sort(key=lambda x: (x[0], x[1]))
    return out


def build_intervals_manual(marks, t_end):
    out, cur = [], None
    for ev, val, t in marks:
        if ev == 'hold_mark' and val in ('left', 'right'):
            if cur is not None:
                cur.t_end = t
                out.append(cur)
            cur = HoldInterval(val, t, source='marker')
        elif ev == 'release_mark' and cur is not None:
            cur.t_end = t
            out.append(cur)
            cur = None
        elif ev == 'scene' and cur is not None:
            cur.t_end = t
            out.append(cur)
            cur = None
    if cur is not None:
        cur.t_end = t_end
        out.append(cur)
    return out


def build_intervals_source(events, t_end, join_gap=HOLD_JOIN_GAP):
    """用证据源原始事件合并出牵手区间（输入信号，不是判定结果）。"""
    out, cur = [], None
    for t, kind, side in events:
        if kind == 'hold' and side in ('left', 'right'):
            if cur is not None and cur.side == side and t - cur.t_end <= join_gap:
                cur.t_end = t
            else:
                if cur is not None:
                    out.append(cur)
                cur = HoldInterval(side, t, t, source='source')
        elif kind == 'hold_release' and cur is not None:
            cur.t_end = max(cur.t_end, t)
            out.append(cur)
            cur = None
    if cur is not None:
        cur.t_end = t_end
        out.append(cur)
    return out


def assign(intervals, triggers):
    """把触发分给牵手区间，返回没落在任何区间的触发（= 误触发）。"""
    taken = set()
    for iv in intervals:
        lo = iv.t_start - 1e-6
        hi = iv.t_end + RELEASE_SLACK
        for i, (t, side, _f) in enumerate(triggers):
            if i in taken:
                continue
            if lo <= t <= hi:
                iv.triggers.append((t, side))
                taken.add(i)
    return [tr for i, tr in enumerate(triggers) if i not in taken]


def replay(path, mode='strict', params=None, show=False):
    params = dict(params or {})
    recs = _read_all(path)
    frames = [r for r in recs if r.get('kind') == 'frame']
    base = float(frames[0].get('t_mono') or 0.0)
    det, speech, actions, handhold = build(mode, params)

    holds_present = any(r.get('kind') in ('hold', 'hold_release') for r in recs)
    marks = []
    hold_events = []
    scenes = []
    cur = Scene('(before-first-scene)', None, 0.0)
    scenes.append(cur)
    triggers = []          # [(t, side, frames)]
    events = []            # 逐帧明细
    last_t = 0.0

    for t, _i, rec in _order(recs, base):
        kind = rec.get('kind')
        if kind == 'frame':
            last_t = t
            sp = rec.get('speech') or {}
            speech.sample({'speaking': sp.get('speaking'),
                           'enabled': sp.get('enabled'),
                           'tts_samples': sp.get('tts_samples')}, t)
            deg = rec.get('deg') or {}
            side = det.feed(deg, rec.get('age_s'), t, frames=rec.get('frames'))
            cur.frames += 1
            if side:
                triggers.append((t, side, rec.get('frames')))
                cur.triggers.append((t, side, rec.get('frames')))
                events.append((t, '%s TRIGGER %s frame=%s reason=%s'
                               % (mode, side, rec.get('frames'),
                                  det.reason)))
            elif show:
                events.append((t, '%s - frame=%s reason=%s dev=%s'
                               % (mode, rec.get('frames'), det.reason,
                                  (rec.get('decision') or {}).get('dev'))))
        elif kind == 'hold':
            side = rec.get('side')
            if handhold is not None and side in ('left', 'right'):
                handhold.update(side, t, seq=rec.get('seq'), source='file')
            hold_events.append((t, 'hold', side))
        elif kind == 'hold_release':
            side = rec.get('side')
            if handhold is not None:
                handhold.release(side, t, seq=rec.get('seq'), source='file')
            hold_events.append((t, 'hold_release', side))
        elif kind == 'marker':
            ev = rec.get('event')
            if ev == 'scene':
                if cur.frames or cur.triggers:
                    cur.close(t)
                cur = Scene(rec.get('value') or 'scene', rec.get('expect'), t)
                scenes.append(cur)
                marks.append(('scene', None, t))
            elif ev == 'expect':
                cur.expect = rec.get('value')
            elif ev in ('hold_mark', 'release_mark'):
                marks.append((ev, rec.get('value'), t))

    if cur.t_end is None:
        cur.close(last_t)

    if marks and any(m[0] == 'hold_mark' for m in marks):
        intervals = build_intervals_manual(marks, last_t)
        interval_source = 'marker'
    elif hold_events:
        intervals = build_intervals_source(hold_events, last_t)
        interval_source = 'source'
    else:
        intervals = []
        interval_source = 'none'

    false_triggers = assign(intervals, triggers)
    iv_rows = [iv.score() for iv in intervals]
    scoring = 'hold_interval' if intervals else 'scene_expect'

    rows = []
    for sc in scenes:
        if not sc.frames:
            continue
        lo = sc.t0
        hi = sc.t_end if sc.t_end is not None else last_t
        sc_iv = [iv for iv in intervals if lo - 1e-6 <= iv.t_start <= hi]
        sc_false = [tr for tr in false_triggers if lo - 1e-6 <= tr[0] <= hi]
        row = {'scene': sc.name, 'expect': sc.expect,
               'seconds': round(max(0.0, hi - lo), 2), 'frames': sc.frames,
               'triggers': len(sc.triggers),
               'sides': [s for _, s, _ in sc.triggers],
               'false_trigger': len(sc_false), 'missed': 0, 'wrong_side': 0,
               'repeated': 0, 'latency_s': None,
               'intervals': [iv.score() for iv in sc_iv]}
        if sc_iv:
            row['missed'] = sum(1 for iv in sc_iv if iv.verdict == 'missed')
            row['wrong_side'] = sum(1 for iv in sc_iv
                                    if iv.verdict == 'wrong_side')
            row['repeated'] = sum(1 for iv in sc_iv
                                  if iv.verdict == 'repeated')
            lat = [iv.latency_s for iv in sc_iv if iv.latency_s is not None]
            row['latency_s'] = min(lat) if lat else None
        elif scoring == 'scene_expect':
            row.update(sc.score_legacy())
        rows.append(row)

    totals = {
        'mode': mode,
        'scoring': scoring,
        'hold_input': 'raw_events' if holds_present else 'none',
        'interval_source': interval_source,
        'scenes': len(rows),
        'frames': sum(r['frames'] for r in rows),
        'triggers': len(triggers),
        'hold_intervals': len(intervals),
        'false_triggers': len(false_triggers),
        'false_trigger_scenes': sum(1 for r in rows if r['false_trigger']),
        'missed_holds': sum(1 for iv in intervals if iv.verdict == 'missed'),
        'wrong_side_holds': sum(1 for iv in intervals
                                if iv.verdict == 'wrong_side'),
        'repeated_holds': sum(1 for iv in intervals
                              if iv.verdict == 'repeated'),
        'latencies_s': [iv.latency_s for iv in intervals
                        if iv.latency_s is not None],
        # 兼容旧报告的字段名
        'missed_scenes': sum(1 for r in rows if r['missed']),
        'wrong_side_scenes': sum(1 for r in rows if r['wrong_side']),
        'repeated_scenes': sum(1 for r in rows if r['repeated']),
    }
    return rows, totals, events, det, iv_rows


def main(argv=None):
    p = argparse.ArgumentParser(description='回放 arm_look 采集 JSONL（离线）')
    p.add_argument('jsonl')
    p.add_argument('--mode', choices=['strict', 'compat', 'both'],
                   default='strict')
    p.add_argument('--threshold', type=float, default=15.0)
    p.add_argument('--sustain', type=float, default=0.4)
    p.add_argument('--rearm', type=float, default=8.0)
    p.add_argument('--rearm-hold', type=float, default=1.5)
    p.add_argument('--cooldown', type=float, default=3.0)
    p.add_argument('--max-age', type=float, default=1.0)
    p.add_argument('--max-gap', type=float, default=0.6)
    p.add_argument('--show', action='store_true', help='打印逐帧判定')
    p.add_argument('--json', default=None, help='把统计写进 JSON')
    a = p.parse_args(argv)

    params = dict(threshold=a.threshold, sustain=a.sustain, rearm=a.rearm,
                  rearm_hold=a.rearm_hold, cooldown=a.cooldown,
                  max_age=a.max_age, max_gap=a.max_gap)
    modes = ['strict', 'compat'] if a.mode == 'both' else [a.mode]
    out = {'file': os.path.abspath(a.jsonl), 'results': {}}
    any_bad = False
    for mode in modes:
        try:
            rows, totals, events, det, iv_rows = replay(
                a.jsonl, mode, params, a.show)
        except ReplayError as e:
            print('回放失败：%s' % e, file=sys.stderr)
            return 2
        out['results'][mode] = {'totals': totals, 'scenes': rows,
                                'holds': iv_rows,
                                'stats': det.snapshot()['stats']}
        print('== mode=%s 评分=%s 牵手区间来源=%s 原始证据=%s =='
              % (mode, totals['scoring'], totals['interval_source'],
                 totals['hold_input']))
        print('帧 %d，场景 %d，触发 %d 次；牵手 %d 次，误触发 %d，漏触发 %d，'
              '方向错误 %d，重复 %d' % (
                  totals['frames'], totals['scenes'], totals['triggers'],
                  totals['hold_intervals'], totals['false_triggers'],
                  totals['missed_holds'], totals['wrong_side_holds'],
                  totals['repeated_holds']))
        if mode == 'strict' and totals['hold_input'] == 'none':
            print('[warn] 文件里没有 kind=hold / hold_release 原始牵手事件：'
                  '严格模式必然全部静默，不能当作验收通过。')
        for iv in iv_rows:
            print('  · 牵手 %-5s %6.2fs–%6.2fs  触发%d  延迟%s  → %s'
                  % (iv['side'], iv['start'], iv['end'], iv['triggers'],
                     '-' if iv['latency_s'] is None else
                     '%.2fs' % iv['latency_s'], iv['verdict']))
        for r in rows:
            flag = []
            if r['false_trigger']:
                flag.append('误触发%d' % r['false_trigger'])
            if r['missed']:
                flag.append('漏触发%d' % r['missed'])
            if r['wrong_side']:
                flag.append('方向错%d' % r['wrong_side'])
            if r['repeated']:
                flag.append('重复%d' % r['repeated'])
            print('  - %-16s expect=%-5s %5.1fs 帧%-5d 触发%d %s%s' % (
                r['scene'], r['expect'], r['seconds'], r['frames'],
                r['triggers'], r['sides'],
                ('  ← ' + '/'.join(flag)) if flag else ''))
            if r['false_trigger'] or r['missed'] or r['wrong_side'] \
                    or r['repeated']:
                any_bad = True
        print('  检测器统计: %s' % json.dumps(det.snapshot()['stats'],
                                          ensure_ascii=False))
        if a.show:
            for t, line in events:
                print('    %8.2fs  %s' % (t, line))
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        print('统计已写入 %s' % os.path.abspath(a.json))
    if any_bad:
        print('结论：存在误触发/漏触发/方向错误/重复，不能算通过。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
