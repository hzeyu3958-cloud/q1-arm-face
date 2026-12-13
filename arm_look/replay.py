# -*- coding: utf-8 -*-
"""回放采集到的 JSONL，离线重算判定并按场景评分。

不需要 ROS、不需要板子、不碰串口：只读 JSONL，跑 ``guard.LiftDetector``。

用法::

    python3 arm_look/replay.py run_20261213.jsonl
    python3 arm_look/replay.py run.jsonl --mode compat       # 看旧算法残余误触发
    python3 arm_look/replay.py run.jsonl --show              # 逐帧判定明细
    python3 arm_look/replay.py run.jsonl --json out.json     # 机器可读统计

评分口径（按采集时的人工标记分场景）：

* 误触发：期望 none，却触发了；
* 漏触发：期望 left/right，却一次没触发；
* 方向错误：触发侧与期望不符；
* 重复触发：同一场景触发超过 1 次；
* 触发延迟：场景开始到第一次触发的秒数。

**人工标记只用于事后评分，不参与识别**；回放里没有任何"标签 → 判定"的通路。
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


class Scene(object):
    def __init__(self, name, expect, t):
        self.name = name
        self.expect = expect
        self.t0 = t
        self.t_end = None
        self.frames = 0
        self.triggers = []      # [(t, side)]
        self.marks = []         # [('hold','left',t), ('release',None,t)]

    def close(self, t):
        self.t_end = t

    @property
    def duration(self):
        end = self.t_end if self.t_end is not None else self.t0
        return max(0.0, end - self.t0)

    def score(self):
        sides = [s for _, s in self.triggers]
        out = {'scene': self.name, 'expect': self.expect,
               'seconds': round(self.duration, 2), 'frames': self.frames,
               'triggers': len(sides), 'sides': sides,
               'false_trigger': False, 'missed': False,
               'wrong_side': False, 'repeated': False,
               'latency_s': None}
        if sides:
            out['latency_s'] = round(self.triggers[0][0] - self.t0, 3)
        if self.expect == 'none' and sides:
            out['false_trigger'] = True
        if self.expect in ('left', 'right'):
            if not sides:
                out['missed'] = True
            else:
                if sides[0] != self.expect:
                    out['wrong_side'] = True
                if len(sides) > 1:
                    out['repeated'] = True
        return out


def load(path):
    with open(path, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except ValueError:
                continue


def build(mode, params):
    speech = guard.SpeechGate()
    actions = guard.ActionGate()
    handhold = guard.HandHoldTracker() if mode == 'strict' else None
    det = guard.LiftDetector(mode=mode, speech=speech, actions=actions,
                             handhold=handhold, log=lambda m: None, **params)
    return det, speech, actions, handhold


def first_frame_t(path):
    """先扫一遍拿到首帧单调时间，作为所有相对时间的基准。"""
    for rec in load(path):
        if rec.get('kind') == 'frame':
            return float(rec.get('t_mono') or 0.0)
    return 0.0


def replay(path, mode='strict', params=None, show=False):
    params = dict(params or {})
    det, speech, actions, handhold = build(mode, params)
    base = first_frame_t(path)
    scenes = []
    cur = Scene('(before-first-scene)', None, 0.0)
    scenes.append(cur)
    events = []
    last_t = 0.0
    for rec in load(path):
        kind = rec.get('kind')
        if kind == 'frame':
            t = float(rec.get('t_mono') or base) - base
            last_t = t
            sp = rec.get('speech') or {}
            speech.sample({'speaking': sp.get('speaking'),
                           'enabled': sp.get('enabled'),
                           'tts_samples': sp.get('tts_samples')}, t)
            if handhold is not None:
                c = (rec.get('hold') or {}).get('confirmed')
                if c in ('left', 'right'):
                    handhold.update(c, t)
            deg = rec.get('deg') or {}
            side = det.feed(deg, rec.get('age_s'), t, frames=rec.get('frames'))
            cur.frames += 1
            if side:
                cur.triggers.append((t, side))
                events.append((t, '%s TRIGGER %s dev=%s reason=%s'
                               % (mode, side,
                                  (rec.get('decision') or {}).get('dev'),
                                  det.reason)))
            elif show:
                events.append((t, '%s - reason=%s dev=%s'
                               % (mode, det.reason,
                                  (rec.get('decision') or {}).get('dev'))))
        elif kind == 'marker':
            ev = rec.get('event')
            t = float(rec.get('t_mono') or base) - base
            if ev == 'scene':
                if cur.frames or cur.triggers:
                    cur.close(t)
                cur = Scene(rec.get('value') or 'scene',
                            rec.get('expect'), t)
                scenes.append(cur)
            elif ev == 'expect':
                cur.expect = rec.get('value')
            elif ev in ('hold_mark', 'release_mark'):
                cur.marks.append((ev, rec.get('value'), t))
    if cur.t_end is None:
        cur.close(last_t)   # 末场景没有结束标记：用最后一帧时间收尾

    rows = []
    for sc in scenes:
        if not sc.frames:
            continue
        rows.append(sc.score())
    totals = {
        'mode': mode,
        'scenes': len(rows),
        'frames': sum(r['frames'] for r in rows),
        'triggers': sum(r['triggers'] for r in rows),
        'false_trigger_scenes': sum(1 for r in rows if r['false_trigger']),
        'missed_scenes': sum(1 for r in rows if r['missed']),
        'wrong_side_scenes': sum(1 for r in rows if r['wrong_side']),
        'repeated_scenes': sum(1 for r in rows if r['repeated']),
    }
    return rows, totals, events, det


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
        rows, totals, events, det = replay(a.jsonl, mode, params, a.show)
        out['results'][mode] = {'totals': totals, 'scenes': rows,
                                'stats': det.snapshot()['stats']}
        print('== mode=%s ==' % mode)
        print('帧 %d，场景 %d，触发 %d 次；误触发场景 %d，漏触发 %d，'
              '方向错误 %d，重复 %d' % (
                  totals['frames'], totals['scenes'], totals['triggers'],
                  totals['false_trigger_scenes'], totals['missed_scenes'],
                  totals['wrong_side_scenes'], totals['repeated_scenes']))
        for r in rows:
            flag = []
            if r['false_trigger']:
                flag.append('误触发')
            if r['missed']:
                flag.append('漏触发')
            if r['wrong_side']:
                flag.append('方向错')
            if r['repeated']:
                flag.append('重复')
            print('  - %-16s expect=%-5s %5.1fs 帧%-5d 触发%d %s%s' % (
                r['scene'], r['expect'], r['seconds'], r['frames'],
                r['triggers'], r['sides'],
                ('  ← ' + '/'.join(flag)) if flag else ''))
            if any(v for k, v in r.items() if k in (
                    'false_trigger', 'missed', 'wrong_side', 'repeated')):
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
    return 0


if __name__ == '__main__':
    sys.exit(main())
