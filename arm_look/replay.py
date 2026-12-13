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
* 牵手证据：``{"kind":"hold","side":"left","seq":N,"t_src":...}`` /
  ``{"kind":"hold_release",...}`` / ``{"kind":"hold_invalid",...}`` —— 这是
  **信号源原始事件**，不是 ``frame.hold.confirmed``（后者是判定结果，回放一律不读）；
  ``t_mono`` 是到达时间（喂入顺序与 NOW 都按它），``t_src`` 是来源时间（只用来验新），
  ``t_sample`` 是判定用采样时刻（新鲜度按它算，缺则用到达时间）；
* 派发与执行：``{"kind":"dispatch"|"suppress"|"action_result","side":...,"ok":...}``
  —— 判定、派发、忙碩抑制、动作执行四层分开统计；纯采集文件没有这些记录，
  报告里标 ``dispatch.unknown=true``（不把检测当成派发，也不补播）；
* 人工标记：``{"kind":"marker","event":"scene|expect|hold_mark|release_mark"}``；
* 运行配置：``{"kind":"meta","mode":...,"speech_gate":bool,"params":{...},
  "hold_params":{...}}``——回放按它还原；缺字段 / 被命令行覆盖会在报告里标出。

评分口径（每次牵手单独统计）：

* 误触发：落在任何**人工牵手区间**之外的触发；
* 漏触发：一次人工牵手区间里没有任何触发；
* 方向错误：区间内首次触发的侧与标记不符；
* 重复触发：同一区间内触发 ≥ 2 次；
* 触发延迟：首次触发时刻 - 该次牵手的开始时刻。

评分**只认人工区间或人工场景期望**：有 ``hold_mark`` 时用牵手区间；否则按
``marker:scene/expect`` 声明（``expect none`` 场景里的任何触发都计误触发）。
证据源原始事件**不能**被当成标准答案（那等于用被测信号自证），只作诊断输出；
两者都没有时报告标 ``scored=false``（未评分）。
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

SUPPORTED = ('frame', 'hold', 'hold_release', 'hold_invalid', 'marker',
             'meta', 'log', 'action', 'signal', 'hold_skip',
             'dispatch', 'suppress', 'action_result')

# 与 arm_look 命令行默认值一致：记录里没带就用这份
DEFAULTS = dict(threshold=15.0, sustain=0.4, rearm=8.0, rearm_hold=1.5,
                cooldown=3.0, max_age=1.0, max_gap=0.6)
HOLD_DEFAULTS = dict(min_samples=3, window=0.8, max_sample_age=0.6,
                     release_grace=1.5)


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


def _meta(recs):
    for r in recs:
        if r.get('kind') == 'meta' and (r.get('params') or r.get('hold_params')):
            return r
    return {}


def restore_config(recs, params):
    """把记录里的运行配置还原成参数。

    → ``(eff_params, cfg, info)``。命令行显式给的值优先，并在 ``info`` 里记下
    被覆盖的键；记录缺字段也记下来（旧记录的配置不可信）。
    """
    meta = _meta(recs)
    given = dict(params or {})
    saved = dict(meta.get('params') or {})
    eff = dict(DEFAULTS)
    eff.update(saved)
    overridden = []
    for k, v in given.items():
        if k in eff and eff[k] != v:
            overridden.append(k)
        eff[k] = v
    missing = [k for k in DEFAULTS if k not in saved]
    hold_saved = dict(meta.get('hold_params') or {})
    hold = dict(HOLD_DEFAULTS)
    hold.update({k: v for k, v in hold_saved.items() if k in HOLD_DEFAULTS})
    cfg = {
        'mode': meta.get('mode'),
        'speech_gate': meta.get('speech_gate'),
        'speech_min_samples': meta.get('speech_min_samples'),
        'allow_unknown_speech': meta.get('allow_unknown_speech'),
        'hold': hold,
        'hold_max_age': hold_saved.get('max_age'),
        'hold_clock_skew': hold_saved.get('clock_skew'),
    }
    info = {'has_meta': bool(meta), 'overridden': overridden,
            'missing': missing}
    return eff, cfg, info


def _order(recs, base):
    """按**到达时间**（t_mono）排序；缺失时退到来源时间；同刻保持文件顺序。"""
    out = []
    for i, r in enumerate(recs):
        t = r.get('t_mono')
        if t is None:
            t = r.get('t_src')
        try:
            t = float(t) - base
        except (TypeError, ValueError):
            t = 0.0
        out.append((t, i, r))
    out.sort(key=lambda x: (x[0], x[1]))
    return out


def build(mode, params, cfg=None):
    cfg = cfg or {}
    min_tts = cfg.get('speech_min_samples')
    if cfg.get('speech_gate') is False:
        speech = None                      # 录制时关了语音屏蔽 → 回放也关
    else:
        kw = {'block_on_unknown': not cfg.get('allow_unknown_speech', False)}
        if min_tts:
            kw['min_tts_samples'] = int(min_tts)
        speech = guard.SpeechGate(**kw)
    actions = guard.ActionGate()
    hold = dict(HOLD_DEFAULTS)
    hold.update(cfg.get('hold') or {})
    handhold = (guard.HandHoldTracker(**hold) if mode == 'strict' else None)
    det = guard.LiftDetector(mode=mode, speech=speech, actions=actions,
                             handhold=handhold, log=lambda m: None, **params)
    return det, speech, actions, handhold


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
    recs = _read_all(path)
    params, cfg, cfg_info = restore_config(recs, params)
    frames = [r for r in recs if r.get('kind') == 'frame']
    base = float(frames[0].get('t_mono') or 0.0)
    det, speech, actions, handhold = build(mode, params, cfg)

    src_base = {}          # 来源时间 → 回放时间轴的偏移（首次对齐）

    def src_rel(rec, t):
        """来源时间归一化到与到达时间同一刻度；没有就返回 None。"""
        ts = rec.get('t_src')
        if ts is None:
            return None
        try:
            ts = float(ts)
        except (TypeError, ValueError):
            return None
        if 'base' not in src_base:
            src_base['base'] = ts - t
        return round(ts - src_base['base'], 6)

    def smp_rel(rec, t):
        """判定用的采样时刻：与到达时间同一单调时钟，只减基准。"""
        ts = rec.get('t_sample')
        if ts is None:
            return t
        try:
            return round(float(ts) - base, 6)
        except (TypeError, ValueError):
            return t

    holds_present = any(r.get('kind') in ('hold', 'hold_release',
                                          'hold_invalid') for r in recs)
    marks = []
    hold_events = []
    scenes = []
    dispatched = []        # [(t, side)] 真正派发过动作的
    suppressed = []        # [(t, side)] 因忙碌被抑制（不补播）
    action_events = []     # [(t, side, ok)]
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
            if speech is not None:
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
        elif kind in ('hold', 'hold_release', 'hold_invalid'):
            side = rec.get('side')
            t_src = src_rel(rec, t)      # 按来源时间验新，NOW 仍用到达时间
            t_smp = smp_rel(rec, t)      # 新鲜度按采样时刻，不靠延迟到达续命
            if handhold is not None:
                if kind == 'hold' and side in ('left', 'right'):
                    handhold.update(side, t_smp, seq=rec.get('seq'),
                                    source='file', t_src=t_src, t_arrive=t)
                elif kind == 'hold_release':
                    handhold.release(side, t_smp, seq=rec.get('seq'),
                                     source='file', t_src=t_src, t_arrive=t)
                elif kind == 'hold_invalid':
                    handhold.invalidate(side, t_smp, seq=rec.get('seq'),
                                        source='file', t_src=t_src,
                                        t_arrive=t)
            hold_events.append((t, kind, side))
        elif kind == 'dispatch':
            dispatched.append((t, rec.get('side')))
        elif kind == 'suppress':
            suppressed.append((t, rec.get('side')))
        elif kind == 'action_result':
            action_events.append((t, rec.get('side'), rec.get('ok')))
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

    # 评分只用人工标注：hold_mark 区间 > 场景 expect；证据事件不能当标准答案
    if marks and any(m[0] == 'hold_mark' for m in marks):
        intervals = build_intervals_manual(marks, last_t)
        interval_source = 'marker'
        scoring = 'hold_interval'
    else:
        intervals = []
        scoring = 'scene_expect'
        interval_source = 'source(仅诊断)' if hold_events else 'none'

    diag_intervals = ([] if intervals else
                      build_intervals_source(hold_events, last_t))
    false_triggers = assign(intervals, triggers)
    iv_rows = [iv.score() for iv in intervals]
    scored = bool(intervals) or any(
        sc.expect in ('none', 'left', 'right') for sc in scenes if sc.frames)

    rows = []
    for sc in scenes:
        if not sc.frames:
            continue
        lo = sc.t0
        hi = sc.t_end if sc.t_end is not None else last_t
        sc_iv = [iv for iv in intervals if lo - 1e-6 <= iv.t_start <= hi]
        sc_false = [tr for tr in false_triggers if lo - 1e-6 <= tr[0] <= hi]
        in_scene = (lambda e: lo - 1e-6 <= e[0] <= hi)
        row = {'scene': sc.name, 'expect': sc.expect,
               'seconds': round(max(0.0, hi - lo), 2), 'frames': sc.frames,
               'triggers': len(sc.triggers),
               'sides': [s for _, s, _ in sc.triggers],
               'false_trigger': len(sc_false), 'missed': 0, 'wrong_side': 0,
               'repeated': 0, 'latency_s': None,
               'dispatched': sum(1 for e in dispatched if in_scene(e)),
               'suppressed': sum(1 for e in suppressed if in_scene(e)),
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
        'scored': scored,
        'hold_input': 'raw_events' if holds_present else 'none',
        'interval_source': interval_source,
        'scenes': len(rows),
        'frames': sum(r['frames'] for r in rows),
        'triggers': len(triggers),
        'hold_intervals': len(intervals),
        'diagnostic_intervals': [iv.score() for iv in diag_intervals],
        'false_triggers': sum(r['false_trigger'] for r in rows),
        'false_trigger_scenes': sum(1 for r in rows if r['false_trigger']),
        'config': cfg_info,
        # 判定 → 派发 → 抑制 → 执行，四层分开：检测命中不等于动作真的跑了
        'dispatch': {
            'recorded': bool(dispatched or suppressed),
            'unknown': not bool(dispatched or suppressed),
            'detected': len(triggers),
            'dispatched': len(dispatched),
            'suppressed': len(suppressed),
            'action_ok': sum(1 for e in action_events if e[2] is True),
            'action_failed': sum(1 for e in action_events if e[2] is False),
            'action_unknown': max(0, len(dispatched) - len(action_events)),
        },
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
    p.add_argument('--threshold', type=float, default=None,
                   help='不填就用记录里的配置')
    p.add_argument('--sustain', type=float, default=None)
    p.add_argument('--rearm', type=float, default=None)
    p.add_argument('--rearm-hold', type=float, default=None)
    p.add_argument('--cooldown', type=float, default=None)
    p.add_argument('--max-age', type=float, default=None)
    p.add_argument('--max-gap', type=float, default=None)
    p.add_argument('--show', action='store_true', help='打印逐帧判定')
    p.add_argument('--json', default=None, help='把统计写进 JSON')
    a = p.parse_args(argv)

    params = {k: v for k, v in (
        ('threshold', a.threshold), ('sustain', a.sustain),
        ('rearm', a.rearm), ('rearm_hold', a.rearm_hold),
        ('cooldown', a.cooldown), ('max_age', a.max_age),
        ('max_gap', a.max_gap)) if v is not None}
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
        print('== mode=%s 评分=%s%s 牵手区间来源=%s 原始证据=%s =='
              % (mode, totals['scoring'],
                 '' if totals['scored'] else '（未评分）',
                 totals['interval_source'], totals['hold_input']))
        info = totals['config']
        if not info['has_meta']:
            print('[warn] 记录里没有 kind=meta：无法还原运行配置，'
                  '下列参数用内置默认值，结论只能当参考。')
        elif info['missing']:
            print('[warn] 记录缺配置字段 %s：按默认值补齐。'
                  % '/'.join(info['missing']))
        if info['overridden']:
            print('[warn] 命令行覆盖了记录里的配置：%s'
                  % '/'.join(info['overridden']))
        if not totals['scored']:
            print('[warn] 没有人工牵手区间或场景期望：本文件只作诊断，未评分。')
        print('帧 %d，场景 %d，触发 %d 次；牵手 %d 次，误触发 %d，漏触发 %d，'
              '方向错误 %d，重复 %d' % (
                  totals['frames'], totals['scenes'], totals['triggers'],
                  totals['hold_intervals'], totals['false_triggers'],
                  totals['missed_holds'], totals['wrong_side_holds'],
                  totals['repeated_holds']))
        if mode == 'strict' and totals['hold_input'] == 'none':
            print('[warn] 文件里没有 kind=hold / hold_release 原始牵手事件：'
                  '严格模式必然全部静默，不能当作验收通过。')
        d = totals['dispatch']
        if d['unknown']:
            print('[warn] 没有 dispatch/suppress 记录（纯采集文件）：判定 %d 次，'
                  '是否真的派发、执行结果均未知。' % d['detected'])
        else:
            print('派发 %d 次，忙碌抑制 %d 次，执行成功 %d / 失败 %d / 未回执 %d'
                  % (d['dispatched'], d['suppressed'], d['action_ok'],
                     d['action_failed'], d['action_unknown']))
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
