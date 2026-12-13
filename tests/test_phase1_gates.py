# -*- coding: utf-8 -*-
"""第一阶段验收用例（任务书 §4 九条）。

全部离线：不连板子、不碰串口、不调用动作脚本。严格模式默认要求
「角度候选 + 新鲜连续牵手证据」，兼容模式只用于对照残余误触发。
"""
import json
import os

import arm_look
import guard

STEP = 0.1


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
BOTH_L = pose(roll_l=47.0, pitch_l=20.0, roll_r=-80.0, pitch_r=-20.0)
SILENT = {'speaking': False, 'enabled': True, 'tts_samples': 20}


class Ctx(object):
    """一帧一帧喂的测试夹具。"""

    def __init__(self, mode='strict', speech=True, actions=True, hold=True,
                 **kw):
        self.mode = mode
        self.speech = guard.SpeechGate() if speech else None
        self.actions = guard.ActionGate() if actions else None
        self.hold = guard.HandHoldTracker() if hold else None
        self.det = arm_look.LiftDetector(
            mode=mode, speech=self.speech, actions=self.actions,
            handhold=self.hold, log=lambda m: None, **kw)
        self.t = 0.0
        self.frames = 0
        self.seq = 0
        self.log = []
        self.triggers = []

    def tick(self, p, n=1, hold=None, age=0.05, raw_frames=None,
             speech=SILENT):
        for _ in range(n):
            if hold and self.hold is not None:
                self.seq += 1
                self.hold.update(hold, self.t, seq=self.seq)
            if speech is not None and self.speech is not None:
                self.speech.sample(speech, self.t)
            if raw_frames is not None:
                fr = raw_frames
            else:
                self.frames += 1
                fr = self.frames
            side = self.det.feed(p, age, self.t, frames=fr)
            self.log.append((round(self.t, 2), side, self.det.reason))
            if side:
                self.triggers.append((round(self.t, 2), side))
            self.t = round(self.t + STEP, 6)

    def calibrate(self):
        self.tick(REST, 30)   # 3s：2s 采样 + 余量

    @property
    def sides(self):
        return [s for _, s in self.triggers]


# ---------------------------------------------------------------- 1. 证据决定
def test_strict_zero_without_evidence_one_with_evidence():
    """同一 34° 左肩轨迹：无证据 0 次；可信左牵 1 次（含正例）。"""
    a = Ctx()
    a.calibrate()
    a.tick(PULL_L, 30)
    assert a.sides == [], '严格模式无证据必须静默'

    b = Ctx()
    b.calibrate()
    b.tick(PULL_L, 30, hold='left')
    assert b.sides == ['left'], '有可信左牵时必须触发 1 次'


# ---------------------------------------------------------------- 2. 左右不混
def test_evidence_side_wins_over_bigger_angle():
    """已确认左牵：左 34°、右 67°，只向左一次；镜像只向右一次。"""
    c = Ctx()
    c.calibrate()
    c.tick(BOTH_L, 30, hold='left')
    assert c.sides == ['left'], '空闲手摆更大也必须按证据侧'

    d = Ctx()
    d.calibrate()
    d.tick(BOTH_L, 30, hold='right')
    assert d.sides == ['right']


# ---------------------------------------------------------------- 3. 讲话屏蔽
def test_speech_blocks_then_requires_release():
    """说话前已有候选、说完手还举着：不补触发；回位后新一轮可触发。"""
    c = Ctx()
    c.calibrate()
    c.tick(PULL_L, 3, hold='left')          # 0.3s 候选（未到 0.4s）
    on = {'speaking': True, 'enabled': True, 'tts_samples': 20}
    c.tick(PULL_L, 30, hold='left', speech=on)
    assert c.sides == [], '讲话期间不得触发'
    c.tick(PULL_L, 20, hold='left')          # 说完，手仍举着
    assert c.sides == [], '讲话结束不得补播'
    c.tick(REST, 25)                         # 手放下 > release_hold
    c.tick(PULL_L, 30, hold='left')
    assert c.sides == ['left'], '稳定回位后新一轮应正常触发'


def test_action_gate_blocks_then_requires_release():
    c = Ctx()
    c.calibrate()
    c.tick(PULL_L, 3, hold='left')
    c.actions.start(3004, source='event', now=c.t)   # 已知挥手开始
    c.tick(PULL_L, 30, hold='left')
    assert c.sides == [], '已知自主动作期间不得触发'
    c.actions.end(3004, source='event', now=c.t)
    c.tick(PULL_L, 20, hold='left')
    assert c.sides == [], '动作结束但手未回位：不得补触发'
    c.tick(REST, 25)
    c.tick(PULL_L, 30, hold='left')
    assert c.sides == ['left']


def test_action_ack_is_not_action_end():
    g = guard.ActionGate()
    g.start(3004, source='event', now=1.0)
    g.ack(3004, now=1.1)
    assert g.blocked() and g.phase == 'active', '回执不能当动作结束'


# ---------------------------------------------------------------- 4. 无声挥手
def test_silent_wave_strict_zero_compat_residual_reported():
    """无动作来源的自主挥手：严格 0 次；兼容模式残余误触发单独报告。"""
    s = Ctx()
    s.calibrate()
    s.tick(POSE_WAVE, 30)
    assert s.sides == [], '严格模式无声挥手必须 0 次'

    c = Ctx(mode='compat')
    c.calibrate()
    c.tick(POSE_WAVE, 30)
    assert len(c.triggers) == 1, '兼容模式残余误触发（已知风险，报告单列）'


POSE_WAVE = pose(roll_r=-47.0, pitch_r=-20.0)


# ---------------------------------------------------------------- 5. 帧新鲜度
def test_duplicate_frame_does_not_advance_timer():
    c = Ctx()
    c.calibrate()
    c.tick(PULL_L, 1, hold='left')
    fr = c.frames
    for _ in range(6):                        # 同一帧重复 0.6s
        c.tick(PULL_L, 1, hold='left', raw_frames=fr)
    assert c.sides == [], '相同帧重复不得推进计时'
    c.tick(PULL_L, 10, hold='left')           # 新鲜帧恢复，重新计时
    assert c.sides == ['left']


def test_gap_breaks_continuity():
    c = Ctx()
    c.calibrate()
    c.tick(PULL_L, 3, hold='left')
    c.t += 3.0                                # 断流 3s
    c.tick(PULL_L, 1, hold='left')
    assert c.sides == [], '断流恢复首帧不得直接触发'
    c.tick(PULL_L, 8, hold='left')
    assert c.sides == ['left'], '恢复后重新积累可触发'


def test_single_hold_sample_is_not_a_hold():
    c = Ctx()
    c.calibrate()
    c.hold.update('left', c.t, seq=1)          # 只一帧牵手信号
    c.tick(PULL_L, 30)
    assert c.sides == [], '单帧牵手信号不能当持续牵手'


# ---------------------------------------------------------------- 6. 异常输入
def test_bad_frames_are_explained_not_crashing():
    c = Ctx()
    c.calibrate()
    assert c.det.feed(PULL_L, 0.05, c.t, frames=0) is None
    assert 'frame_reset' in c.det.reason

    bad = dict(PULL_L)
    bad.pop('left_shoulder_roll_joint')
    assert c.det.feed(bad, 0.05, c.t, frames=900) is None
    assert 'missing_joint' in c.det.reason

    nan = dict(PULL_L)
    nan['left_shoulder_roll_joint'] = float('nan')
    assert c.det.feed(nan, 0.05, c.t, frames=901) is None
    assert 'non_finite' in c.det.reason

    assert c.det.feed(PULL_L, 5.0, c.t, frames=902) is None
    assert 'stale_age' in c.det.reason
    assert c.sides == []


def test_speech_unknown_or_disabled_blocks():
    c = Ctx()
    c.calibrate()
    c.speech.sample(None, c.t)                 # 状态接口超时 → 未知
    c.tick(PULL_L, 30, hold='left', speech=None)
    assert c.sides == [], '说话状态未知默认阻断'
    assert 'speech_unknown' in c.det.reason

    d = Ctx()
    d.calibrate()
    d.tick(PULL_L, 30, hold='left',
           speech={'speaking': False, 'enabled': False})
    assert d.sides == [], '服务未启用按未知处理'


def test_conflicting_hold_sides_are_ambiguous():
    c = Ctx()
    c.calibrate()
    for _ in range(30):
        c.seq += 1
        c.hold.update('left', c.t, seq=c.seq)
        c.seq += 1
        c.hold.update('right', c.t, seq=c.seq)
        c.speech.sample(SILENT, c.t)
        c.frames += 1
        assert c.det.feed(BOTH_L, 0.05, c.t, frames=c.frames) is None
        c.t = round(c.t + STEP, 6)
    assert c.sides == [], '双侧冲突不得新增触发'


# ---------------------------------------------------------------- 7. 锁定态
def test_locked_side_does_not_switch_repeat_or_dropout():
    c = Ctx()
    c.calibrate()
    c.tick(PULL_L, 30, hold='left')
    assert c.sides == ['left']
    c.tick(PULL_L, 70, hold='left')                 # 一直牵住 7s
    assert c.sides == ['left'], '牵住期间不重复'
    c.tick(BOTH_L, 30, hold='left')                 # 另一侧大幅摆动
    assert c.sides == ['left'], '已锁定不换边'
    c.t += 3.0                                      # 短暂掉线
    c.tick(PULL_L, 10, hold='left')
    assert c.sides == ['left'], '掉线不算松手'
    c.tick(REST, 25)                                # 肩膀回位，但没有松手事件
    assert c.det._locked == 'left', '没明确松手不得解锁'
    c.hold.release('left', c.t, seq=c.seq + 1)      # 明确的松手事件
    c.seq += 1
    c.tick(REST, 20)
    assert c.det.armed and c.det._locked is None
    c.tick(PULL_L, 30, hold='left')                 # 冷却已过，再牵
    assert c.sides == ['left', 'left'], '确认松手+冷却后允许下一次'


def test_cooldown_after_action_still_applies():
    c = Ctx(cooldown=3.0)
    c.calibrate()
    c.tick(PULL_L, 30, hold='left')
    c.det.notify_done(c.t)
    c.tick(REST, 20)                                # 回位并保持
    c.hold.release('left', c.t, seq=c.seq + 1)      # 明确的松手才解锁
    c.seq += 1
    c.tick(REST, 1)
    assert c.det.armed and c.det._locked is None, '回位+明确松手应解锁'
    c.tick(PULL_L, 10, hold='left')                 # 冷却中
    assert c.sides == ['left']
    c.tick(PULL_L, 20, hold='left')
    assert c.sides == ['left', 'left']


# ---------------------------------------------------------------- 8. 只读约束
def test_dry_run_does_not_run_script(monkeypatch):
    calls = []
    monkeypatch.setattr(arm_look.subprocess, 'run',
                        lambda *a, **k: calls.append((a, k)))
    assert arm_look.run_look('left', dry=True) is True
    assert calls == [], '--dry-run 不得执行动作脚本'


def test_tools_do_not_touch_serial_or_actions():
    import inspect
    import collect
    import replay
    for mod in (collect, replay):
        src = inspect.getsource(mod)
        assert 'import serial' not in src
        assert 'termios' not in src
        assert 'subprocess' not in src, '%s 不应能拉起外部命令' % mod.__name__


# ---------------------------------------------------------------- 9. 回放闭环
def _frame(t, p, frames, hold=None, speech=SILENT):
    return {'kind': 'frame', 't_mono': t, 'frames': frames, 'age_s': 0.04,
            'deg': p, 'speech': dict(speech),
            'hold': {'confirmed': hold, 'source_connected': hold is not None},
            'action': {'phase': 'idle', 'id': None, 'source': None},
            'decision': {}}


def test_collect_jsonl_replay_scores_scenes(tmp_path):
    import replay
    rows = [{'kind': 'marker', 't_mono': 0.0, 'event': 'scene',
             'value': 'rest', 'expect': 'none'}]
    t = 0.0
    for i in range(30):
        rows.append(_frame(t, REST, i + 1))
        t = round(t + STEP, 6)
    rows.append({'kind': 'marker', 't_mono': t, 'event': 'scene',
                 'value': 'left_hold', 'expect': 'left'})
    for i in range(30):
        rows.append({'kind': 'hold', 't_mono': t, 'side': 'left',
                     'seq': i + 1, 'source': 'file'})
        rows.append(_frame(t, PULL_L, 100 + i))
        t = round(t + STEP, 6)
    p = os.path.join(str(tmp_path), 'run.jsonl')
    with open(p, 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    scenes, totals, _, _, holds = replay.replay(p, 'strict')
    assert totals['triggers'] == 1
    assert totals['false_triggers'] == 0
    assert totals['missed_holds'] == 0
    assert totals['hold_input'] == 'raw_events'
    # 没有人工 hold_mark：只能按场景声明的 expect 评分，证据事件仅作诊断
    assert totals['scoring'] == 'scene_expect' and totals['scored'] is True
    assert holds == [], '证据源事件不得被当成评分区间（不能自证）'
    assert len(totals['diagnostic_intervals']) == 1
    assert totals['diagnostic_intervals'][0]['side'] == 'left'
    by_name = {s['scene']: s for s in scenes}
    assert by_name['left_hold']['sides'] == ['left']
    assert by_name['left_hold']['missed'] == 0
    assert by_name['rest']['false_trigger'] == 0
