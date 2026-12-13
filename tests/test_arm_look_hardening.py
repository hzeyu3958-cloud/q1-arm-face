# -*- coding: utf-8 -*-
"""22 项旧用例移植（rizhi/证据包_20261207/02_离线回归/test_arm_look_hardening.py）。

原脚本写死 ``D:\\Desktop\\DDC\\scripts\\q1_arm_look\\arm_look.py``，这里改成仓库
相对路径，并保留适用断言。

适用范围说明：

* T1–T9 / S1–S9 全部按 **兼容模式（mode='compat'）** 保留，它们是 d9cf039
  旧算法的回归基线，用来证明这次改造没有破坏已调好的回差/冷却/自愈行为。
* 其中 S6「未回位就换另一侧不摇头」依赖旧算法"两侧最大偏差决定解锁"，
  **仅适用于兼容模式**：严格模式按侧独立解锁，原手确认放下后另一侧摆动属于
  新一轮（但仍需牵手证据，否则静默）。该差异由
  ``test_phase1_gates.py::test_locked_side_does_not_switch`` 覆盖。
"""
import time

import arm_look
import guard

ACTION = 5.6          # curious_look.sh 整段实测约 5.6s


def pose(roll_l=13.0, pitch_l=1.0, roll_r=-13.0, pitch_r=-1.0, yaw=0.5):
    return {
        "left_shoulder_roll_joint": roll_l,
        "left_shoulder_pitch_joint": pitch_l,
        "left_shoulder_yaw_joint": yaw,
        "right_shoulder_roll_joint": roll_r,
        "right_shoulder_pitch_joint": pitch_r,
        "right_shoulder_yaw_joint": yaw,
    }


REST = pose()
DIRTY = pose(roll_l=27.9, pitch_l=22.2, roll_r=-29.3, pitch_r=-8.9, yaw=5.0)
RAISE_R = pose(roll_r=-40.0, pitch_r=-20.0)
RAISE_L = pose(roll_l=40.0, pitch_l=20.0)
OFFSET = pose(roll_l=19.0, pitch_l=14.0, roll_r=-19.0, pitch_r=-14.0)
PULL_R = pose(roll_r=-47.0, pitch_r=-20.0)     # dev 34°，日志里的真拉手
PULL_L = pose(roll_l=47.0, pitch_l=20.0)
WIG_A = pose(roll_r=-22.0)                     # dev 9°，回差死区内
WIG_B = pose(roll_r=-27.0)                     # dev 14°
OVER = pose(roll_r=-25.0, pitch_r=-6.0)        # 松手回摆过冲 dev 12°


def run(det, p, t0, t1, step=0.1, age=0.05):
    out = []
    n = int(round((t1 - t0) / step))
    for i in range(n):
        t = t0 + i * step
        s = det.feed(p, age, t)
        if s:
            out.append((round(t, 2), s))
    return out


def loop(det, segs, t0=0.0, step=0.1):
    """真实主循环语义：触发后 busy ACTION 秒不 feed，结束调 notify_done。"""
    out = []
    t = t0
    busy_until = None
    for dur, p in segs:
        n = int(round(dur / step))
        for _ in range(n):
            if busy_until is not None and t >= busy_until - 1e-9:
                det.notify_done(t)
                busy_until = None
            if busy_until is None:
                s = det.feed(p, 0.05, t)
                if s:
                    out.append((round(t, 2), s))
                    busy_until = t + ACTION
            t = round(t + step, 6)
    return out


def compat(**kw):
    kw.setdefault('mode', 'compat')
    return arm_look.LiftDetector(log=lambda m: None, **kw)


def test_t1_t6_calibration_and_rearm():
    d = compat(recalib_after=3.0)
    tr = run(d, DIRTY, 0, 5)
    assert d.baseline is None and not tr, "T1 被举着启动不校准"

    tr = run(d, REST, 5, 8)
    assert d.baseline is not None
    assert abs(d.baseline["left_shoulder_roll_joint"] - 13.0) < 0.5, "T2 放下后校准"

    tr = run(d, RAISE_R, 8, 10)
    assert [s for _, s in tr] == ["right"], "T3 抬右手触发"

    tr = run(d, RAISE_R, 10, 16)
    assert tr == [] and not d.armed, "T4 举着不重复触发"

    tr = run(d, REST, 16, 18)
    assert d.armed, "T5 放回重新武装"

    tr = run(d, RAISE_L, 18, 20)
    assert [s for _, s in tr] == ["left"], "T6 再抬左手触发"


def test_t7_dirty_baseline_self_heals():
    d = compat(recalib_after=3.0)
    run(d, OFFSET, 0, 3)
    assert d.baseline is not None, "T7a 偏置基线已校准"
    tr = run(d, RAISE_R, 3, 5)
    assert [s for _, s in tr] == ["right"], "T7b 偏置基线下仍能触发"
    run(d, REST, 5, 12)
    assert d.baseline is not None
    assert abs(d.baseline["left_shoulder_roll_joint"] - 13.0) < 0.5
    assert d.armed, "T7c 3s 自愈重校准"
    tr = run(d, RAISE_L, 12, 14)
    assert [s for _, s in tr] == ["left"], "T7d 自愈后抬手仍触发"


def test_t8_stale_frames_do_not_trigger():
    d = compat()
    run(d, REST, 0, 3)
    tr = run(d, RAISE_R, 3, 6, age=2.0)
    assert tr == [], "T8 陈旧帧不触发"


def test_t9_cooldown_blocks_repeat():
    d = compat(cooldown=5.0)
    run(d, REST, 0, 3)
    tr = run(d, RAISE_R, 3, 4)
    tr += run(d, REST, 4, 4.5)
    tr += run(d, RAISE_R, 4.5, 6)
    assert len(tr) == 1, "T9 冷却期不连发"


def test_s1_light_touch_no_trigger():
    d = compat()
    run(d, REST, 0, 3)
    tr = run(d, WIG_A, 3, 8) + run(d, WIG_B, 8, 13)
    assert tr == [] and d.armed, "S1 轻微碰手不触发"


def test_s2_deadband_wiggle_no_repeat():
    d = compat()
    run(d, REST, 0, 3)
    tr = run(d, PULL_R, 3, 4)
    for i in range(40):
        t0 = 4 + i * 0.25
        tr += run(d, WIG_A if i % 2 else WIG_B, t0, t0 + 0.25)
    assert len(tr) == 1 and not d.armed, "S2 死区反复晃不重复触发"


def test_s3_quiet_window_after_action():
    d = compat()
    tr = loop(d, [(3.0, REST), (1.0, PULL_R), (7.0, REST), (1.0, PULL_R)])
    assert len(tr) == 1 and not any(9.0 <= t < 12.1 for t, _ in tr), \
        "S3 动作结束静默期内不触发"


def test_s4_can_trigger_again_after_quiet():
    d = compat()
    tr = loop(d, [(3.0, REST), (1.0, PULL_R), (7.0, REST), (3.5, PULL_R)])
    assert [s for _, s in tr] == ["right", "right"]
    assert tr[1][0] >= 12.1, "S4 静默+回位稳定后可再触发"


def test_s5_release_overshoot_no_second_look():
    d = compat()
    tr = loop(d, [(3.0, REST), (1.0, PULL_R), (5.0, REST),
                  (0.4, OVER), (4.0, REST)])
    assert len(tr) == 1, "S5 松手回摆不摇头"


def test_s6_no_direction_flip_compat_only():
    """S6 仅适用于兼容模式（旧算法用两侧最大偏差决定解锁）。"""
    d = compat()
    tr = loop(d, [(3.0, REST), (1.0, PULL_L), (5.0, REST), (6.0, PULL_R)])
    assert [s for _, s in tr] == ["left"], "S6 方向来回不摇头"


def test_s7_static_noise_one_minute():
    import random
    d = compat()
    run(d, REST, 0, 3)
    rnd = random.Random(7)
    tr = []
    for i in range(600):
        t = 3 + i * 0.1
        p = pose(roll_l=13.0 + rnd.uniform(-0.6, 0.6),
                 roll_r=-13.0 + rnd.uniform(-2.5, 2.5),
                 pitch_r=-1.0 + rnd.uniform(-2.0, 2.0))
        s = d.feed(p, 0.05, t)
        if s:
            tr.append((t, s))
    assert tr == [], "S7 静止噪声 60s 不触发"


def test_s8_real_pull_triggers():
    d = compat()
    run(d, REST, 0, 3)
    tr = run(d, PULL_R, 3, 5)
    assert [s for _, s in tr] == ["right"], "S8a 真拉手 34° 触发"
    d2 = compat()
    run(d2, REST, 0, 3)
    tr = run(d2, pose(roll_r=-80.0), 3, 5)
    assert [s for _, s in tr] == ["right"], "S8b 大幅 67° 触发"


def test_s9_short_release_does_not_rearm():
    d = compat()
    tr = loop(d, [(3.0, REST), (1.0, PULL_R), (5.0, REST),
                  (1.0, REST), (4.0, PULL_R)])
    assert len(tr) == 1 and not d.armed, "S9 回位不足 1.5s 不武装"


def test_module_is_repo_copy():
    """确保测的是仓库里的实现，而不是工作区里另一份源码。"""
    assert hasattr(arm_look, 'LiftDetector')
    assert isinstance(guard.LiftDetector, type)
    assert arm_look.LiftDetector is guard.LiftDetector
    assert time is not None
