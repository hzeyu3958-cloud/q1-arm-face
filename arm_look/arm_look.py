#!/usr/bin/env python3
"""抬手 → 泰迪熊头"看向人"联动（跑在 RDK X5 上）。

信号流（Q1 侧全程只读）：
  Q1 上报 /upper_body_joint_states
    → joint-web 服务（custom/joint_web，已部署）缓存为 /api/joints
    → 本脚本 0.1s 轮询，检测"哪边的手被抬起"
    → 调 curious_look.sh <left|right> 执行整段编排：
      转向被抬起那侧 + 抬头20° + 四眉全抬 → 好奇眉 → 嘴开合6次(同侧耳朵甩4~5下) → 满5s回中。
      （增量帧写法：每帧只改要动的通道，头转过去后不会被后续眉毛/嘴巴带回正）
      回中后保持静止，不再自动播待机表情（idle_face.sh 仍可手动或网页单独跑）。
      甩耳（2026-12-07 新增）：抬左手甩左耳(通道5)、抬右手甩右耳(通道24)，
      ±20°、每次随机 4~5 下，与嘴开合共用同一帧下发 → 动作总长仍 5.6s，
      检测/回差/冷却参数全部沿用，不需要重新调。EAR_FLAPS=0 可单独关掉甩耳。

方向推断：无相机，按"抬左手看向左、抬右手看向右"。
若实际转头方向反了，用 --flip-pan 一键翻转。

用法：
  python3 arm_look.py                  # 正式运行（需 joint-web 与 servo-web 在跑）
  python3 arm_look.py --dry-run        # 只检测打印，不动舵机
  python3 arm_look.py --test-look left # 单独执行一次整段动作（标定/验证用）
  python3 arm_look.py --threshold 25   # 触发阈值（度），走路摆臂误触发就调大

检测逻辑（2026-12-06 二次加固：消除"同一次拉手反复摇头"）：
  - 启动后采集 2 秒关节帧取中位数作"自然下垂"基线（门槛：roll<20/pitch<15/yaw<10）；
  - 某侧肩 pitch/roll 偏离基线 > threshold(默认15°) 且持续 sustain(0.4s) → 触发该侧；
  - 回差：触发 15° / 回位 rearm 8°，中间 7° 死区，手小幅晃动不会反复触发
    （实测静止噪声仅 0.6°/2.5°，真拉手 34–67°；旧版 threshold=rearm=8 无回差）；
  - 回位须连续稳定 rearm_hold(1.5s) 都低于 rearm 才重新武装，瞬间掠过不算；
  - 静默期 cooldown(3s) 从"动作真正结束"算起（notify_done），不是从触发时算起
    —— 动作本身约 5.6s，旧版 2s 冷却被动作吞掉，结束第一帧就再触发；
  - 脏基线自愈：触发后持续 recalib_after 秒回不到基线附近、且当前姿势自然下垂
    → 自动重新校准（2026-12-06 事故：被扶着的手臂骗过旧 30° 门槛污染基线，
    真垂下后偏离 21.6° 永远 >rearm 8°，卡死在未武装态，只能重启）；
  - 数据陈旧（帧龄 > 1s）不触发；动作执行中不喂检测器，不重复触发。

已知局限：Q1 走路时手臂大幅摆动仍可能误触发，可调大 --threshold / --sustain。
本脚本不打开串口、不 import rclpy、不向 Q1 发布任何话题或调用任何服务。
"""
import argparse
import json
import os
import signal
import statistics
import subprocess
import sys
import threading
import time
import urllib.request

JOINTS_URL = 'http://127.0.0.1:8082/api/joints'
# 预制动作名：定义在板上 /home/sunrise/expressions.sh 的 PRESETS 段，
# 网页 8080 上会自动出现同名按钮，可单独点着看效果。
#
# 「看向我」= 头转向抬手的那一侧并微抬头。举 Q1 手的人就站在那边，
# 所以肩关节给出的「哪只手」就是人的方位，不需要相机。
# 幅度取到软限位边界（S16 50/130 = ±40°），保证肉眼看得出来。
LOOK_SCRIPT = 'curious_look.sh'   # 整段时序由它负责（增量帧，头会保持朝向）
LOOK_TOTAL_S = 5.6                # 转向+四眉+好奇+嘴6次+满5s回中，实测 5.6s
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIDE_JOINTS = {
    'left': ('left_shoulder_pitch_joint', 'left_shoulder_roll_joint'),
    'right': ('right_shoulder_pitch_joint', 'right_shoulder_roll_joint'),
}


def ts():
    return time.strftime('%H:%M:%S')


def look_side(side, flip=False):
    """哪只手被抬起 = 人在那一侧。抬左手 → 头转向左。

    flip=True 时左右互换（现场目视发现转反了就加 --flip-pan）。
    """
    if side not in ('left', 'right'):
        side = 'left'
    if flip:
        side = 'right' if side == 'left' else 'left'
    return side


def run_look(side, flip=False, dry=False, log=print, hold=0.0,
             script=None):
    """执行整段：转向抬手侧 + 抬头20° + 四眉全抬 → 好奇眉 → 嘴开合6次 → 5s后回中。

    时序与角度都在 curious_look.sh 里（参考已验证的增量帧写法：
    每帧只改要动的通道，其余沿用上段目标，所以头转过去后不会被眉毛/嘴巴带回正）。
    """
    s = look_side(side, flip)
    path = script or os.path.join(SCRIPT_DIR, LOOK_SCRIPT)
    if dry:
        log('%s DRY curious=%s' % (ts(), s))
        return True
    try:
        r = subprocess.run(['bash', path, s], capture_output=True,
                           text=True, timeout=30)
    except Exception as e:
        log('%s LOOK_FAIL %s %s' % (ts(), s, e))
        return False
    if r.returncode != 0:
        log('%s LOOK_REJECT %s rc=%d %s'
            % (ts(), s, r.returncode, (r.stderr or '').strip()[:160]))
        return False
    if hold > 0:
        time.sleep(hold)
    log('%s LOOK_DONE %s' % (ts(), s))
    return True


def _bye(signum, frame):
    """SIGTERM/SIGINT 转成 SystemExit，干净退出。"""
    raise SystemExit(0)


# 自然下垂门槛（2026-12-06 收紧）：实测真下垂 roll≈13°/pitch≈1°/yaw≈0.5°；
# 旧 30° 门槛曾被"被扶着微抬"的手臂（roll 27.9°/pitch 22.2°）骗过，污染基线。
NATURAL_ROLL = 20.0
NATURAL_YAW = 10.0
NATURAL_PITCH = 15.0


def natural_pose(deg):
    """手臂自然下垂才允许校准，避免把抬起的姿势当成基准。"""
    for side in ('left', 'right'):
        for axis, lim in (('roll', NATURAL_ROLL), ('yaw', NATURAL_YAW),
                          ('pitch', NATURAL_PITCH)):
            n = '%s_shoulder_%s_joint' % (side, axis)
            if n in deg and abs(deg[n]) > lim:
                return False
    return True


class LiftDetector:
    """纯逻辑，喂 (关节角度dict, 帧龄, now) 返回 'left'/'right'/None。"""

    def __init__(self, threshold=15.0, sustain=0.4, rearm=8.0,
                 cooldown=3.0, calib_s=2.0, recalib_after=30.0,
                 rearm_hold=1.5):
        self.threshold = threshold
        self.sustain = sustain
        self.rearm = rearm
        self.cooldown = cooldown
        self.calib_s = calib_s
        self.recalib_after = recalib_after
        self.rearm_hold = rearm_hold
        self.baseline = None
        self._samples = []
        self._calib_t0 = None
        self._above_since = None
        self._above_side = None
        self._disarmed_since = None
        self._back_since = None      # 回位后连续低于 rearm 的起点
        self._done_at = -1e9         # 上次动作真正结束的时刻
        self.armed = True
        self.last_trigger = -1e9
        self._wait_logged = -1e9

    def notify_done(self, now):
        """动作线程结束时调用：静默期从这里算起，而不是从触发时算起。"""
        self._done_at = now
        self._back_since = None
        self._above_since = None
        self._above_side = None

    def deviations(self, deg):
        out = {}
        for side, names in SIDE_JOINTS.items():
            vals = [abs(deg[n] - self.baseline[n])
                    for n in names if n in deg and n in self.baseline]
            out[side] = max(vals) if vals else 0.0
        return out

    def feed(self, deg, age_s, now):
        if age_s is None or age_s > 1.0 or not deg:
            return None
        if self.baseline is None:
            if not natural_pose(deg):
                self._calib_t0 = None
                self._samples = []
                if now - self._wait_logged >= 5.0:
                    self._wait_logged = now
                    print('%s WAIT_NATURAL_POSE (arms down to calibrate)'
                          % ts(), flush=True)
                return None
            if self._calib_t0 is None:
                self._calib_t0 = now
            self._samples.append(deg)
            if now - self._calib_t0 >= self.calib_s and len(self._samples) >= 5:
                keys = set.intersection(*[set(d) for d in self._samples])
                self.baseline = {
                    k: statistics.median(d[k] for d in self._samples)
                    for k in keys}
                print('%s CALIBRATED baseline=%s' % (
                    ts(), {k: round(v, 1) for k, v in self.baseline.items()
                           if 'shoulder' in k}), flush=True)
            return None
        dev = self.deviations(deg)
        if not self.armed:
            # 回位判定带回差 + 持续：必须连续 rearm_hold 秒都低于 rearm，
            # 才认为手真放下了。瞬间掠过阈值不算（防松手回摆来回摇头）。
            if max(dev.values()) < self.rearm:
                if self._back_since is None:
                    self._back_since = now
                elif now - self._back_since >= self.rearm_hold:
                    self.armed = True
                    self._above_since = None
                    self._above_side = None
                    self._disarmed_since = None
                    self._back_since = None
                    print('%s REARMED (hand back, held %.1fs)'
                          % (ts(), self.rearm_hold), flush=True)
                    return None
            else:
                self._back_since = None
            # 脏基线自愈：迟迟回不到基线附近、但姿势已是自然下垂
            # → 基线可疑，丢弃重采，不再永久卡死。
            # _back_since is None 才算"回不到"：手已在基线附近时只是还没
            # 稳定够 rearm_hold，基线是好的，不能抢在 REARMED 前把它丢掉。
            if (self._disarmed_since is not None
                    and self._back_since is None
                    and now - self._disarmed_since >= self.recalib_after
                    and natural_pose(deg)):
                print('%s RECALIB (baseline stale, arms natural)' % ts(),
                      flush=True)
                self.baseline = None
                self._samples = []
                self._calib_t0 = None
                self._disarmed_since = None
                self._above_since = None
                self._above_side = None
                self._back_since = None
                self.armed = True
            return None
        # 静默期：从"上次动作结束"算起 cooldown 秒（动作本身 5.6s，
        # 旧版从触发时算，动作一结束冷却早过了，手还在晃就立刻再触发）。
        quiet_until = max(self.last_trigger, self._done_at) + self.cooldown
        if now < quiet_until:
            self._above_since = None
            self._above_side = None
            return None
        side = max(dev, key=dev.get)
        if dev[side] > self.threshold:
            if self._above_side != side or self._above_since is None:
                self._above_side = side
                self._above_since = now
            elif now - self._above_since >= self.sustain:
                self.armed = False
                self._disarmed_since = now
                self._back_since = None
                self.last_trigger = now
                self._above_since = None
                self._above_side = None
                print('%s TRIGGER %s dev=%.1f deg' % (ts(), side, dev[side]),
                      flush=True)
                return side
        else:
            self._above_since = None
            self._above_side = None
        return None


def fetch_joints(url, timeout=2):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        d = json.loads(r.read())
    deg = {j['name']: j['deg'] for j in d.get('joints', [])}
    return deg, d.get('age_s'), d.get('frames', 0)


def main(argv=None):
    p = argparse.ArgumentParser(description='Q1 arm-lift -> teddy look-at')
    p.add_argument('--threshold', type=float, default=15.0)
    p.add_argument('--sustain', type=float, default=0.4)
    p.add_argument('--rearm', type=float, default=8.0)
    p.add_argument('--rearm-hold', type=float, default=1.5,
                   help='回位后须连续稳定多少秒才重新武装（防来回摇头）')
    p.add_argument('--cooldown', type=float, default=3.0,
                   help='动作结束后的静默秒数（防同一次拉手重复触发）')
    p.add_argument('--recalib-after', type=float, default=30.0,
                   help='触发后持续多少秒回不到基线附近且姿势自然下垂时，'
                        '自动重新校准（脏基线自愈，0=禁用）')
    p.add_argument('--hold', type=float, default=0.0,
                   help='整段做完后额外停留秒数（脚本内部已满5s才回中）')
    p.add_argument('--flip-pan', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--test-look', choices=['left', 'right'])
    p.add_argument('--joints-url', default=JOINTS_URL)
    p.add_argument('--no-idle', action='store_true',
                   help='（已废弃，保留兼容）现在默认回中后就静止，不播待机表情')
    a = p.parse_args(argv)

    if a.test_look:
        ok = run_look(a.test_look, a.flip_pan, a.dry_run, hold=a.hold)
        return 0 if ok else 1

    det = LiftDetector(a.threshold, a.sustain, a.rearm, a.cooldown,
                       recalib_after=(a.recalib_after
                                      if a.recalib_after > 0 else 1e18),
                       rearm_hold=a.rearm_hold)
    busy = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, _bye)
    print('%s ARM_LOOK_START threshold=%.1f sustain=%.2f rearm=%.1f '
          'rearm_hold=%.1f cooldown=%.1f dry=%s' % (
              ts(), a.threshold, a.sustain, a.rearm, a.rearm_hold,
              a.cooldown, a.dry_run), flush=True)

    def worker(side):
        busy.set()
        try:
            run_look(side, a.flip_pan, a.dry_run, hold=a.hold)
        finally:
            det.notify_done(time.monotonic())
            busy.clear()

    fails = 0
    while True:
        try:
            deg, age, frames = fetch_joints(a.joints_url)
            fails = 0
        except Exception as e:
            fails += 1
            if fails in (1, 30):
                print('%s JOINTS_FETCH_FAIL %s (joint-web 在跑吗?)' % (ts(), e),
                      flush=True)
            time.sleep(1.0)
            continue
        if not busy.is_set():
            side = det.feed(deg, age, time.monotonic())
            if side:
                busy.set()   # 先占位再起线程，避免线程还没 set 就又喂一帧
                threading.Thread(target=worker, args=(side,),
                                 daemon=True).start()
        time.sleep(0.1)


if __name__ == '__main__':
    sys.exit(main())