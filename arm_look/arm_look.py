#!/usr/bin/env python3
"""抬手 → 毛眉奇"看向人"联动（跑在 RDK X5 上）。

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
  python3 arm_look.py --dry-run        # 只检测打印，不动舵机（同时对照 compat/strict）
  python3 arm_look.py --test-look left # 单独执行一次整段动作（标定/验证用）
  python3 arm_look.py --threshold 25   # 触发阈值（度），走路摆臂误触发就调大
  python3 arm_look.py --hold-file /tmp/hold.jsonl   # 接入外力牵手证据（严格模式）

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

第一阶段（2026-12-13）触发判断：
  - 默认 strict：必须同时有「同侧角度候选（阈值+持续）」和「新鲜连续的外力
    牵手证据」（--hold-file 只读桥）才触发一次；没证据一律静默。
    --compat-angle 可回退旧角度判定，但仍可能误触发，禁止自动降级。
  - 帧去重/断流：相同 frames、帧号回退、帧龄>1s、间隔>0.6s、关键关节缺失或
    NaN 都中断连续计时，恢复后重新积累（断流时间不算）。
  - 说话屏蔽：默认读 mouth_talk /status（短超时 0.3s）。说话开始清候选；
    说完时手还举着要等该侧稳定回位；tts_samples=0、服务重启、字段非法一律
    按未知处理并阻断（0 样本 ≠ 安静）。
  - 自主动作屏蔽：ActionGate 提供 start/running/end/ack；已知 3001/3004/
    3012–3014。动作发起端不在本仓库，未接通时严格模式本来就静默。
  - 牵手证据三态：held / released / unknown。信号消失算未知、**不算松手**；
    锁定后必须看到明确的 release（或来源持续的 holding=false）才可能解锁。
    --hold-file 每行可带 t（来源墙钟秒）与 seq；首次打开会跳过文件里已有的
    内容（历史/积压不算新证据），过期/超前/重复/乱序一律丢弃。
  - 已锁定后不换边、不重复；短暂掉线/牵引减小不算松手；确认回位+冷却后才
    允许下一轮。
  - 表情执行期间继续观察与记录，但不排队、不补播。
本脚本不打开串口、不 import rclpy、不向 Q1 发布任何话题或调用任何服务。
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request

JOINTS_URL = 'http://127.0.0.1:8082/api/joints'
# mouth_talk 的只读状态接口（speaking / enabled / tts_samples）。
SPEECH_URL = 'http://127.0.0.1:8083/status'
# 预制动作名：定义在板上 /home/sunrise/expressions.sh 的 PRESETS 段，
# 网页 8080 上会自动出现同名按钮，可单独点着看效果。
#
# 「看向我」= 头转向抬手的那一侧并微抬头。举 Q1 手的人就站在那边，
# 所以肩关节给出的「哪只手」就是人的方位，不需要相机。
# 幅度取到软限位边界（S16 50/130 = ±40°），保证肉眼看得出来。
LOOK_SCRIPT = 'curious_look.sh'   # 整段时序由它负责（增量帧，头会保持朝向）
LOOK_TOTAL_S = 5.6                # 转向+四眉+好奇+嘴6次+满5s回中，实测 5.6s
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
# 触发守卫在 guard.py（纯逻辑、无 I/O）：帧新鲜度与去重、说话/自主动作屏蔽、
# 外力牵手证据、严格/兼容两套检测器。按文件路径注入 sys.path，保证直接运行与
# importlib 按路径加载（测试）两种方式都能 import。
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from guard import (  # noqa: E402
    LiftDetector, SpeechGate, ActionGate, HandHoldTracker,
)


def ts():
    return time.strftime('%H:%M:%S')


_MISSING = object()      # 区分「字段没写」与「写了非法值」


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


# 自然下垂门槛、SIDE_JOINTS、旧 LiftDetector 已移入 guard.py（2026-12-13 第一阶段）。



def fetch_joints(url, timeout=2):
    """只读：取关节角度、帧龄、帧号。帧号用于去重（相同帧不推进计时）。"""
    with urllib.request.urlopen(url, timeout=timeout) as r:
        d = json.loads(r.read())
    deg = {j['name']: j['deg'] for j in d.get('joints', [])}
    return deg, d.get('age_s'), d.get('frames', 0)


def fetch_status(url, timeout=0.3):
    """只读：取 mouth_talk 状态。短超时——状态接口慢不能拖慢关节轮询。

    取不到时返回 None，SpeechGate 会记为未知（默认阻断）。
    """
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


class StatusPoller(threading.Thread):
    """后台轮询 /status，主循环只读最新值，不因 HTTP 阻塞。

    说话判断只看 speaking/enabled，不看文本；主控说的话、用户说话引起的
    任何状态变化都由 mouth_talk 自己汇总。
    """

    def __init__(self, url, gate, interval=0.25, timeout=0.3, log=None):
        threading.Thread.__init__(self, daemon=True)
        self.url = url
        self.gate = gate
        self.interval = max(0.05, float(interval))
        self.timeout = float(timeout)
        self._stop = threading.Event()
        self._log = log or (lambda m: print(m, flush=True))
        self.fails = 0

    def run(self):
        while not self._stop.is_set():
            try:
                st = fetch_status(self.url, self.timeout)
                self.fails = 0
            except Exception as e:  # 超时/拒连/JSON 错都算未知
                st = None
                self.fails += 1
                if self.fails in (1, 20):
                    self._log('%s STATUS_FAIL %s (mouth_talk 在跑吗？)'
                              % (ts(), e))
            self.gate.sample(st, time.monotonic())
            self._stop.wait(self.interval)

    def stop(self):
        self._stop.set()


class HoldFileWatcher(threading.Thread):
    """外部牵手证据桥（只读文件）。

    一行一个样本或事件（JSON 或纯文本）::

        left
        right
        release                 # 明确的松手（两侧）
        release left
        {"side":"left","seq":12,"t":1765000000.123}
        {"event":"release","side":"left","seq":13,"t":1765000000.456}
        {"side":"left","holding":false,"seq":14,"t":1765000000.789}

    验新规则（全部可配）：
      * 首次打开时**跳过文件里已有的内容**——历史/积压不算新证据；
      * 带 ``t``（来源端墙钟秒）的行按「来源时间」判新旧：比本地老超过
        ``max_age`` → stale；比本地超前超过 ``max_clock_skew`` → clock_skew；
        超前但在容差内的样本按「到达时间」记，**不会因为负帧龄而延长有效期**；
      * 不带 ``t`` 的行只能用「到达时间」：能排除积压，排除不了旧数据，
        所以正式信号源应当带 ``t`` 或 ``seq``；
      * 文件被截断/重建 → 重新跳到末尾并 ``tracker.reset_source()`` 清序号；
      * 序号必须严格递增、来源时间必须前进，重复/乱序一律丢弃；
      * 本地单调时间与来源墙钟**分开校验**：松手可以只带 ``seq``（不带
        ``t``），不会被「Unix 时间 vs 单调时间」误判成乱序；
      * ``holding`` / ``valid`` 必须是 JSON 布尔：``0``、``"false"``、``null``
        都算非法（整行记 bad 跳过），绝不默认成「已牵手」；
      * ``valid:false`` **优先于**松手：两者同时出现按失效处理（未知，不解锁）；
      * ``side`` 写了但写错 → 整行记 bad，不会放大成「两侧松手」；
      * ``valid:false`` → ``invalidate``（未知），**不是**松手；
        ``holding:false`` / ``release`` 才是明确松手；
      * 事件名不是字符串等类型错误 → 计 bad 并跳过，
        不中断读取、也绝不被推断成牵手或松手。

    时钟与重启约定：来源端与板端必须同一台机器或做过对时；进程重启后文件
    里残留的旧行会被整体跳过，因此「重启时正牵着」需要来源端在重启后重新
    追加带新 ``t`` 的样本，否则会被当成未知（未知不会解锁）。

    本进程只读，不向该文件写入任何东西。
    """

    def __init__(self, path, tracker, interval=0.1, max_age=0.6,
                 max_clock_skew=1.0, on_skip=None, log=None):
        threading.Thread.__init__(self, daemon=True)
        self.path = path
        self.tracker = tracker
        self.interval = max(0.02, float(interval))
        self.max_age = float(max_age)
        self.max_clock_skew = float(max_clock_skew)
        self._stop = threading.Event()
        self._log = log or (lambda m: print(m, flush=True))
        self._on_skip = on_skip
        self._offset = None       # None = 还没成功打开过
        self._ident = None
        self.bad = 0
        self.stats = {'lines': 0, 'applied': 0, 'stale': 0, 'skew': 0,
                      'bad': 0, 'skipped_history': 0, 'resets': 0}

    # ------------------------------------------------------------- 解析
    def _parse(self, line):
        """→ (kind, side, seq, t_src) 或 None。"""
        s = line.strip()
        if not s or s.startswith('#'):
            return None
        if s.startswith('{'):
            try:
                o = json.loads(s)
            except ValueError:
                self.bad += 1
                self.stats['bad'] += 1
                return None
            if not isinstance(o, dict):
                self.bad += 1
                self.stats['bad'] += 1
                return None
            side_raw = o.get('side')
            side = (side_raw if isinstance(side_raw, str)
                    and side_raw in ('left', 'right') else None)
            if side_raw is not None and side is None:
                # 声明了侧别却写错：不猜。尤其不能把坏侧别放大成「两侧松手」
                self._bad_line()
                return None
            seq = o.get('seq')
            t_src = o.get('t')
            ev = o.get('event')
            if ev is None:
                ev = ''
            elif not isinstance(ev, str):
                self._bad_line()       # 事件名类型不对：整行坏，不当任何事件
                return None
            ev = ev.strip().lower()
            # 布尔字段严格校验：0 / "false" / null 都不能被当成「已牵手」
            holding = o.get('holding', _MISSING)
            valid = o.get('valid', _MISSING)
            if ((holding is not _MISSING and not isinstance(holding, bool))
                    or (valid is not _MISSING and not isinstance(valid, bool))):
                self._bad_line()
                return None
            # 失效优先：valid:false 与松手同时出现时按失效处理（不解锁）
            if valid is False or ev in ('invalid', 'invalidated'):
                return ('invalid', side, seq, t_src)
            if ev in ('release', 'letgo', 'released') or holding is False:
                return ('release', side, seq, t_src)
            if ev:
                self._bad_line()       # 未知事件名：不猜
                return None
            if side is None:
                self._bad_line()
                return None
            return ('hold', side, seq, t_src)
        parts = s.split(None, 1)
        cmd = parts[0].lower()
        if cmd in ('left', 'right'):
            return ('hold', cmd, None, None)
        if cmd in ('release', 'letgo', 'released', 'idle', 'none'):
            side = parts[1].strip() if len(parts) > 1 else None
            return ('release', side if side in ('left', 'right') else None,
                    None, None)
        self._bad_line()
        return None

    def _bad_line(self):
        self.bad += 1
        self.stats['bad'] += 1

    # ------------------------------------------------------------- 读取
    def _skip_to_end(self, st, reason):
        try:
            with open(self.path, 'rb') as f:
                f.seek(0, os.SEEK_END)
                self._offset = f.tell()
        except OSError:
            self._offset = None
            return
        self._ident = (st.st_dev, st.st_ino)
        self.stats['skipped_history'] += 1
        self._log('%s HOLD_SKIP_HISTORY %s offset=%d'
                  % (ts(), reason, self._offset))

    def poll_once(self, now=None, wall=None):
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        try:
            st = os.stat(self.path)
        except OSError:
            return 0
        ident = (st.st_dev, st.st_ino)
        if self._offset is None:
            # 首次出现：文件里已有的内容全部当历史，不当新证据
            self._skip_to_end(st, 'first_open')
            return 0
        if ident != self._ident:
            self.tracker.reset_source()
            self.stats['resets'] += 1
            self._skip_to_end(st, 'recreated')
            return 0
        if st.st_size < self._offset:
            # 被截断重写：旧序号作废，从新文件末尾重新开始
            self.tracker.reset_source()
            self.stats['resets'] += 1
            self._skip_to_end(st, 'truncated')
            return 0
        if st.st_size == self._offset:
            return 0
        try:
            with open(self.path, 'r', encoding='utf-8',
                      errors='replace') as f:
                f.seek(self._offset)
                lines = f.readlines()
                self._offset = f.tell()
        except OSError as e:
            self._log('%s HOLD_FILE_FAIL %s' % (ts(), e))
            return 0
        n = 0
        for line in lines:
            self.stats['lines'] += 1
            got = self._parse(line)
            if got is None:
                continue
            kind, side, seq, t_src = got
            t_src_used = None
            if t_src is not None:
                try:
                    t_src = float(t_src)
                except (TypeError, ValueError):
                    self._bad_line()
                    continue
                t_src_used = t_src
                age = wall - t_src
                if age > self.max_age:
                    self.stats['stale'] += 1
                    self._skip(kind, side, seq, 'stale', age)
                    continue
                if age < -self.max_clock_skew:
                    self.stats['skew'] += 1
                    self._skip(kind, side, seq, 'clock_skew', -age)
                    continue
                # 负帧龄不能延长有效期：超前样本按到达时间记
                t_mono = now - max(age, 0.0)
            else:
                t_mono = now
            if kind == 'release':
                ok = self.tracker.release(side, t_mono, seq=seq,
                                          source='file', t_src=t_src_used,
                                          t_arrive=now)
            elif kind == 'invalid':
                ok = self.tracker.invalidate(side, t_mono, seq=seq,
                                             source='file', t_src=t_src_used,
                                             t_arrive=now)
            else:
                ok = self.tracker.update(side, t_mono, seq=seq,
                                         source='file', t_src=t_src_used,
                                         t_arrive=now)
            if ok:
                n += 1
                self.stats['applied'] += 1
        return n

    def _skip(self, kind, side, seq, reason, detail):
        if self._on_skip is None:
            return
        try:
            self._on_skip(kind=kind, side=side, seq=seq, reason=reason,
                          detail=round(detail, 3))
        except Exception:
            pass

    def run(self):
        while not self._stop.is_set():
            self.poll_once()
            self._stop.wait(self.interval)

    def stop(self):
        self._stop.set()


class Session(object):
    """喂帧 → 判定 → 记录 → 派发，一次动作只派发一次。

    表情执行期间**不暂停观测**：帧照常进检测器、照常落盘；这段时间判定出的
    触发只计入 ``suppressed``，不排队、不补播。
    """

    def __init__(self, det, det_cmp=None, speech=None, actions=None,
                 handhold=None, recorder=None, launch=None, log=None,
                 compare_period=1.0, clock=time.monotonic):
        self.det_cmp = det_cmp
        self.speech = speech
        self.actions = actions
        self.handhold = handhold
        self.recorder = recorder
        self.launch = launch
        self.det = det
        self._log = log or (lambda m: None)
        self.clock = clock
        self.compare_period = float(compare_period)
        self.busy = False
        self.looks = []          # [(t, side)] 真正派发过的
        self.suppressed = []     # [(t, side)] 表情期间判定出但不补播的
        self.stats = {'frames': 0, 'dispatched': 0, 'suppressed': 0}
        self._last_cmp = -1e9

    def handle_frame(self, deg, age_s, frames, now=None):
        now = self.clock() if now is None else now
        side = self.det.feed(deg, age_s, now, frames=frames)
        cmp_side = None
        if self.det_cmp is not None:
            cmp_side = self.det_cmp.feed(deg, age_s, now, frames=frames)
        self.record(deg, age_s, frames, now, side, cmp_side)
        self.stats['frames'] += 1
        if self.det_cmp is not None and (cmp_side or side
                                         or now - self._last_cmp
                                         >= self.compare_period):
            self._last_cmp = now
            self._log('%s COMPARE compat=%s strict=%s reason=%s dev=%s' % (
                ts(), cmp_side, side, self.det.reason,
                self.det.snapshot(deg).get('dev')))
        if not side:
            return None
        if self.busy:
            self.stats['suppressed'] += 1
            self.suppressed.append((now, side))
            self._write({'kind': 'suppress', 'side': side,
                         't_mono': round(float(now), 4),
                         'reason': self.det.reason})
            self._log('%s SUPPRESS %s (表情执行中，不排队不补播)'
                      % (ts(), side))
            return None
        self.busy = True
        self.stats['dispatched'] += 1
        self.looks.append((now, side))
        self._write({'kind': 'dispatch', 'side': side,
                     't_mono': round(float(now), 4),
                     'reason': self.det.reason})
        if self.launch is not None:
            self.launch(side)
        return side

    def finish(self, now=None, side=None, ok=None):
        now = self.clock() if now is None else now
        self.busy = False
        self.det.notify_done(now)
        if self.det_cmp is not None:
            self.det_cmp.notify_done(now)
        if side is not None or ok is not None:
            # 动作执行结果单独落盘（判定/派发/执行三层分开统计）
            self._write({'kind': 'action_result', 'side': side,
                         'ok': (None if ok is None else bool(ok)),
                         't_mono': round(float(now), 4)})

    def _write(self, obj):
        if self.recorder is not None:
            self.recorder.write(obj)

    def record(self, deg, age_s, frames, now, side, cmp_side):
        if self.recorder is None:
            return
        sp, act, hh = self.speech, self.actions, self.handhold
        self.recorder.write({
            'kind': 'frame', 'frames': frames, 'age_s': age_s,
            'deg': {k: v for k, v in (deg or {}).items()
                    if 'shoulder' in k or 'elbow' in k},
            'speech': {'speaking': getattr(sp, 'speaking', None),
                       'enabled': getattr(sp, 'enabled', None),
                       'tts_samples': getattr(sp, 'tts_samples', 0),
                       'reason': getattr(sp, 'reason', 'off')},
            'action': {'phase': getattr(act, 'phase', None),
                       'id': getattr(act, 'action_id', None),
                       'source': getattr(act, 'source', None)},
            'hold': {'state': ({'left': hh.state('left', now),
                                'right': hh.state('right', now)}
                               if hh is not None else None),
                     'confirmed': (hh.confirmed(now)
                                   if hh is not None else None),
                     'source_connected': getattr(hh, 'src_connected', False),
                     'note': 'decision_only_not_input'},
            'decision': {'side': side, 'reason': self.det.reason,
                         'armed': self.det.armed,
                         'locked': self.det._locked,
                         'compat': cmp_side, 'busy': self.busy},
        })


def main(argv=None):
    p = argparse.ArgumentParser(description='Q1 arm-lift -> teddy look-at')
    # ---- 角度判定（两种模式共用） ----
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
    p.add_argument('--max-age', type=float, default=1.0,
                   help='关节帧龄上限（秒），超过视为陈旧')
    p.add_argument('--max-gap', type=float, default=0.6,
                   help='两次新鲜帧最大间隔（秒），超过视为断流并中断连续计时')
    # ---- 模式 ----
    p.add_argument('--compat-angle', action='store_true',
                   help='兼容模式：只靠角度+屏蔽判定（仍可能被摆臂/自主动作'
                        '误触发，仅供回归对照与临时回退，禁止自动降级）')
    # ---- 说话屏蔽 ----
    p.add_argument('--speech-url', default=SPEECH_URL)
    p.add_argument('--no-speech-gate', action='store_true',
                   help='不读 mouth_talk /status（不推荐：说话时会误触发）')
    p.add_argument('--status-interval', type=float, default=0.25)
    p.add_argument('--status-timeout', type=float, default=0.3,
                   help='状态查询超时，故意比关节轮询短')
    p.add_argument('--status-max-age', type=float, default=1.0,
                   help='状态样本多旧就算未知')
    p.add_argument('--allow-unknown-speech', action='store_true',
                   help='说话状态未知时仍允许触发（默认阻断）')
    p.add_argument('--speech-min-samples', type=int, default=1,
                   help='tts_samples 低于该值一律按未知处理（0 样本≠安静）')
    # ---- 外力牵手证据 ----
    p.add_argument('--hold-file', default=None,
                   help='外部牵手证据桥（只读）：每行 left/right 或'
                        ' {"side":"left","seq":3}')
    p.add_argument('--hold-min-samples', type=int, default=3,
                   help='窗口内至少几个样本才算持续牵手（单帧不算）')
    p.add_argument('--hold-window', type=float, default=0.8)
    p.add_argument('--hold-grace', type=float, default=1.5,
                   help='牵手信号消失多久才算未知（短暂丢样本不算松手）')
    p.add_argument('--hold-max-age', type=float, default=0.6,
                   help='来源时间比本地老多少秒算历史/积压（不算新证据）')
    p.add_argument('--hold-clock-skew', type=float, default=1.0,
                   help='来源时钟最多可超前本地多少秒（超过算时钟错位并丢弃；'
                        '容差内的超前样本按到达时间记，不延长有效期）')
    # ---- 运行 ----
    p.add_argument('--hold', type=float, default=0.0,
                   help='整段做完后额外停留秒数（脚本内部已满5s才回中）')
    p.add_argument('--flip-pan', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--test-look', choices=['left', 'right'])
    p.add_argument('--joints-url', default=JOINTS_URL)
    p.add_argument('--record', default=None,
                   help='把每帧判定写成 JSONL（只读采集，不影响动作）')
    p.add_argument('--no-idle', action='store_true',
                   help='（已废弃，保留兼容）现在默认回中就静止，不播待机表情')
    a = p.parse_args(argv)

    if a.test_look:
        ok = run_look(a.test_look, a.flip_pan, a.dry_run, hold=a.hold)
        return 0 if ok else 1

    strict = not a.compat_angle
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, _bye)

    recorder = None
    if a.record:
        try:
            from collect import Recorder
            recorder = Recorder(a.record)
        except Exception as e:
            print('%s RECORD_DISABLED %s' % (ts(), e), flush=True)

    def record_hold_event(kind, side, t, seq=None, **extra):
        """原始牵手事件落盘（回放只认这些，不认判定结果）。

        ``t_mono`` 是**到达时间**（本地单调），``t_sample`` 是**判定用的采样
        时刻**（到达减样本年龄，新鲜度按它算），``t_src`` 是来源端墙钟。
        回放按到达顺序喂入、按采样时刻算新鲜度、按来源时间验新，三者必须分开存。
        """
        if recorder is None:
            return
        ev = {'kind': kind, 'side': side, 'seq': seq,
              'source': extra.get('source'),
              'verified': extra.get('verified'),
              't_mono': round(float(t if extra.get('t_arrive') is None
                                    else extra['t_arrive']), 4),
              't_sample': round(float(t), 4)}
        if extra.get('t_src') is not None:
            try:
                ev['t_src'] = round(float(extra['t_src']), 4)
            except (TypeError, ValueError):
                pass
        recorder.write(ev)

    def record_hold_skip(kind, side, seq, reason, detail):
        if recorder is None:
            return
        recorder.write({'kind': 'hold_skip', 'event_kind': kind,
                        'side': side, 'seq': seq, 'reason': reason,
                        'detail': detail})

    speech = None
    if not a.no_speech_gate:
        speech = SpeechGate(max_age=a.status_max_age,
                            block_on_unknown=not a.allow_unknown_speech,
                            min_tts_samples=a.speech_min_samples)
    actions = ActionGate()
    handhold = HandHoldTracker(min_samples=a.hold_min_samples,
                               window=a.hold_window,
                               release_grace=a.hold_grace,
                               on_event=record_hold_event)

    common = dict(threshold=a.threshold, sustain=a.sustain, rearm=a.rearm,
                  cooldown=a.cooldown, max_age=a.max_age, max_gap=a.max_gap,
                  recalib_after=(a.recalib_after if a.recalib_after > 0
                                 else 1e18),
                  rearm_hold=a.rearm_hold)
    det = LiftDetector(mode='strict' if strict else 'compat', speech=speech,
                       actions=actions, handhold=handhold, **common)
    det_cmp = None
    if a.dry_run:
        # 对照：同一帧再跑一份兼容判定，只记录不动作
        det_cmp = LiftDetector(mode='compat', speech=speech, actions=actions,
                               handhold=None, **common)

    poller = None
    if speech is not None:
        poller = StatusPoller(a.speech_url, speech, a.status_interval,
                              a.status_timeout)
        poller.start()
    holder = None
    if a.hold_file:
        holder = HoldFileWatcher(a.hold_file, handhold,
                                 max_age=a.hold_max_age,
                                 max_clock_skew=a.hold_clock_skew,
                                 on_skip=record_hold_skip)
        holder.start()

    sess = Session(det, det_cmp=det_cmp, speech=speech, actions=actions,
                   handhold=handhold, recorder=recorder,
                   log=lambda m: print(m, flush=True))

    if recorder is not None:
        # 运行配置 + 证据桥参数：回放按这份还原（缺字段会在报告里标出）
        recorder.write({'kind': 'meta', 'tool': 'arm_look/arm_look.py',
                        'mode': 'strict' if strict else 'compat',
                        'speech_gate': speech is not None,
                        'speech_min_samples': a.speech_min_samples,
                        'allow_unknown_speech': bool(a.allow_unknown_speech),
                        'hold_file': a.hold_file,
                        'params': dict(common),
                        'hold_params': {'min_samples': handhold.min_samples,
                                        'window': handhold.window,
                                        'max_sample_age': handhold.max_sample_age,
                                        'release_grace': handhold.release_grace,
                                        'max_age': a.hold_max_age,
                                        'clock_skew': a.hold_clock_skew}})

    def worker(side):
        """动作线程：跑完（或抛异常）都必须交回会话，否则会话永久忙。"""
        ok = False
        try:
            ok = run_look(side, a.flip_pan, a.dry_run, hold=a.hold)
        except Exception as e:                      # noqa: BLE001
            print('%s LOOK_FAILED %s %s: %s' % (ts(), side, type(e).__name__, e),
                  flush=True)
        finally:
            if not ok:
                print('%s LOOK_NOT_OK %s（动作返回失败，已释放忙碌状态；'
                      '冷却后仍可接受下一次合法请求）' % (ts(), side), flush=True)
            sess.finish(time.monotonic(), side=side, ok=ok)

    sess.launch = lambda side: threading.Thread(
        target=worker, args=(side,), daemon=True).start()


    print('%s ARM_LOOK_START mode=%s threshold=%.1f sustain=%.2f rearm=%.1f '
          'rearm_hold=%.1f cooldown=%.1f max_age=%.1f max_gap=%.1f dry=%s '
          'speech_gate=%s hold_source=%s' % (
              ts(), 'strict' if strict else 'compat', a.threshold, a.sustain,
              a.rearm, a.rearm_hold, a.cooldown, a.max_age, a.max_gap,
              a.dry_run, speech is not None, a.hold_file or 'NONE'), flush=True)
    if strict and not a.hold_file:
        print('%s STRICT_SILENT 无外力牵手证据源（--hold-file 未设置）：'
              '严格模式不会触发；外力牵手识别尚未验证。' % ts(), flush=True)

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
            det.interrupt('fetch_fail')   # 失败期间不推进任何连续计时
            if det_cmp is not None:
                det_cmp.interrupt('fetch_fail')
            time.sleep(1.0)
            continue
        # 表情执行期间也照常喂帧与落盘：不排队、不补播（Session 内部禁止）
        sess.handle_frame(deg, age, frames)
        time.sleep(0.1)


if __name__ == '__main__':
    sys.exit(main())