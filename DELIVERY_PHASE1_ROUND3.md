# 第一阶段第三轮复验交付（清单 `1e6d036`）

本轮只改「触发判断与回放」，不动行走、速度、App、遥控器，不切运动模式，
不实现另一只手挥手；全部离线验证，未连真机、未部署、未执行动作脚本。

- 修复范围：`arm_look/arm_look.py`、`arm_look/guard.py`、`arm_look/replay.py`、
  `arm_look/collect.py`
- 回归：`python3 -m pytest -q tests` → **67 passed**
  （14 旧用例 + 17 第一阶段验收 + 20 复验修正 + 2 主程序派发 + 14 本轮）
- 对照脚本：`arm_look/repro_round3.py --pkg <旧版本目录>`（本轮）、
  `arm_look/repro_compare.py --pkg <旧版本目录>`（上一轮，仍全部通过）

## P0　主程序转头调用（本轮最严重）

（下列行号按复验基线 `1e6d036` 标注，修复后行号已变。）

`main()` 里 `worker()` 定义了两次：第 615 行正确版本在 `finally` 里调
`sess.finish()`；第 635 行旧版本调 `busy.set()`，而 `busy` 从未定义。启动线程时
取到后一次定义 → 首次触发即 `NameError`，且 `Session.busy` 永远 `True`，
左右两侧的请求都会被压掉（不是「转不了」，而是「一次都转不了、之后全堵死」）。

修复：删掉旧 `worker`，只留 `sess.launch` 那个版本；动作返回失败或抛异常时
打印 `LOOK_NOT_OK` / `LOOK_FAILED`，`finally` 一定交回 `sess.finish()`。

| 检查项 | 修正前 | 修正后 |
| --- | --- | --- |
| 替身 `run_look` 收到的方向 | `[]` | `['left', 'right']` |
| 后台线程异常 | `NameError: name 'busy' is not defined` | 无 |
| 结束时 `Session.busy` | `True`（右侧被压） | `False` |
| `run_look` 抛异常 / 返回 False | 未覆盖 | 日志可见、忙碌释放、冷却后可接下一次 |

新增 `tests/test_main_dispatch.py`（清单附录原样，严格 + 兼容两种模式）与
`tests/test_phase1_round3.py::test_main_releases_busy_when_look_fails`
（抛异常 / 返回 False 两种失败）。

## P1　信号语义

| 问题 | 修正前 | 修正后 |
| --- | --- | --- |
| `valid:false` 被当松手 | 记 `released`、解锁，同侧再抬**又转一次**（共 2 次） | 记 `hold_invalid` → `unknown`，撤销确认但**不解锁**，再抬仍是 1 次 |
| 松手后拼计数 | 3.0/3.1 牵、3.2 松、3.3 一条 → `confirmed=left`（3 条） | 松手清掉该侧旧样本 → `confirmed=None`（1 条） |
| 来源时间超前 2s | 接受（容差 5s）且按负帧龄延长有效期 → **触发 1 次** | 超过 `--hold-clock-skew`（默认 1s）直接丢弃 → 0 次；容差内按到达时间记 |
| 同一来源时刻 + seq 递增 | 凑成 3 个样本 → `confirmed=left` | 时间必须前进 → `None`，`rejected=2` |
| `{"event":5}` | `AttributeError: 'int' object has no attribute 'lower'` | 计 `bad`、跳过、不中止；后续合法记录照常生效 |

实现要点：

- `HandHoldTracker.update(valid=False)` → 新方法 `invalidate()`；`state()` 按
  「最近一次是 seen / released / invalidated」三选一，失效晚于一切即 `unknown`；
- `release()` 同时清该侧样本，松手前后从 0 重新数；
- 时间与序号**双验**（`t_src` 优先，没有就用到时间），按侧分别记时间：
  同一时刻左右各一条合法，同一侧的重复上报不算持续；
- `HoldFileWatcher` 超前样本 `t_mono = now - max(age, 0)`，`--hold-clock-skew`
  默认 5 → 1；事件名/`side` 类型错误一律计入 `bad`。

## P1　回放可用于验收

| 问题 | 修正前 | 修正后 |
| --- | --- | --- |
| 评分拿被测信号当标准答案 | 无人工区间时用 `kind=hold` 合并出的区间 → `expect none` 场景误转 1 次仍判 `ok` | 只有 `hold_mark` 才按区间评分；否则按 `scene/expect`（`expect none` 里任何触发都算误触）→ 误触 1、漏触 0，场景与总计一致 |
| 来源时间与到达时间混用 | 记录只有到达时间，回放也只能用到达时间 | 两条写入路径都存 `t_mono`（到达）+ `t_src`（来源）；回放按到达顺序喂入、用来源时间验新 |
| 运行配置没还原 | 回放总新建默认语音门控，`--no-speech-gate` 的录制重算后 **0 次** | 从 `kind=meta` 还原模式/语音开关/阈值/牵手参数 → 同一段录制 **1 次**，与实时一致 |
| `action_desc` 漏读 | `(0, None, 100, 'app')` | `(0, 'wave', 100, 'app')`（`info` 顶层与 `current_action` 内嵌两种结构都认） |

回放报告新增：`scoring` / `scored` / `interval_source` / `diagnostic_intervals`
/ `config{has_meta, overridden, missing}`。缺 `meta` 或命令行覆盖参数时打印
`[warn]`；两者都没有人工标注时标「未评分」，不再假装给了结论。

## 修正前后对照（`repro_round3.py`）

同一脚本对 `1e6d036` 导出快照与本仓库各跑一次：

| 场景 | 修正前 | 修正后 |
| --- | --- | --- |
| 1 主程序真实派发 | `run_look=[]`、`busy=True`、`NameError: busy` | `['left','right']`、`busy=False` |
| 2 `valid:false` | `released`，共 2 次 | `unknown`，共 1 次 |
| 3 松手后拼计数 | `confirmed=left`（3 条） | `None`（1 条） |
| 4 超前 2s 来源时间 | 触发 1 次，`skew=0` | 0 次，`skew=3` |
| 5 同一来源时刻 | `confirmed=left` | `None`，`rejected=2` |
| 6 `event` 非字符串 | `AttributeError` | 返回 `None`，`bad=1` |
| 7 `expect none` 误报 | 误触 0（判 ok） | 误触 1，`holds=0` |
| 8 回放重复来源时间 | 触发 1 次 | 0 次 |
| 9 关语音门控的录制 | 触发 0 次 | 1 次 |
| 10 `action_desc` 顶层 | `(0, None, 100, 'app')` | `(0, 'wave', 100, 'app')` |

复现命令：

```bash
git archive --format=tar -o old.tar 1e6d036 && mkdir old && tar -xf old.tar -C old
python3 arm_look/repro_round3.py --pkg old      # 修正前
python3 arm_look/repro_round3.py                # 修正后
```

## 三个结论分开看

1. **模拟测试已通过**：67 项离线回归 + 两个对照脚本，均在内存/文件里跑，
   不连板子、不碰串口、不执行动作脚本。
2. **真实信号仍未接通**：`--hold-file` 目前没有任何程序在持续提供可信的
   左右牵手与明确松手事件；严格模式在真机上会整体静默（设计如此，
   `STRICT_SILENT`）。`ActionGate` 也还没有真实动作起止事件接入。
3. **真机验收未做**：本轮没有连真机、没有部署、没有执行动作脚本。
   `--ros-get-mc-action` 的只读采集仍未在真机跑过。

现场验收矩阵（每个场景单独标注）：无人牵手、无声挥手、讲话摆臂、
左牵、右牵、松手再牵；每个场景记录「检测器触发次数 / 动作入口调用次数 /
误触与漏触」三列。
