# 第一阶段复验修正｜`2552fee` → 本次提交

日期：2026-12-13　复验依据：`Q1_第一阶段_复验与修正清单_2552fee.md`
仓库：https://github.com/hzeyu3958-cloud/q1-arm-face

一句话结论：清单里 4 个会引起误转头的场景、3 个回放缺陷全部改掉并各自补了回归用例；
**真实牵手信号源仍未接通**（本轮只补了只读的 `GetMcAction` 查询入口），
所以严格模式「不误触发」有了更强的保证、「该触发时能触发」仍待现场信号。

## 1. 四个误触发场景

| 场景 | 修正前 | 修正后 | 代码 |
|---|---|---|---|
| 牵手文件里是历史/积压数据 | 从文件头开始读，用**读取时刻**当证据时间 → 旧数据变成新牵手 | 首次打开先跳到末尾；带 `t` 的行按来源时间判 stale/clock_skew；序号严格递增，重复/乱序丢弃 | `arm_look.py` `HoldFileWatcher` |
| 信号消失 + 肩膀回位 = 松手 | `still_held()` 过期就解锁 → 再抬一次又转 | 三态 `held / released / unknown`；**未知不解锁、不补播**；只有明确 `release` 事件能解锁 | `guard.HandHoldTracker.state/release` |
| compat 忽略「等该侧回位」 | 说话结束立刻触发 | 两种模式都检查本侧 `_pending_release`；另一侧未回位不影响本侧 | `guard._compat_trigger` |
| `tts_samples=0` 当安静 | 服务刚启动也能触发 | 有效样本数 < `--speech-min-samples` → 记未知（`no_tts_samples`）并阻断；服务重启/恢复单独计数 | `guard.SpeechGate` |

镜像用例：四个场景都有左右对称断言（`test_hold_file_history_is_not_new_evidence`、
`test_hold_unknown_does_not_unlock` 各两份）。

## 2. 三个回放缺陷

| 缺陷 | 修正后 |
|---|---|
| 判定结果被当输入 | 只读 `kind=hold` / `hold_release` 原始事件；`frame` 里的 `hold.confirmed`、`decision` 一律不进识别；没有原始事件时 `totals.hold_input='none'` 并打印警告（避免「全零=合格」的假通过） |
| 主程序与采集工具格式不一致 | `--record` 与 `collect.py` 都写 `kind='frame'`；空文件、无 `frame`、非法 JSON、未知 `kind` 直接 `ReplayError` 报错退出（exit 2） |
| 只按场景评分 | 按**牵手区间**评分：每次牵手单独判误/漏/方向/重复，延迟从**牵住时刻**起算；人工标记优先，否则用原始事件合并区间并注明 `source` |

## 3. 修正前后复现结果

同一份脚本（`arm_look/repro_compare.py`）跑 `2552fee` 与本次代码：

```bash
git archive --format=tar -o old.tar 2552fee && mkdir old && tar -xf old.tar -C old
python3 arm_look/repro_compare.py --pkg old      # 修正前
python3 arm_look/repro_compare.py                # 修正后
```

| # | 场景 | 修正前 | 修正后 |
|---|---|---|---|
| 1 | 文件晚出现，内含 3 条旧左牵（t=0.1/0.2/0.3） | 触发 `left` | 不触发，`skipped_history=1` |
| 2 | 牵住→触发→表情结束→信号停发+肩回位→再抬 | 无明确松手就解锁，第二次又触发（`left, left`） | 不解锁，仍只有 1 次 |
| 3 | compat：讲话期间举肩，话音落地 | 立刻触发 `left` | 不触发（`release_pending`） |
| 4 | `enabled=true, speaking=false, tts_samples=0` | 判为安静 → 触发 `left` | 判为未知（`no_tts_samples`）→ 不触发 |
| 5 | 旧 `--record` 文件（无 `kind`） | 静默通过：0 帧 0 场景 | `ReplayError`：没有可识别记录 |
| 6 | 只有 `frame.hold.confirmed`（判定结果） | 当成输入 → 触发 1 次 | 不触发，`hold_input=none` |
| 7 | 空文件 | 静默通过：0 场景 | `ReplayError`：文件是空的 |
| 8 | 两次牵手，第二次毫无反应 | 只按场景评分：延迟 4.4s、**没有漏触发概念** | `missed_holds=1`，延迟 0.4s（从牵住时刻算） |
| 9 | 表情执行 3–4 秒 | 这期间 0 帧进检测器（观测盲区） | 40 帧照常判定+落盘；期间判定出的触发记 `suppressed`，不排队不补播 |

场景 9 的「修正前」是按 `2552fee` 的 `arm_look.py:399`（`if not busy.is_set(): feed + record`）
原样复刻的，不是猜的。

## 4. 新增测试

`tests/test_phase1_fix.py`（20 项，全部离线、不连板子/不碰串口）：

- 历史积压：`test_hold_file_history_is_not_new_evidence`（左右各一）、
  `test_hold_file_small_source_times_are_history`、
  `test_hold_file_rejects_stale_skew_and_out_of_order`；
- 三态：`test_hold_state_tristate_unit`、`test_hold_unknown_does_not_unlock`（左右各一）；
- 等回位：`test_compat_waits_for_pending_release`、`test_pending_release_is_per_side`、
  `test_strict_action_end_requires_release`；
- 语音样本：`test_speech_zero_samples_is_unknown`、`test_speech_restart_and_recovery`；
- 回放：`test_replay_ignores_decisions_as_input`、`test_replay_rejects_empty_and_unknown`、
  `test_replay_scores_each_hold_interval`、`test_replay_latency_from_hold_start`；
- 记录格式：`test_arm_look_record_writes_kind_frame`、`test_collect_record_replays`；
- 观测不断档：`test_session_keeps_observing_during_look`；
- 只读信号：`test_mc_action_field_extraction`。

`python -B -m pytest -q tests -p no:cacheprovider` → **51 passed**（原 31 + 新增 20）。

## 5. 实际接通的信号来源

| 来源 | 状态 |
|---|---|
| `--hold-file`（只读文件桥） | **接口已就绪，现场无信号源**：格式、来源时间、序号、明确 `release`、时钟偏差、重启跳读全部实现并有测试；但谁往里写仍是空的 |
| `collect.py --ros-get-mc-action` | **新增只读轮询** `/aimdk_5Fmsgs/srv/GetMcAction`（`req.request = CommonRequest()`，读 `status.value` / `current_action.value` / `action_desc`），只记录不接入屏蔽；字段来自板端已验证的 `q1_face_bridge.py`，但**本轮未在真机上跑过** |
| 话题 `/aima/mc/common/state` | 保留防御式解析，字段仍未现场核实 |
| `ActionGate`（招手 3001 / 挥手 3004 / 讲话 3012–3014） | 接口与语义已测；**真实事件源不存在**，现场没有事件时等于未启用 |

表情执行期间不再停止观测（`Session`）：帧照常判定、照常落盘，期间判定出的触发只计数，
既不会重复播放，也不会在表情结束后补播。

## 6. 未验证项（如实列出）

- 真机仍未取得「牵的是哪只手 / 何时松手」的可靠信号 → 严格模式在真机上是**全静默**，
  这是设计意图，不是故障；**不自动退回角度模式**。
- `GetMcAction` 只读查询本轮未在板子上跑，字段与刷新频率待实测。
- 自主无声挥手、讲话摆臂、App 预设动作在有信号源之前无法做「屏蔽前后」对照，
  采集矩阵（无人牵 / 左牵 / 松开 / 右牵 / 松开 + 无声挥手 + 讲话摆臂）仍需现场跑。
- 未改动行走控制，未尝试另一只手挥手，未部署、未切模式。
