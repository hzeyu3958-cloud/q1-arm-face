# 第一阶段交付｜抬手转头防误触发

日期：2026-12-13　仓库：https://github.com/hzeyu3958-cloud/q1-arm-face
基线：`main` = `d9cf039a6ac0994e24f5c2637db82f2fe841990d`（与任务书核对一致）

> 本文是 `2552fee` 那一轮交付的快照。之后的复验修正（牵手未知态、来源时间、
> 区间评分、51 项回归）见 [DELIVERY_PHASE1_FIX.md](DELIVERY_PHASE1_FIX.md)；
> 两处口径不同时，以修正文档为准。

## 1. 改的是哪份代码

| 文件 | 变化 |
|---|---|
| `arm_look/guard.py` | **新增**。帧闸门、说话屏蔽、动作屏蔽、牵手证据、严格/兼容两套检测器（纯逻辑，无 I/O） |
| `arm_look/arm_look.py` | 改造主循环：接 `frames` 去重、读 `/status`、`--hold-file` 只读桥、strict 默认、`--dry-run` 双判定对照、`--record` |
| `arm_look/collect.py` | **新增**。只读采集（HTTP + 可选 ROS 只读订阅 + 人工标记）→ JSONL |
| `arm_look/replay.py` | **新增**。离线回放 JSONL，按场景评分（误/漏/方向/重复/延迟） |
| `tests/conftest.py`、`tests/test_arm_look_hardening.py`、`tests/test_phase1_gates.py` | **新增**。22 项旧用例移植 + 第一阶段 9 组验收 |
| `arm_look/README.md`、`README.md` | 追加第一阶段说明、命令、残余风险、回退 |

未改动：`curious_look.sh`（时序/角度/通道）、`mouth_talk.py`、systemd、任何部署脚本。
升级后 `arm_look.py` 的默认模式从「纯角度」变成 **strict**，不再可能在无牵手证据时自行转头。

## 2. 验收用例（任务书 §4）

离线全部通过，命令 `python3 -m pytest tests -q` → **31 passed**。

| 用例 | 结果 |
|---|---|
| 同一 34° 左肩轨迹：无证据 / 有可信左牵 | 0 次 / 向左 1 次（含正例） |
| 已确认左牵，左 34°、右 67°；镜像 | 只向左 1 次；镜像只向右 1 次 |
| 讲话前已有候选、结束时手仍举着 | 0 次；回位 1.5s 后新一轮可触发 |
| 无声自主挥手（来源不可见） | strict 0 次；compat 残余误触发 1 次（单列） |
| 同一抬手帧重复 0.6s / 断流 3s | 均 0 次，恢复后重新计时可触发 |
| 肩角持续更新、牵手信号只 1 帧 | 0 次 |
| 帧号重置 / 缺关节 / NaN / TTS 离线 / 未启用 / 双侧不明 | 不崩溃、不触发，`reason` 可解释 |
| 一直牵住 + 掉线 + 另一侧摆动 | 不重复、不换边；确认松手 + 冷却后可再触发 |
| `--dry-run` / 采集 / 回放 | 不执行动作脚本、不碰串口、不下发命令 |

对应的测试函数见 `tests/test_phase1_gates.py`（每个用例一个 `test_*`）。

## 3. 22 项旧用例移植

来源 `rizhi/证据包_20261207/02_离线回归/test_arm_look_hardening.py`（原脚本写死另一份源码路径）。

- 改为仓库相对路径，由 `tests/conftest.py` 注入 `arm_look/`；
- T1–T9、S1–S9 的断言全部保留，按 **compat 模式** 跑（旧算法回归基线）；
- 合并为 14 个 pytest 函数（T1–T6 是有状态的顺序流，不能拆）；
- **S6「未回位就换另一侧不摇头」仅适用于兼容模式**：严格模式按侧独立解锁，
  原手确认放下后另一侧摆动属于新一轮，由 `test_locked_side_does_not_switch_repeat_or_dropout` 覆盖。

## 4. 只读采集与回放

采集（板端，只读）：

```bash
python3 arm_look/collect.py --out /tmp/run_20261213.jsonl --duration 120 \
    --hold-file /tmp/hold.jsonl --scene left_hold --expect left
```

- 每帧记录：`frames`、`age_s`、左右肩/肘角、`speaking/enabled/tts_samples`、
  动作阶段（`idle/active/release_pending/unknown`）、信号有效性、strict 与 compat 判定、原因；
- 保留 `t_wall`（可对齐）与 `t_mono`（单调）；
- 人工标记：终端输入 `scene / expect / hold / release / note / q`，只用于事后评分；
- 不记录语音内容、不记录连接凭据；不启动/停止/重启服务，不写串口，不调 `servo-web`。

回放（PC 或板端，无需 ROS）：

```bash
python3 arm_look/replay.py /tmp/run_20261213.jsonl --mode both --json stats.json
```

端到端冒烟（假 joint-web + 假 status + 牵手文件）：采集 98 帧 → 回放 strict 判定
**向左 1 次**，误 0 / 漏 0 / 方向错 0 / 重复 0；`arm_look.py --dry-run` 同时打印
`COMPARE compat=left strict=left`，且 `LOOK_DONE` 出现 0 次（未执行动作脚本）。

## 5. 三个必答问题

**能否获得实际牵手侧和松手信号？**
仓库里能拿到「侧 + 时刻」的通用接口已经做好（`--hold-file`，只读、自己带序号/时间戳，
单帧不算、双侧冲突算不明、消失 1.5s 才算松手）。**但真实信号源尚未接通**：
Q1 原生牵手随行是否对外暴露「牵的是哪只手 / 何时松手」需现场核实，
`/aima/mc/common/state`、`GetMcAction` 的字段与更新频率也待实测。
因此本阶段**不能声称已经能识别实际牵手**。

**哪些自主动作已接入屏蔽？**
接口层已接入并测试：招手 3001、挥手 3004、讲话动作 3012–3014（开始/进行/结束/回执语义，
回执不解锁）。但**动作发起端不在本仓库**，现场若无可用事件，则这些屏蔽只是「待接通的接口」，
不能算已生效。

**哪些仍可能误触发？**
- strict（默认）：无牵手证据时**不会**误触发，代价是该触发时也不会触发（漏触）；
- compat（`--compat-angle`）：走路摆臂、无声自主挥手、说话带手势仍可能误触发（已离线复现）；
- strict 下「讲话期间确有牵手」这类漏触被单独计数（`speech_missed`），按任务书不补播。

## 6. 验证状态

| 类别 | 内容 |
|---|---|
| 已离线通过 | 31 项 pytest（22 旧 + 9 新）、采集→回放闭环、`--dry-run` 对照、无串口/无动作脚本调用 |
| 已真机验证 | **无**（本轮未接触板子；上一版 2026-12-07 的转头/甩耳真机结论不适用于本次触发逻辑） |
| 仍待验证 | 实际牵手侧与松手信号能否取得；`/aima/mc/common/state` 字段；App/遥控器动作是否会触发本地事件；真机上 strict 的漏触率与延迟 |

**明确声明：外力牵手识别尚未验证；本阶段只验证了已知误触发过滤。**
验证场景是模拟帧序列（`tests/`）与假服务端到端（`collect`→`replay`），
数据来源为合成姿态，不是真机关节记录。

## 7. 启用与回退

启用（不改 systemd，先观察）：

```bash
python3 arm_look.py --dry-run --hold-file /tmp/hold.jsonl --record /tmp/dry.jsonl
# 确认 COMPARE / STRICT_SKIP 合理后，再按原部署方式跑正式模式
python3 arm_look.py --hold-file /tmp/hold.jsonl
```

回退：

```bash
python3 arm_look.py --compat-angle        # 回到纯角度判定（本次生效）
# 或恢复 2026-12-07 备份的 arm_look.py 后重启 arm-look
```

本阶段不覆盖线上程序、不修改 systemd、不自动部署。
