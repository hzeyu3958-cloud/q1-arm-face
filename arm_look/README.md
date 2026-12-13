# q1_arm_look — 抬起 Q1 的手 → 毛眉奇转头看向那侧做「好奇」表情

有人抬起 Q1 的任意一只手，Q1 的关节状态话题自动上报（已实测实时），
本脚本检测到抬手，就让毛眉奇执行一段编排动作：

1. **头转向被抬起（被动）的那一侧**（抬左手 → 转向左）；
2. **抬头 20°**（S8 = 110，正好软限位上限）；
3. **四个眉毛舵机一起抬到最高**；
4. 随后做**好奇表情**：左眉外侧高、左眉内侧居中偏下；右眉外侧下、右眉内侧居中偏上；
5. **嘴巴开合六次**；
6. **满 5 秒后头部回中、表情复位**（中性）。

> **方位怎么来的**：Q1 原来的头（带相机/麦克风）已被换成毛眉奇头部，没有相机；
> 声源定位方案已被明确排除。**举 Q1 手的人就站在那一侧**，
> 所以「哪只手被抬起」= 人的方位，不需要相机。这就是「看向我」。

## 信号流（Q1 侧全程只读）

```
Q1 /upper_body_joint_states   (sensor_msgs/JointState, BEST_EFFORT)
  → joint-web 服务（custom/joint_web，端口 8082，systemd 常驻）
  → arm_look.py 每 0.1s 轮询 /api/joints，检测抬手
  → curious_look.sh <left|right> → /dev/ttyS1 增量帧 → 毛眉奇头部舵机
```

不 import rclpy、不向 Q1 发布任何话题或调用任何服务。
只依赖 `joint-web` 提供关节数据；动作直接写自家毛眉奇头部串口，**不碰 Q1**。

## 为什么用增量帧，而不是网页预制动作

`servo_web.build_frame()` 会**先把所有通道复位到 REST** 再套用预设列出的通道。
用它做多步编排，每一步都会把头带回正前方 —— 头转过去立刻被下一步复位。

`curious_look.sh` 沿用已验证的**增量帧**写法：每帧只改要动的通道，
其余通道**沿用上段目标**，所以头转过去之后会一直保持朝向，
眉毛和嘴巴再单独动。实测帧序中 `H1600,P1800` 在整段嘴部动作期间保持不变。

## 通道语义（以参考代码 + 板上预设互相印证）

| 帧字母 | 舵机 | 含义 | 中性 | 软限位 |
|---|---|---|---|---|
| **H** | S8 | 颈部**俯仰**，**大 = 抬头** | 90 | 70–110 |
| **P** | S16 | 颈部左右转，**大 = 左、小 = 右** | 90 | 50–130 |
| **E / X** | **S5 / S24** | **左耳 / 右耳** | 110 / 70 | E 70–130 / X 50–110 |
| **G** | S7 | **左外眉**，**小 = 抬高** | 100 | 30–170 |
| **F** | S6 | **左内眉**，**大 = 抬高** | 100 | 50–140 |
| **S** | S19 | **右外眉**，**小 = 抬高** | 100 | 30–170 |
| **W** | S23 | **右内眉**，**大 = 抬高** | 100 | 50–140 |
| **M** | S13 | 下颌（嘴），**小 = 张开** | 135（闭） | 65–135 |

> **眉毛方向定标依据**（参考代码原文）：
> `03 双外眉压低，双内眉抬高` = `G:150 F:130 S:150 W:130`；
> `02 左外眉高、右内眉高` = `G:55 … W:130`
> → **外眉角度小 = 高，内眉角度大 = 高**。
> 板上预设 `惊讶 6 140 23 140 7 30 19 30` 正是「四眉全抬」，与此一致。
>
> **更正早期文档**：S6/S23 不是「眼」，是**内眉**；S7/S19 是**外眉**。
> 本机毛眉奇**没有眼睛机构**，7/6/19/23 四个都是眉毛舵机。
>
> **S8 方向**：`害怕 8 80`、`害羞 8 82` 是缩头（低），
> `歪头好奇 8 100`、`傲娇 8 100` 是仰头（高）→ 大 = 抬头。
>
> **P 方向**：参考代码 `P 大 = 左`。早期「看向左 16 50」写反了，现按 `左 = 130`。

标定：`90° = 1400µs`，每度 `10µs`（`脉宽 = 1400 + (角度-90)×10`）。

## 时序：舵机是先加速后减速的

舵机走**梯形速度曲线**，给的时长必须够走完整个行程，
否则没到位就被下一帧接管，看起来只是轻微抽动而不是真的开合。

参考代码里 `EAR_MS=180` 能成立，是因为耳朵只走 **30°**（110→80）。
嘴巴行程大一倍多，时间必须按比例放大。本脚本按同一速率（≈167°/s）折算：

| 段 | 时长 | 行程 | 说明 |
|---|---|---|---|
| 转向 + 抬头 + 四眉全抬 | `POSE_MS` 700ms | 颈 40° / 眉满行程 | `P:130或50 H:110 G:30 F:140 S:30 W:140` |
| 好奇眉 | `BROW_MS` 350ms | 60~90° | `G:55 F:80 S:145 W:110` |
| 嘴开 / 合 ×6 | `MOUTH_MS` 300ms 每半程 | **50°**（135↔85） | 12 段，与耳朵 30°/180ms 同速率 |
| 补足到 5s | 60ms | — | `HOLD_TOTAL_MS=5000` |
| 回中复位 | 700ms | — | `H:90 P:90 G/F/S/W:100 M:135` |

**回中前总时长正好 5000ms，含复位全程 5.74s**（空跑逐帧核对 + 真机实测一致）。

> 早期版本嘴巴用 `65↔135`（70° 行程）却只给 180ms，**走不到位**。
> 现在改成 50° 行程配 300ms，既走得完，12 段又刚好塞进 5s 预算。

四个时长都可用环境变量覆盖，现场微调不必改文件：

```bash
MOUTH_MS=350 POSE_MS=800 ./curious_look.sh left
```

## 甩耳：抬哪侧手，那侧耳朵甩 4~5 下（2026-12-07 新增）

需求：**左手动 → 左耳动 4~5 下；右手同理右耳。**

| 项 | 值 |
|---|---|
| 左耳 | 帧字母 **E** = 通道 **5**，静止 **110°**，甩出 **130°** |
| 右耳 | 帧字母 **X** = 通道 **24**，静止 **70°**，甩出 **50°** |
| 行程 | **±20°**，与 `servo_web.py` 走路联动（`{5:130,24:90}`/`{5:90,24:50}`）实测幅度一致 |
| 次数 | 每次触发**随机 4 或 5** 下；`EAR_FLAPS=N` 固定，`EAR_FLAPS=0` 关掉甩耳 |
| 触发 | **与转头同一次触发**，沿用已加固的 `LiftDetector`，检测/回差/冷却逻辑一个字没改 |

> ⚠️ **两个坑**：
> 1. 旧注释把 E/X 写成「左右耳(1/21)」——**1/21 是嘴角**，耳朵其实是 **5/24**。
>    帧字母 E=第5个、X=第24个（`CHANNELS='ABCDEFGHIJKLMNOPQRSTUVWX'`），字母是对的、括号里的编号是错的。
> 2. 脚本内 E/X 旧限位写死 `70–110`，**甩不出去**（左耳要到 130、右耳要到 50）。
>    已放宽为 `E="70 130"`、`X="50 110"`；`servo_web.py` 侧本来就是 0–180，不冲突。

**关键实现：耳朵与嘴开合共用同一帧下发。**
嘴本来就要开合 6 次（3840ms），前 4~5 次在**同一帧**里带上耳朵目标，
两只舵机并行运动 → **动作总长不变**，所以 `cooldown` / `rearm_hold` / `LOOK_TOTAL_S`
全都不用重调，也不会重新引入「同一次拉手反复摇头」。
剩下的次数只动嘴；**另一侧耳朵全程保持静止位**；末帧照旧全复位。

```bash
DRY=1 bash curious_look.sh left              # 只打印帧，默认随机 4~5 下
DRY=1 EAR_FLAPS=5 bash curious_look.sh left  # 固定 5 下
DRY=1 EAR_FLAPS=0 bash curious_look.sh right # 只转头不甩耳
```

## 用法

```bash
cd /home/sunrise/doc/4-robot/custom/arm_look

./curious_look.sh left            # 单独执行一次整段（左侧）
DRY=1 ./curious_look.sh right     # 只打印帧，不开串口、不动舵机

./start.sh                        # 正式运行（检测抬手自动触发）
./start.sh --dry-run              # 只检测打印，不动舵机
./start.sh --test-look left       # 单独做一次整段动作
./start.sh --threshold 8          # 更灵敏（旧现场值，已不推荐：无回差会反复摇头）
./start.sh --threshold 25         # 走路摆臂误触发 → 调大阈值
./start.sh --rearm-hold 2.5       # 回位要稳定更久才算放下（更钝更稳）
./start.sh --cooldown 5           # 动作结束后静默更久
./start.sh --hold 2               # 整段做完后额外停留秒数
./start.sh --flip-pan             # 目视发现转反了 → 左右互换
```

`arm_look.py` 只负责**判断方向**（`look_side()`）并调用脚本；
角度与时序**全部在 `curious_look.sh` 一处**，改动作只改那一处，
脚本每次现读，**改完立即生效，不用重启服务**。

## 待机表情 `idle_face.sh`（已不再自动播放，仅手动备用）

**改动（2026-12-06）**：好奇段回中后**不再自动播待机表情**，头就停在回中姿态。
`arm_look.py` 里的 `IdleFace` 子进程接线（启动 / 互斥停 / 限频重启 / atexit 收尾）已整段删除。
`idle_face.sh` 文件保留，想单看那套 **01~09 循环表情**（左上看 / 右下扫 / 回正 / 右上看 /
左下扫 / 朝前抬头 / 低头侧看 / 回正扇耳 / 小幅抬头）时手动跑或点网页按钮。

- 角度与参考代码**逐字一致**（离线测试把 102 个通道目标逐个比对过）。
- 与参考一致，**只发 8 路**（H P E X G F S W），不发嘴巴/嘴角；
  嘴沿用上一段目标（好奇段结束时是闭合）。
- 一轮 28 帧、约 **10.1 s**（`POSE_MS=560 BROW_MS=300 EAR_MS=180 GUARD_MS=20`）。
- **串口互斥**：现在常驻服务不写串口，只有触发好奇段时 `curious_look.sh` 写 `/dev/ttyS1`；
  手动跑 `idle_face.sh` 时先 `sudo systemctl stop arm-look`，避免两边帧交错。

```bash
./idle_face.sh                    # 手动无限循环（服务已不会自动调它）
ROUNDS=1 ./idle_face.sh           # 只跑 1 轮
DRY=1 ROUNDS=1 ./idle_face.sh     # 只打印帧，不开串口、不动舵机
./start.sh --no-idle              # 已废弃的空开关，保留兼容；默认就是回中后静止
```

> 注意：手动跑待机表情时它一直在写串口，**别一边点 8080 网页按钮一边让它跑**，
> 两边帧会交错。要标定时先 `sudo systemctl stop arm-look`。

## 常驻服务（开机自启）

已装成正式 systemd 服务，**不再是临时单元**：

```bash
sudo systemctl status arm-look
sudo systemctl restart arm-look
sudo journalctl -u arm-look -f          # 看日志必须加 sudo，否则读到空
sudo systemctl stop arm-look
```

单元要点：`After/Wants=network-online.target joint-web.service`、
`Restart=always`、`RestartSec=3`、`TimeoutStopSec=15`、`WantedBy=multi-user.target`。

> **为什么改成正式服务**：板子在 18:20 之后重启过一次，
> 日志出现 `-- Boot ... --`，`systemd-run` 临时单元**重启就没了**
> （`joint-web` 是正式服务所以自己回来了）。现已 `enabled`，重启自动恢复。

## 检测逻辑

- **先等手臂自然下垂**才校准：`natural_pose()` 要求 6 个肩关节
  `|roll| < 20°`、`|yaw| < 10°`、`|pitch| < 15°`（2026-12-06 收紧，旧 30° 门槛
  曾被"被扶着微抬"的手臂骗过）；不满足就丢弃样本并每 5s 打印
  `WAIT_NATURAL_POSE`，直到姿势自然再采 2 秒取中位数作基线；
- 某侧肩 pitch/roll 偏离基线 > `--threshold`（默认 **15°**）且持续
  `--sustain`（默认 **0.4s**）→ 触发；
- **回差**：触发 15° / 回位 `--rearm` 8°，中间 7° 死区。手在死区内晃动
  既不会触发也不会重新武装（实测静止噪声左 0.6°/右 2.5°，真拉手 34–67°）；
- **回位要稳定**：偏离连续 `--rearm-hold`（默认 **1.5s**）都低于 rearm
  才打印 `REARMED (hand back, held 1.5s)` 并重新武装，瞬间掠过不算；
- **脏基线自愈**：触发后持续 `--recalib-after`（默认 30s，0=禁用）回不到
  基线 ±rearm 内、且当前姿势已自然下垂 → 打印 `RECALIB` 并自动重新校准，
  不再永久卡死在未武装态（2026-12-06 事故修复）；手已在基线附近时不会误自愈；
- 帧龄 > 1s（数据陈旧）不触发；`--cooldown`（默认 **3s**）从**动作真正结束**
  算起（`notify_done()`），不是从触发时算起 —— 动作本身约 5.6s，
  旧版 2s 冷却被动作吞掉，结束第一帧就再触发；
- 动作执行中不喂检测器；`busy` 在起线程**之前**占位，杜绝竞态重复触发；
- 角度在脚本内由 `LIMITS` 逐通道校验，越界直接报错退出，不发帧。

## 已知局限

- Q1 走路摆臂可能误触发：调大 `--threshold`/`--sustain`，或走路时先停本服务。
- **「始终对着你」的连续追踪做不到**：需要知道人的实时方位，而相机
  GS130W/IMX219 电气层不通（dmesg 无 probe、I2C 扫不到），声源定位已被排除。
  现在是用「哪只手被抬 = 人在那侧」的启发式替代，只在抬手瞬间转一次。
- 没有眼睛机构 → 表情靠四眉 + 颈部 + 下颌。
- 串口 `/dev/ttyS1` 与 `servo-web` 共用：两者同时发帧会交错，
  标定/演示时避免一边点网页一边触发本动作。

## 核验记录

### 真机部署：删掉回中后的待机表情（2026-12-06 20:20）

证据 `tmp/q1_arm_look_noidle_deploy_20261206.json`（板子 `192.168.8.61`，主机名 `oumeng`）：

- 旧版备份 `arm_look.py.bak_noidle_20261206_202005`（12982 B）；新版 10308 B
- **sha256 双端一致** `4104917bd5…62a943`；板上 `python3 -m py_compile` → `COMPILE_OK`
- 板上 `grep IdleFace|idle.|atexit` → `NO_IDLE_WIRING`
- `systemctl restart arm-look` → `active / running`，`NRestarts=0`；
  新进程日志 `ARM_LOOK_START threshold=8.0 sustain=0.25 dry=False`（**已无 `idle=` 字段**）
- `pgrep -af '[i]dle_face.sh'` → `NO_IDLE_PROCESS`；`arm-look / joint-web / servo-web` 三个服务均 active
- 开机自启与崩溃自愈当场核实：`Restart=always`、`UnitFileState=enabled`、
  `ExecStart=/usr/bin/python3 -u …/arm_look.py --threshold 8`

> 回滚：`cp -a arm_look.py.bak_noidle_20261206_202005 arm_look.py && sudo systemctl restart arm-look`

### 离线测试
- `scratch/test_arm_look.py` **63/63 全过**（只读静态断言、方向映射、
  脚本角度/时序契约解析、梯形曲线时长下限、抬手触发/去重/重新武装/陈旧数据、
  脚本调用契约与非零退出/异常处理、走 `main()` 的 argparse 路径）。
- 测试总数**动态计数**，不写死数字。

### 空跑逐帧核对（证据 `tmp/q1_curious_check_20261206.json`）
`DRY=1` 不开串口，左右各跑一遍，逐帧确认：

```
!M,0700,H1600,P1800,...,G0800,F1900,S0800,W1900,M1850   转向左+抬20°+四眉全抬
!M,0350,H1600,P1800,...,G1050,F1300,S1950,W1600,M1850   好奇眉（H/P 不变）
!M,0300,...,M1350 / !M,0300,...,M1850                   嘴 85°开 / 135°闭 ×6
!M,0060,...                                             补足到 5000ms
!M,0700,H1400,P1400,...,G1500,F1500,S1500,W1500,M1850   回中复位
[完成] 总时长约 5740 ms
```

- `H1600` = 110°（抬头 20°）、`P1800` = 130°（左）/ `P1000` = 50°（右）；
- 嘴 `M1350`/`M1850` 交替**正好 6 开 6 合**；
- **`H1600,P1800` 在整段嘴部动作期间保持不变** → 头不回正（增量帧生效）；
- `bash -n` **BASH_OK**，sha256 逐字节 **MATCH**；
- 传错参数 `RC=2` 被拒。

### 真机执行 + 闭环（证据 `tmp/q1_curious_run_20261206.json`、
`tmp/q1_arm_look_persist_20261206.json`、`tmp/q1_arm_look_restart_20261206.json`）
- 单独真跑 `./curious_look.sh left`：帧全部发出，`总时长约 5740 ms，已回中`；
- `arm_look.py` sha256 **MATCH**、板上 `py_compile` **COMPILE_OK**，旧版已备份；
- **服务 active + enabled**（开机自启），`joint-web` active；
- **左右两侧真实抬手闭环均通过，0 报错**：
  ```
  18:28:00 TRIGGER left  dev=12.1 → 18:28:06 LOOK_DONE left  → REARMED
  18:28:07 TRIGGER right dev=10.5 → 18:28:13 LOOK_DONE right → REARMED
  18:28:19 TRIGGER right dev=64.8 → 18:28:24 LOOK_DONE right → REARMED
  ```
  耗时 5~6s，与编排的 5.74s 吻合。

### 已修复的真机 bug
1. `main()` 用了 `a.hold` 但 argparse 缺 `--hold` → 抬手**已触发**却在执行动作时
   `AttributeError` 崩溃（头没动）。已补参数 + 走 `main()` 的回归测试。
2. **`REARMED` 后同侧再抬 → 服务崩溃**：重新武装时只清了 `_above_since`，
   没清 `_above_side`，下一帧同侧仍抬着就走到 `now - None` → `TypeError`。
   真机两次命中（16:50:22、17:36:18，`status=1/FAILURE`）。
   修法：重新武装时同时清 `_above_side`，判断条件加 `_above_since is None` 兜底。
3. **临时单元重启即丢**：板子重启后 `arm-look` 变 `inactive`。已改正式服务 + `enabled`。
4. **嘴巴时长不足**：70° 行程只给 180ms，舵机（梯形曲线）走不到位。
   已改 50° 行程 / 300ms。

### 校准加固
旧版在手臂被牵起时启动会污染基线（实测采到右肩 roll −100.6°、左肩 47.6°），
检测偏差虚高到 20–25°。现由 `natural_pose()` 把关，并有回归测试覆盖。

### 仍待人工
- **目视确认好奇眉的高低关系是否符合预期**（软件已确认发出正确脉宽，
  物理观感需现场看；若某侧眉毛反了，改 `curious_look.sh` 里那一行即可）。
- 现场 listen `--echo` 验证 ASR / 触摸（与本功能无关，属另一条待办）。

### 加固：脏基线自愈 + 校准门槛收紧（2026-12-06 21:43）

**事故**：20:20 重启后手臂被牵 6 分钟，20:26:16 采到脏基线
（左肩 pitch 22.2°/roll 27.9°，骗过旧 30° 门槛）；20:26:24 触发一次后，
真垂下的手臂相对脏基线偏离 21.6° 永远 >rearm 8°，**卡死在未武装态**，
之后所有抬手被忽略，只能人工重启（21:36 重启恢复）。

**加固**（`arm_look.py`，12146 B，sha256 `02f7990d…74bd4` 双端一致）：
1. `natural_pose()` 门槛收紧：roll 30→20、pitch 30→15、yaw 15→10
   （实测真下垂 roll≈13°/pitch≈1°，事故脏姿势 roll 27.9° 被拒）；
2. 触发后持续 `--recalib-after`（默认 30s）回不到基线附近且姿势自然下垂
   → `RECALIB` 自动重校准；手臂仍被举着（姿势不自然）则绝不重校准。

**验证**：
- 离线回归全过（`scratch/test_arm_look_hardening.py`，早期 23 项 + 现版 12 项）：
  事故复现→卡死→30s 自愈→再抬可触发；举着不重校准；原有触发/去重/重新武装/
  同侧再抬不崩溃/陈旧帧不触发/冷却不连发均不回归；
- 板上 `py_compile` COMPILE_OK；旧版备份
  `arm_look.py.bak_hardening_20261206_214256`（10308 B）；
- 21:43:00 重启 → 21:43:03 CALIBRATED，基线干净
  （左 roll 13.4°/pitch 0.6°，右 roll −12.3°/pitch 0.8°），active、NRestarts=0。
- 21:46 复核重部署：sha256 双端 MATCH、`py_compile` COMPILE_OK，重启后
  21:46:35 CALIBRATED 基线干净（左 roll 13.8°/pitch 0.2°，右 roll −12.3°/pitch 0.9°），
  active、NRestarts=0；备份 `arm_look.py.bak_hardening_20261206_214629`。

> 回滚：`cp -a arm_look.py.bak_hardening_20261206_214256 arm_look.py && sudo systemctl restart arm-look`

### 加固：消除"同一次拉手反复摇头"（2026-12-06 22:35）

**现象**：拉一次手，毛眉奇有时一直左右摇头；轻轻碰一下手就开始摇。

**诊断**（`scratch/q1_shake_diag.py`）：服务无崩溃、`NRestarts=0`、无 Traceback，
舵机/串口/传感器都正常 —— 是**重复触发链**。日志实锤：

```
21:43:30 TRIGGER right dev=11.8 → :36 LOOK_DONE + REARMED → :37 TRIGGER right dev=11.9
21:45:19 TRIGGER left  dev=34.0 → 21:45:26 TRIGGER right dev=9.9   ← 方向翻转＝摇头
22:01:12 TRIGGER right dev=34   → :18 LOOK_DONE → :24 REARMED → :25 TRIGGER 12.5
```

**静止噪声实测**（`scratch/q1_rest_noise.py`，PC 直连 8082，10Hz×20s）：
左 dev max 0.6°、右 dev 中位 2.1°/max 2.5° → **排除传感器噪声**。

**三个缺口**：
1. **无回差**：现场 `--threshold 8` 与 `--rearm` 默认 8 相同，手在 8° 附近
   抖一下就"触发→回位→再触发"；
2. **冷却被动作吞掉**：`cooldown=2s` 从触发时算，而动作本身约 5.6s，
   动作一结束冷却早过了；
3. **结束第一帧即判定**：动作期间不喂帧，结束立刻用当前姿势判定 → 马上再触发。

**修法**（`arm_look.py`，14894 B / 336 行，
sha256 `6610207df82ef4e4b49a5f6d82bc32c2017f651286d12151922cf6be65340c91`）：
1. 触发阈值 8→**15°**（真拉手 34–67°，误触多在 9–17°），`sustain` 0.25→**0.4s**；
2. `rearm` 保持 8° → 形成 **7° 回差死区**（静止噪声仅 2.5°，余量充足）；
3. 新增 `--rearm-hold`（默认 **1.5s**）：回位须**连续稳定**才 `REARMED`；
4. `--cooldown` 2→**3s**，且改从 `notify_done()`（动作真正结束）算起；
5. `busy` 在起线程**之前**占位，杜绝"线程还没 set 就又喂一帧"的竞态；
6. `RECALIB` 增加 `_back_since is None` 守卫：手已回到基线附近时只是还没
   稳定够 1.5s，基线是好的，不能抢在 `REARMED` 前把它丢掉。

**验证**：离线回归 **22/22 ALL PASS**（`scratch/test_arm_look_hardening.py`）
= 原加固 12 项（T1–T9、T7a–d）+ 新稳定性 10 项：

| 用例 | 覆盖 |
| --- | --- |
| S1 | 轻微碰手 dev 9°/14° 不触发（旧 threshold 8 必误触） |
| S2 | 触发后在死区 9°↔14° 反复晃 10s → 不武装、不再触发 |
| S3 | 动作结束→刚回位就再抬：静默期内不触发 |
| S4 | 静默期过后再抬 → 正常触发第二次（没被钝死） |
| S5 | 松手回摆过冲 dev 12° 掠过 0.4s → 不摇头 |
| S6 | 未回位就换另一侧（left34°→right）→ 不摇头 |
| S7 | 静止噪声（左 0.6°/右 2.5°）60s 不触发 |
| S8a/b | 真拉手 34° / 大幅 67° 仍灵敏触发 |
| S9 | 回位不足 1.5s 就又抬回去 → 不算放下 |

S3–S6/S9 用**真实主循环语义**模拟（busy 期间不喂帧、动作 5.6s 后 `notify_done`）。
本机 `py_compile` COMPILE_OK。

**部署完成（2026-12-07 00:13）**：板子恢复在线后已部署并核验
（证据 `tmp/q1_arm_look_stability_deploy_20261206.json`）：
- 旧版备份 `arm_look.py.bak_stability_20261207_001158`（12146 B）；
- sha256 双端一致 `6610207d…340c91`，板上 `py_compile` COMPILE_OK；
- drop-in `/etc/systemd/system/arm-look.service.d/10-stability.conf`
  已去掉 ExecStart 里的 `--threshold 8`（否则代码新默认 15 不生效）；
- 启动日志 `ARM_LOOK_START threshold=15.0 sustain=0.40 rearm=8.0 rearm_hold=1.5 cooldown=3.0`，
  随后 CALIBRATED 基线干净（左 roll 13.4°/pitch 0.4°，右 roll −13.4°/pitch 0.4°），
  active、NRestarts=0（独立二次复核一致）；
- 部署脚本：会话 scratch `q1_deploy_stability.py`（自然下垂门槛→备份→上传→
  sha256→py_compile→drop-in→restart→核验，任一步失败即中止并打印回滚）；
- 插曲：板上 sshd 被 127.0.0.1 的反复失败认证占满 MaxStartups，重试后恢复；
  重启前旧版仍在 dev 9.4/11.0 重复触发（00:09–00:10 日志，摇头实锤）。

部署流程（脚本自动执行）：① 校验手臂自然下垂（不满足等待/退出，不写任何东西）→
② 备份 + 上传 + sha256 双端比对 + 板上 `py_compile` → ③ drop-in 去掉
`--threshold 8` → ④ `daemon-reload` + restart + 核验启动日志，失败即中止并打印回滚。

期望启动日志：
`ARM_LOOK_START threshold=15.0 sustain=0.40 rearm=8.0 rearm_hold=1.5 cooldown=3.0`

> 回滚（部署后）：`cp -a arm_look.py.bak_stability_20261207_001158 arm_look.py`
> `&& sudo rm -f /etc/systemd/system/arm-look.service.d/10-stability.conf`
> `&& sudo systemctl daemon-reload && sudo systemctl restart arm-look`

**独立复核（2026-12-07 00:15，本会话）**：
- 板上 `arm_look.py` sha256 `6610207d…340c91` 与本机一致；特征串计数
  `rearm_hold`×10、`notify_done`×3、`_back_since`×11，确认跑的是稳定性版；
- `systemctl cat` 确认 drop-in 生效：原单元仍写 `--threshold 8`，
  但 `10-stability.conf` 用 `ExecStart=` 清空后重设，实际命令已无 `--threshold`；
- **静止期实测**（`scratch/q1_rest_watch.py`，40s / 97 采样，相对 00:13:18 基线）：
  dev max 左 **0.89°** / 右 **1.64°**，远低于 rearm 8° 与 threshold 15°；
  重启以来 journal **零 TRIGGER / 零 RECALIB / 零 Traceback**，active、NRestarts=0。

> ⚠️ 回滚陷阱：板上还有个 `arm_look.py.bak_stability_20261207_001314`（14894 B），
> 那是**并发部署后**才做的备份，内容已是**新版**（`rearm_hold`×10），
> **不能用它回滚**。回滚只认 `bak_stability_20261207_001158`（12146 B，
> `rearm_hold`×0）或等价的 `bak_hardening_20261206_214629`。

待真机确认（需人手操作，无法代做）：轻碰手不触发 / 正常拉手只转一次 /
松手回摆不再左右摇头。

### 甩耳功能核验（2026-12-07 00:45 离线 / 00:47 已部署）

**DRY 逐帧自检 24/24 PASS**（`scratch/test_ear_flap.py`）。
新脚本传到板上 **`/tmp`** 跑 `DRY=1`，**不覆盖线上文件、不开串口、不动舵机**；
同时跑线上旧脚本取时长基线做对比。帧字段形如 `E1800`，解析需去掉字母前缀。

| 用例 | 结果 |
|---|---|
| T2/T12 左耳甩出 130° 恰 5 次 / 右耳 50° 恰 4 次 | PASS |
| T4/T13 **另一侧耳朵全程不动**（右恒 70° / 左恒 110°） | PASS |
| T5/T14 耳朵只在静止位↔甩出位两个值之间 | PASS |
| T6/T15 头一直保持朝向（左转130°/右转50°），没被耳朵帧带回正 | PASS |
| T7 嘴仍开合 **6** 次 | PASS |
| **T8/T16 总时长 5740ms，与线上旧版完全一致** | PASS |
| T9 末帧全复位 H90 P90 E110 X70 M135 | PASS |
| T10 每个耳朵甩出帧 M 都=85°（证实同帧、不额外占时间） | PASS |
| T18/T19 默认跑 24 次，次数只出现 4/5 且两者都出现（`{5:14, 4:10}`） | PASS |
| T20/T21/T22 `EAR_FLAPS=0` 不动耳 / `=7` 退 2 / 非法方向退 2 | PASS |
| T23 正常路径零 ERROR（限位校验未被绕过） | PASS |

**防重复触发回归 22/22 ALL PASS**（`scratch/test_arm_look_hardening.py`），
`arm_look.py` `py_compile` COMPILE_OK —— 本次只改动作脚本与 docstring，
`LiftDetector` 零改动，所以「轻碰不触发 / 一次拉手只转一次 / 松手回摆不摇头」全部保持。

**已部署（2026-12-07 00:46:47）**：`curious_look.sh` + `arm_look.py`（docstring）。
不动 systemd 参数、无新增 drop-in，`10-stability.conf` 原样生效。

| 项 | 值 |
|---|---|
| 备份 | `curious_look.sh.bak_ear_20261207_004647`、`arm_look.py.bak_ear_20261207_004647` |
| 旧 `curious_look.sh` sha | `715725e0b9bfb7aca9a919f1bb343c8b7dd188f7de40597c0af583bac6bd84e7` |
| 新 `curious_look.sh` sha | `dad2377533b7358b332a1ee31c0c3b7e5f4f9dc45212113fb7340a10ff5d20f0` |
| 新 `arm_look.py` sha | `22aaff042c47c8dbb8463285c771f72b73c291b35f48725ee1259877b064b338` |
| 校验 | sha256 双端 **MATCH**、`bash -n` OK、`py_compile` OK |
| 线上 DRY | 左 `E1800`(130°)×5、右 `X1000`(50°)×4 ✓ |
| 参数未变 | `threshold=15.0 sustain=0.40 rearm=8.0 rearm_hold=1.5 cooldown=3.0` |

**真机已成功执行一次**（00:48:01，新版上线后）：
`TRIGGER left dev=23.9` → 6s 后 `LOOK_DONE left` → `REARMED (hand back, held 1.5s)`，
**只触发一次**，重启以来 `Traceback / LOOK_REJECT / LOOK_FAIL` 计数 **0**。

**回滚**（不涉及 systemd）：
```bash
cd /home/sunrise/doc/4-robot/custom/arm_look
cp -a curious_look.sh.bak_ear_20261207_004647 curious_look.sh
cp -a arm_look.py.bak_ear_20261207_004647 arm_look.py
echo 'sunrdk!' | sudo -S systemctl restart arm-look
```

> ⚠️ **外部并发停服务（不是本功能的 bug）**：`arm-look` 在 **00:39:15** 和 **00:51:09**
> 两次被外部 `systemctl stop`（journal 为 `Deactivated successfully`，
> `NRestarts=0`、零 Traceback → 不是崩溃）。疑为并行会话做视觉时
> `pkill python3` / 抢 `/dev/ttyS1` 连带停掉。00:53:48 已重新拉起，
> 基线干净（左 roll 12.9 / 右 −13.5）。**若发现转头/甩耳没反应，先查
> `systemctl is-active arm-look`，别先怀疑阀值。**

**待真机人工确认**（需人眼，无法代做）：抬左手时左耳是否真的看得见地甩 4~5 下、
右手同理右耳，且转头/眉毛/嘴的表现与之前一致。
（串口无位置回读，只能证明帧已下发且脚本 rc=0，看不到耳朵实际摆幅。）

---

# 第一阶段：抬手转头防误触发（2026-12-13）

目标：人牵起左手 → 毛眉奇向左看一次；右臂之后无论怎么摆都不再转向右边或再转一次；
松手后再牵才允许下一轮。**Q1 原生牵手随行、行走、App 与遥控器保持原样**，本阶段
只改「毛眉奇联动的触发判断」，`curious_look.sh` 的时序、角度、通道一律未动。

## 两层判断

| 层 | 做什么 | 代码 |
|---|---|---|
| 第一层 | 已知误触发过滤：只累计新鲜且不同的帧；说话/已知自主动作期间屏蔽 | `guard.FrameGate` / `SpeechGate` / `ActionGate` |
| 第二层 | 外力牵手证据与角度候选分开；严格模式只认证据 | `guard.HandHoldTracker` + `mode='strict'` |

## 两种模式

- **strict（默认）**：必须同时满足「同侧肩角候选（>15° 持续 0.4s）」和「新鲜、连续、
  能区分左右的外力牵手证据」才触发一次。没有证据一律静默，日志写 `STRICT_SKIP` 原因。
  已锁定后不换边、不重复；短暂掉线/牵引减小**不算**松手；确认该侧稳定回位 1.5s + 冷却
  3s 后才接受下一轮。
- **compat（`--compat-angle`）**：只靠角度 + 屏蔽，保留 d9cf039 的旧算法（两侧最大偏差
  决定候选与解锁）。**仍可能被摆臂/自主动作误触发**，只用于回归对照或临时回退，
  不会自动降级到它。

## 帧闸门：什么情况才算「连续」

- `frames` 与上一帧相同 → 丢弃（关节没真的更新，不推进校准/触发/松手计时）；
- `frames` 回退 → 视为关节服务重连，中断计时；
- 帧龄 `age_s > 1.0s`、两次放行间隔 `>0.6s`、关键关节缺失或 NaN/inf → 中断计时；
- 允许正常轮询跳号（只要严格递增）；恢复后**重新积累**，断流那段时间不算数。

## 说话屏蔽（mouth_talk `/status`）

后台线程按 0.25s 轮询，**超时 0.3s**（比关节轮询短，拖慢不了主循环）。

- 说话开始 → 立即清两侧候选；讲话期间不积累；
- 说完 → 置「等回位」：手还举着就一直不触发，直到该侧稳定回位 1.5s；
- 状态接口超时 / `enabled=false` / 无有效样本 → 记为未知，**默认阻断**（`--allow-unknown-speech` 可放开，不推荐）；
- `tts_samples` 小于 `--speech-min-samples`（默认 1，即 `0` 也算）→ 记未知
  （`no_tts_samples`）：服务刚启动、样本数为 0 时**不能**当成安静；
  服务重启回落（样本数变少）单独计 `restarts`。

## 自主动作屏蔽

`ActionGate` 提供 `start/running/end/ack` 四个入口，已知编号 3001（招手）、
3004（挥手）、3012–3014（说话动作）。`ack`（请求回执）**不会**解除屏蔽。
动作结束后同样要求「动作期间抬起过的那一侧」稳定回位才解除。

> 动作发起端不在本仓库。现场若拿不到动作事件，就只保留接口——严格模式本来就
> 不认角度，所以不会因此误触发；兼容模式则会（见下方残余风险）。

## 外力牵手证据（`--hold-file`，只读桥）

```bash
python3 arm_look.py --hold-file /tmp/hold.jsonl
```

文件按行追加（**本程序只读，绝不写**）：

```text
left                                            # 此刻牵的是左手（纯文本只能用到达时间）
{"side":"right","seq":42,"t":1765000000.123}  # 带序号 + 来源时间（推荐）
{"event":"release","side":"left","seq":43}    # 明确的松手
{"side":"left","holding":false,"seq":44}      # 同上
{"side":"left","valid":false,"seq":45}        # 显式失效 = 未知（不是松手）
release left                                    # 纯文本松手，两侧用 release
```

规则（都是本次复验修正的重点）：

- **首次打开先跳到文件末尾**：文件里已有的行是历史/积压，不算新证据；
  文件被截断或重建同样重新跳到末尾，并清空序号（`tracker.reset_source()`）；
- 带 `t`（来源端墙钟秒）的行按**来源时间**判新旧：比本地老超过 `--hold-max-age`
  → stale；比本地超前超过 `--hold-clock-skew`（默认 1s）→ 丢弃。超前但落在容差内的
  样本按**到达时间**记，不会因为负帧龄延长有效期。不带 `t` 的行只能用到达时间，
  只能排除积压、排除不了旧数据，所以正式信号源应当带 `t` 或 `seq`；
- **时间和序号都验新**：序号必须严格递增，同一侧的来源时间必须前进；同一采样时刻
  连写 `seq=1,2,3` 不能凑成"持续牵手"（按侧分别记时间，左右各一条是合法的）；
- **本地时刻与来源墙钟分开校验**：松手可以只带 `seq`（不带 `t`），不会被
  「Unix 秒 vs 单调秒」误判成乱序——之前合法松手被拒就是这个原因；
- **`holding` / `valid` 必须是 JSON 布尔**：`0`、`"false"`、`null` 都是坏行
  （计 `bad` 跳过），**绝不默认成「已牵手」**；
- **失效优先于松手**：`valid:false` 与 `holding:false` 同时出现时按失效处理，不解锁；
- **侧别写错不放大**：`{"event":"release","side":"center"}` 只是坏行，
  不会退化成「两侧都松手」（不写 `side` 的纯文本 `release` 才是两侧）；
- 窗口 0.8s 内同侧样本 ≥ 3 个才算「持续牵手」，**只收到一帧不算**；
- 双侧同时有样本 → 不明，不触发；
- **三态**：牵住 / 已松开 / 未知。`--hold-grace`（1.5s）内短暂丢样本仍算牵住，
  超过就只是**未知**；未知期间不解锁、不补播，只有明确的松手事件才能解锁；
- **`valid:false` 是失效不是松手**：立即撤销该侧确认（样本清空、记 `hold_invalid`），
  该侧变**未知**，锁定状态保持不变。`holding:false` / `release` / `letgo` 才是松手，
  松手会清掉该侧旧样本——松手前后不得拼计数，该侧从 0 重新数；
- 事件名不是字符串、`side` 不是 `left`/`right`、未知事件名：计 `bad` 并跳过该行，
  不中断读取，也**绝不**被推断成牵手或松手；后续合法记录照常生效；
- **落盘三分**：`t_mono` = 到达时刻、`t_sample` = 判定取样时刻（到达 − 样本年龄，
  新鲜度按它算）、`t_src` = 来源端墙钟。延迟到达的样本**不会因为来晚了就
  多活 0.5s**（之前回放提前用它就是这个错误）；
- 时钟约定：来源端与板端同机或做过对时；进程重启时若正牵着，来源端必须重新追加
  带新 `t` 的样本，否则记未知（未知不会解锁，不会误转头）。

没有这个桥（或现场没接上）时，严格模式**永远不触发**，启动日志会明确打印：
`STRICT_SILENT 无外力牵手证据源`。

## 命令

```bash
# 离线回归（95 项：14 项旧用例 + 17 组第一阶段验收 + 20 项复验修正
# + 2 项主程序派发 + 14 项第三轮复验 + 11 项文件边界 + 17 项第四轮补充）
python3 -m pytest -q tests

# 只检测不动舵机；严格模式下同时打印兼容判定对照（COMPARE）
python3 arm_look/arm_look.py --dry-run --record /tmp/arm_look_dry.jsonl

# 板端只读采集（不启动/停止服务、不写串口、不下发动作）
python3 arm_look/collect.py --out /tmp/run_20261213.jsonl --duration 120 \
    --hold-file /tmp/hold.jsonl --scene left_hold --expect left
# 采集时可在终端输入：scene / expect / hold / release / note / q
# 想同时看 Q1 自己的动作状态（只记录、不接入屏蔽）：
#     --ros-get-mc-action --mc-poll 1.0

# 离线回放评分（无 ROS、无板子；参数默认取记录里的 meta 配置）
python3 arm_look/replay.py /tmp/run_20261213.jsonl --mode both
python3 arm_look/replay.py /tmp/run_20261213.jsonl --mode strict --show
python3 arm_look/replay.py /tmp/run_20261213.jsonl --threshold 20   # 显式覆盖
# 评分口径：有 hold_mark 才按牵手区间；否则只看 marker 的 scene/expect
# （expect none 场景里的任何触发都算误触发）。证据源原始事件只作诊断，
# 两者都没有时报告标 "未评分"。
# 检测/派发/抑制/执行四层分开：报告里的 dispatch 段给出 detected / dispatched /
# suppressed / action_ok / action_failed；纯采集文件（没有 dispatch 记录）
# 标 dispatch.unknown=true——检测命中不等于动作真的跑了，也不补播。

# 复验清单的场景复现（可对任意版本跑，用于修正前后对照）
python3 arm_look/repro_compare.py --pkg <含 arm_look/ 的旧版本目录>
python3 arm_look/repro_round3.py --pkg <含 arm_look/ 的旧版本目录>
```

## 残余风险与未验证项（如实说明）

- **外力牵手识别尚未在真机验证**：本阶段的证据桥是通用接口，现场需要把真实
  牵手信号接进 `--hold-file` 才能启用严格模式。在此之前严格模式只验证了
  「屏蔽 + 帧闸门 + 不误触发」，没有验证「该触发时能触发」。
- 复验修正后，**未知不再等于松手**：信号断供时严格模式会一直锁住（不误转头，
  代价是必须有人明确松手才能进入下一轮）。这是有意的取舍，不要用「信号消失」当松手。
- 兼容模式在「无动作来源的自主挥手」场景下**会误触发**（离线用例已复现 1 次），
  所以禁止自动降级；要回退请人工加 `--compat-angle` 并知晓风险。
- `collect.py --ros-get-mc-action` 只读轮询 `/aimdk_5Fmsgs/srv/GetMcAction`
  （`req.request = CommonRequest()`），字段来自板端已跑通的 `q1_face_bridge.py`，
  但**本轮未在真机上跑过**，取不到就记 `available=false`，不做猜测。
- 采集工具的人工标记只用于事后评分，不参与识别；回放也**不读**判定结果字段
  （`hold.confirmed` / `decision`），只认 `kind=hold` / `hold_release` / `hold_invalid`
  原始事件。两条写入路径都存「到达时间 `t_mono`」+「来源时间 `t_src`」：回放按到达
  顺序喂入、用来源时间验新，晚到的证据不会被提前使用。
- 回放会从记录的 `kind=meta` 还原模式、语音开关、阈值和牵手参数；旧记录缺字段时
  按内置默认补齐并在报告里打印 `[warn]`，结论只能当参考。
- 不记录语音内容与连接凭据。

## 回退

本阶段不碰 systemd、不自动部署。要回到纯角度判定：

```bash
python3 arm_look.py --compat-angle          # 本次生效，不变更任何文件
```

要完全回到 d9cf039 行为，恢复上一版 `arm_look.py` 后重启 `arm-look` 即可：

```bash
cd /home/sunrise/doc/4-robot/custom/arm_look
cp -a arm_look.py.bak_ear_20261207_004647 arm_look.py   # 备份仍在
sudo systemctl restart arm-look
```