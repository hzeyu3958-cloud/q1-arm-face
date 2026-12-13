# q1_mouth_talk —— 毛眉奇说话时嘴巴循环开合

**目标**：只要毛眉奇在说话（**包括他自己跟用户对话**，不只是我们主动发的 TTS），
嘴巴就循环「张开 ↔ 闭合」；说完立刻闭上停住。

## 一、为什么不用现成办法（实测结论，别重复踩）

| 试过的办法 | 结果 |
|---|---|
| 订阅 `/interaction/tts_status`（官方 `TtsStatus`） | ❌ `ImportError`：装的 `q1-sdk-v1.1.8.0` **没有这个消息定义**（同缺 `PlayStateChange`/`AgentShowText`/`GreetingState` 等，SDK 比机器人固件旧） |
| 读 ALSA `/proc/asound/.../status` | ❌ 说话全程 `closed`。**语音不在 X5 上播**，X5 只是 ROS2 参与者 |
| 用现有 36 个消息里找替代（`CommonState`/`NeckLightState`…） | ❌ 语义不符，没有能代表"正在说话"的 |
| 麦克风能量判断 | ❌ 会把**用户说话**误判成机器人说话，嘴乱动 |

**能用的事实**：`/interaction/tts_status` 话题**存在且有数据**，发布者 `aimrt_agent_node`
（跑在机器人主控上），QoS = `BEST_EFFORT` + `TRANSIENT_LOCAL`。
缺的只是**消息定义**，不是数据。

## 二、解决办法：自建消息 overlay + raw 订阅

1. 在板上建一个**只含 `TtsStatus` 一个消息**的独立包 `~/tts_msgs_ws`
   （**原 SDK 一个字没改**，不 source 它就完全回到原状）。
2. 用 `create_subscription(..., raw=True)` 收**原始 CDR 字节**——
   DDS 类型匹配只看类型名，所以这样能匹配上发布者（实测订阅数 4→6，出现我们的节点）。
3. 按实测布局从字节里解出 `state`：**2 = 开始播报，4 = 播报结束**（见 §八）。
4. `--active` 驱动通道 13 做开合循环，说完闭嘴。

> ⚠️ 占位定义必须是 **`uint8[256] blob`**。早先用 `uint8 placeholder` 时
> FastRTPS 报 `Change payload size of '84' bytes is larger than the history
> payload size of '11' bytes` 并**丢掉全部数据**。改大后样本自动流入，
> 不需要专门配合采样。

## 三、嘴部通道（沿用现有约定）

| 项 | 值 | 出处 |
|---|---|---|
| 通道 | **13 = 嘴巴开合** | `servo_web.py` NAMES |
| 闭嘴 | **135°** | `REST[13]=135`、`curious_look.sh` |
| 张嘴 | **85°** | `curious_look.sh` |
| 单程 | **220 ms**（每句首帧 160 ms） | 原照抄 `MOUTH_MS=300`，600ms 一轮跟不上语速，见 §八 |
| 软限位 | 40–135 | `LIMITS[13]=(40,135)`，代码内再钳一次 |
| 下发 | `POST 127.0.0.1:8080/api/servo {id,angle,duration}` | 与表情/好奇段同一条链 |

## 四、用法

```bash
cd ~/doc/4-robot/custom/mouth_talk

# 1) 只记录，不动嘴（默认，安全）
bash start.sh

# 2) 物理自检：开合 4 次后闭嘴（会动舵机！）
bash start.sh --demo 4 --active

# 3) 正式启用（服务里用的就是这条）
bash start.sh --active --states 2,3 --grace 0.4 --watchdog 25 \
              --step 220 --first-ms 160 --brows

# 4) 嘴动太快/太慢就调 --step（毫秒单程）；觉得机械感重就加大到 260~300
bash start.sh --active --step 260

# 5) 不依赖 ROS 的兜底：只认 HTTP /mouth 外部驱动
bash start.sh --no-ros --active
```

HTTP（默认 **8083**，避开 8080 servo-web / 8081 walk / 8082 joint-web）：

```bash
curl -s http://127.0.0.1:8083/status          # 状态 + 最近样本 + 延迟指标（见 §八）
curl -X POST http://127.0.0.1:8083/mouth -d '{"on":true}'   # 外部(A方案/表情脚本)直接驱动
curl -X POST http://127.0.0.1:8083/mouth -d '{"on":false}'
curl -X POST http://127.0.0.1:8083/brows -d '{"on":true}'   # 开/关眉毛情绪（见 §九）
curl -X POST http://127.0.0.1:8083/brow  -d '{"id":3}'      # 单独预览第 3 个眉毛动作
```

让路机制：`--busy-file /tmp/curious_busy`，该文件存在时**不抢嘴也不动眉**
（好奇段 `curious_look.sh` 自己会动通道 13 与四眉，避免两处对打）。
即使没有 busy 文件，也会扫 `/proc` 检测好奇段脚本，见 §九。

## 五、稳定性设计

- **异常/退出必闭嘴**：`atexit` + `finally` + SIGTERM 处理三重保证；
  SIGTERM 里先闭嘴、等 0.45s 再 `os._exit(0)`（用 `sys.exit()` 会因 rclpy
  spin 线程仍在跑而 `terminate called without an active exception`，实测过）。
- **看门狗**：`--watchdog 25`，25s 没有说话信号强制闭嘴（防结束信号丢包）。
- **句间防抖**：`--grace 0.4`，结束信号后 0.4s 才闭嘴，避免一句话内部抽动。
- **舵机报错不卡死**：HTTP 超时 0.8s、失败重连一次，动画线程常驻不退出。
- **限位钳位**：任何路径过来的角度都钳进 40–135。
- **服务级自愈**：`Restart=always` / `RestartSec=3` / `TimeoutStopSec=10`。
- **零侵入**：不改 `servo_web.py`、`arm_look.py`、原 SDK；overlay 只在本脚本里 source。

## 六、安装 / 回滚

```bash
# 安装服务（默认 learn 模式，不动嘴）
sudo cp mouth-talk.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now mouth-talk
tail -f ~/mouth_talk.log

# 关掉
sudo systemctl disable --now mouth-talk

# 彻底回滚（连 overlay 一起不要）
sudo systemctl disable --now mouth-talk
rm -rf ~/tts_msgs_ws          # 原 SDK 从未被修改，删掉即恢复
```

## 七、当前状态

- [x] 消息 overlay 编译通过、`import TtsStatus` 成功
- [x] raw 订阅**匹配成功**，真实样本自动流入（72/76/84/96 字节全部解析正确）
- [x] **字段已确认**：同一请求 ID 先 `state=2`，约 3.5~4.5s 后 `state=4`
- [x] 真机验证过：`state=2 → SPEAKING=True`、`state=4 → MOUTH_STOP`，
      大模型对话连续 4 句 cycles 递增（说明 LLM 对话确实触发嘴形）
- [x] **「对话时不动嘴/延迟高」已定位并修好**（见 §八），离线仿真 7 项全过
- [x] **说话时随机平和眉毛情绪**已实现（见 §九），离线仿真 **34/34 PASS**
- [x] **已上板并真机核验 13/13 PASS**（2026-12-07 08:46，见 §九「真机实测」）：
      `MOUTH_FIRST lag=5~17ms`、6s 说话 cycles≈30 / 挑眉 2~3 次、`BROW_RESET` 正常、
      `brow_errors=0`、`servo_errors=0`、`NRestarts=0`
- [x] 上板过程中发现并修掉**中断收尾不复位**缺陷（见 §九「实测发现并修复的缺陷」）
- [ ] **待你现场跟 Q1 对话**做最终观感确认（眉毛自然度、与好奇段是否打架）

## 八、「对话时不动嘴 / 延迟高」的定位与修复

### 先排除硬件
实测单次 `POST /api/servo` 耗时 **8~86 ms**，串口帧 `!M,300,M1350`（85°）/
`M1850`（135°）。下发链路本身不慢，问题在动画逻辑。

### 四个真实原因
| # | 原因 | 后果 | 修法 |
|---|---|---|---|
| 1 | **句间竞态**：旧版每句起一个线程，`if self._thread.is_alive(): return`。上一句收尾线程还在发闭嘴指令时，下一句 `state=2` 被直接丢弃，而 `_speaking` 已置 True | **整句话嘴都不动**（对话一句接一句，经常中招） | 改**常驻单线程**，只读标志，不再起/停线程 |
| 2 | 信号要等 `control_loop` 0.1s 轮询 + 动画线程 0.05s 轮询才落地 | 最坏 150ms 才开口 | `request(True)` **立即置位**；空闲轮询降到 20ms |
| 3 | 开合周期 300+300=**600ms** | 跟不上语速，看着像"延迟" | `--step 220`（440ms 一轮），每句**首帧 160ms** |
| 4 | 每次 POST 新建 TCP 连接 | 8~86ms 抖动 | `http.client` **持久连接**，失败重连一次 |

另外 `--busy-file` 让行以前是**静默**的：好奇段占用通道 13 时嘴完全不动却无日志。
现在会打 `MOUTH_YIELD` / `MOUTH_RESUME`，一眼能看出是不是被让行挡住。

### 离线仿真结果（不碰真机，`_send` 换成记录器）
| 场景 | 结果 |
|---|---|
| 单句 1.2s | 4 次开合，收尾角度 135（闭嘴） |
| **连续 6 句、句间只停 0.05s** | 每句开口次数 `[1,1,1,1,1,1]` —— 旧版会漏，现在全过 |
| 句间停 0.5s（超过 grace） | 每句都动，各自停顿闭嘴 |
| 起始延迟 ×10 | **9~11 ms**（最大 11ms） |
| 舵机服务报错后恢复 | 线程不退出，恢复后继续动，收尾仍闭嘴 |
| busy 让行 → 解除 | 让行期间 0 条指令，解除后恢复 |
| learn 模式 | 0 条指令（绝不动舵机） |

### 上板后怎么核验（真机）
```bash
sudo systemctl restart mouth-talk
tail -f ~/mouth_talk.log
# 说一句话，应看到：
#   TTS state=2 …            ← 收到开始
#   SPEAKING=True (signal)
#   MOUTH_FIRST lag=12ms servo=9ms   ← 真实起始延迟，应 <100ms
#   TTS state=4 …
#   MOUTH_STOP cycles=N
curl -s http://127.0.0.1:8083/status
# 看 last_start_lag_ms / servo_ms_avg / servo_ms_max / busy_yields / servo_errors
```

判读：
- `lag` 小但**人耳觉得嘴比声音晚** → 是 `state=2` 发得比实际发声晚（厂商侧），
  我们已无优化空间；反过来若嘴比声音**早**，用 `--start-delay 0.3` 往后挪。
- `servo_ms_max` 很大 / 频繁 `SERVO_SLOW` → 舵机服务被别的节点占用（如
  `face_center` 50ms 一步发头部指令），需要仲裁而不是改嘴形。
- `busy_yields` 增长 → 被好奇段让行挡住，见 §四 的 `--busy-file`。

### TtsStatus 实测字节布局（无 schema 解析依据）
前 4 字节封装头 `00 01 00 00`（小端），其后 body 偏移：

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u32 | 恒 1 |
| 4 / 8 | u32 | 恒 0 |
| 12 | u32 | 字符串长度 `n`（含结尾 NUL） |
| 16 … 16+n-1 | char[] | 请求 ID，如 `interaction_slave_nlg__xxxx`（大模型对话）/ `item_0_event_*` |
| **16+n** | **uint8** | **state：2=开始播报，4=结束** |

> `state` 偏移**必须按 n 算**，不能写死 63 —— ID 变长，消息有 72/76/84/96 字节多种。
> 文本字段是请求 ID、**恒非空**，所以"文本非空即在说话"的启发式已被证伪（会让嘴一直动）。

## 九、说话时的眉毛情绪（5 个随机动作，只做平和表情）

**目标**：说话期间随机插入眉毛小动作，让毛眉奇看起来「有情感」，
但**绝不出现愤怒/凶相**。不说话时四眉保持中性 100，一个帧都不发。

### 通道与方向（沿用 `servo_web.py`）
| 通道 | 名称 | 方向 | 软限位 | 中性 |
|---|---|---|---|---|
| 7 | 左眉外侧 | **小 = 抬高** | 30–170 | 100 |
| 6 | 左眉内侧 | **大 = 抬高** | 50–140 | 100 |
| 19 | 右眉外侧 | 小 = 抬高 | 30–170 | 100 |
| 23 | 右眉内侧 | 大 = 抬高 | 50–140 | 100 |

下发同样是 `POST 127.0.0.1:8080/api/servo {id,angle,duration}` —— 这是
**单通道增量帧**（`build_single`），不会复位其它通道；**不要用 `/api/play`**（全帧会复位）。
眉毛走**独立的 keep-alive 连接**，与嘴部 `_send` 互不影响（`http.client` 非线程安全）。

### 5 个预设（`BROW_PRESETS`）
| id | 名称 | 相位（角度） | 观感 |
|---|---|---|---|
| 1 | 温和 | `7:80 6:110 19:80 23:110` | 双眉轻抬，柔和 |
| 2 | 好奇 | `7:55 6:105 19:95 23:115` | 左外眉明显抬起，偏头疑问感 |
| 3 | 思考 | `7:100 6:122 19:100 23:122` | 只收内眉，皱眉思考但不凶 |
| 4 | 明亮 | `7:62 6:126 19:62 23:126` | 四眉齐抬，眼睛发亮/惊喜 |
| 5 | 轻挑 | `7:68 6:112 19:100 23:100` → `7:100 6:100 19:68 23:112` | 左右各挑一次，两相位 |

### 「平和」是硬约束，不是调参感觉
参考代码里的**愤怒态是 `7:150 6:130 19:150 23:130`**（双外眉压低 + 双内眉抬高）。
因此规则定为：**外眉（7/19）一律 ≤100，只抬不压；内眉（6/23）≤130**。
`brow_calm()` 在构造时逐个校验预设（超限 / 外眉 >100 / 内眉 >130 直接剔除），
**物理上做不出怒态**。仿真断言：外眉 max=100、内眉 max=126。

### 节奏（舵机上限 ~167°/s，行程必须走得完）
| 参数 | 默认 | 说明 |
|---|---|---|
| `--brow-ms` | 360 ms | 进入表情单程；实测最大角速度 150°/s < 167 |
| 回中性 | 300 ms | **每个动作做完立刻回中性**，下个动作从中性起，不会越挑越夸张 |
| `--brow-gap` | `0.9,2.0` s | 两次动作之间的随机间隔 |
| 保持 | 0.35–0.70 s | 到位后停一会儿，避免一闪而过 |

随机**不重复上一次**（`randrange(n-1)` + 偏移）。默认参数下一句 4s 的话约 2~4 次挑眉。

### 让路：不跟好奇段抢舵机
`curious_look.sh` / `idle_face.sh` 直接写串口 `/dev/ttyS1` 且会动四眉，
而 `arm_look` **不创建 busy 文件**，所以除了 `--busy-file`，还扫 `/proc/*/cmdline`
检测这两个脚本（不起子进程）。命中 → 打 `BROW_YIELD` 并停手；脚本结束 → `BROW_RESUME`。

### 用法
```bash
# 正式启用（服务里已带 --brows）
bash start.sh --active --step 220 --first-ms 160 --brows

# 只预览眉毛，不依赖 ROS：5 个动作各来一遍
bash start.sh --brow-demo 1

# 表情太频繁/太快就调
bash start.sh --active --brows --brow-gap 1.5,3.0 --brow-ms 420
```

HTTP：
```bash
curl -X POST http://127.0.0.1:8083/brows -d '{"on":false}'   # 临时关掉（并回中性）
curl -X POST http://127.0.0.1:8083/brow  -d '{"id":4}'       # 预览「明亮」
curl -X POST http://127.0.0.1:8083/brow  -d '{"name":"思考"}'
curl -X POST http://127.0.0.1:8083/brow  -d '{}'             # 随机一个
curl -s http://127.0.0.1:8083/status
# brows_enabled / brow_moves / brow_last / brow_errors / brow_yields / brow_ms / brow_presets
```

### 安全边界
- **learn 模式（无 `--active`）绝不动眉毛**，`_moved` 守卫保证**退出时也不发复位帧**。
- 只动 6/7/19/23 四个通道；嘴部仍只动 13；**不碰头/耳/手臂**。
- 退出 / SIGTERM：闭嘴 + 四眉回中性。
- 舵机报错线程不退出，恢复后继续，收尾仍中性。
- 全程只读 Q1：不 import rclpy 控制、不向 Q1 发话题/调服务。

### 离线仿真（34/34 PASS，开发期脚本，未随板部署）
无愤怒态、外眉 ≤100、内眉 ≤126、角速度 150°/s、随机 4000 次无连续重复且分布均匀、
不说话 0 帧、只动四眉、每动作与收尾回中性、busy-file 与 `/proc` 让路及恢复、
舵机报错后存活并恢复、`stop()` 回中性、`play` 预览与非法 id 拒绝、
learn 模式全程 0 帧（含退出复位）、默认参数 4s 内 2~4 次、
**说话中途结束时四眉收尾全中性**、**让路结束后补回中性**。

### 实测发现并修复的缺陷（2026-12-07 上板时）
| # | 现象 | 根因 | 修法 |
|---|---|---|---|
| 1 | 说话在动作中途结束，日志 `BROW xxx (中断)` 后**没有** `BROW_RESET` | 每个动作后的复位无条件把 `was_on` 清掉，收尾分支就不再兜底；复位失败/让路时眉毛会**停在挑眉位** | 复位成功才清 `was_on`；失败或让路则保留，交给收尾分支重试并打 `BROW_RESET ... ok=` |
| 2 | 让路期间仍会发回中性帧 | 每动作收尾的 `_apply(neutral)` **没查 `_busy()`**，会跟 `curious_look.sh` 抢串口 | 加 `not self._busy()` 前置；被挡住时打一次 `BROW_RESET_WAIT`，通道空下来再补 |
| 3 | `BROW_RESET` 日志比实际复位**晚 1~2s** | 复位后还要 `_nap(back_ms + gap)` 睡完才轮到收尾分支打日志 | 复位成功当场打 `BROW_RESET 回中性 moves=N` |
| 4 | 空闲轮询翻倍 | 编辑残留的重复 `self._stop.wait(0.05)` | 删掉 |

### 真机实测（2026-12-07 08:46，13/13 PASS）
证据：`tmp/q1_mouth_brows_verify_20261207.json`、`tmp/q1_mouth_brows_reset_probe_20261207.json`

```
08:46:18 SPEAKING=True (signal)
08:46:18 MOUTH_FIRST lag=17ms servo=6ms      ← 起始延迟 5~17ms
08:46:18 BROW 明亮
08:46:19 BROW_RESET 回中性 moves=6
08:46:23 BROW 轻挑
08:46:23 BROW_RESET 回中性 moves=7
08:46:24 SPEAKING=False (grace)
08:46:24 BROW 明亮 (中断)
08:46:25 MOUTH_STOP cycles=31
08:46:25 BROW_RESET 回中性 moves=8           ← 中断也补上了复位
```

| 指标 | 实测 |
|---|---|
| 5 个预设逐个预览 | 全部 `ok:true`，覆盖 温和/好奇/思考/明亮/轻挑 |
| 模拟说话 6s | 嘴巴 `cycles≈30`，眉毛增量 **2~3 次** |
| 起始延迟 | `MOUTH_FIRST lag=5~17ms` |
| 报错 | `brow_errors=0`、`servo_errors=0` |
| 服务 | `active`、`NRestarts=0` |
| 中断收尾 | `BROW xxx (中断)` 后必跟 `BROW_RESET`（探针 `RESET_OK`） |

> 注：模拟说话是用 `POST /mouth {"on":true}` 伪造说话信号，**不触发 Q1 TTS**、
> 不向 Q1 发任何控制。最终观感仍需真人跟 Q1 对话确认。

### 真机核验步骤（上板后）
```bash
sudo systemctl restart mouth-talk && tail -f ~/mouth_talk.log
# 1) 逐个预览，肉眼确认没有凶相
for i in 1 2 3 4 5; do curl -X POST 127.0.0.1:8083/brow -d "{\"id\":$i}"; sleep 2; done
# 2) 模拟说话 6s，看眉毛是否随机插入
curl -X POST 127.0.0.1:8083/mouth -d '{"on":true}'; sleep 6
curl -s 127.0.0.1:8083/status        # brow_moves 应 >0
curl -X POST 127.0.0.1:8083/mouth -d '{"on":false}'   # 日志应出现 BROW_RESET
# 3) 真跟 Q1 对话：确认嘴形同步（220/160ms）+ 眉毛自然 + 好奇段不打架
```

### 部署 / 回滚
部署脚本：`q1_deploy_brows.py`（scratch）——手臂自然下垂门槛 → 备份 py+service →
SFTP → sha256 双端比对 → 板上 `py_compile` → 写 service（含 `--brows`）→
`daemon-reload` + `restart` → 核验 `/status.brows_enabled`。可续跑（sha 已一致则跳过上传）。
证据：`tmp/q1_mouth_brows_deploy_20261207.json`。

```bash
# 回滚（STAMP 用脚本打印的实际备份名）
cp -a ~/doc/4-robot/custom/mouth_talk/mouth_talk.py.bak_brows_STAMP \
      ~/doc/4-robot/custom/mouth_talk/mouth_talk.py
cp -a ~/mouth-talk.service.bak_brows_STAMP /tmp/svc.old
sudo cp /tmp/svc.old /etc/systemd/system/mouth-talk.service
sudo systemctl daemon-reload && sudo systemctl restart mouth-talk
# 只想关眉毛、保留新嘴形：
curl -X POST http://127.0.0.1:8083/brows -d '{"on":false}'
```

> ⚠️ 本次部署会**一并带上嘴部同步修复**（板上原为旧版 17274B，无 `--step/--first-ms`）。