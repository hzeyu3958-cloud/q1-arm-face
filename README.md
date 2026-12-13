# Q1 抬手联动 + 说话嘴形（RDK X5 上跑）

地瓜 Q1 机器人换装「毛眉奇」后的两段交互脚本，都跑在 RDK X5 板端，用 Python 写成，
通过 HTTP 读取关节/播报状态，再经串口驱动面部舵机。

| 子目录 | 作用 |
|---|---|
| [`arm_look/`](arm_look/) | 有人抬起 Q1 的手 → 毛眉奇转向那一侧，抬头 20°、四眉全抬、做好奇表情、嘴开合 6 次、同侧耳朵甩 4~5 下，满 5 秒回中 |
| [`mouth_talk/`](mouth_talk/) | 机器人说话时嘴巴循环开合（含它自己跟用户的对话），说完立刻闭嘴 |

## 共同前提

- 毛眉奇的面部舵机由 24 路舵机控制器驱动，走 `/dev/ttyS1`（9600 8N1）；
  通道与角度标定见 `arm_look/README.md`、协议见下。
- 板端另有常驻服务 `servo-web`（端口 8080，下发动作）与 `joint-web`（端口 8082，缓存关节状态）。
- 舵机串口协议：文本行 `#<通道>P<脉宽>...!`，脉宽 = 500 + 角度 × 200 / 180（角度 0~180°）。
  帧尾 `!` 触发执行；`arm_look` 用的是「增量帧」——每帧只改需要动的通道，避免后续动作把已就位的头带回正。

## arm_look：抬手 → 看向我

```
Q1 /upper_body_joint_states → joint-web(8082) /api/joints
  → arm_look.py 每 0.1s 轮询，判断哪只手被抬起
  → curious_look.sh <left|right> → /dev/ttyS1 → 毛眉奇头部
```

无相机（原头已换掉），方向按「抬左手看左、抬右手看右」推断；实际方向反了直接加 `--flip-pan`。
对 Q1 全程只读，不发布话题、不调用 Q1 服务。

```bash
bash arm_look/start.sh                 # 正式运行（需 joint-web 与 servo-web 在跑）
python3 arm_look/arm_look.py --dry-run # 只检测打印，不动舵机
python3 arm_look/arm_look.py --test-look left   # 单独跑一遍整段动作，标定用
python3 arm_look/arm_look.py --threshold 25     # 走路摆臂误触发就调大
```

细节（转向角度、甩耳参数 `EAR_FLAPS`、二次加固的防抖逻辑）见 [arm_look/README.md](arm_look/README.md)。

## mouth_talk：说话时嘴动

官方 SDK `q1-sdk-v1.1.8.0` 缺 `TtsStatus` 消息定义，所以自建了一个**只含该消息**的 overlay 包
（`~/tts_msgs_ws`，原 SDK 不动），用 `raw=True` 收原始 CDR 字节，按实测状态值
`2 = 开始播报 / 4 = 结束` 驱动通道 13 开合。判状态而不判文本，避免「文本恒非空导致嘴一直动」。

```bash
bash mouth_talk/start.sh --port 8083 --active --states 2,3 --grace 0.4 \
    --step 220 --first-ms 160 --brows
```

systemd 常驻写法见 `mouth_talk/mouth-talk.service`（`After=servo-web.service`，`Restart=always`）。
踩坑过程与字节布局见 [mouth_talk/README.md](mouth_talk/README.md)。

## 触发判断加固（第一阶段，2026-12-13）

抬手转头从「只靠肩角」改成**两层判断**，避免走路摆臂、说话手势、自主挥手误触发：

1. **帧闸门**：相同 `frames`、帧号回退、帧龄 > 1s、间隔 > 0.6s、关键关节缺失或 NaN
   都会中断连续计时，恢复后重新积累；
2. **说话/自主动作屏蔽**：读 `mouth_talk /status`（短超时 0.3s），ActionGate 覆盖
   招手 3001 / 挥手 3004 / 讲话 3012–3014，动作结束后要求稳定回位；
3. **严格模式（默认）**：还要有「新鲜、连续、能区分左右」的外力牵手证据才触发，
   接口是只读文件桥 `--hold-file`。没有证据就静默，不会用角度自己触发；
   证据三态「牵住 / 已松开 / 未知」，**未知不解锁也不补播**，只有明确松手才能进入下一轮。

```bash
python3 -m pytest -q tests                                  # 95 项离线回归
python3 arm_look/arm_look.py --dry-run                      # 只看判定（含 compat 对照）
python3 arm_look/collect.py --out run.jsonl --duration 120  # 板端只读采集
python3 arm_look/replay.py run.jsonl --mode both            # 离线回放评分（按牵手区间）
```

细节、残余风险与回退步骤见 [arm_look/README.md](arm_look/README.md) 第一节「第一阶段」。
2026-12-13 复验修正的逐条对照与「修正前后复现结果」见
[DELIVERY_PHASE1_FIX.md](DELIVERY_PHASE1_FIX.md)、
[DELIVERY_PHASE1_ROUND3.md](DELIVERY_PHASE1_ROUND3.md)、
[DELIVERY_PHASE1_ROUND4.md](DELIVERY_PHASE1_ROUND4.md)。
外力牵手识别目前**尚未在真机验证**。

## 环境

- RDK X5 + ROS 2 Humble（`mouth_talk` 需要 ROS；`arm_look` 不需要）
- Python 3.10、`requests`
- Q1 厂家 SDK（`q1-sdk-v1.1.8.0`）与自建 `tts_msgs_ws` overlay（仅 mouth_talk 需要）

## 说明

脚本里的路径（`/home/sunrise/...`）、串口设备与舵机通道号对应的是作者本机机器人，
移植时按自己的接线改 `servo_map` 与 `start.sh` 顶部的环境变量。
