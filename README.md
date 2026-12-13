# Q1 毛眉奇 · 牵手转头与说话嘴形

机器人说话时嘴巴跟随开合。安静时，持续收到同侧牵手信号并检测到抬肩，头部向该侧转一次。松手、回位并结束冷却后才会再次触发。

## 运行环境

RDK X5、Python 3.10、Bash、curl、ROS 2 Humble。板端需已有以下服务和消息定义。

- `servo-web` 在 8080 提供 `/api/frame`、`/api/release` 和 `/api/servo`。启动前核对 [头部通道与限位](arm_look/curious_look.sh)。
- `joint-web` 在 8082 提供 `/api/joints`，返回 `frames`、`age_s` 和含 `name`、`deg` 的 `joints` 数组。
- 嘴形服务订阅 `/interaction/tts_status`，需要 `aimdk_msgs/msg/TtsStatus`。SDK 缺少该类型时需预先安装匹配的 `tts_msgs_ws`。路径可通过 `SDK_SETUP`、`OVERLAY_SETUP` 指定。

## 先检查颈部动作

在仓库根目录执行。第一条只打印计划帧，不连接硬件。第二条会实际转头，**仅在确认颈部两轴均静止在 90°、机械行程无阻挡、追视和其他头部控制程序未运行时执行**。小幅预览仅转 8°、抬头 4° 后回中，换成 `right` 可检查另一侧。

```bash
DRY=1 bash arm_look/curious_look.sh left
NECK_CENTERED=1 NECK_PREVIEW=1 bash arm_look/curious_look.sh left
```

完整转头和回中各分 20 步，每步水平 2°、俯仰 1°，首尾各 400 ms，中间最快 80 ms。单程含间隔约 3.72 秒。水平分段平均指令速度最高 25°/s，相邻段速度变化按 80°/s² 限制，俯仰为一半。旧的 `POSE_MS=700` 会自动延长到 3320 ms。此缓动仅用于牵手转头，独立待机和说话嘴形不变。

默认严格模式下，持续牵手时转到位后注视约 1.66 秒，嘴巴开合两次，随后自动回中，整段计划约 9.1 秒。单独运行完整演示仍约 12 秒，不监听松手。

转头中收到同侧或双侧明确松手，会完成当前分段，必要时再走最多两步减速，从已下发的位置平滑回中。注视时松手会跳过余下表情，已张嘴或甩耳时先闭嘴、收耳。回中期间不会再次折返。仅另一侧松手、无效数据或断流不会提前结束或解锁。

`NECK_CENTERED=1` 是人工确认，程序无法读取实际角度、电流或温度。实机速度取决于控制板和负载。出现卡滞、抖动、异响或异常发热时立即停止并断开舵机供电。中途失败会保留锁，防止从未知姿态重试。排除故障、确认没有动作进程且两轴已静止回中后，才可执行 `rmdir /tmp/q1-arm-look-in-progress`。

## 启动

在仓库根目录执行。已运行嘴形服务时跳过第一步，避免重复启动。

```bash
# 终端 1，启动嘴形服务，提供 8083/status
bash mouth_talk/start.sh --port 8083 --active --states 2,3 --grace 0.4 --step 220 --first-ms 160 --brows
```

```bash
# 终端 2，双臂自然下垂约 3 秒完成校准
NECK_CENTERED=1 bash arm_look/start.sh --hold-file /tmp/hold.jsonl
```

**牵手信号由外部程序提供，仓库不含信号源。** 缺少牵手数据或语音状态未知时，默认不会转头。只看判定、不驱动头部时，在第二条命令末尾加 `--dry-run`。

## 牵手文件格式

外部程序向 `/tmp/hold.jsonl` 逐行追加 JSON。牵住期间建议每 0.1 秒写一条，`seq` 递增，`side` 为机器人自身的 `left` 或 `right`。可加 `t` 表示采样时的 Unix 秒数。程序首次打开文件会跳过已有内容。

```jsonl
{"side":"left","holding":true,"seq":1}
{"side":"left","holding":true,"seq":2}
{"side":"left","holding":true,"seq":3}
{"side":"left","holding":false,"seq":4}
```

前三行示意连续采样，实际松手时才发最后一行。每条记录都要以换行符结束并及时写出。信号失效用 `"valid":false`，不会解除本次牵手锁定。
