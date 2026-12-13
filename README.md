# Q1 毛眉奇 · 牵手转头与说话嘴形

机器人说话时嘴巴跟随开合。安静时，持续收到同侧牵手信号并检测到抬肩，头部向该侧转一次。松手、回位并结束冷却后才会再次触发。

## 运行环境

RDK X5、Python 3.10、Bash、curl、ROS 2 Humble。板端需已有以下服务和消息定义。

- `servo-web` 在 8080 提供 `/api/frame`、`/api/release` 和 `/api/servo`。启动前核对 [头部通道与限位](arm_look/curious_look.sh)。
- `joint-web` 在 8082 提供 `/api/joints`，返回 `frames`、`age_s` 和含 `name`、`deg` 的 `joints` 数组。
- 嘴形服务订阅 `/interaction/tts_status`，需要 `aimdk_msgs/msg/TtsStatus`。SDK 缺少该类型时需预先安装匹配的 `tts_msgs_ws`。路径可通过 `SDK_SETUP`、`OVERLAY_SETUP` 指定。

## 启动

在仓库根目录执行。已运行嘴形服务时跳过第一步，避免重复启动。

```bash
# 终端 1，启动嘴形服务，提供 8083/status
bash mouth_talk/start.sh --port 8083 --active --states 2,3 --grace 0.4 --step 220 --first-ms 160 --brows
```

```bash
# 终端 2，双臂自然下垂约 3 秒完成校准
bash arm_look/start.sh --hold-file /tmp/hold.jsonl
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

前三行示意连续采样，实际松手时才发最后一行。信号失效用 `"valid":false`，不会解除本次牵手锁定。
