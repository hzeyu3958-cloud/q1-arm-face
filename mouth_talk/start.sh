#!/usr/bin/env bash
# 毛眉奇 · 说话嘴形 —— 启动脚本
#
# 关键：必须 source 三层环境，缺一个就订阅不到 /interaction/tts_status
#   1) /opt/ros/humble            ROS2 本体
#   2) q1-sdk .../install         厂家 SDK（其它节点用的消息）
#   3) ~/tts_msgs_ws/install      我们自建的 TtsStatus 定义 overlay
#
# 第 3 层只含 TtsStatus 一个消息，原 SDK 一个字没改；
# 不 source 第 3 层 = 回到原状（这就是回滚方式）。
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK="${SDK_SETUP:-/home/sunrise/doc/4-robot/q1-sdk-v1.1.8.0/install/setup.bash}"
OVERLAY="${OVERLAY_SETUP:-/home/sunrise/tts_msgs_ws/install/setup.bash}"

source /opt/ros/humble/setup.bash
if [ -f "$SDK" ]; then source "$SDK"; fi
if [ -f "$OVERLAY" ]; then
  source "$OVERLAY"
else
  echo "[mouth_talk] 警告：找不到 $OVERLAY，TtsStatus 订阅会失败（可用 --no-ros 走兜底）" >&2
fi

export PYTHONUNBUFFERED=1
exec python3 -u "$HERE/mouth_talk.py" "$@"