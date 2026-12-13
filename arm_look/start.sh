#!/bin/bash
# 不需要 ROS 环境：数据来自 joint-web 的 HTTP 接口，动作走 servo-web。
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
exec python3 -u "$ROOT/arm_look.py" "$@"