#!/bin/bash
# 待机表情：好奇编排回中之后接着跑，让脸一直有动作而不是僵住。
# 动作 01~09 与参考代码逐字一致（左上看 / 右下扫 / 回正 / 右上看 / 左下扫 /
# 朝前抬头 / 低头侧看 / 回正扇耳 / 小幅抬头），默认无限循环。
#
# 帧写法与 curious_look.sh 相同：每帧只给要改的通道，其余沿用上段目标。
# 与参考一致，本脚本不发嘴巴/嘴角通道 —— 嘴沿用上一段目标（好奇段结束时是闭合）。
#
# 用法: ./idle_face.sh              # 无限循环，由 arm_look.py 在下一次抬手时停掉
#       ROUNDS=1 ./idle_face.sh     # 只跑 1 轮（核验用）
#       DRY=1 ROUNDS=1 ./idle_face.sh   # 只打印帧，不开串口、不动舵机
#
# 通道: H=颈俯仰(8) P=颈旋转(16) E/X=左右耳(1/21)
#       G=左外眉(7) F=左内眉(6) S=右外眉(19) W=右内眉(23)
# 标定: 90° = 1400us, 每度 10us
set -euo pipefail

DRY=${DRY:-0}
PORT=${PORT:-/dev/ttyS1}
ROUNDS=${ROUNDS:-0}        # 0 = 无限循环

POSE_MS=${POSE_MS:-560}    # 颈部与整组姿态的过渡时间
BROW_MS=${BROW_MS:-300}    # 眉毛快速变换
EAR_MS=${EAR_MS:-180}      # 折耳或立直的单程时间
GUARD_MS=${GUARD_MS:-20}   # 每段衔接余量

CHANNELS=(H P E X G F S W)
declare -A TARGET=(
    [H]=90 [P]=90 [E]=110 [X]=70
    [G]=100 [F]=100 [S]=100 [W]=100
)
declare -A LIMITS=(
    [H]="70 110" [P]="50 130" [E]="70 110" [X]="70 110"
    [G]="30 170" [F]="50 140" [S]="30 170" [W]="50 140"
)

ELAPSED_MS=0

if [[ $DRY != 1 ]]; then
    stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
        -crtscts -ixon -ixoff clocal -echo
    exec 3>"$PORT"
fi

trap 'printf "\n[停止] 不再发送新目标，最后一段会走完。\n"; exit 130' INT TERM

# move 时长 通道:角度 ...  其余通道沿用上段目标
move() {
    local ms=$1 item channel angle bounds low high pulse frame wait_ms delay
    shift

    for item in "$@"; do
        channel=${item%:*}
        angle=${item#*:}
        bounds=${LIMITS[$channel]:-}
        if [[ -z $bounds || ! $angle =~ ^[1-9][0-9]{1,2}$ ]]; then
            printf '[ERROR] 无效目标 %s\n' "$item" >&2
            return 1
        fi
        read -r low high <<< "$bounds"
        if ((angle < low || angle > high)); then
            printf '[ERROR] %s 超出标定范围 %d-%d\n' "$item" "$low" "$high" >&2
            return 1
        fi
        TARGET[$channel]=$angle
    done

    printf -v frame '!M,%04d' "$ms"
    for channel in "${CHANNELS[@]}"; do
        pulse=$((1400 + (TARGET[$channel] - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    if [[ $DRY != 1 ]]; then
        printf '%s\n' "$frame" >&3
    fi
    printf '[TX] %s\n' "$frame"

    # 固件按 20ms 一帧取整，上一段完成后直接接下一段
    wait_ms=$((((ms + 19) / 20) * 20 + GUARD_MS))
    ELAPSED_MS=$((ELAPSED_MS + wait_ms))
    if [[ $DRY != 1 ]]; then
        printf -v delay '%d.%03d' "$((wait_ms / 1000))" "$((wait_ms % 1000))"
        sleep "$delay"
    fi
}

pose() {
    local label=$1
    shift
    printf '\n[动作] %s\n' "$label"
    move "$POSE_MS" "$@"
}

# 双耳一起折起再立直，连续两次
flap_twice() {
    local i
    for ((i = 0; i < 2; i++)); do
        move "$EAR_MS" E:80  X:100
        move "$EAR_MS" E:110 X:70
    done
}

pose '准备：头回正、眉毛居中、双耳直立' \
    H:90 P:90 G:100 F:100 S:100 W:100 E:110 X:70

round=0
while :; do
    round=$((round + 1))
    printf '\n========== 第 %d 轮 ==========\n' "$round"

    pose '01 左上看：右眉高、左眉低，左耳折起' \
        H:103 P:110 G:145 F:65 S:55 W:130 E:85 X:70

    pose '02 右下扫：左外眉高、右内眉高，双耳立直后快扇两次' \
        H:78 P:72 G:55 F:70 S:145 W:130 E:110 X:70
    flap_twice

    pose '03 回正：双外眉压低，双内眉抬高' \
        H:90 P:90 G:150 F:130 S:150 W:130
    move "$BROW_MS" G:60 F:65 S:60 W:65

    pose '04 右上看：左眉高、右眉低，右耳折起' \
        H:103 P:70 G:55 F:130 S:145 W:65 E:110 X:95

    pose '05 左下扫：右外眉高、左内眉高，双耳立直后快扇两次' \
        H:78 P:108 G:145 F:130 S:55 W:70 E:110 X:70
    flap_twice

    pose '06 朝前抬头：外眉居中，内眉交替' \
        H:101 P:90 G:100 F:130 S:100 W:65
    move "$BROW_MS" F:65 W:130
    move "$BROW_MS" F:120 W:75

    pose '07 低头侧看：内眉居中，外眉交替' \
        H:80 P:100 G:55 F:100 S:150 W:100
    move "$BROW_MS" G:150 S:55
    move "$BROW_MS" G:65 S:130

    pose '08 回正：左右耳交替扇动，外眉跟着换边' \
        H:90 P:90 G:100 F:100 S:100 W:100 E:110 X:70
    for ((i = 0; i < 2; i++)); do
        move "$EAR_MS" E:80  X:70  G:75  S:115
        move "$EAR_MS" E:110 X:100 G:115 S:75
    done

    pose '09 小幅抬头：眉毛做对角错位，双耳立直' \
        H:97 P:85 G:65 F:75 S:140 W:130 E:110 X:70
    move "$BROW_MS" G:135 F:125 S:65 W:75

    if ((ROUNDS > 0 && round >= ROUNDS)); then
        break
    fi
done

printf '[完成] 共 %d 轮，约 %d ms\n' "$round" "$ELAPSED_MS"