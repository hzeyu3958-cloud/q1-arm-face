#!/bin/bash
# 颈部从已确认的中位开始，分段加速、减速，保持表情后沿原轨迹回中。
# 用法: ./curious_look.sh left|right
#       DRY=1 ./curious_look.sh left     # 只打印帧，不开串口、不动舵机
#
# 通道（与参考代码一致）:
#   H=颈俯仰(8)  P=颈旋转(16)  E=左耳(通道5)  X=右耳(通道24)
#   G=左外眉(7)  F=左内眉(6)   S=右外眉(19)  W=右内眉(23)  M=下颌(13)
# 标定: 90° = 1400us, 每度 10us
# 眉毛方向: 外眉 G/S 角度小=抬高; 内眉 F/W 角度大=抬高
set -euo pipefail

SIDE=${1:-left}
DRY=${DRY:-0}
PORT=${PORT:-/dev/ttyS1}

# 下发通道（2026-12-07 改）：默认走 servo-web 的 /api/frame，不再自己开串口。
# 原因：本脚本原先 exec 3>/dev/ttyS1，与 servo_web.py 抢同一个串口，
# 所以 perception_pkg/start_test.sh 只能 stop arm-look 来回避，抬手转头就被硬停了。
# 走 HTTP 后所有写入都过 servo_web 的同一把锁，两个功能可以共存。
#   TRANSPORT=http   （默认）经 8080 下发，并申请头部独占窗口，追视期间让位
#   TRANSPORT=serial 老行为，直接写串口，仅在 servo-web 没起时用
TRANSPORT=${TRANSPORT:-http}
API=${API:-http://127.0.0.1:8080}
OWNER=${OWNER:-arm-look}
CURL_MAX=${CURL_MAX:-3}

# 每步水平 2°、俯仰 1°。按 20 ms 的整倍数规划，时长只允许加长。
# 前半段逐步缩短，后半段镜像，构成离散 S 形位置曲线。
RAMP_MS=(400 280 200 160 140 120 100 100 80 80)
POSE_MS=${POSE_MS:-3320}
BROW_MS=${BROW_MS:-350}
MOUTH_MS=${MOUTH_MS:-300}
GUARD_MS=${GUARD_MS:-20}
HOLD_TOTAL_MS=${HOLD_TOTAL_MS:-5000}
EAR_SWING=${EAR_SWING:-40}
EAR_FLAPS=${EAR_FLAPS:-$((4 + RANDOM % 2))}
check_range() {
    local key=$1 lo=$2 hi=$3
    if [[ ! ${!key} =~ ^(0|[1-9][0-9]{0,4})$ ]] || (( ${!key} < lo || ${!key} > hi )); then
        printf '[ERROR] %s 需为 %d..%d 的整数\n' "$key" "$lo" "$hi" >&2
        exit 2
    fi
}
check_range EAR_SWING 0 60
check_range EAR_FLAPS 0 6
check_range POSE_MS 1 6000
check_range BROW_MS 350 1000
check_range MOUTH_MS 300 600
check_range GUARD_MS 20 100
check_range HOLD_TOTAL_MS 0 6000
check_range DRY 0 1
NECK_PREVIEW=${NECK_PREVIEW:-0}
check_range NECK_PREVIEW 0 1
STEPS=20
if ((NECK_PREVIEW)); then STEPS=4; fi
if ((POSE_MS < 3320)); then POSE_MS=3320; fi
if [[ $TRANSPORT != http && $TRANSPORT != serial ]]; then exit 2; fi

case "$SIDE" in
    left)  PAN=130; EAR=E; EAR_REST=110; EAR_OUT=$((110 + EAR_SWING)); ;;  # P 大 = 左转
    right) PAN=50;  EAR=X; EAR_REST=70;  EAR_OUT=$((70 - EAR_SWING));  ;;  # P 小 = 右转
    *) printf '[ERROR] 用法: %s left|right\n' "$0" >&2; exit 2 ;;
esac

declare -A TARGET=(
    [H]=90 [P]=90 [E]=110 [X]=70
    [G]=100 [F]=100 [S]=100 [W]=100 [M]=135
)
declare -A LIMITS=(
    [H]="70 110" [P]="50 130" [E]="60 175" [X]="5 120"
    [G]="30 170" [F]="50 140" [S]="30 170" [W]="50 140"
    [M]="65 135"
)
# 字母通道 -> servo-web 的舵机号（与 servo_web.py 的 JOINTS/NAMES 一致）
declare -A SID=([H]=8 [P]=16 [E]=5 [X]=24 [G]=7 [F]=6 [S]=19 [W]=23 [M]=13)

# 轨迹从静止出发，分别校验每段的平均角速度和相邻段的速度变化。
# 校验含起止零速。时间单位 ms，速度单位 0.001°/s。
plan_neck() {
    local i j ms v prev=0 delta
    NECK_MS=()
    for ((i=0; i<STEPS; i++)); do
        j=$((i < STEPS/2 ? i : STEPS-1-i))
        ms=$(((RAMP_MS[j] * POSE_MS + 3320*20 - 1) / (3320*20) * 20))
        v=$((2000000 / ms))
        delta=$((v - prev))
        if ((v > 25000 || delta > 80 * ms || delta < -80 * ms)); then
            echo '[ERROR] 颈部指令超速或相邻段速度变化过大' >&2
            exit 2
        fi
        NECK_MS+=("$ms")
        prev=$v
    done
    if ((prev > 80 * ms)); then exit 2; fi
}

plan_neck
ELAPSED_MS=0
HOLD_APPLIED=0
# 当前接口没有角度反馈。只接受已确认的静止中位，异常退出保留互斥目录。
NECK_LOCK=/tmp/q1-arm-look-in-progress
if [[ $DRY != 1 ]]; then
    if [[ ${NECK_CENTERED:-0} != 1 ]]; then
        echo '[ERROR] 请确认颈部两轴静止在 90° 且无其他控制源，再设置 NECK_CENTERED=1' >&2
        exit 2
    fi
    if ! mkdir "$NECK_LOCK" 2>/dev/null; then
        echo "[ERROR] 已有动作运行或上次未回中，请检查 $NECK_LOCK" >&2
        exit 2
    fi
    if [[ $TRANSPORT == serial ]]; then
        stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
            -crtscts -ixon -ixoff clocal -echo
        exec 3>"$PORT"
    elif ! command -v curl >/dev/null 2>&1; then
        printf '[ERROR] TRANSPORT=http 需要 curl；或改用 TRANSPORT=serial\n' >&2
        exit 2
    fi
fi

# 完整回中后主动释放。
release_head() {
    if [[ $DRY != 1 && $TRANSPORT != serial && $HOLD_APPLIED == 1 ]]; then
        curl -q -sS -m "$CURL_MAX" -o /dev/null -X POST "$API/api/release" 2>/dev/null || true
    fi
}

trap 'printf "\n[停止] 不再发送新目标。\n"; exit 130' INT TERM HUP
# 若中途失败，保留目录，头部独占窗口自行到期，避免立即触发其他动作。

# move 时长 通道:角度 ...  其余通道沿用上段目标
move() {
    local ms=$1 item channel angle bounds low high pulse frame wait_ms delay
    local targets body resp
    local -a changed=()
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
        changed+=("$channel")
        TARGET[$channel]=$angle
    done

    printf -v frame '!M,%04d' "$ms"
    for channel in "${changed[@]}"; do
        pulse=$((1400 + (TARGET[$channel] - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    if [[ $DRY != 1 ]]; then
        if [[ $TRANSPORT == serial ]]; then
            printf '%s\n' "$frame" >&3
        else
            targets=''
            for channel in "${changed[@]}"; do
                targets+="${targets:+,}\"${SID[$channel]}\":${TARGET[$channel]}"
            done
            body="{\"duration\":$ms,\"owner\":\"$OWNER\",\"targets\":{$targets}"
            # 每帧续约，避免编排超过单次 8 秒上限时追视抢占。结束时主动释放。
            body+=',"hold_ms":8000}'
            resp=$(curl -q -sS -m "$CURL_MAX" -o /dev/null -w '%{http_code}' \
                -H 'Content-Type: application/json' -X POST --data "$body" \
                "$API/api/frame" 2>/dev/null || echo 000)
            if [[ $resp != 200 ]]; then
                printf '[ERROR] /api/frame 返回 %s（servo-web 在跑吗？）\n' "$resp" >&2
                return 1
            fi
            HOLD_APPLIED=1
        fi
    fi
    printf '[TX] %s\n' "$frame"

    # 按 20 ms 向上取整并预留间隔，不追赶延迟帧。
    wait_ms=$((((ms + 19) / 20) * 20 + GUARD_MS))
    ELAPSED_MS=$((ELAPSED_MS + wait_ms))
    if [[ $DRY != 1 ]]; then
        printf -v delay '%d.%03d' "$((wait_ms / 1000))" "$((wait_ms % 1000))"
        sleep "$delay"
    fi
}

neck_pose() {
    local direction=$1 i n pan tilt g f s w
    for ((i=0; i<STEPS; i++)); do
        if [[ $direction == out ]]; then
            n=$((i+1))
            g=$((100 - (70*n+10)/20)); s=$g
            f=$((100 + 2*n)); w=$f
        else
            n=$((STEPS-1-i))
            g=$((100 - (45*n+10)/20)); s=$((100 + (45*n+10)/20))
            f=$((100 - n)); w=$((100 + (10*n+10)/20))
        fi
        pan=$((90 + (PAN-90)*n/20))
        tilt=$((90+n))
        if ((NECK_PREVIEW)); then
            move "${NECK_MS[i]}" P:$pan H:$tilt
        else
            move "${NECK_MS[i]}" P:$pan H:$tilt G:$g F:$f S:$s W:$w
        fi
    done
}

neck_pose out
if ((NECK_PREVIEW == 0)); then
    # 2) 好奇表情：左外眉高、左内眉居中偏下；右外眉下、右内眉居中偏上
    #    外眉小=高 -> G:55；内眉大=高 -> F:80(偏下)
    #    右外眉大=下 -> S:145；右内眉 W:110(居中偏上)
    move "$BROW_MS" G:55 F:80 S:145 W:110

    # 3) 嘴巴开合 6 次（闭=135，开=85；走 50° 行程，留够加减速时间）
    #    前 EAR_FLAPS 次同时甩被抬起那侧的耳朵：同一帧一起下发，两只舵机并行运动，
    #    所以不额外加时间；剩下的次数只动嘴。另一侧耳朵全程保持静止位。
    for ((i = 0; i < 6; i++)); do
        if ((i < EAR_FLAPS)); then
            move "$MOUTH_MS" M:85 "$EAR:$EAR_OUT"
            move "$MOUTH_MS" M:135 "$EAR:$EAR_REST"
        else
            move "$MOUTH_MS" M:85
            move "$MOUTH_MS" M:135
        fi
    done

    # 4) 保持到最短时长后，颈部和眉毛分段回中
    if ((ELAPSED_MS < HOLD_TOTAL_MS)); then
        pad=$((HOLD_TOTAL_MS - ELAPSED_MS))
        printf '[保持] 还需 %d ms\n' "$pad"
        sleep_ms=$((pad + GUARD_MS))
        if [[ $DRY != 1 ]]; then
            printf -v delay '%d.%03d' "$((sleep_ms/1000))" "$((sleep_ms%1000))"
            sleep "$delay"
        fi
        ELAPSED_MS=$((ELAPSED_MS + sleep_ms))
    fi

fi
neck_pose back
if [[ $DRY != 1 ]]; then
    release_head
    rmdir "$NECK_LOCK"
fi
printf '[完成] 计划时长约 %d ms，末帧目标为中位\n' "$ELAPSED_MS"
