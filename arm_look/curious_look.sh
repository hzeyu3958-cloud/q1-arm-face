#!/bin/bash
# 被抬起哪侧手臂，就转向那侧 + 抬头20° + 四眉全抬 -> 好奇眉 -> 嘴开合6次(同侧耳朵甩4~5下) -> 5s后回中。
#
# 帧写法参考已验证的八通道增量脚本：每帧只给要改的通道，其余沿用上段目标，
# 所以头转过去之后会一直保持，不会被后续眉毛/嘴巴动作带回去。
#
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

# 舵机是先加速后减速的梯形曲线：给的时间必须够走完整个行程，
# 否则没到位就被下一帧接管，看起来只是轻微抽动而不是真的开合。
# 参考：耳朵 30° 行程用 180ms；嘴巴 70° 行程要按比例放大。
POSE_MS=${POSE_MS:-700}    # 颈部转 40° + 四眉满行程
BROW_MS=${BROW_MS:-350}    # 眉毛换形（60~90° 行程）
MOUTH_MS=${MOUTH_MS:-300}  # 嘴开/合单程 50° 行程（与耳朵 30°/180ms 同速率）
GUARD_MS=${GUARD_MS:-20}   # 每段衔接余量
HOLD_TOTAL_MS=${HOLD_TOTAL_MS:-5000}   # 回中前的最短总时长

# 耳朵甩动（2026-12-07 新增）：与嘴开合共用同一帧下发，不额外占用时间，
# 动作总长仍约 5.6s，所以 arm_look 的冷却/回差参数都不用重调。
# 只甩被抬起那一侧的耳朵；默认每次随机 4~5 下，EAR_FLAPS=0 可关掉。
# 摆幅可调（2026-12-07 二改）：原来只有 ±20°，幅度太小，肉眼看不明显。
# 耳朵舵机文档量程 0~180（ddc2026-robot/README.md 通道表），
# 脚本里 70~130 / 50~110 只是保守软限位，不是机械死点，所以可以放大。
# EAR_SWING=单侧摆幅角度，默认 40°（左 110->150，右 70->30）。
# 单程时间沿用 MOUTH_MS=300（与嘴开合同帧），40°/300ms 观感清楚且不冲。
EAR_SWING=${EAR_SWING:-40}
if ((EAR_SWING < 0 || EAR_SWING > 60)); then
    printf '[ERROR] EAR_SWING 需在 0..60\n' >&2
    exit 2
fi
EAR_FLAPS=${EAR_FLAPS:-$((4 + RANDOM % 2))}
if ((EAR_FLAPS < 0 || EAR_FLAPS > 6)); then
    printf '[ERROR] EAR_FLAPS 需在 0..6（不能多于嘴开合次数）\n' >&2
    exit 2
fi

case "$SIDE" in
    left)  PAN=130; EAR=E; EAR_REST=110; EAR_OUT=$((110 + EAR_SWING)); EAR_CN=左 ;;  # P 大 = 左转
    right) PAN=50;  EAR=X; EAR_REST=70;  EAR_OUT=$((70 - EAR_SWING));  EAR_CN=右 ;;  # P 小 = 右转
    *) printf '[ERROR] 用法: %s left|right\n' "$0" >&2; exit 2 ;;
esac

CHANNELS=(H P E X G F S W M)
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

ELAPSED_MS=0
HOLD_APPLIED=0
# 头部独占窗口：覆盖整段编排 + 回中 + 余量，服务端上限 8000ms
HOLD_MS=$((HOLD_TOTAL_MS + POSE_MS + 500))
if ((HOLD_MS > 8000)); then HOLD_MS=8000; fi

if [[ $DRY != 1 ]]; then
    if [[ $TRANSPORT == serial ]]; then
        stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
            -crtscts -ixon -ixoff clocal -echo
        exec 3>"$PORT"
    elif ! command -v curl >/dev/null 2>&1; then
        printf '[ERROR] TRANSPORT=http 需要 curl；或改用 TRANSPORT=serial\n' >&2
        exit 2
    fi
fi

# 无论正常结束还是中途报错，都把头部交还给追视，不用等窗口超时
release_head() {
    if [[ $DRY != 1 && $TRANSPORT != serial && $HOLD_APPLIED == 1 ]]; then
        curl -sS -m "$CURL_MAX" -o /dev/null -X POST "$API/api/release" 2>/dev/null || true
    fi
}

trap 'release_head; printf "\n[停止] 不再发送新目标。\n"; exit 130' INT
trap release_head EXIT

# move 时长 通道:角度 ...  其余通道沿用上段目标
move() {
    local ms=$1 item channel angle bounds low high pulse frame wait_ms delay
    local targets body resp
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
        if [[ $TRANSPORT == serial ]]; then
            printf '%s\n' "$frame" >&3
        else
            targets=''
            for channel in "${CHANNELS[@]}"; do
                targets+="${targets:+,}\"${SID[$channel]}\":${TARGET[$channel]}"
            done
            body="{\"duration\":$ms,\"owner\":\"$OWNER\",\"targets\":{$targets}"
            # 只在第一帧申请独占窗口，后续帧不续期，避免窗口被无限拖长
            if ((HOLD_APPLIED == 0)); then
                body+=",\"hold_ms\":$HOLD_MS"
            fi
            body+='}'
            resp=$(curl -sS -m "$CURL_MAX" -o /dev/null -w '%{http_code}' \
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

    # 固件按 20ms 一帧取整
    wait_ms=$((((ms + 19) / 20) * 20 + GUARD_MS))
    ELAPSED_MS=$((ELAPSED_MS + wait_ms))
    if [[ $DRY != 1 ]]; then
        printf -v delay '%d.%03d' "$((wait_ms / 1000))" "$((wait_ms % 1000))"
        sleep "$delay"
    fi
}

printf '[动作] 转向%s + 抬头20 + 四眉全抬 -> 好奇 -> 嘴开合6次(%s耳甩%d下) -> 回中\n' \
    "$SIDE" "$EAR_CN" "$EAR_FLAPS"

# 1) 转向被抬起那侧，抬头 20°(H=110 上限)，四个眉毛一起抬到最高
#    外眉抬最高=30(下限)，内眉抬最高=140(上限)
move "$POSE_MS" P:$PAN H:110 G:30 F:140 S:30 W:140 E:110 X:70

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

# 4) 补足到 5s，然后头回中、表情复位
if ((ELAPSED_MS < HOLD_TOTAL_MS)); then
    pad=$((HOLD_TOTAL_MS - ELAPSED_MS))
    printf '[保持] 还需 %d ms 到 5s\n' "$pad"
    move "$pad" M:135
fi

move "$POSE_MS" H:90 P:90 G:100 F:100 S:100 W:100 E:110 X:70 M:135
printf '[完成] 总时长约 %d ms，已回中\n' "$ELAPSED_MS"
