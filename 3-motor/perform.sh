sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
POSE_MS=560        # 常规姿态切换
BROW_MS=300        # 眉毛和嘴角的快速变化
EAR_MS=180         # 耳朵折起或立直，单位 ms
GUARD_MS=20        # 每段结束留一帧，避免下一段过早覆盖
ROUNDS=0           # 0 = 无限循环；想先试看一轮就改为 1

# A/U 左右嘴角，M 嘴巴，G/S 左右外眉，F/W 左右内眉，
# E/X 左右耳，H 颈部俯仰，P 颈部左右转。
CHANNELS=(A U M G S F W E X H P)
declare -A TARGET=(
    [A]=100 [U]=100 [M]=135 [G]=100 [S]=100 [F]=100
    [W]=100 [E]=110 [X]=70 [H]=90 [P]=90
)
declare -A LIMITS=(
    [A]="60 140" [U]="60 140" [M]="40 135"
    [G]="30 170" [S]="30 170" [F]="50 140" [W]="50 140"
    [E]="70 110" [X]="70 110" [H]="70 110" [P]="50 130"
)
NEUTRAL=(A:100 U:100 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:90 P:90)

stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"

trap 'printf "%s\n" "!STOP" >&3; printf "\n[停止] 已发送停止指令。\n"; exit 130' INT

# 只需列出本段要变的关节。其余关节沿用上一段目标。
# 每次都发固定长度的 11 路指令，让串口发送时间一致。
move() {
    local ms=$1 token channel angle bounds low high pulse frame wait_ms delay
    shift

    for token in "$@"; do
        if [[ ! $token =~ ^([A-X]):([0-9]{1,3})$ ]]; then
            printf '[ERROR] 无效动作参数：%s\n' "$token" >&2
            return 1
        fi
        channel=${BASH_REMATCH[1]}
        angle=$((10#${BASH_REMATCH[2]}))
        bounds=${LIMITS[$channel]:-}
        if [[ -z $bounds ]]; then
            printf '[ERROR] 通道 %s 未标定。\n' "$channel" >&2
            return 1
        fi
        read -r low high <<< "$bounds"
        if ((angle < low || angle > high)); then
            printf '[ERROR] %s 的 %d° 超出 %d–%d°。\n' \
                "$channel" "$angle" "$low" "$high" >&2
            return 1
        fi
        TARGET[$channel]=$angle
    done

    printf -v frame '!M,%04d' "$ms"
    for channel in "${CHANNELS[@]}"; do
        # 沿用标定坐标：90° = 1400 µs，每度 10 µs。
        pulse=$((1400 + (TARGET[$channel] - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    printf '%s\n' "$frame" >&3
    printf '[TX] %s\n' "$frame"

    # 等本段轨迹结束，随后直接接下一段。
    wait_ms=$((((ms + 19) / 20) * 20 + GUARD_MS))
    printf -v delay '%d.%03d' "$((wait_ms / 1000))" "$((wait_ms % 1000))"
    sleep "$delay"
}

pose() {
    local label=$1
    shift
    printf '\n[动作] %s\n' "$label"
    move "$POSE_MS" "$@"
}

# 双耳快速折起再立直两次，嘴和嘴角同时做小幅动作。
flap_twice() {
    local i
    for ((i = 0; i < 2; i++)); do
        move "$EAR_MS" E:80 X:100 M:95  A:125 U:75
        move "$EAR_MS" E:110 X:70 M:135 A:115 U:85
    done
}

printf '[准备] 回静止姿态\n'
move 900 "${NEUTRAL[@]}"

for ((round = 1; ROUNDS == 0 || round <= ROUNDS; round++)); do
    printf '\n========== 第 %d 轮 ==========\n' "$round"

    pose '01 左上看：折左耳、抬右眉、压左眉、嘴角下摆' \
        P:110 H:105 E:80 X:70 G:135 F:75 S:65 W:125 A:80 U:120 M:135

    pose '02 左下看：双眉压低、嘴角上扬，快速扇耳和开合嘴' \
        P:110 H:75 E:110 X:70 G:170 F:50 S:170 W:50 A:120 U:80 M:135
    flap_twice

    pose '03 正前方：眉毛错位、张大嘴、双耳直立' \
        P:90 H:90 E:110 X:70 G:70 F:85 S:130 W:115 A:120 U:80 M:40
    move "$BROW_MS" M:95 G:90 F:120 S:90 W:120 A:127 U:73

    pose '04 右上看：折右耳、抬左眉、压右眉、嘴角下摆' \
        P:70 H:105 E:110 X:100 G:65 F:125 S:135 W:75 A:80 U:120 M:135

    pose '05 右下看：双眉压低、嘴角上扬，快速扇耳和开合嘴' \
        P:70 H:75 E:110 X:70 G:170 F:50 S:170 W:50 A:120 U:80 M:135
    flap_twice

    pose '06 左嘴角单挑：左眉带动，嘴微张，头向左' \
        P:105 H:95 E:110 X:70 G:75 F:120 S:100 W:100 A:130 U:100 M:110
    move "$BROW_MS" A:90 M:135 G:120 F:90

    pose '07 右嘴角单挑：右眉带动，嘴微张，头向右' \
        P:75 H:95 E:110 X:70 G:100 F:100 S:75 W:120 A:100 U:70 M:110
    move "$BROW_MS" U:110 M:135 S:120 W:90

    pose '08 内眉交替：外眉居中，张嘴并抬左内眉' \
        P:90 H:90 E:110 X:70 G:100 S:100 F:130 W:70 A:110 U:90 M:90
    move "$BROW_MS" F:70  W:130 M:120 A:90  U:110
    move "$BROW_MS" F:125 W:75  M:85  A:115 U:85

    pose '09 外眉交替：内眉居中，先抬左外眉' \
        P:90 H:90 E:110 X:70 G:65 S:135 F:100 W:100 A:120 U:100 M:125
    move "$BROW_MS" G:135 S:65  A:100 U:80  M:80
    move "$BROW_MS" G:75  S:125 A:115 U:100 M:125

    pose '10 左右耳快速交替，眉毛和嘴角跟随' \
        P:90 H:90 E:110 X:70 G:100 S:100 F:100 W:100 A:100 U:100 M:135
    for ((i = 0; i < 2; i++)); do
        move "$EAR_MS" E:80  X:70  G:75  S:110 A:118 U:100 M:105
        move "$EAR_MS" E:110 X:100 G:110 S:75  A:100 U:82  M:125
    done
    move "$EAR_MS" E:110 X:70

    pose '11 惊喜抬头：双眉抬高、嘴角上扬、张嘴' \
        P:90 H:105 E:110 X:70 G:60 F:130 S:60 W:130 A:128 U:72 M:50
    move "$BROW_MS" G:85 F:110 S:85 W:110 M:115 A:115 U:85
done

# 只有 ROUNDS 设为有限轮数时，播完才会执行这里。
pose '结束：回静止姿态' "${NEUTRAL[@]}"
BASH

