sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
POSE_MS=560   # 颈部与整组姿态的过渡时间
BROW_MS=300   # 眉毛快速变换
EAR_MS=180    # 折耳或立直的单程时间
GUARD_MS=20   # 每段衔接余量，没有额外停顿

# H/P：颈部俯仰和左右转；E/X：左右耳。
# G/F：左外眉、左内眉；S/W：右外眉、右内眉。
# 每帧只发送这八路。不发送嘴巴和嘴角通道。
CHANNELS=(H P E X G F S W)
declare -A TARGET=(
    [H]=90 [P]=90 [E]=110 [X]=70
    [G]=100 [F]=100 [S]=100 [W]=100
)
declare -A LIMITS=(
    [H]="70 110" [P]="50 130" [E]="70 110" [X]="70 110"
    [G]="30 170" [F]="50 140" [S]="30 170" [W]="50 140"
)

stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"

trap 'printf "\n[停止] 不再发送新目标，最后一段会走完。\n"; exit 130' INT

# 写法：move 时长 通道:角度 ...
# 其余通道沿用上段目标。每次发送固定长度的八路指令。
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
            printf '[ERROR] %s 超出标定范围 %d–%d°\n' "$item" "$low" "$high" >&2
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

    # 固件按 20 ms 一帧取整，上一段完成后直接接下一段。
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

# 双耳一起折起再立直，连续两次。
flap_twice() {
    local i
    for ((i = 0; i < 2; i++)); do
        move "$EAR_MS" E:80  X:100
        move "$EAR_MS" E:110 X:70
    done
}

pose '准备：头回正、眉毛居中、双耳直立' \
    H:90 P:90 G:100 F:100 S:100 W:100 E:110 X:70

for ((round = 1; ; round++)); do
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
done
BASH
