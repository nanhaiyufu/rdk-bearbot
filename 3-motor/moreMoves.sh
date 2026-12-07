sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
POSE_MS=1000   # 常规姿态过渡时间，单位 ms
FAST_MS=360    # 折耳、立耳、张嘴、闭嘴的单程时间

stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"

# 停止当前轨迹，保留最后输出的位置。
trap 'printf "%s\n" "!STOP" >&3; printf "\n[停止] 已发送保持当前位置指令。\n"; exit 130' INT

# 把同一段的各路目标打包，固件在同一 PWM 帧启动。
# 参数格式：时长毫秒 通道:角度 通道:角度 ...
move() {
    local ms=$1 token channel angle pulse wait_ms wait_seconds
    local frame="!M,$ms"
    shift

    for token in "$@"; do
        channel=${token%:*}
        angle=${token#*:}

        # 沿用标定坐标：90° = 1400 µs，每度 10 µs。
        pulse=$((1400 + (angle - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    printf '%s\n' "$frame" >&3
    printf '[TX] %s\n' "$frame"

    # 等固件完成这段轨迹，再接下一段。
    wait_ms=$((ms + 120))
    printf -v wait_seconds '%d.%03d' \
        "$((wait_ms / 1000))" "$((wait_ms % 1000))"
    sleep "$wait_seconds"
}

pose() {
    local name=$1
    shift
    printf '\n[动作] %s\n' "$name"
    move "$POSE_MS" "$@"
}

# 张嘴与折耳同步，闭嘴与立耳同步，连做两次。
flap_and_mouth() {
    local repeat
    for ((repeat = 1; repeat <= 2; repeat++)); do
        move "$FAST_MS" M:65  E:80  X:100
        move "$FAST_MS" M:135 E:110 X:70
    done
}

# A/U 左右嘴角，M 嘴巴，G/S 左右外眉，F/W 左右内眉，
# E/X 左右耳，H 颈部俯仰，P 颈部左右转。
neutral=(A:100 U:100 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:90 P:90)
pose '准备：回到静止姿态' "${neutral[@]}"

for ((loop = 1; ; loop++)); do
    printf '\n========== 第 %d 轮 ==========\n' "$loop"

    pose '01 左上看：折左耳、抬右眉、压左眉、嘴角下摆' \
        A:80 U:120 M:135 G:135 S:65 F:75 W:125 E:80 X:70 H:105 P:110

    pose '02 左下看：双眉压低、嘴角上扬，接两次开合嘴和扇耳' \
        A:120 U:80 M:135 G:170 S:170 F:50 W:50 E:110 X:70 H:75 P:110
    flap_and_mouth

    pose '03 正前方：左右眉错位、张大嘴、双耳直立' \
        A:120 U:80 M:40 G:70 S:130 F:85 W:115 E:110 X:70 H:90 P:90

    pose '04 右上看：折右耳、抬左眉、压右眉、嘴角下摆' \
        A:80 U:120 M:135 G:65 S:135 F:125 W:75 E:110 X:100 H:105 P:70

    pose '05 右下看：双眉压低、嘴角上扬，接两次开合嘴和扇耳' \
        A:120 U:80 M:135 G:170 S:170 F:50 W:50 E:110 X:70 H:75 P:70
    flap_and_mouth

    pose '06 左嘴角单挑：右嘴角居中，歪头看左' \
        A:130 U:100 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:95 P:105

    pose '07 右嘴角单挑：左嘴角居中，转头看右' \
        A:100 U:70 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:95 P:75

    pose '08 内眉交替：外眉居中，先左内眉抬、右内眉压' \
        A:100 U:100 M:135 G:100 S:100 F:130 W:70 E:110 X:70 H:90 P:90
    move 700 F:70 W:130

    pose '09 外眉交替：内眉居中，先左外眉抬、右外眉压' \
        A:100 U:100 M:135 G:65 S:135 F:100 W:100 E:110 X:70 H:90 P:90
    move 700 G:135 S:65

    pose '10 双耳交替：头朝前，先折左耳、右耳直立' \
        A:100 U:100 M:135 G:100 S:100 F:100 W:100 E:80 X:70 H:90 P:90
    move 600 E:110 X:100
    move 600 E:80  X:70
    move 600 E:110 X:100

    pose '11 惊喜抬头：双眉抬起、嘴角上扬、张嘴、双耳立直' \
        A:125 U:75 M:55 G:65 S:65 F:125 W:125 E:110 X:70 H:105 P:90
done
BASH
