sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
MOVE_MS=1200  # 悲伤 / 愤怒 / 中性的切换时长，改成 2000 就更慢
POSE_MS=1000  # 常规姿态过渡时间，单位 ms
FAST_MS=360   # 折耳、立耳、张嘴、闭嘴的单程时间

# 先打开，再设串口。只 stty 再 open 时，打开动作会把波特率设回去。
exec 3>"$PORT"
stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo -hupcl

# Ctrl+C 请求停止当前轨迹，舵机保持当时的位置。
trap 'printf "%s\n" "!STOP" >&3; printf "\n[停止] 已发送保持当前位置指令。\n"; exit 130' INT

# 把同一段的各路目标打包，固件在同一 PWM 帧启动。
# 参数：时长毫秒  sync|async  通道:角度 ...
# sync 等这段走完再返回，给后面还有下一步的动作用。
# async 发出就返回；外层间隔最短 3 秒，长于单帧时长，不会截断最后一帧。
move() {
    local ms=$1 sync=$2 token channel angle pulse wait_ms wait_seconds
    local frame="!M,$ms"
    shift 2

    for token in "$@"; do
        channel=${token%:*}
        angle=${token#*:}

        # 沿用标定换算：90° = 1400 µs，每度 10 µs。
        pulse=$((1400 + (angle - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    printf '%s\n' "$frame" >&3
    printf '[TX] %s\n' "$frame"

    if [[ $sync == sync ]]; then
        wait_ms=$((ms + 120))
        printf -v wait_seconds '%d.%03d' \
            "$((wait_ms / 1000))" "$((wait_ms % 1000))"
        sleep "$wait_seconds"
    fi
}

# A/U 左右嘴角，M 嘴巴，G/S 左右外眉，F/W 左右内眉，
# E/X 左右耳，H 颈部俯仰，P 颈部左右转。
# 悲伤 / 愤怒仍用原来的眉角度，其余关节回到静止，避免上一个全身动作残留。
rest=(A:100 U:100 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:90 P:90)

act_sad() {
    move "$MOVE_MS" async \
        A:100 U:100 M:135 G:115 S:115 F:125 W:125 E:110 X:70 H:90 P:90
}

act_angry() {
    move "$MOVE_MS" async \
        A:100 U:100 M:135 G:85 S:85 F:75 W:75 E:110 X:70 H:90 P:90
}

act_neutral() {
    move "$MOVE_MS" async "${rest[@]}"
}

# 张嘴与折耳同步，闭嘴与立耳同步，连做两次。最后一帧交给外层间隔。
flap_and_mouth() {
    local repeat
    for ((repeat = 1; repeat <= 2; repeat++)); do
        move "$FAST_MS" sync M:65 E:80 X:100
        if ((repeat == 2)); then
            move "$FAST_MS" async M:135 E:110 X:70
        else
            move "$FAST_MS" sync M:135 E:110 X:70
        fi
    done
}

act_look_up_left() {
    move "$POSE_MS" async \
        A:80 U:120 M:135 G:135 S:65 F:75 W:125 E:80 X:70 H:105 P:110
}

act_look_down_left() {
    move "$POSE_MS" sync \
        A:120 U:80 M:135 G:170 S:170 F:50 W:50 E:110 X:70 H:75 P:110
    flap_and_mouth
}

act_front() {
    move "$POSE_MS" async \
        A:120 U:80 M:40 G:70 S:130 F:85 W:115 E:110 X:70 H:90 P:90
}

act_look_up_right() {
    move "$POSE_MS" async \
        A:80 U:120 M:135 G:65 S:135 F:125 W:75 E:110 X:100 H:105 P:70
}

act_look_down_right() {
    move "$POSE_MS" sync \
        A:120 U:80 M:135 G:170 S:170 F:50 W:50 E:110 X:70 H:75 P:70
    flap_and_mouth
}

act_left_smile() {
    move "$POSE_MS" async \
        A:130 U:100 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:95 P:105
}

act_right_smile() {
    move "$POSE_MS" async \
        A:100 U:70 M:135 G:100 S:100 F:100 W:100 E:110 X:70 H:95 P:75
}

act_inner_brow() {
    move "$POSE_MS" sync \
        A:100 U:100 M:135 G:100 S:100 F:130 W:70 E:110 X:70 H:90 P:90
    move 700 async F:70 W:130
}

act_outer_brow() {
    move "$POSE_MS" sync \
        A:100 U:100 M:135 G:65 S:135 F:100 W:100 E:110 X:70 H:90 P:90
    move 700 async G:135 S:65
}

act_ears() {
    move "$POSE_MS" sync \
        A:100 U:100 M:135 G:100 S:100 F:100 W:100 E:80 X:70 H:90 P:90
    move 600 sync E:110 X:100
    move 600 sync E:80 X:70
    move 600 async E:110 X:100
}

act_surprise() {
    move "$POSE_MS" async \
        A:125 U:75 M:55 G:65 S:65 F:125 W:125 E:110 X:70 H:105 P:90
}

names=()
funcs=()
add() {
    names+=("$1")
    funcs+=("$2")
}

add '悲伤' act_sad
add '愤怒' act_angry
add '中性' act_neutral
add '01 左上看' act_look_up_left
add '02 左下看' act_look_down_left
add '03 正前方' act_front
add '04 右上看' act_look_up_right
add '05 右下看' act_look_down_right
add '06 左嘴角单挑' act_left_smile
add '07 右嘴角单挑' act_right_smile
add '08 内眉交替' act_inner_brow
add '09 外眉交替' act_outer_brow
add '10 双耳交替' act_ears
add '11 惊喜抬头' act_surprise

count=${#funcs[@]}
printf '先回到静止姿态，再随机播放 %d 个表情和动作。相邻两次不重复，间隔 3～6 秒。Ctrl+C 停止。\n' \
    "$count"
printf '[动作] 静止\n'
move "$POSE_MS" sync "${rest[@]}"

prev=-1
while true; do
    idx=$((RANDOM % count))
    while ((idx == prev)); do
        idx=$((RANDOM % count))
    done
    prev=$idx

    printf '\n[动作] %s\n' "${names[$idx]}"
    "${funcs[$idx]}"

    delay=$((3 + RANDOM % 4))
    printf '[等待] %d 秒后切换\n' "$delay"
    sleep "$delay"
done
BASH
