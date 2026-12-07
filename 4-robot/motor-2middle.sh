#!/bin/bash

sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
BAUD=115200     # 如果你之前用 9600 跑通，就改成 9600
LOW=900         # 一侧端点，单位 µs
HIGH=2100       # 另一侧端点，单位 µs
CENTER=1500     # SDS2451 的中位
MOVE_MS=3000    # 每个完整单程 3 秒
WAIT=3.2        # 比单程多等 0.2 秒，避免提前换向
CYCLES=5

timeout --foreground -k 1s 3s stty -F "$PORT" "$BAUD" \
    raw cs8 -parenb -cstopb -crtscts -ixon -ixoff clocal -echo

send() {
    local frame=$1
    if ! timeout --foreground -k 1s 3s \
        bash -c 'printf "%s" "$2" > "$1"' _ "$PORT" "$frame"; then
        printf '[ERROR] 串口写入失败或超时\n' >&2
        return 1
    fi
    printf '[TX] X5 已写入 %d 字节\n' "${#frame}"
}

move_all() {
    local target=$1 duration=$2 stage=$3
    local frame='{' physical command

    # 物理口 0–21 → ID 002–023，放进同一帧以同步下发
    for ((physical = 0; physical <= 21; physical++)); do
        printf -v command '#%03dP%04dT%04d!' \
            "$((physical + 2))" "$target" "$duration"
        frame+="$command"
    done
    frame+='}'

    printf '[DEBUG] %s | 22 路目标 %d µs | 移动时间 %d ms\n' \
        "$stage" "$target" "$duration"
    send "$frame"
}

# 按 Ctrl+C 时尝试发出全通道软件停止指令
trap 'printf "\n[DEBUG] 已中断，尝试停止\n"; send "\$DST!" || true; exit 130' INT

move_all "$LOW" "$MOVE_MS" '慢速到起点'
sleep "$WAIT"

# 从低端到高端再回到低端，计为一次完整往返
for ((cycle = 1; cycle <= CYCLES; cycle++)); do
    move_all "$HIGH" "$MOVE_MS" "第 $cycle/$CYCLES 次去程"
    sleep "$WAIT"

    move_all "$LOW" "$MOVE_MS" "第 $cycle/$CYCLES 次回程"
    sleep "$WAIT"
done

move_all "$CENTER" 1500 '慢速回中'
sleep 1.7
printf '[DEBUG] 5 次往返及回中指令已全部发送\n'
BASH
