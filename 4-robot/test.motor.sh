#/bin/bash

sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
BAUD=9600
CENTER_ANGLE=90
DELAY_SECONDS=0.15
CHANNELS=ABCDEFGHIJKLMNOPQRSTUVWXYZ
CHANNEL_COUNT=24

# 新板 USART3 使用 9600 / 8N1，关闭软硬件流控
stty -F "$PORT" "$BAUD" raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"

# S1–S24 对应 A–X。每条指令保留 $ 和 #，末尾不加换行。
for ((index = 0; index < CHANNEL_COUNT; index++)); do
    channel=${CHANNELS:index:1}
    printf -v frame '$%s%03d#' "$channel" "$CENTER_ANGLE"
    printf '%s' "$frame" >&3
    printf '[TX] S%-2d | %s\n' "$((index + 1))" "$frame"
    sleep "$DELAY_SECONDS"
done

printf '[DEBUG] 24 路回中指令已发送。\n'
BASH
