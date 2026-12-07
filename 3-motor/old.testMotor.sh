#!/usr/bin/env bash
set -euo pipefail

port=/dev/ttyS$1
echo $port
baud=115200

stty -F "$port" "$baud" raw cs8 -cstopb -parenb -crtscts -ixon -ixoff -echo
exec 3>"$port"

trap 'printf "%s" "\$DST:0!" >&3' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# 先用 1 秒走到中位测试值
printf '%s' '#000P1500T1000!' >&3
sleep 1.2

while true; do
    # 每次移动用 800 ms，等 1 秒再发下一条
    printf '%s' '#000P1450T0800!' >&3
    sleep 1
    printf '%s' '#000P1550T0800!' >&3
    sleep 1
done
