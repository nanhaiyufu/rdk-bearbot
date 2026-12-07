sudo bash <<'BASH'
set -euo pipefail

PORT=/dev/ttyS1
CHANNELS=ABCDEFGHIJKLMNOPQRSTUVWX  # S1 对应 A，S24 对应 X
REFERENCE_US=1400                 # 输入 90° 时的脉宽
US_PER_DEG=10                     # 每度对应的脉宽变化
MOVE_MS=2000                      # 每次移动用 2 秒；调大就更慢

stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"

# Ctrl+C 停止轨迹，舵机会保持最后输出的位置
trap 'printf "%s\n" "!STOP" >&3; exit 130' INT

printf '输入「舵机编号 角度」，例如 21 90。输入 q 退出。\n'

while read -r -p '> ' servo angle extra </dev/tty; do
    [[ "$servo" == q ]] && break

    if [[ ! "$servo" =~ ^[0-9]{1,2}$ ||
          ! "$angle" =~ ^[0-9]{1,3}$ || -n "$extra" ]]; then
        printf '请输入两个整数，例如 21 90。\n'
        continue
    fi

    servo=$((10#$servo))
    angle=$((10#$angle))

    if ((servo < 1 || servo > 24 || angle > 180)); then
        printf '舵机编号应为 1–24，角度应为 0–180。\n'
        continue
    fi

    pulse=$((REFERENCE_US + (angle - 90) * US_PER_DEG))
    if ((pulse < 800 || pulse > 2200)); then
        printf '换算结果 %d µs 超出固件范围 800–2200 µs，未发送。\n' "$pulse"
        continue
    fi

    channel=${CHANNELS:$((servo - 1)):1}
    printf '!M,%d,%s%04d\n' "$MOVE_MS" "$channel" "$pulse" >&3
    printf '[TX] S%d → %d°（%d µs），用时 %d ms\n' \
        "$servo" "$angle" "$pulse" "$MOVE_MS"
done
BASH
