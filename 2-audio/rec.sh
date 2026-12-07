#!/bin/bash
OUTPUT="record.wav"

# Built-in mic: duplex-audio / ES8326 (card 1, device 0)
CARD=1
DEVICE="plughw:${CARD},0"

# ES8326 defaults leave ADC PGA at 0 → near-silent capture. Boost before record.
amixer -c "$CARD" -q sset 'ADC PGA' 5
amixer -c "$CARD" -q sset 'ADC PGA Gain' 10
amixer -c "$CARD" -q sset 'ADC' 255

# Safe exit (Ctrl+C saves)
cleanup() {
    echo -e "\n\n✅ 录音已停止，文件已保存为 $OUTPUT"
    pkill -SIGINT -f arecord 2>/dev/null
    exit 0
}
trap cleanup SIGINT

echo "使用内置麦录音: $DEVICE (ES8326 card $CARD)"
echo "启动中..."
while true; do
    arecord -D "$DEVICE" -r 16000 -f S16_LE -c 1 \
    --period-size=1024 --buffer-size=4096 "$OUTPUT" > /dev/null 2>&1 &

    REC_PID=$!

    sleep 1
    if ps -p $REC_PID > /dev/null; then
        echo -ne "\r录音中..."
        wait $REC_PID
        break
    else
        kill $REC_PID 2>/dev/null
        echo -ne "\r启动中..."
        sleep 0.5
    fi
done
