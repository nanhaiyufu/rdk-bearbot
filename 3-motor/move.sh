sudo python3 - <<'PY'
import subprocess
import time

PORT = "/dev/ttyS1"
BEAT_SECONDS = 1.0  # 相邻两个主姿态的启动间隔
POSE_MS = 940       # 主姿态过渡时间
EAR_MS = 180        # 快速折耳或立耳的单程时间
MOUTH_SECONDS = 15  # 只在启动后的前 15 秒开合嘴巴

# 每行角度按下面的顺序填写。
# A/U 左右嘴角，G/S 左右外眉，F/W 左右内眉，
# E/X 左右耳，H 颈部俯仰，P 颈部左右转。
CHANNELS = "A U G S F W E X H P".split()
NEUTRAL = dict(zip(CHANNELS, (100, 100, 100, 100, 100, 100, 110, 70, 90, 90)))
NEUTRAL["M"] = 135  # S13 嘴巴闭合

LIMITS = {
    "A": (60, 140), "U": (60, 140),
    "G": (30, 170), "S": (30, 170),
    "F": (50, 140), "W": (50, 140),
    "E": (70, 110), "X": (70, 110),
    "H": (70, 110), "P": (50, 130), "M": (40, 135),
}

# 每行依次是：动作名、十路角度。
#                                 A    U    G    S    F    W    E    X    H    P
POSES = [
    ("左上打量，折左耳",          (110,  95,  65, 135, 120,  80,  82,  70, 103, 110)),
    ("左下皱眉，嘴角下压",        ( 82, 118,  65,  65,  65,  65, 110,  70,  78, 108)),
    ("回正挑眉，左嘴角单独抬",    (128, 100,  72, 130, 128,  78, 110,  70,  90,  90)),
    ("右上打量，折右耳",          ( 95,  82, 135,  65,  80, 125, 110,  98, 104,  72)),
    ("右下委屈，外眉低内眉高",    ( 85, 115, 148, 148, 130, 130, 110,  70,  79,  74)),
    ("朝前惊喜，双耳快扇",        (125,  75,  60,  60, 125, 125, 110,  70,  98,  90)),
    ("左内眉高，右内眉低",        (115, 100, 100, 100, 132,  65, 110,  70,  90, 100)),
    ("右内眉高，左内眉低",        (100,  85, 100, 100,  65, 132, 110,  70,  90,  80)),
    ("左外眉高，右外眉低",        (122, 100,  58, 145, 100, 100, 110,  70,  94,  98)),
    ("右外眉高，左外眉低",        (100,  77, 145,  58, 100, 100, 110,  70,  94,  82)),
    ("朝前低头，左右耳交替",      (110,  90,  82, 120, 115,  85, 110,  70,  81,  90)),
    ("抬头咧嘴，双眉一起抬",      (128,  72,  62,  62, 128, 128, 110,  70, 105,  90)),
    ("左看歪笑，左右嘴角反向",    (130, 115,  70, 135, 120,  75,  88,  70,  92, 108)),
    ("右看歪笑，交换两侧",        ( 85,  70, 135,  70,  75, 120, 110,  92,  92,  72)),
    ("正面收尾，双耳再快扇",      (118,  82,  78,  78, 116, 116, 110,  70,  90,  90)),
]

def make_frame(ms, targets):
    fields = [f"!M,{ms}"]
    for channel, angle in targets.items():
        low, high = LIMITS[channel]
        if not low <= angle <= high:
            raise ValueError(f"{channel}={angle} 超出标定范围 {low}–{high}")
        pulse = 1400 + (angle - 90) * 10
        fields.append(f"{channel}{pulse:04d}")
    return ",".join(fields)

# 主姿态保持原样，耳朵的小动作只写 E/X，不打断其他关节。
body_events = []
for index, (label, angles) in enumerate(POSES):
    at = index * BEAT_SECONDS
    body_events.append((at, label, make_frame(POSE_MS, dict(zip(CHANNELS, angles)))))

    if index in (5, 14):
        # 双耳同步快扇两次，在下个主姿态前立直。
        for offset, left, right in ((0.10, 82, 98), (0.31, 110, 70),
                                    (0.52, 82, 98), (0.73, 110, 70)):
            body_events.append((at + offset, "", make_frame(EAR_MS, {"E": left, "X": right})))

    if index == 10:
        # 左耳、右耳、再左耳，最后双耳立直。
        for offset, left, right in ((0.10, 82, 70), (0.31, 110, 98),
                                    (0.52, 82, 70), (0.73, 110, 70)):
            body_events.append((at + offset, "", make_frame(EAR_MS, {"E": left, "X": right})))

# 仅加到开场：一秒一次，按大、中、小三种幅度循环。
# M 的数字越小，嘴张得越大。最后一次闭嘴在第 15 秒前完成。
mouth_events = []
openings = (72, 96, 82)
for beat in range(MOUTH_SECONDS):
    mouth_events.append((beat + 0.12, "", make_frame(260, {"M": openings[beat % 3]})))
    mouth_events.append((beat + 0.60, "", make_frame(260, {"M": 135})))

cycle_seconds = len(POSES) * BEAT_SECONDS
if MOUTH_SECONDS > cycle_seconds:
    raise SystemExit("嘴部时长不能超过第一轮时长，请调整 MOUTH_SECONDS。")

body_events.sort(key=lambda event: event[0])
first_round = sorted(body_events + mouth_events, key=lambda event: event[0])

subprocess.run([
    "stty", "-F", PORT, "9600", "raw", "cs8", "-parenb", "-cstopb",
    "-crtscts", "-ixon", "-ixoff", "clocal", "-echo",
], check=True)

with open(PORT, "wb", buffering=0) as serial:
    def send(frame):
        data = (frame + "\n").encode("ascii")
        if serial.write(data) != len(data):
            raise OSError("串口指令未完整写入")

    try:
        send(make_frame(1000, NEUTRAL))
        time.sleep(1.15)

        start = time.monotonic()
        cycle = 0
        while True:
            print(f"\n[第 {cycle + 1} 轮]", flush=True)
            events = first_round if cycle == 0 else body_events

            for at, label, frame in events:
                deadline = start + cycle * cycle_seconds + at
                delay = deadline - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                send(frame)
                if label:
                    print(f"[{at:04.1f}s] {label}", flush=True)

            cycle += 1

    except KeyboardInterrupt:
        send("!STOP")
        print("\n[停止] 已请求保持当前位置。")
PY

