"""Turn the bear neck toward a ListenGo azimuth.

Motor frames match ../3-motor/facialMotion.sh and perform.sh:
90° = 1400 µs, 10 µs per degree, channel letter + 4-digit pulse.
H is neck pitch (S8). P is neck yaw (S16).
Labeled poses there use a larger H to look up (H:105) and a smaller H
to look down (H:75), so +20° from the 90° rest is H:110.
Only H and P are sent, so the mouth, brows and ears stay where they are.
"""

import math

PITCH_CHANNEL = "H"
YAW_CHANNEL = "P"
PITCH_REST = 90
HEAD_UP = 20
PITCH_HOLD = PITCH_REST + HEAD_UP  # 110, the perform.sh upper stop
PITCH_LIMIT = (70, 110)
YAW_REST = 90
YAW_LIMIT = (50, 130)  # ±40° from rest, same as perform.sh
REFERENCE_US = 1400
US_PER_DEG = 10
PULSE_LIMIT = (800, 2200)

WINDOW_S = 1.0
MIN_SAMPLES = 10
BIN_DEG = 5
CLUSTER_DEG = 10
CLUSTER_SHARE = 0.5
REARM_DEG = 15
MOVE_MS_MIN = 200
MOVE_MS_MAX = 900
EASE_STEPS = 6


def pulse(angle):
    return REFERENCE_US + (angle - 90) * US_PER_DEG


def _check(channel, angle, limits):
    lo, hi = limits
    if angle < lo or angle > hi:
        raise ValueError("%s %s° is outside %s–%s" % (channel, angle, lo, hi))
    width = pulse(angle)
    if width < PULSE_LIMIT[0] or width > PULSE_LIMIT[1]:
        raise ValueError("%s pulse %s µs is outside 800–2200" % (channel, width))
    return width


def neck_frame(yaw, duration_ms, pitch=PITCH_HOLD):
    """One PWM frame: hold pitch up and move yaw. Other joints are omitted."""
    duration_ms = int(duration_ms)
    yaw = int(yaw)
    pitch = int(pitch)
    if duration_ms < 20 or duration_ms > 60000:
        raise ValueError("duration %s ms is outside 20–60000" % duration_ms)
    hp = _check(PITCH_CHANNEL, pitch, PITCH_LIMIT)
    pp = _check(YAW_CHANNEL, yaw, YAW_LIMIT)
    return "!M,%d,%s%04d,%s%04d" % (
        duration_ms, PITCH_CHANNEL, hp, YAW_CHANNEL, pp)


def pitch_frame(duration_ms=400, pitch=PITCH_HOLD):
    """Lift the head without touching yaw."""
    duration_ms = int(duration_ms)
    pitch = int(pitch)
    if duration_ms < 20 or duration_ms > 60000:
        raise ValueError("duration %s ms is outside 20–60000" % duration_ms)
    hp = _check(PITCH_CHANNEL, pitch, PITCH_LIMIT)
    return "!M,%d,%s%04d" % (duration_ms, PITCH_CHANNEL, hp)


def wrap180(deg):
    return (deg + 180) % 360 - 180


def _snap(theta):
    snapped = int(math.floor(float(theta) / BIN_DEG + 0.5)) * BIN_DEG
    return snapped % 360


def consensus(samples):
    """RMS-weighted mode of (theta, rms) pairs.

    Returns the 5° bin of the winning ±10° cluster when that cluster holds
    at least half the weight and there are enough samples. Otherwise None.
    """
    if len(samples) < MIN_SAMPLES:
        return None
    bins = [0.0] * (360 // BIN_DEG)
    for theta, rms in samples:
        if rms <= 0:
            continue
        bins[_snap(theta) // BIN_DEG] += float(rms)
    total = sum(bins)
    if total <= 0:
        return None
    peak = max(range(len(bins)), key=lambda i: bins[i])
    radius = CLUSTER_DEG // BIN_DEG
    cluster = [(peak + offset) % len(bins) for offset in range(-radius, radius + 1)]
    if sum(bins[i] for i in cluster) < CLUSTER_SHARE * total:
        return None
    sin_sum = 0.0
    cos_sum = 0.0
    for index in cluster:
        ang = math.radians(index * BIN_DEG)
        sin_sum += bins[index] * math.sin(ang)
        cos_sum += bins[index] * math.cos(ang)
    deg = math.degrees(math.atan2(sin_sum, cos_sum)) % 360
    return _snap(deg)


def move_ms(delta_deg):
    ms = 200 + 15 * abs(int(delta_deg))
    if ms < MOVE_MS_MIN:
        return MOVE_MS_MIN
    if ms > MOVE_MS_MAX:
        return MOVE_MS_MAX
    return ms


def _smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def ease_move(start, target, pitch=PITCH_HOLD):
    """Split one yaw move into equal-time slices on a smoothstep.

    The first and last slices cover fewer degrees than the middle, so the
    servo speeds up after it starts and slows down before the target.
    A new frame replaces a trajectory that is still running, so the caller
    waits out each slice before sending the next. Returns (frame, ms, yaw).
    """
    start = int(start)
    target = int(target)
    delta = target - start
    if delta == 0:
        return []
    total = move_ms(delta)
    base, extra = divmod(total, EASE_STEPS)
    raw = []
    for i in range(1, EASE_STEPS + 1):
        if i == EASE_STEPS:
            angle = target
        else:
            angle = int(round(start + delta * _smoothstep(i / EASE_STEPS)))
            lo, hi = (start, target) if start < target else (target, start)
            if angle < lo:
                angle = lo
            elif angle > hi:
                angle = hi
        ms = base + (1 if i <= extra else 0)
        raw.append((angle, ms))
    merged = []
    carry = 0
    for angle, ms in raw:
        if merged and merged[-1][0] == angle:
            merged[-1][1] += ms
        elif not merged and angle == start:
            carry += ms
        else:
            merged.append([angle, ms + carry])
            carry = 0
    if carry and merged:
        merged[-1][1] += carry
    segments = []
    for angle, ms in merged:
        if ms < 20:
            ms = 20
        segments.append((neck_frame(angle, ms, pitch), ms, angle))
    return segments


class NeckAim:
    """Decide one yaw target from the last 1 second, and hold pitch at +20°."""

    def __init__(self, sign=1, yaw=YAW_REST):
        if sign not in (1, -1):
            raise ValueError("sign must be +1 or -1")
        self.sign = sign
        self.yaw = int(yaw)
        self.samples = []
        self.busy_until = 0.0

    def push(self, theta, rms, now):
        """Return a neck frame when the head should move, else None."""
        if now < self.busy_until:
            return None
        self.samples = [
            item for item in self.samples if now - item[0] <= WINDOW_S]
        self.samples.append((now, _snap(theta), float(rms)))
        phi = consensus([(theta, weight) for _, theta, weight in self.samples])
        if phi is None or phi == 0:
            return None
        error = wrap180(phi - 180)
        target = self.yaw + self.sign * error
        lo, hi = YAW_LIMIT
        if target < lo:
            target = lo
        elif target > hi:
            target = hi
        target = int(target)
        if abs(target - self.yaw) < REARM_DEG:
            return None
        segments = ease_move(self.yaw, target)
        duration = sum(ms for _, ms, _ in segments)
        self.yaw = target
        self.samples = []
        self.busy_until = now + duration / 1000.0
        return {
            "phi": phi,
            "error": error,
            "yaw": target,
            "pitch": PITCH_HOLD,
            "duration_ms": duration,
            "frame": segments[-1][0],
            "segments": segments,
        }
