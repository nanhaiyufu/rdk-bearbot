"""Offline checks for the neck frame and the 1-second DOA choice."""

import unittest

import doa_neck


def fill(aim, theta, count=10, rms=200.0, t0=10.0, step=0.05):
    command = None
    for i in range(count):
        command = aim.push(theta, rms, t0 + i * step)
    return command


class FrameTest(unittest.TestCase):
    def test_up_twenty_degrees_is_channel_h_110(self):
        self.assertEqual(doa_neck.PITCH_HOLD, 110)
        frame = doa_neck.pitch_frame()
        self.assertEqual(frame, "!M,400,H1600")

    def test_yaw_and_pitch_share_one_frame(self):
        # P=120 → 1400 + 30*10 = 1700. Duration 200+15*30 = 650.
        frame = doa_neck.neck_frame(120, 650)
        self.assertEqual(frame, "!M,650,H1600,P1700")

    def test_limits_match_perform_sh(self):
        self.assertEqual(doa_neck.neck_frame(50, 200), "!M,200,H1600,P1000")
        self.assertEqual(doa_neck.neck_frame(130, 900), "!M,900,H1600,P1800")
        with self.assertRaises(ValueError):
            doa_neck.neck_frame(49, 200)
        with self.assertRaises(ValueError):
            doa_neck.neck_frame(131, 200)
        with self.assertRaises(ValueError):
            doa_neck.pitch_frame(pitch=111)


class AimTest(unittest.TestCase):
    def test_stable_side_turns_and_holds_pitch(self):
        aim = doa_neck.NeckAim()
        command = fill(aim, 210)
        self.assertIsNotNone(command)
        self.assertEqual(command["phi"], 210)
        self.assertEqual(command["error"], 30)
        self.assertEqual(command["yaw"], 120)
        self.assertEqual(command["pitch"], 110)
        self.assertEqual(command["duration_ms"], 650)
        self.assertEqual(command["segments"][-1][2], 120)
        self.assertIn("H1600", command["frame"])
        self.assertIn("P1700", command["frame"])

    def test_same_direction_does_not_move_again_until_window_refills(self):
        aim = doa_neck.NeckAim()
        self.assertIsNotNone(fill(aim, 210))
        # Busy through the move, then a new window of the same head-frame angle
        # is a fresh error and may move. A sample during the move is ignored.
        self.assertIsNone(aim.push(210, 200, 10.2))

    def test_small_error_holds(self):
        aim = doa_neck.NeckAim()
        # 10° off the face is under the 15° re-turn gate.
        self.assertIsNone(fill(aim, 190))

    def test_rear_does_not_move(self):
        aim = doa_neck.NeckAim()
        self.assertIsNone(fill(aim, 0))

    def test_scattered_window_does_not_move(self):
        aim = doa_neck.NeckAim()
        command = None
        for i, theta in enumerate([0, 90, 180, 270] * 4):
            command = aim.push(theta, 100, 10.0 + i * 0.05)
        self.assertIsNone(command)

    def test_far_side_clamps_to_forty_degrees(self):
        aim = doa_neck.NeckAim()
        command = fill(aim, 90)  # error -90, clamp to 50
        self.assertEqual(command["yaw"], 50)
        self.assertIn("P1000", command["frame"])
        self.assertIn("H1600", command["frame"])

    def test_flip_reverses_yaw(self):
        aim = doa_neck.NeckAim(sign=-1)
        command = fill(aim, 210)  # error +30, flipped → 60
        self.assertEqual(command["yaw"], 60)

    def test_needs_ten_samples(self):
        aim = doa_neck.NeckAim()
        self.assertIsNone(fill(aim, 210, count=9))

    def test_ease_is_slow_at_both_ends(self):
        segments = doa_neck.ease_move(90, 120)
        self.assertGreaterEqual(len(segments), 3)
        yaws = [90] + [yaw for _frame, _ms, yaw in segments]
        speeds = []
        for (frame, ms, yaw), previous in zip(segments, yaws):
            self.assertIn("H1600", frame)
            speeds.append(abs(yaw - previous) / ms)
        self.assertEqual(yaws[-1], 120)
        self.assertLess(speeds[0], max(speeds))
        self.assertLess(speeds[-1], max(speeds))
        self.assertEqual(sum(ms for _frame, ms, _yaw in segments), 650)

    def test_samples_older_than_one_second_drop_out(self):
        aim = doa_neck.NeckAim()
        for i in range(9):
            self.assertIsNone(aim.push(210, 200, i * 0.05))
        # Newest of those nine is at 0.40 s. One more sample 1.01 s later
        # leaves only itself inside the window, short of the 10-sample gate.
        self.assertIsNone(aim.push(210, 200, 0.40 + 1.01))


if __name__ == "__main__":
    unittest.main()
