#!/usr/bin/env python3
"""Point the bear head at a ListenGo azimuth and publish that degree.

Yaw and pitch use the same serial frame as ../3-motor/:
  /dev/ttyS1, 9600 8N1, !M,<ms>,H<pulse>,P<pulse>
H is pitch. Looking up increases H, so +20° from rest is H:110.
P is yaw, limited to 50–130 (±40°). A turn speeds up after it starts
and slows down again as it reaches the target. Other face joints are not sent.

    source /opt/ros/humble/setup.bash
    python3 head_turn.py              # publish DOA, print frames, do not move
    python3 head_turn.py --move       # also open /dev/ttyS1 and move
    python3 head_turn.py --move --flip

The neck moves only with --move. Without it the frames are printed and
/dev/ttyS1 stays closed. Every RMS-gated estimate is also published as
std_msgs/Int32 on /doa/degree: 0° is the back of the head, 180° is
straight ahead, in steps of 5.

The six-channel stream is used only to estimate azimuth. Nothing is written to disk.
"""

import argparse
import sys
import threading
import time

import serial

import doa_neck
from serial_reader import (
    DEFAULT_AUDIO_PORT,
    DEFAULT_CONTROL_PORT,
    SerialMessageReader,
)

MOTOR_PORT = "/dev/ttyS1"
MOTOR_BAUD = 9600
DOA_TOPIC = "/doa/degree"


class NeckPort:
    def __init__(self, port, dry_run):
        self.port = port
        self.dry_run = dry_run
        self.conn = None
        self._write_lock = threading.Lock()
        self._generation = 0
        self._generation_lock = threading.Lock()

    def open(self):
        if self.dry_run:
            print("dry-run: not opening %s" % self.port)
            return
        self.conn = serial.Serial(
            self.port, MOTOR_BAUD,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        print("neck port %s open" % self.port)

    def send(self, frame):
        print("[TX] %s" % frame, flush=True)
        with self._write_lock:
            if self.dry_run or self.conn is None:
                return
            self.conn.write((frame + "\n").encode())
            self.conn.flush()

    def play(self, segments):
        """Send each slice only after the previous one has had its full time.

        The neck controller replaces a trajectory that is still running, so
        the slices of one ease cannot be written back to back.
        """
        with self._generation_lock:
            self._generation += 1
            generation = self._generation

        def run():
            for frame, duration_ms, _yaw in segments:
                with self._generation_lock:
                    if generation != self._generation:
                        return
                self.send(frame)
                deadline = time.monotonic() + duration_ms / 1000.0
                while True:
                    with self._generation_lock:
                        if generation != self._generation:
                            return
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    time.sleep(min(0.02, remaining))

        threading.Thread(target=run, name="neck-ease", daemon=True).start()

    def stop(self):
        """Hold the last commanded position, same as the 3-motor Ctrl+C trap."""
        with self._generation_lock:
            self._generation += 1
        if self.dry_run or self.conn is None or not self.conn.is_open:
            return
        with self._write_lock:
            self.conn.write(b"!STOP\n")
            self.conn.flush()

    def close(self):
        if self.conn is not None and self.conn.is_open:
            self.conn.close()
        self.conn = None


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Publish ListenGo DOA degrees and, with --move, turn the neck")
    parser.add_argument("--move", action="store_true",
                        help="send frames to the neck. Default prints frames only")
    parser.add_argument("--flip", action="store_true",
                        help="reverse yaw if the head turns away from the sound")
    parser.add_argument("--motor-port", default=MOTOR_PORT)
    parser.add_argument("--topic", default=DOA_TOPIC,
                        help="std_msgs/Int32 topic for the azimuth in degrees")
    parser.add_argument("-p", "--control-port", default=DEFAULT_CONTROL_PORT)
    parser.add_argument("--raw-audio-port", default=DEFAULT_AUDIO_PORT)
    parser.add_argument("-b", "--baudrate", type=int, default=115200)
    args = parser.parse_args(argv)

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Int32
    except ImportError:
        print("rclpy is not available. Source /opt/ros/humble/setup.bash first.",
              file=sys.stderr)
        return 1

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("head_doa")
    publisher = node.create_publisher(Int32, args.topic, 10)
    spin = threading.Thread(
        target=rclpy.spin, args=(node,), name="doa-spin", daemon=True)
    spin.start()

    aim = doa_neck.NeckAim(sign=-1 if args.flip else 1)
    neck = NeckPort(args.motor_port, dry_run=not args.move)
    reader = SerialMessageReader(
        args.control_port, args.raw_audio_port, args.baudrate, pcm_file=None)

    def on_doa(angle, rms, now):
        message = Int32()
        message.data = int(angle)
        publisher.publish(message)
        try:
            command = aim.push(angle, rms, now)
        except Exception as exc:
            print("doa decision failed: %s" % exc)
            return
        if command is None:
            return
        print("phi=%s° error=%s° yaw P=%s° pitch H=%s°" % (
            command["phi"], command["error"], command["yaw"], command["pitch"]))
        neck.play(command["segments"])

    reader.on_doa = on_doa
    try:
        neck.open()
        neck.send(doa_neck.pitch_frame())
        if not reader.open_serial():
            return 1
        print("publishing %s (std_msgs/Int32). "
              "0° is the back of the head, 180° is straight ahead. "
              "head pitch is held at %s° (up %s°)%s. q then Enter quits." % (
                  args.topic, doa_neck.PITCH_HOLD, doa_neck.HEAD_UP,
                  "" if args.move else "; neck serial is closed"))
        reader.read_messages()
    except KeyboardInterrupt:
        print("\nstopping")
        reader.running = False
    finally:
        neck.stop()
        reader.running = False
        try:
            reader.send_stop_original_audio()
        except Exception:
            pass
        neck.close()
        reader.close_serial()
        if rclpy.ok():
            rclpy.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
    return 0


if __name__ == "__main__":
    sys.exit(main())
