# rdk-bearbot

Programs for a teddy-bear robot, running on a D-Robotics RDK X5. The X5 runs the vision models, drives the bear-head servos, and is the ROS2 client that talks to the robot body.

## Board

This repository is for one board: the **RDK X5** (8GB).

- TogetheROS (`tros.b`) on ROS2 Humble
- GS130W stereo camera, with body, face, and hand models for person following
- Serial servos on the X5 for the bear head: neck, brows, mouth, and ears
- A six-microphone array on the X5, used to turn the head toward a voice

Walking, speech playback, and joint state stay on the robot. Code in this tree calls those services from the X5. It does not reimplement the robot's motion stack.

The vendor motion SDK is a local checkout only. Put it at `4-robot/q1-sdk-v1.1.8.0/` on the machine that builds the clients. That directory is gitignored and is not part of this repository.

## Layout

| Path | What it does |
| --- | --- |
| `1-camera/` | Person follow on the X5: GS130W capture, detection, follow policy, `/cmd_vel`, and espeak-ng prompts. See `1-camera/README.md`. |
| `2-audio/` | Direction of arrival from the six-mic array, then turn the bear head toward the sound. See `2-audio/docs/head-turn.md`. |
| `3-motor/` | Shell scripts that drive the local facial servos on `/dev/ttyS1`. |
| `4-robot/custom/` | X5 clients for the robot body: listen to speech and touch, short walks, look toward a raised arm, move the mouth while speech plays, a joint monitor page, TTS, and shutdown helpers. See `4-robot/custom/README.md`. |
| `5-interaction/` | Notes for the interaction design (talk, follow, raise a hand). Not a running program yet. |

## Follow on the X5

Build and run from `1-camera/` after sourcing TogetheROS and the workspace overlays. Details and the Stereonet checks are in `1-camera/README.md`.

```bash
cd 1-camera
source /opt/tros/humble/setup.bash
source third_party/mipi_cam_ws/install/setup.bash
source install/setup.bash
ros2 launch follow_bringup follow_system_test.launch.py
```

An OK gesture above the shoulder, within 3 m, locks a person. Palm cancels. The follow stack publishes `/cmd_vel`. The robot body does not execute that topic directly. `4-robot/custom/walk/` is the client that asks the robot to walk.

The test launch previews video at `http://<board-ip>:8000/`.
