# 开发 PC：发送文本让机器人 TTS 播报

调用机器人服务 `/aimdk_5Fmsgs/srv/PlayTts`，把文字交给板端 TTS 播报。

> 成功仅表示请求进入播报队列，不代表语音已播完。无网时无法播报未缓存的新文本。

## 用法

```bash
cd /home/sunrise/doc/4-robot/custom/play_tts

./start.sh "你好，我是启元机器人"

# 不打断同优先级播报（排队）
./start.sh "下一句" --no-interrupt

# 指定优先级（默认 interaction = L6）
./start.sh "注意安全" --priority warning
```

也可在已 `source` ROS + SDK 的环境中直接调用：

```bash
python3 play_tts.py "你好"
python3 play_tts.py --text "你好" --domain custom_play_tts
```

## 作为函数导入

```python
from play_tts import speak

ok = speak("你好，我是启元机器人")
```

## 前提

1. 机器人已开**开发者模式**，本机与机器人 DDS 互通。
2. 本机已 `source` SDK：`q1-sdk-v1.1.8.0/install/setup.bash`（`start.sh` 会自动 source）。
3. `ros2 service list | grep PlayTts` 能看到服务。
