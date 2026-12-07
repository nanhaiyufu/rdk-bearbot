# Q1 → 地瓜 路线A 首验工具（只读监听）

用途：验证 **Q1 主动给地瓜发消息** 这条方向。只订阅 Q1 出厂广播的话题（语音识别 `/aima/agent/asr_result`、摸头 `/aima/hal/touch/state`），**不发布任何话题、不调用任何控制服务**，对机器人零风险。

部署目录：`/home/sunrise/doc/4-robot/custom/listen`。

## 用法

```bash
cd /home/sunrise/doc/4-robot/custom/listen
./start.sh                      # 只读检查：链路 + GetMcAction 服务发现 + /aima/ 话题清单
./start.sh --echo --seconds 60  # 听 60 秒；期间先唤醒 Q1（"你好启仔"），再说一句话
./start.sh --echo               # 一直听，Ctrl+C 退出
```

## 验收判据

- `--check` 输出 `CHECK_OK` 且列出 `/aima/` 话题 → DDS 发现正常。
- `--echo` 期间对 Q1 说话，终端出现 `FIRST_MESSAGE_OK` 和 `ASR FINAL | <你说的话>` → **"Q1→地瓜"真机打通**。
- 摸一下 Q1 头，出现 `TOUCH sensor=1 event=N` → 事件方向也通。
- 打通后即可跑 `tmp/q1_face_bridge.py`（ASR 关键词→表情映射已内置）看熊头联动。

## 退出码

| 码 | 含义 |
|---|---|
| 0 | 成功（echo：至少收到一条消息） |
| 2 | BLOCKED：eth0 carrier≠1，或 8 秒内没发现 GetMcAction 服务 |
| 3 | 到时/中断时一条消息都没收到 |

## 排查表

| 现象 | 方向 |
|---|---|
| carrier=0 | 网线 / 两端端口 / PHY 自协商（见 docs/12 §2，不能断定是 Q1 腰口问题） |
| 有链路、无服务无话题 | APP 开发者模式未开（开启失维保，先问主办方）；`ROS_DOMAIN_ID` 必须 0；FastDDS `interfaceWhiteList` 要含 X5 的 10.1.1.99（X5 同时有 WiFi 时尤其要设，见 docs/11 §3） |
| 有话题、无 ASR | Q1 没被唤醒（先"你好启仔"）；识别可能需要联网 |
| 有 ASR 无 TOUCH | 摸头部（sensor_id=1），事件是触发式上报，不摸就没有 |

## 边界声明

本工具与 `q1_face_bridge.py` 的接收方向都不向 Q1 发送任何指令。走路/TTS 等下发方向是另外的工具（`custom/walk`、`custom/play_tts`）。

## 核验记录

2026-12-06 部署核验：三文件上传至板端 `/home/sunrise/doc/4-robot/custom/listen`，sha256 回读全部匹配；板上 `bash -n`、`python3 -m py_compile` 通过；本机 8 项离线测试通过（桩 rclpy）。

**真机核验（链路已恢复，eth0 carrier=1）**：
- `./start.sh --check` 退出码 0：`CHECK_OK`，发现 **44 个 `/aima/` 话题**（含 asr_result、touch/state、bms/state，另有 semantic_intent、face_info 等文档未列的话题）。开发者模式已生效。
- `--echo --seconds 15`：无人对 Q1 说话/触摸，0 条消息、退出码 3（触发式话题的预期行为，非故障）。
- 被动证据：`ros2 topic echo /aima/hal/bms/state --once` 收到真实电池数据（79%、51.47V、放电 1.96A）——**"Q1→地瓜"数据方向已在真机打通**。
- 待现场完成：对 Q1 说"你好启仔 + 一句话"，确认 `ASR FINAL` 文本行；摸头确认 `TOUCH sensor=1`。
- 证据：`tmp/q1_listen_deploy_20261206.json`、`tmp/q1_listen_echo15_20261206.json`、`tmp/q1_listen_passive_probe_20261206.json`。