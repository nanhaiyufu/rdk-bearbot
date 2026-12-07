# q1_joint_web — Q1 上身关节实时监视网页（只读）

跑在 RDK X5 上，订阅 Q1 的 `/upper_body_joint_states`，浏览器实时看
肩/肘/腰共 10 个上身关节的角度。**全程只读**：不发布话题、不调服务、
不下发任何指令（与 `custom/listen` 同一安全边界）。

## 用法

```bash
cd /home/sunrise/doc/4-robot/custom/joint_web
./start.sh                 # 监听 0.0.0.0:8082
./start.sh --port 9000     # 换端口
./start.sh --no-ros        # 离线调页面（不订阅，永远"等待首帧"）
```

浏览器打开 `http://192.168.8.61:8082/`：

- **正视图**火柴人：肩 roll（侧张）+ 肘弯曲投影；
- **侧视图**火柴人：肩 pitch（前后摆）+ 肘弯曲；
- **角度表**：10 个关节，度 + ±180° 条形指示；
- 每秒刷新 `/api/joints`（JSON，也给别的程序用）。

## 实测注意（2026-12-06）

| 项 | 事实 |
|---|---|
| 真实话题 | `/upper_body_joint_states`（文档写的 `/aima/hal/joint/state` 不存在） |
| 消息类型 | `sensor_msgs/msg/JointState`，发布者 `legged_odom_node` |
| QoS | BEST_EFFORT，须用 sensor_data 配置订阅 |
| 频率 | 持续订阅时连续上报（实测最新帧 0.01 秒前，真实时）；一次性 `ros2 topic echo` 反而难收到，勿据此判断"慢速" |
| 字段 | 只有 `position`（rad）；velocity/effort 为空 |
| 关节名 | left/right_shoulder_pitch/roll/yaw_joint、left/right_elbow_joint、waist_roll/yaw_joint |

## 排查

| 现象 | 检查 |
|---|---|
| 页面"等待首帧"超过 1 分钟 | `cat /sys/class/net/eth0/carrier` 应为 1；Q1 是否开机；`ros2 topic list \| grep upper_body` |
| 页面"服务不可达" | 进程是否在跑：`pgrep -af joint_web`；端口是否被占 |
| 角度一直不变 | 机器人没动就是不变；掰一下手臂（放松状态）看下一帧 |

## 核验记录

- 2026-12-06 本地：`py_compile` 通过；离线测试 11 项全过（scratch/test_joint_web.py，
  含只读静态断言：源码不含 `create_publisher` / `call_async` / `.call(`；JS node --check 通过）。
- 2026-12-06 部署：`custom/joint_web` 三文件 sha256 一致；板上 `bash -n` / `py_compile` 通过；
  systemd 服务 `joint-web` active（开机自启，Restart=on-failure）。
- 2026-12-06 真机验证：板上与 Windows 侧均可访问 `http://192.168.8.61:8082/`；
  `/api/joints` 收到真实关节帧（frames=504，age_s=0.01，10 关节，
  左肩 roll +14.4° / 右肩 roll −14.5°）。证据：`tmp/q1_joint_web_deploy_20261206.json`。
- 2026-12-06 修复：rclpy 自装的 SIGTERM 只关 context 不退进程，曾致 systemd 停止挂 90s；
  现主线程接管 SIGTERM/SIGINT 干净退出，unit 加 `TimeoutStopSec=15` 兜底。
  复验：restart 秒级完成，重启后帧龄 0.02s，Windows 侧页面/接口均正常。