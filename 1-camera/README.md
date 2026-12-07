# 人体跟随系统（RDK X5 + GS130W）

文档：`docs/requirements.md`、`docs/design.md`（v0.3）。

本期：**感知 + 策略 + espeak-ng TTS**；发布 `/cmd_vel`，底盘后续对接。

## 编译

```bash
cd /home/sunrise/doc/1-camera
source /opt/tros/humble/setup.bash
colcon build --packages-select follow_msgs follow_manager voice_alert follow_bringup
source install/setup.bash
```

## 运行

须在工作区根目录（保证 `config/` 模型链接可用）：

```bash
cd /home/sunrise/doc/1-camera
source /opt/tros/humble/setup.bash
source third_party/mipi_cam_ws/install/setup.bash   # FOV/cal_alpha 修复 overlay
source install/setup.bash
# 或: source source_overlay.bash
export FOLLOW_WS_ROOT=/home/sunrise/doc/1-camera
```

**测试模式（Web 预览 http://&lt;板IP&gt;:8000 ，可录包）：**

```bash
ros2 launch follow_bringup follow_system_test.launch.py
# 录包：
# ros2 launch follow_bringup follow_system_test.launch.py enable_bag:=true
```

**生产模式（systemd 亦用此 launch）：**

```bash
ros2 launch follow_bringup follow_system.launch.py
```

## 手势

- **OK（过肩）**：锁定并跟随（距离 ≤ 3 m）
- **Palm（过肩）**：取消（优先于 OK）
- 跟丢后须再 OK；允许新人 OK

## systemd（可选）

```bash
sudo cp src/follow_bringup/systemd/follow-system.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now follow-system.service
```

## 主要话题

| 话题 | 说明 |
| --- | --- |
| `/cmd_vel` | 速度指令（本期无底盘执行） |
| `/follow_manager/status` | 状态机 / 锁定 id / 距离 |
| `/voice_alert/event` | TTS 事件 |
| `/StereoNetNode/stereonet_depth` | 深度 |
| `/hobot_mono2d_body_detection` | 人体/人脸/手 |
| `/hobot_hand_gesture_detection` | 手势 |

## Stereonet 排障（GS130W）

若日志反复出现 `top is not left image`：

1. 对调通道再启：`mipi_channel:=0 mipi_channel2:=2`（或改回 `2/0`）
2. Stereonet 需要上下拼接时用：`dual_combine:=1`
3. 确认标定：`SC132gs_dual_calibration.yaml` 是否匹配本模组；日志若有 `Target FOV 0.00°` 说明 GDC/标定未生效，需模组专用标定或 EEPROM 方案
4. **切勿热插拔** MIPI 排线

检测主视觉默认订阅 `/image_left_raw`；Web 默认同左目。

## 当前联调状态（2026-11-24）

- 已跑通：左目裁切 `/follow/left_image`、mono2d 人体检测、`follow_manager` 状态、`voice_alert`、JPEG/Web 编码
- Stereonet 仍可能报 `top is not left image`（通道/模组标定）；深度可用前先按上文排障
- 测试预览：`http://<板IP>:8000/`

## 修复 Web 无画面 / Stereonet `top is not left image`

### Web 无流
1. 板端确认：`curl --noproxy \'*\' -I http://127.0.0.1:8000/` 应返回 200  
2. 电脑浏览器访问 `http://<板IP>:8000/`，并确保 **8000 与 8080** 都能通（视频走 WebSocket 8080）  
3. 若本机开了 HTTP 代理，把板 IP 加到代理例外  
4. 当前测试 launch 默认用 `/image_combine_raw` 出图（约十余 Hz），不要用慢速裁切话题做 Web  

### `top is not left image`
含义：上下拼接图的**上半幅不是左目**（或与标定不一致）。

按顺序试：
```bash
# 1) 软件对调通道（已做成默认 0/2，可再试 2/0）
ros2 launch follow_bringup follow_system_test.launch.py mipi_channel:=2 mipi_channel2:=0

# 2) 裁切改下半幅作为检测左目
# 在 follow_perception 里给 left_crop 加参数 crop_side:=bottom（见下）

# 3) 断电后物理交换两根 22pin MIPI 线，再启动

# 4) 日志若有 Target FOV 0.00°：通用 SC132gs_dual_calibration 与模组不匹配，需模组标定/EEPROM
```
对调通道后若仍报错但深度话题有数据，可先用检测+Web；深度精度需标定修好后再信。
