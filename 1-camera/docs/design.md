# 人体跟随系统 — 开发方案

| 项 | 内容 |
| --- | --- |
| 文档版本 | v0.3 |
| 日期 | 2026-11-24 |
| 状态 | 方案已对齐需求冻结（仅文档，未开始开发；待你确认开工） |
| 对应需求 | [requirements.md](./requirements.md) v0.3 |
| 原则 | 优先复用 TROS 现成节点；缺口用自定义 ROS2 节点；先文档确认再开发 |

---

## 1. 方案总览

### 1.1 一句话

用 **GS130W 左目 + TROS 人体/手势 + Stereonet** 做感知，用 **自定义 follow_manager** 做 1.5 m 偏好、跑动放宽、左右绕障（3 s 失败停）、跟丢与 **espeak-ng TTS**；发布 **`/cmd_vel`**（本期底盘不执行）；测试独立 launch 用 TROS Web（**:8000/:8080**）与含原图录包。

### 1.2 逻辑架构

```text
                    ┌─────────────────────────────────────────┐
                    │              RDK X5 (8GB)               │
                    │                                         │
 GS130W ═══════════►│  mipi_cam (dual)                        │
                    │       │                                 │
                    │       ├─► mono2d_body_detection         │
                    │       │     (人体/人脸框/手/关键点+MOT)   │
                    │       ├─► hand_lmk + hand_gesture       │
                    │       │     (OK / Palm，配合过肩判定)   │
                    │       └─► hobot_stereonet               │
                    │             (深度图，米制距离 / 避障)     │
                    │                    │                    │
                    │                    ▼                    │
                    │         follow_manager (自定义)         │
                    │    · 手势状态机 · 选目标 · 距离/速度    │
                    │    · 快速逼近后退 · 绕障 · 跟丢不换人   │
                    │         │                │              │
                    │         ▼                ▼              │
                    │    /cmd_vel          voice_alert (TTS)  │
                    │         │            → 扬声器 (USB OK)  │
                    │         ▼                               │
                    │    底盘驱动（后续补齐，本期不执行）       │
                    │                                         │
                    │  [测试 launch] websocket + rosbag(含原图)│
                    │  [生产] systemd → follow_system.launch  │
                    └─────────────────────────────────────────┘
```

### 1.3 `/cmd_vel` 与节点（再说明）

- **`/cmd_vel`**：跟随策略节点发布的速度命令；底盘订阅后执行前进/转向/后退。详见需求文档 §2.1。
- **本期**：照常发布，供策略验证与录包；**底盘暂不响应**。
- **节点**：每个虚线框/模块尽量对应一个 ROS2 进程，便于单独重启与录包。详见需求文档 §2.2。

---

## 2. 技术选型

| 能力 | 选型 | 理由 |
| --- | --- | --- |
| 双目采集 | TROS `mipi_cam` 双通道 | GS130W 官方路径；已在板端验证出图 |
| 人体 + 人脸框 | `mono2d_body_detection`（多任务 `…body_head_face_hand_kps…`） | 单模型含人脸框；官方跟随同源；儿童也跟需调过肩/置信参数 |
| 手势 | `hand_lmk_detection` + `hand_gesture_detection` | 官方 OK/Palm；`body_tracking` 可参考过肩逻辑 |
| 深度 | `hobot_stereonet` | 米制距离 + 障碍 ROI |
| 跟随策略 | **自定义** `follow_manager` | 官方 `body_tracking` 无米制距离/跑动 3 m/绕障/TTS/不换人等完整策略 |
| 避障 | **GS130W 深度 ROI** | **左右反应式**绕行；**3 s** 无法通过则停 + TTS |
| 语音 | **espeak-ng** → 板端扬声器（USB Audio 已验证） | 本地小型 TTS；中文已验证；新告警可打断 |
| Web/录包 | 测试专用 launch：TROS `websocket`（**HTTP 8000 / WS 8080**）+ `ros2 bag`（**含原图**） | 生产默认关 Web |
| 检测主视觉 | **左目**图像 → mono2d / 手势 | 与 Stereonet 左目深度对齐；不双路检测 |
| 自启 | **systemd** 服务 | 无桌面也拉起生产 launch |

**明确不采用作为主路径：**

- 仅用官方 `body_tracking` 像素阈值做距离（无法满足 1.5 m / 3 m 偏好）。
- 再单独上一套仅为人脸框的检测模型（与 mono2d 重复）。
- 额外激光/超声波作为本期避障主传感器（需求确认仅深度）。

---

## 3. 模块设计

### 3.1 状态机（`follow_manager`）

```text
                 Palm（优先）/ 故障复位
          ┌──────────────────────────────────┐
          ▼                                  │
     [IDLE 待命] ──OK且 d≤3m──► [FOLLOWING 跟随]
          ▲                         │    │
          │                    跟丢 │    │ 障碍需绕行
          │                         ▼    ▼
          │              [STOPPED_ALERT] [AVOIDING 绕行]
          │                    │              │
          │                    │         绕行成功 → FOLLOWING
          │                    │         绕行失败 → STOPPED_ALERT
          └──── 再次 OK（可为新人）─┘
```

| 状态 | 行为 |
| --- | --- |
| IDLE | 零速；检测手势；生产模式无 Web |
| FOLLOWING | 按距离带与朝向发 `/cmd_vel`；监听 Palm、跟丢、障碍、快速逼近 |
| AVOIDING | 在保持锁定目标的前提下做**左右反应式**绕行；**连续 3 s 无法通过** → STOPPED_ALERT |
| STOPPED_ALERT | 零速；TTS；**保持原 target_id 不自动换人**；须再 OK（允许新人 OK 改锁） |

手势优先级：同一时刻 **Palm > OK**。

### 3.2 目标锁定

1. 手势节点报告 OK，且手部位置满足**过肩**（相对该人体框高度比例，已确认；比例可配）。
2. 关联到对应 `track_id` 的人体目标。
3. 用深度估计该人距离 \(d\)；若 \(d > 3\,\mathrm{m}\) 则拒绝锁定并可选 TTS。
4. 写入 `locked_id`，进入 FOLLOWING。

跟丢后：进入 STOPPED_ALERT；**不**自动改选其他人。再次收到有效 OK 时：可锁定**新人**（需求确认）。

### 3.3 距离与速度策略

用人体框中心（或框下 1/3 躯干区域）在深度图上取**有效深度中值** \(d\)（滤除 0/无效）。

| 模式判断（启发式） | 条件（可配置） | 距离目标 |
| --- | --- | --- |
| 步行 | 目标速度估计较低 / \(d\) 变化缓 | 偏好 **1.5 m**，舒适带约 1.0–2.0 m |
| 跑动 | 目标远离加快或 \(d\) 快速增大 | 允许拉远到约 **3.0 m**，跟随加速 |

速度控制（建议）：

- 朝向：根据人体框相对图像中心的水平偏差 → `angular.z`（带死区），封顶 \(ω_{max}\)。
- 前后：
  - \(d > d_{far}\)（步行 2 m / 跑动 3 m）→ 前进，速度随误差增大，**封顶慢跑上限** \(v_{max}\)。
  - \(d < d_{near}\)（约 1.0 m）且**非**快速逼近事件 → 一般**不主动大幅后退**。
  - 舒适带内 → `linear.x ≈ 0`，仅转向对齐。
- 快速逼近：深度短时快速减小 → 允许短时负向 `linear.x`，**倒车速度 ≤ 0.3 m/s**，本次/累计后退位移 ≤ **1 m**。

> \(v_{max}\) 初值 **1.5–2.0 m/s**，\(ω_{max}\) 初值 **0.8–1.2 rad/s**，实车标定。

### 3.4 跟丢

- 连续 N 帧（或 T 秒）看不到 `locked_id`，或深度长期无效 → 判定跟丢。
- 进入 STOPPED_ALERT：`/cmd_vel` 置零；TTS「跟丢了，请重新比 OK」；不改选其他人。
- 恢复：再次有效 OK（可为新人）。

### 3.5 障碍物与绕行

- **传感器**：仅 GS130W 深度。
- **触发**：机器人正前深度带状 ROI，最小障碍距离 &lt; **0.8 m** → 进入 AVOIDING。
- **绕行**：左右反应式——比较左右侧通畅度，转向更通畅一侧并短时前进；绕开后回 FOLLOWING。
- **失败**：进入 AVOIDING 后连续 **3 s** 仍无法通过（前方持续 &lt; 0.8 m 或左右均堵）→ 零速 + TTS「无法绕行，已停止」→ STOPPED_ALERT。
- **不做**完整导航栈对接。

### 3.6 人脸

- 直接使用 `mono2d_body_detection` 输出的 **face Roi**。
- Web 测试模式叠加绘制即可；不参与控制闭环。

### 3.7 语音（TTS）

- 抽象 `voice_alert`：`play(event_id)` / `speak(text)`。
- 引擎：**espeak-ng**（板端已装；`-v zh` 中文已验证可合成 wav 并播放）。
- 输出：默认扬声器（USB Audio 已验证）。
- 默认文案见需求 §8.1。
- **打断**：新告警抢占/停止当前播报后立即播新内容。

### 3.8 测试模式 vs 生产模式

| 模式 | 启动方式 | Web | rosbag |
| --- | --- | --- | --- |
| 生产 | systemd → `follow_system.launch.py` | 关 | 默认可关或仅关键状态 |
| 测试 | **独立** `follow_system_test.launch.py` | 开（**HTTP :8000**，WS **:8080**） | 开，**含原图** + 检测/深度/状态/`/cmd_vel` |

### 3.9 开机自启

- **systemd** 服务启动生产 launch（等待相机/驱动就绪）。
- 不依赖桌面登录会话。

### 3.10 儿童与光照

- **儿童**：过肩用相对人体框高度比例；检测置信与最小框高可配，避免矮小目标被滤掉。
- **室内外 / 大光照变化**：优先依赖相机/ISP 自动曝光；必要时降低帧率保稳；深度无效时保守（不乱加速、易进跟丢保护）。

### 3.11 主视觉与深度对齐

- **检测 / 手势 / Web 叠加**：订阅 GS130W **左目**（或 Stereonet `rectify_left_image`，开发时按实测选延迟更低的一路）。
- **深度采样**：在 Stereonet 深度图上按人体框坐标取中值；要求检测图与深度图在同一左目坐标系/分辨率（必要时做缩放映射）。
- **不**在左右目各跑一套 mono2d，以节省 BPU。

---

## 4. 软件包与目录规划（开发阶段再创建）

> 当前阶段**不创建代码包**，仅规划：

```text
/home/sunrise/doc/1-camera/
├── docs/
│   ├── requirements.md      # 需求
│   └── design.md            # 本方案
└── (后续) src/
    └── follow_system/
        ├── follow_manager/          # 自定义：状态机与 /cmd_vel
        ├── voice_alert/             # 自定义：TTS 播报
        ├── follow_bringup/          # 生产/测试 launch、参数、systemd 示例
        └── follow_msgs/             # 可选：系统状态消息
```

复用系统已安装的 TROS 包，不 vendoring 除非必要。

---

## 5. 接口（草稿）

### 5.1 主要订阅

| 话题（名可调） | 用途 |
| --- | --- |
| `/hobot_mono2d_body_detection` | 人体/人脸/手等感知 |
| `/hobot_hand_gesture_detection` | OK / Palm |
| `/StereoNetNode/stereonet_depth` | 深度 / 避障 |
| 图像话题（测试录包） | 原图 |

### 5.2 主要发布

| 话题 | 用途 |
| --- | --- |
| `/cmd_vel` | 速度指令（本期无底盘执行） |
| `/follow_manager/status`（自定义） | IDLE/FOLLOWING/AVOIDING/STOPPED_ALERT、locked_id、距离估计 |

### 5.3 关键参数（YAML）

| 参数 | 建议初值 | 含义 |
| --- | --- | --- |
| `desired_distance` | 1.5 | 偏好距离 (m) |
| `distance_band_walk` | [1.0, 2.0] | 步行舒适带 |
| `distance_band_run_max` | 3.0 | 跑动最大跟随距离 |
| `lock_max_distance` | **3.0** | OK 锁定最远距离 |
| `v_max_linear` | 1.8 | 线速度上限 (m/s) |
| `v_max_angular` | 1.0 | 角速度上限 (rad/s) |
| `v_max_reverse` | **0.3** | 倒车速度上限 (m/s) |
| `approach_backup_max` | 1.0 | 快速逼近最大后退 (m) |
| `lost_timeout_sec` | 1.0–2.0 | 跟丢判定 |
| `obstacle_stop_distance` | **0.8** | 障碍触发距离 |
| `avoid_fail_timeout_sec` | **3.0** | 绕行失败超时 (s) |
| `gesture_require_over_shoulder` | true | 过肩才生效 |
| `over_shoulder_ratio` | 0.55（初值，实机调） | 手部 y 相对人体框高度比例 |
| `palm_priority` | true | Palm 优先于 OK |
| `detection_camera` | left | 检测主视觉 |
| `tts_engine` | espeak-ng | 本地 TTS |
| `tts_voice` | zh | 中文语音 |
| `tts_interrupt` | true | 新告警打断旧播报 |
| `web_http_port` | 8000 | 测试模式 HTTP（TROS nginx） |
| `web_ws_port` | 8080 | 测试模式 WebSocket |

### 5.4 测试模式建议录包话题

- `/follow_manager/status`
- `/cmd_vel`
- `/hobot_mono2d_body_detection`
- `/hobot_hand_gesture_detection`
- 深度（或降采样深度）
- **原图**（需求确认需要；注意磁盘与带宽，仅测试 launch 默认开启）

---

## 6. 与官方 `body_tracking` 的关系

| 点 | 官方 `body_tracking` | 本方案 |
| --- | --- | --- |
| 启停手势 | 支持 OK/Palm | 沿用；Palm 优先 |
| 距离 | 像素阈值（框顶边） | **Stereonet 米制** |
| 跑动 3 m / 慢跑限速 | 无 | 有 |
| 跟丢不换人 + TTS + 再 OK | 无完整匹配 | 有 |
| 障碍绕行 | 无 | 有（左右反应式，3 s 失败停） |
| 快速逼近有限后退 | 无 | 有（倒车 ≤0.3 m/s） |

结论：**可参考其 launch 拼装方式与过肩逻辑，但不作为最终控制核心**；控制核心为自定义 `follow_manager`。

---

## 7. 分阶段实施计划（确认需求后再开工）

| 阶段 | 内容 | 产出 |
| --- | --- | --- |
| P0 文档冻结 | **v0.3 已完成**；你确认后开工 | 可开发基线 |
| P1 感知打通 | GS130W + mono2d + 手势 + Stereonet + 测试 Web | 可视化人体/人脸/手势/深度 |
| P2 策略闭环 | `follow_manager` + 距离速度 + 绕行启发式 + 录包（含原图） | 无底盘也可看 `/cmd_vel` |
| P3 语音与自启 | TTS 告警、systemd、生产/测试 launch | 可交付感知试用 |
| P4 实车（后续） | 对接底盘 `/cmd_vel`、限速标定、倒车/绕障真机 | 真机跟随 |

每阶段结束更新文档修订记录；**本回合不进入编码**。

---

## 8. 风险与缓解

| 风险 | 影响 | 缓解 |
| --- | --- | --- |
| 无底盘执行 | 无法真跟 | 本期接受；用 `/cmd_vel`+bag+语音验收策略 |
| 仅深度左右绕行 | 玻璃/近距盲区/误绕 | 0.8 m；**3 s** 失败即停；参数可调 |
| 双目 + 多模型 + 原图录包 | 掉帧、磁盘满 | 测试/生产拆分；原图仅测试 launch |
| 儿童过肩误判 | 难触发 OK/Palm | 相对框高比例；实机调参 |
| 大光照变化 | 检测/深度不稳 | AE/降帧；深度无效时保守 |
| TTS 延迟 | 提示滞后 | 短句；**espeak-ng**；新告警打断 |
| 跑动 3 m 深度变差 | 距离抖动 | 滤波 + 跑动单独参数 |

---

## 9. 推荐验收用例（开发后执行）

1. 单人 OK（过肩）→ FOLLOWING；Palm → IDLE（零速）。
2. 步行：距离估计大致在 1–2 m，中心靠近 1.5 m（看 status/`/cmd_vel`）。
3. 目标加速跑离：允许拉远到 ~3 m，速度升高但不超过 \(v_{max}\)。
4. 多人：仅 OK 者被锁；另一人穿插不抢锁。
5. 目标出画：零速 + TTS；不锁他人；新人 OK 可锁新人。
6. 前方障碍：左右绕行；**3 s** 仍堵则停 + TTS。
7. 手快速伸向镜头：短暂后退且 ≤1 m，倒车 ≤0.3 m/s。
8. 儿童 OK：可锁定（相对框高过肩）。
9. 测试 launch：浏览器 `http://<板IP>:8000/` 可见框与状态；bag 含原图可回放。
10. 复电：systemd 自启进入 IDLE；无 Web。

---

## 10. 待澄清问题

> **v0.3：已关闭。** 与 [requirements.md](./requirements.md) 一致，可确认开工。

---

## 11. 修订记录

| 版本 | 日期 | 说明 |
| --- | --- | --- |
| v0.1 | 2026-11-15 | 首版草案：架构、选型、状态机、分期；明确暂不开发 |
| v0.2 | 2026-11-24 | 对齐需求 v0.2：本期无底盘、TTS、绕行状态、锁定 3 m、倒车 0.3、systemd、测试独立 launch 含原图、儿童与光照 |
| v0.3 | 2026-11-24 | 冻结：左右绕行 3 s、过肩比例、espeak-ng、左目检测、Web 8000/8080 |
