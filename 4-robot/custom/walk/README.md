# 地瓜 X5 → Q1 限时走路

用途：在 X5 上调用 Q1 的正式运控接口。与 `custom/play_tts/start.sh` 的用法一致。现有网页的 `/api/walk` 仍是面部动画，本脚本负责 Q1 腿部指令。

部署目录：`/home/sunrise/doc/4-robot/custom/walk`。

```bash
cd /home/sunrise/doc/4-robot/custom/walk
./start.sh --check
# Q1 已在场地中站稳、周围有足够空间时执行：
./start.sh --walk --forward 0.2 --seconds 1
```

默认无参数等同 `--check`，只查询连接和服务。只有 `--walk` 才会切换模式、注册输入源并发布速度。允许前进 0.2–0.3 m/s、持续不超过 5 秒；这些是本工具保守限制，不代表机器人性能上限。

调用流程：
1. 检查 eth0 链路和 GetMcAction 响应。
2. 只接受 RUNNING 的 BIPED_STAND_DEFAULT 或 BIPED_WALK_RUN；不会自动从急停、躺姿或收储状态起身。
3. 必要时使用 SDK 的 McActionSwitcher 切到 BIPED_WALK_RUN。
4. 以本次唯一名称注册输入源，优先级 30（SDK 文档二开范围 20–39），超时 1000 ms。先发布零速并确认当前输入源确为本进程。
5. 按 50 Hz 定时发布前进速度，查询模式与控制权；失联、控制权改变、Ctrl+C/SIGTERM 或到时后尝试发送零速，再释放输入源。

网络中断时无法保证停车帧抵达；SDK 的输入超时是控制权超时，不能作为物理急停保证。机器人实机急停仍由现场操作。脚本成功只表示指令流程成功，实际是否移动必须现场观察；本脚本不把发布成功当作机器人已走动。

已核对 SDK v1.1.8.0：`examples/python/mc_locomotion_velocity.py`、`common/mc_action_switcher.py`、消息定义与接口文档。注册 ADD 是 1001，DELETE 是 1003。官方示例 priority=80 与接口文档二开范围不同，本工具使用文档范围内的 30。

离线验证：`python -m unittest discover -s scripts/q1_walk -p test_walk.py -v`。模拟传输覆盖默认只读、无链路、模式限制、注册失败、控制权争抢、失联、信号取消、到时零速和释放，不替代实机联调。

2026-12-06 部署核验：文件已上传并逐字节回读匹配；板上 shell/Python 语法检查通过，实际 SDK 类型校验返回 `SDK_TYPES_OK; McActionStatus.RUNNING=100`。`./start.sh --check` 返回 2 并显示 `BLOCKED: eth0 carrier is not 1`。本次没有切换 Q1 模式或发送非零速度，也未证明实机走动。下一阻塞是恢复 X5 ↔ Q1 的有线链路。部署记录：`tmp/q1_walk_deploy_20261206.json`。
