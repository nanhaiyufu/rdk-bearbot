# 开发 PC：机器人关机意图 → 强制关机本机

订阅 `/aima/hal/bms/state`，检测到关机意图后对本机执行强制关机：

```bash
sudo -n systemctl poweroff --force --force
```

触发前会 flush 日志（ROS + stdout + `os.sync()`），并额外 `print(..., flush=True)`，避免 `--force --force` 导致意图行未落盘。

## 触发条件（与运控板 XT30 守卫一致）

- `power_request` ∈ {1, 2}
- 或 `status` bit27 / bit28

## systemd（推荐，开机自启）

单元文件：`pc_force_shutdown.service`（安装到 `/etc/systemd/system/`）。

```bash
sudo systemctl enable --now pc_force_shutdown.service
sudo systemctl status pc_force_shutdown.service
journalctl -u pc_force_shutdown.service -f
# 文件日志
tail -f /home/sunrise/doc/4-robot/custom/pc_force_shutdown/logs/systemd_guard.log
```

停止（不会关机本机）：

```bash
sudo systemctl stop pc_force_shutdown.service
# 或
./stop.sh
```

## 手动用法

```bash
cd /home/sunrise/doc/4-robot/custom/pc_force_shutdown

# 先 dry-run 确认能收到信号（不会真关机）
./start.sh --dry-run

# 实战：后台监听，收到信号后强制关机
./start.sh --daemon

# 停止监听（不会关机）
./stop.sh
```

可选：`--delay 2` 在关机前多等几秒；环境变量 `PC_FORCE_SHUTDOWN_DRY_RUN=1` 等同 dry-run。

## 前提

1. 机器人已开**开发者模式**，本机与运控板 DDS 互通（`source` SDK 后 `ros2 topic echo /aima/hal/bms/state` 有数据）。
2. 当前用户可无密码执行 `sudo`（本机已配置 `NOPASSWD`）。
3. 本守护进程需在机器人关机前提前运行（systemd enable 后会自动跑）。

## 警告

实战模式会**强制关闭本开发 PC**，未保存文件会丢失。调试请始终先加 `--dry-run`。
