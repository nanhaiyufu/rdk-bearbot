# 开发 PC：请求机器人关机

调用 `/aimdk_5Fmsgs/srv/MigrateSystemState`，`state="Shutdown"`，让机器人进入系统关机流程。

> **摔机风险**：本接口不会自动切换动作。关机前务必先让机器人进入趴下 / 零力矩等安全姿态。

## 用法

```bash
cd /home/sunrise/doc/4-robot/custom/robot_poweroff

# 干跑（不真正关机）
./start.sh --help
python3 poweroff.py

# 真正关机（必须加 --confirm）
./start.sh --confirm

# 重启
./start.sh --confirm --reboot
```

## 作为函数导入

```python
from poweroff import poweroff, reboot

ok = poweroff()   # Shutdown
# ok = reboot()   # Reboot
```

## 前提

1. 机器人已开**开发者模式**，本机 DDS 互通。
2. `start.sh` 会自动 `source` SDK：`q1-sdk-v1.1.8.0/install/setup.bash`。
3. 机器人已处于安全姿态。

关机意图出现后，板端 `shutdown_xt30` / 本机 `pc_force_shutdown` 仍可按既有逻辑联动关 XT30 / 关开发 PC。
