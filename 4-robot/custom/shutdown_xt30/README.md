# 关机意图检测 → 关闭 XT30

订阅 `/aima/hal/bms/state`，在检测到关机意图后调用  
`/aimdk_5Fmsgs/srv/SetExt12vPower`（`enable=false`）关闭 XT30 12V。

## 触发条件

- `power_request` 为 `1`（长按关机）或 `2`（短按+长按）
- 或 `status` bit27（正常关机）/ bit28（长按关机）置位
- 进程收到 `SIGTERM`/`SIGINT` 时也会尝试关断（process_manager 停止时兜底）

每个关机周期只关断一次（防抖）。

## 用法

```bash
# 前台运行
/home/run/custom/shutdown_xt30/start.sh

# 后台
/home/run/custom/shutdown_xt30/start.sh --daemon

# 停止后台
/home/run/custom/shutdown_xt30/stop.sh
```

日志：`/home/run/custom/shutdown_xt30/logs/`
