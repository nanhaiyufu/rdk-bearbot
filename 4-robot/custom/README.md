# 客制化模块

路径（开发 PC）：`/home/sunrise/doc/4-robot/custom`  
运控板部署路径：`/home/run/custom`（`shutdown_xt30` 已部署到板端）

| 子目录 | 运行位置 | 说明 |
|--------|----------|------|
| `shutdown_xt30/` | 运控板 | 订阅 BMS 关机意图，关机前关闭 XT30 供电 |
| `pc_force_shutdown/` | 开发 PC | 订阅同一 BMS 关机意图，强制关闭本开发 PC（`pc_force_shutdown.service` 开机自启） |
| `play_tts/` | 开发 PC | 调用 `PlayTts`，发送文本让机器人 TTS 播报 |
| `robot_poweroff/` | 开发 PC | 调用 `MigrateSystemState(Shutdown)`，请求机器人关机（需 `--confirm`） |
