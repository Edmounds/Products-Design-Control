# 主控 API v2 与雨林喷水演示

## 先在电脑上演示

需要 C++17 编译器和 Python 3。首次使用先按 [README](../README.md) 编译主控，以安装 ArduinoJson。以下命令都在仓库根目录运行。

```sh
sh tests/sim/run.sh
sh tests/sim/run.sh --serve
```

第一条跑回归测试，第二条在本机启动[演示网页](http://127.0.0.1:8765/)。可在 `--serve` 后加端口号。按 Ctrl+C 退出。

1. 打开「自动温湿度」。模拟雨林湿度固定在 65%，目标为 65%，回差为 3 个百分点，喷头在沙漠区 (550, 175) mm。模拟器已执行归零、初始定位并开启自动加湿。
2. 将「目标 RH %」改成 75，点击「保存并应用」。此时触发线为 72%，实际湿度 65% 低于触发线。改成 68 时恰好相等，不会喷水。
3. 看白点移动到雨林 (150, 175) mm。停稳 500 ms 后泵输出约 64.9%，持续 3 秒，接着沥水 1 秒，再冷却 120 秒。右侧沙漠加湿保持关闭。
4. 点「关闭自动加湿」避免下一次循环。点「重置演示」恢复初始条件。模拟湿度不会因喷水上升，若一直开着，冷却和次数限制允许后会再次触发。

演示页复用固件网页和 C++ 控制循环，使用本机模拟的步进电机、传感器、队列与存储。时间随页面请求推进，电机按给定步频近似匀速移动。只监听本机回环地址，无串口和板间通信。此演示不模拟机械丢步、湿度变化、水泵流量、BLE、视频或真实网络时序。

## 在设备上使用

接入可信的 MicroDominion 热点。主控为 `http://192.168.4.1`，沿用局域网免登录方式。摄像头控制、视频流和相册地址见[双板路由](../PLAN.md#mobile-link)。[接线与泵供电](../README.md)仍需现场核实。演示坐标及行程仅用于仿真，上板前实测并校准。

主控重启后自动模式关闭、原点无效。确认机构处于固定原点后点「锁紧并设为原点」，核对坐标方向、行程和雨林喷水点。在「自动温湿度」开启「自动加湿」和「雨林加湿」，按当前湿度设置目标并保存。目标和回差会保存，自动模式需每次上电重新开启。

### APP 调用顺序

1. 读取 `GET /api/status`，记录 `device_id`、`api_version`、`firmware_version`、`boot_id` 和 `snapshot_seq`，核对 `estop`、`startup_fault`、`sensors.rain.ok`、`motion.homed`、`motion.enabled` 与 `climate.spray_points`。软件坐标没有编码器反馈。
2. 发送 `POST /api/climate/config`，JSON 示例为 `{"auto_rh":true,"rain_auto_rh":true,"desert_auto_rh":false,"rain_rh":75,"hyst":3}`。仅调整目标时发 `{"rain_rh":75}`。每个数字按数值发送，布尔值用 `true` 或 `false`，勿加引号。
3. HTTP 202 只表示已受理。按回包 `command_id` 轮询 `GET /api/command?id=…`。`queued` 和 `running` 均需继续等待。`failed` 时看 `error` 及可选的 `detail`。同一 `boot_id` 下，取 `snapshot_seq` 不早于命令结果的快照。主控重启后丢弃旧命令号。
4. 配置命令 `completed` 表示配置已应用。查看 `climate.spray_state` 跟踪后续自动动作。移动、投料、定时开泵和相机自检等命令会跟踪到软件动作结束，急停会中断正在执行的动作。长期输出设定只确认设定已应用。延时摄影仍须检查 `timelapse.remote_state`。

| 状态 | 含义 |
|---|---|
| `moving → settling → spraying → draining → cooldown` | 依次移动、停稳、喷水、沥水、冷却。查看 `spray_zone`、`target_x/y`、`remaining_ms`、`cooldown_remaining_ms` 和 `motion.progress_pct`。 |
| `off / zones_disabled / satisfied` | 总开关关闭、所有区域关闭或湿度无需补水。触发线为 `rain_trigger_rh` 与 `desert_trigger_rh`。到位后会重新检查湿度和区域。 |
| `starting / busy / pump_busy / calibrating / not_homed` | 启动等待、控制权占用、水泵占用、校准中或原点未确认。 |
| `quota / pump_disabled / sensor_offline` | 达到次数上限、水泵无有效输出或湿度传感器离线。 |
| `position_invalid / spray_motion_failed / pump_start_failed` | 核实坐标、驱动和泵配置。排除故障后重新保存加湿配置再试。 |

启动等待为 10 秒，按 `startup_remaining_ms` 显示。小时、每日次数是本次启动以来的滚动计数，重启会清空。泵的最大占空比为 65%，`pump_pct` 指相对当前上限的百分比。手动定时和自动脉冲都受 `actuators.manual_pump_sec` 限制。单独发送 `{"auto_rh":false}` 关闭自动加湿，不依赖 NVS 写入。全系统急停使用 `POST /api/estop` 的 `{"active":true}`。

### 重试与配置读回

- 主控 POST 可带 `Idempotency-Key`，建议每个新动作生成一个随机 ID，最长 48 位，仅用字母、数字、下划线或短横。处理中及结束后 30 秒内，在同一次启动中用相同键、路径和相同字节的正文重试会得到原命令号。内容不同时 HTTP 409。急停、单独停泵和内部心跳不做去重。主控结果缓存 128 条，满时普通命令可能返回 503。跨重启或超过窗口后，先核实状态，不要盲目重发。
- `config_pending` 标记等待写入。`config_revision` 按本次启动成功保存的次数递增。`nvs_write_failed` 时原配置仍生效。若写入中急停，`config_saved_during_estop` 表示参数已保存，自动模式保持关闭。
- `motion` 提供 `x_max`、`y_max`、`limits_enabled`、`max_speed_mm_s`、`accel_mm_s2`、`ena_active_low` 和两轴最终使能极性。预留物理限位开关默认关闭，软件行程始终校验普通移动。
- 校准通过 `POST /api/motion/calibration_session` 的 `{"confirmed":true}` 开始，`{"active":false}` 结束。60 秒内自动加湿和巡检暂停。剩余步数为 0 时仍可保存最后一次测量或结束会话。看 `calibration_active`、`calibration_remaining_ms` 和 `calibration_remaining` 区分三者。
- `POST /api/motion/calibrate` 仍支持 `{"set_max":"x"}`。要改大曾误设的行程，先释放电机，再用实测值发送如 `{"x_max":700,"y_max":350,"confirmed":true}`，两轴可单独改。缩短前先检查分区、喷水点、巡检点。巡检点可单独保存，不必启动拍摄。
- 移动错误包括 `motor_disabled`、`not_homed`、`motion_busy`、`enable_settling`、`hardware_limit`、`soft_limit_min`、`soft_limit_max` 等。越界的 `detail` 含轴、目标和允许范围。软件下限固定为零。
