# 微观纪元（Micro-Dominion）电控与双机固件详细实施计划

> **联调前请先读 [README](README.md)**。下文记录设计目标，功能和接口以当前固件为准。第 1.2 节的泵供电方案与[端子图](output/pdf/esp32-terminal-guide.pdf)不一致，核实前请勿接通泵电源。

> **文档用途**：本计划作为 **Codex CLI** 的直接开发规范，覆盖主控（`ESP32-S3-DevKitC-1`）与视觉节点（`ESP32-S3-CAM` + 32GB TF 卡）的硬件引脚、双机通信、运动控制、温湿度闭环、延时摄影、嵌入式测试网页（兼容后续手机 App 的 REST 接口）及分阶段验收标准。

---

## 1. 系统总览与硬件边界

### 1.1 物理场景与设备清单
生态缸分左（雨林）、中（河流 + 岛屿 + 桥）、右（沙漠）三区，铝型材外框搭载笛卡尔 XY 移动机构（非 CoreXY，X/Y 各一轴直驱），末端工具头挂载轻量化执行与采集设备，所有驱动器集中于外部主控盒。

| 节点 | 芯片 / 开发板 | 负责外设 |
| :--- | :--- | :--- |
| **主控节点** (`main_controller`) | `esp32-s3-devkitc-1` (N16R8) | 2× AHT20（雨林/沙漠）、2× JZ MOS（雨林/沙漠直流加热灯）、2× TB6600 + 42 步进电机（XY）、1× TB6612（3.3V 水泵）、1× 5V PWM 鼓风风扇驱动、1× 阀门/翻板投料舵机、1× MAX98357A 小紫板 + 4Ω 3W 震动喇叭 |
| **视觉节点** (`cam_node`) | `freenove_esp32_s3_wroom` (N16R8 CAM) | 固定 Freenove 引脚，本次实测 OV3660 + 32 GB TF 卡（SD_MMC 1-bit）。多组引脚探测仅用于独立的 `cam_test` |

*(注：本版本不包含物理限位开关，无需继电器；小紫板喇叭用于低频震动效果。)*

### 1.2 关键电气与安全约束（固件必须强制遵守）
1. **水泵限幅保护**：固件上限为 `PUMP_MAX_DUTY_PCT = 65`。原计划 TB6612 的 VM 为外部 5 V，端子图 B1 标为 3.3 V，供电方案待实物核对。
2. **加热灯生物安全红线**：两路 JZ MOS 驱动直流加热灯，PWM 频率 1kHz。任一区域温度 **≥ 35.0°C** 或对应 AHT20 **连续读取失败 ≥ 5 秒** 时，固件强制将该区加热灯 PWM 置 `0%` 并上报故障码，直至温度回落至 `≤ 33.5°C` 且传感器恢复正常。
3. **喷水防淹缸保护**：自动加湿采用**安全脉冲模式**（默认单次喷水 `3s`，强制冷却间隔 `120s`，单日/单小时最大喷水次数可配）；手动测试喷水同样带**单次最长保护超时（默认 15s）**，防止网页断连导致水泵一直抽水。
4. **共地要求**：ESP32-S3 与 JZ MOS、风扇 5V 驱动、TB6600（共阴极）、TB6612、舵机独立 5V 电源必须共地（GND 互联）。

---

## 2. 精确 GPIO 引脚分配表

### 2.1 主控节点（ESP32-S3-DevKitC-1 v1.1）

天线朝上，从板正面看，左侧为 J1，右侧为 J3。位号从各排顶部起算。

| 连接器位号 | GPIO | 信号 |
| :--- | :--- | :--- |
| J1-4 / 5 / 6 / 7 | 4 / 5 / 6 / 7 | 雨林灯 PWM / 沙漠灯 PWM / 风扇 PWM / 舵机 PWM |
| J1-8 / 9 / 10 / 11 | 15 / 16 / 17 / 18 | TB6612 PWMA / AIN1 / AIN2 / STBY |
| J1-15 / 16 / 17 | 9 / 10 / 11 | X 轴 STEP / DIR / ENA |
| J1-18 / 19 / 20 | 12 / 13 / 14 | Y 轴 STEP / DIR / ENA |
| J3-4 / 5 | 1 / 2 | 雨林 AHT20 SDA / SCL（Wire，100 kHz，0x38） |
| J3-6 / 7 | 42 / 41 | 沙漠 AHT20 SDA / SCL（Wire1，100 kHz，0x38） |
| J3-8 / 9 / 10 | 40 / 39 / 38 | MAX98357A 小紫板震动喇叭 DIN / BCLK / LRC（I2S0，5V 供电，GAIN 接 GND，实装板 RGB 在 GPIO 48） |
| J3-17 / 18 | 47 / 21 | 预留 X / Y 限位，低电平有效，默认禁用 |
| J1-22，J3-1 / 21 / 22 | — | GND |

两条 I²C 各自上拉到 3.3 V。TB6612 的 VM 由独立泵电源供电，逻辑侧与主控共地。65% PWM 的导通脉冲仍接近 VM，接泵后须测峰值电流及稳态温升。

TB6600 上电默认为失能。分别按实装驱动器测定 ENA 极性及输入电流，必要时使用电平转换或晶体管驱动。编译参数 `X_ENA_ACTIVE_LOW`、`Y_ENA_ACTIVE_LOW` 分别指定各轴的硬件基准极性，旧 NVS 的 `ena_active_low` 保留为两轴相对基准的共同反转。驱动侧须有与实测极性一致的外部失能偏置。带载前分别测上电、释放、急停、复位的 ENA 与励磁状态，核对固件 DIR 200 µs 和 ENA 10 ms 的建立时间。对 MCU 停摆也需要断电保证时，给执行器电源加独立硬件切断，并用假负载测最坏切断时间。

### 2.2 视觉节点（Freenove ESP32-S3-WROOM CAM）

固件使用固定的 Freenove 摄像头引脚表。TF 卡工作于 1-bit SD_MMC，CLK 为 GPIO39、CMD 为 GPIO38、D0 为 GPIO40，由编译期断言检查与摄像头的冲突。

控制 API 使用 80 端口，实时 MJPEG 使用 81，相册使用 82。80 端口旧相册 GET 和 DELETE 地址返回 307。相册会话与照片列表均接受 `page` 和 `limit`，默认每页 20 条，允许 1–50 条。新抓拍附带 VGA 缩略图，历史照片可按需查看原图。

---

## 3. 工程目录结构与构建配置

在 `./` 下新建两个独立 PlatformIO 工程（保留现有 `sensor_test` / `cam_test` / `speaker_test` 不动）：

```text
./
├── PLAN.md                         # 本计划文档
├── main_controller/                # 主控 ESP32-S3 固件工程
│   ├── platformio.ini
│   ├── scripts/
│   │   └── embed_web.py            # Pre-build 脚本：将 web/index.html gzip 压缩生成 include/web_ui_gz.h
│   ├── web/
│   │   └── index.html              # 单文件无外部依赖的手机适配测试控制台（HTML+CSS+JS）
│   ├── include/
│   │   ├── pins.h                  # 全部 GPIO 与硬件常量
│   │   ├── config_store.h          # NVS (Preferences) 持久化参数结构与读写接口
│   │   ├── sensors.h               # 双 I2C AHT20 管理器（掉线自动重连）
│   │   ├── motion.h                # FastAccelStepper XY 笛卡尔运动、软限位、校准与归零
│   │   ├── actuators.h             # 双灯 PWM、水泵 TB6612、风扇 PWM、阀门舵机
│   │   ├── climate.h               # 自动温湿度闭环（平滑 PWM 控温 + 安全脉冲喷水）
│   │   ├── timelapse.h             # 延时摄影调度器（定点巡检 / 原地定时）
│   │   ├── cam_client.h            # 与视觉节点的 HTTP 通信与心跳管理
│   │   ├── arbiter.h               # 运动与执行器优先级仲裁（急停 > 手动/校准 > 自动）
│   │   ├── control.h               # 仿真与实机共用的控制循环
│   │   ├── commands.h              # 命令分派与状态快照
│   │   ├── web_server.h            # esp_http_server REST API + HTTP 状态轮询
│   │   ├── camera_probe.h          # 只读网络测试，核对预览帧与相册中的 JPEG
│   │   └── serial_cli.h            # 电脑通过 USB 串口下达命令
│   └── src/
│       └── main.cpp                # 双核初始化与主调度循环
└── cam_node/                       # 视觉节点 ESP32-S3-CAM 固件工程
    ├── platformio.ini
    ├── include/
    │   ├── cam_hw.h                # 摄像头初始化、互斥锁与 JPEG 尺寸检查
    │   ├── sd_store.h              # TF 卡挂载、目录索引和容量统计
    │   ├── capture.h               # 抓拍、定时摄影与文件写入
    │   ├── mjpeg.h                 # 端口 81 提供 MJPEG 流
    │   └── cam_server.h            # 端口 80 提供控制接口，端口 82 提供相册接口
    └── src/
        └── main.cpp                # 自动连接主控 AP + 定时向主控上报 IP + 独立延时定时器
```

### 3.1 PlatformIO 依赖选型
* **`main_controller/platformio.ini`**：
  * `board = esp32-s3-devkitc-1`，`framework = arduino`，`-DARDUINO_USB_CDC_ON_BOOT=1`
  * `lib_deps`：
    * `adafruit/Adafruit AHTX0@^2.0.5`
    * `gin66/FastAccelStepper`（固定至 0.31.3 对应的 GitHub 提交）
    * ESP-IDF 内置 `esp_http_server`
    * `bblanchon/ArduinoJson@^7.2.0`
  * `extra_scripts = pre:scripts/embed_web.py`（单次 `pio run -t upload` 自动打包前端进固件，无需额外 `uploadfs`）。
* **`cam_node/platformio.ini`**：
  * 复用 [cam_test/platformio.ini](cam_test/platformio.ini) 的 `freenove_esp32_s3_wroom`、`16MB` Flash、`PSRAM` 配置。
  * 依赖 `bblanchon/ArduinoJson@^7.2.0` + ESP-IDF 内置 `esp_camera`、`esp_http_server`、`SD_MMC`。

---

## 4. 网络拓扑与双机通信设计

### 4.1 确定性局域网拓扑（零外部路由依赖）
* **主控节点（AP 模式）**：
  * SSID：`MicroDominion`（密码取自本地 `wifi_local.h` 的 `MD_WIFI_PASSWORD`）
  * 主控固定 IP：`192.168.4.1`，子网掩码 `255.255.255.0`
  * 手机连上 `MicroDominion` 后，浏览器打开 `http://192.168.4.1` 即可进入控制台。
* **视觉节点（STA 模式）**：
  * 开机自动连接 `MicroDominion`，配置**静态 STA IP `192.168.4.10`**（网关 `192.168.4.1`），避免 DHCP 分配漂移；断线每 5 秒自动重连。
  * 接入后向主控发送 `POST http://192.168.4.1/api/cam/heartbeat`。空闲时约每 5 秒一次，抓拍完成或定时状态改变后提前上报，失败约 1 秒后重试。主控校验相机源地址和报文中的 IP，兼容 IPv4 映射的 IPv6 地址。
  * 主控的 `cam.heartbeat_age_ms` 记录距最近一次心跳的毫秒数，达到 16 秒判离线。诊断时同时核对 `cam.online` 和卡、相机的状态，失联时上次快照可能仍有旧值。
* **手机网页直连摄像头视频流与下载**：
  * 手机与摄像头同在 `192.168.4.0/24` 网段下。预览直接请求 `http://192.168.4.10:81/stream`，相册请求 `http://192.168.4.10:82/api/sd/...`。主控应用无需中转图像，无线流量仍经过主控热点。
  * 工作台也可由电脑通过 USB 串口下令，主控通过 Wi-Fi 向视觉板发请求。板间无需另接 UART。见[双板通信实测及复测命令](output/双板通信实测.md)。

<a id="mobile-link"></a>

### 4.2 手机 App 通信方案评估

当前可用的是局域网网页和 HTTP 接口。下表记录下一阶段的建议，尚未开发或实测原生 App 和 BLE 服务。

| 使用场景 | 建议 | 手机是否需要切换网络 |
| --- | --- | --- |
| 看状态、发送控制指令、触发抓拍并确认存卡 | 手机通过 BLE 连主控，主控继续经 Wi-Fi 控制视觉板 | 日常控制不需要切换热点 |
| 无路由器时看实时画面、批量下载原图 | 保留主控热点和视觉板现有的 MJPEG、相册接口 | 看图时接入设备热点 |
| 现场有允许设备互访的路由器 | 用 BLE 配网，让两板接入同一局域网。需先改造固定 IP、设备发现、心跳来源校验和访问授权 | 手机在同一局域网时可直接看图 |

ESP32-S3 支持低功耗蓝牙。视频和原图建议继续使用 Wi-Fi，以便在预览和下载期间保持控制及时响应。实施前应在有人连接主控热点、同时预览和抓拍的条件下测 BLE 延迟、断连恢复与功耗。乐鑫将 SoftAP 有客户端接入时与 BLE 并发的性能稳定性标为 C1，不能沿用本次纯 Wi-Fi 实测数据。参见[蓝牙能力](https://docs.espressif.com/projects/esp-idf/zh_CN/stable/esp32s3/api-guides/bt-architecture/overview.html)、[吞吐量说明](https://docs.espressif.com/projects/esp-faq/zh_CN/latest/software-framework/bt/ble.html)与[射频共存表](https://docs.espressif.com/projects/esp-idf/zh_CN/stable/esp32s3/api-guides/coexist.html)。

---

## 5. 核心功能模块详细规格

### 5.1 运动控制、手动归零与行程校准（`motion.h`）
1. **初始默认参数（存入 NVS，掉电持久化）**：
   * `x_max_mm = 700.0`，`y_max_mm = 350.0`
   * `x_steps_per_mm = 80.0`，`y_steps_per_mm = 80.0`（初始参考值，待实测校准）
   * `x_invert_dir = false`，`y_invert_dir = false`（网页一键反向，免拆线）
   * `max_speed_mm_s = 60.0`，`accel_mm_s2 = 200.0`
   * `ena_active_low = false` 表示保留各轴编译配置。当前 `X_ENA_ACTIVE_LOW=1`、`Y_ENA_ACTIVE_LOW=1`，初始化后 GPIO11 和 GPIO14 均为高电平释放、低电平锁紧。将这个全局选项改为 `true` 会同时反转两轴。
   * 在 `/api/status` 的 `motion` 中核对 `x_ena_active_low` 和 `y_ena_active_low`，当前配置应均为 `true`。这两项反映控制逻辑，驱动器实际锁轴状态仍需现场核对。
2. **手动归零流程**：
   * 用户点击网页「释放电机（解锁手推）」→ 拉起/释放 ENA 使步进电机断励磁 → 手动推工具头到铝型材固定原点角 → 点击「锁紧并设为原点 `(0, 0)`」→ 固件将当前位置置零、标记 `homed = true`。
   * 提供「一键回原点 `(0, 0)`」按钮，关机前停回原点，下次通电点击「已在原点，直接确认归零」即可免手推。
3. **校准向导（两步测准）**：
   * **Step A（测 `steps_per_mm`）**：网页点击「X 轴走 +1000 步」（或 +200 / +500 / ±任意步数，校准模式下允许绕过软限位但限低速安全移动）→ 用尺子量实际移动距离（如 `12.5 mm`）→ 填入实测毫米数 → 固件自动计算 `new_steps_per_mm = steps / measured_mm` 并存入 NVS。Y 轴同理。
   * **Step B（测有效行程 `X_MAX / Y_MAX`）**：归零后用网页点动（`±1 / ±10 / ±50 mm`）慢慢移到安全极限位置 → 点击「将当前 X 设为 X_MAX」/「将当前 Y 设为 Y_MAX」→ 存入 NVS 并立即启用软限位拦截。
   * **Step C（基于 XY 坐标划分三区边界）**：移动工具头到各区交界处，一键保存区域边界到 NVS（如 `rain_x_max` 雨林右边界、`desert_x_min` 沙漠左边界，中间自动为河流/岛屿区，也支持手动输入数值）。系统根据实时 X 坐标自动判断当前所在区域（`RAINFOREST` / `RIVER` / `DESERT`），并用于校验自动喷水等分区动作。

### 5.2 执行器控制与安全互锁（`actuators.h`）
* **双加热灯**：`0~100%` PWM，支持手动设定与自动控温接管；超温 `≥35.0°C` 或传感器掉线强制归零。
* **水泵（TB6612）**：
  * 控制方向固定正转（`AIN1=HIGH, AIN2=LOW`），`STBY=HIGH` 启动，空闲 1 秒后 `STBY=LOW`。
  * 占空比输入 `0~100%` 映射到物理输出 `0~PUMP_MAX_DUTY_PCT`（默认 65%）。
  * 支持「定时喷水 `N` 秒」（默认上限 15 秒，到期自动停泵）。
* **鼓风风扇**：`0~100%` PWM 无级调速。
* **投料舵机（阀门/翻板式）**：
  * NVS 保存 `servo_close_deg`（默认 `0°`）、`servo_open_deg`（默认 `60°`）、`servo_open_ms`（默认 `500ms`）。
  * 支持两种模式：① 直接拖动角度滑块调试阀门开合角；② 点击「一键投料」自动执行 `open_deg → 延时 open_ms → close_deg`（非阻塞状态机实现，不卡主循环和网页）。

### 5.3 自动温湿度闭环与运动仲裁（`climate.h` + `arbiter.h`）
1. **双区独立控温（平滑 PWM）**：
   * 雨林默认目标 `25.0°C`，沙漠默认目标 `30.0°C`（网页可调并存 NVS）。
   * 采用简化比例-积分（PI）或分段平滑 PWM（如温差 `ΔT ≥ 3°C` 输出 `80%`，线性衰减至 `ΔT ≤ 0°C` 输出 `0%`，带 0.5s 软启动），叠加 `35.0°C` 硬断电保护。
2. **雨林自动加湿（XY 联动 + 安全脉冲）**：
   * 网页可标定保存 1~3 个「雨林喷水坐标点」（默认 1 个点，如 `(150, 175)`），支持“将当前 XY 坐标保存为喷水点”。
   * 当雨林湿度 `< target_rh - hyst`（如 `< 70% - 3%`）且冷却计时结束、且运动仲裁空闲时：
     1. 仲裁器获取 `AUTO_SPRAY` 锁；
     2. 移动工具头到雨林喷水点（多点轮询）；
     3. 停稳 500ms → 喷水 `pulse_sec`（默认 3s）→ 停泵沥水 1s → 释放锁并进入冷却期（默认 120s）。
   * 沙漠区默认不开启自动加湿（网页可独立开关）。
3. **优先级仲裁（`arbiter.h`）**：
   * `ESTOP（急停）` > `MANUAL / CALIBRATION（手动/校准）` > `AUTO_SPRAY（自动喷水）` > `TIMELAPSE_PATROL（定点延时）` > `IDLE`。
   * 急停一键立即停止步进电机、关闭两路加热灯、停水泵、停风扇、舵机回关闭位、退出自动模式。

### 5.4 延时摄影与 TF 卡相册管理（`timelapse.h` + `cam_node`）
1. **双模式延时摄影（网页可切换）**：
   * **模式 A：定点巡检延时（主控调度）**：网页保存 1~4 个观测点坐标与拍摄间隔（如每 60s / 300s）。到点且仲裁空闲时，主控依次移动至各观测点 → 停稳 `settle_ms`（默认 800ms）→ 调用 `POST http://192.168.4.10/api/capture?session=<id>&tag=pt1` → 视觉节点拍高清图（默认 `UXGA 1600×1200` 或 `FHD` 可配）写入 `/timelapse/<session>/m0000000000000001_pt1.jpg`。
   * **模式 B：原地定时拍（摄像头独立或主控原地触发）**：不移动 XY，摄像头按设定间隔自主拍存 TF 卡，主控网页可启停和改间隔。
2. **TF 卡并发安全与相册浏览**：
   * `cam_node` 使用 FreeRTOS 互斥锁保护摄像头硬件与 SD 卡读写：抓拍写卡时短暂暂停 MJPEG 帧抓取，避免图像撕裂或 FAT32 损坏。
   * 照片按会话分文件夹存放：`/timelapse/s_0001/00001.jpg`（新照片使用 NVS 预留的全局单调编号，不复用已删文件名）。
   * 列表接口强制分页（每页 20 张），单文件下载采用 `httpd_resp_send_chunk` 4KB 流式分块发送，不占大内存。

---

## 6. 标准化 REST API（直接兼容未来手机 App）

JSON API、MJPEG 与相册均保留 `Access-Control-Allow-Origin: *`。控制台通常每 500 ms 拉取主控状态，自动温湿度页每 250 ms 拉取一次。查看[主控 API v2 与仿真演示](main_controller/API.md)了解命令进度、重试、行程修正与喷水状态。

### 6.1 主控节点 API（`http://192.168.4.1`）
* **`GET /api/status`** 提供完整状态快照。
  ```json
  {
    "mode": "MANUAL",
    "estop": false,
    "sensors": {
      "rain": { "ok": true, "temp": 24.8, "rh": 72.1 },
      "desert": { "ok": true, "temp": 29.5, "rh": 31.4 }
    },
    "motion": { "homed": true, "enabled": true, "moving": false, "x": 120.5, "y": 80.0, "x_max": 700, "y_max": 350, "zone": "RAINFOREST" },
    "zones": { "rain_x_max": 230.0, "desert_x_min": 470.0 },
    "actuators": { "lamp_rain": 35, "lamp_desert": 60, "fan": 0, "pump": 0, "servo_deg": 0 },
    "climate": { "auto_temp": false, "auto_rh": false, "rain_t": 25.0, "desert_t": 30.0, "rain_rh": 75.0 },
    "timelapse": { "active": false, "mode": "patrol", "interval_s": 300, "shots": 12 },
    "cam": { "online": true, "ip": "192.168.4.10", "sd_ok": true, "sd_free_mb": 28410 }
  }
  ```
* **REST 接口清单**：
  * `GET /api/status` — 获取当前完整状态
  * `POST /api/estop` — 急停发送 `{"active":true}`。解除须发送 `active:false`、`confirmed:true` 和状态快照中的 `estop_generation` 作为 `generation`。
  * `GET /api/command?id=...` — 查询已受理命令的状态。
  * `POST /api/motion/move` — `{ "x": 100, "y": 50, "relative": false }`
  * `POST /api/motion/step` — `{ "axis": "x", "steps": 1000 }`（先开启 `POST /api/motion/calibration_session`，明确确认并限时限程）
  * `POST /api/motion/enable` — `{ "enabled": false }`（释放/锁紧电机）
  * `POST /api/motion/exit_limit` — 仅用于已启用物理限位且单轴触发的急停恢复，需确认退出方向及当前急停代数。
  * `POST /api/motion/set_origin` — 将当前位置设为 `(0, 0)`
  * `POST /api/motion/calibrate` — `{ "axis": "x", "steps": 1000, "measured_mm": 12.5 }` 或 `{ "set_max": "x" }` 或 `{ "invert_dir": { "x": true } }`
  * `POST /api/zones/config` — `{ "rain_x_max": 230.0, "desert_x_min": 470.0 }`（或 `{ "set_from_current": "rain_x_max" }` 一键用当前 X 坐标标定分区边界并存 NVS）
  * `POST /api/actuators` — `{ "lamp_rain": 50, "lamp_desert": 0, "fan": 80, "pump_pct": 60, "pump_sec": 3, "servo_deg": 45 }`
  * `POST /api/vibration` — 设置震动模式、频率、幅度和时长，发送 `{"active":false}` 停止。
  * `POST /api/feeder/dispense` — 触发一次阀门投料动作（并支持 `POST /api/feeder/config` 修改开关角与时长）
  * `POST /api/climate/config` — 设置自动控温/控湿开关、目标值、喷水坐标点与脉冲参数
  * `POST /api/timelapse/config` — 设置延时模式（`patrol` / `stationary`）、间隔、观测点列表、启动/停止
  * `POST /api/cam/heartbeat` — 视觉节点内部注册接口
  * `POST /api/test/run` — 单元测试快捷触发（如传感器自检、单外设脉冲测试）

### 6.2 视觉节点 API（`http://192.168.4.10`）
* `GET :81/stream` — MJPEG 实时预览流
* `GET /api/status` — 摄像头、传感器型号、TF 卡总容量/剩余容量、当前会话与张数
* `POST /api/capture?session=s_0001&tag=manual` — 入队拍摄，使用返回的 `id` 通过 `GET /api/capture?id=...` 查询文件、实际尺寸与状态
* `POST /api/timelapse` — 视觉板的定时控制接口。双板联机时通过主控 `POST /api/timelapse/config` 配置 `mode=stationary`，否则空闲主控收到心跳时可能停止单独开启的拍摄。

相册接口直接使用 `http://192.168.4.10:82`。端口 80 的相册 GET 和 DELETE 请求会以 HTTP 307 重定向。下面的会话和文件名需要替换为卡上的实际名称。

* `GET /api/sd/sessions` — 分页列出会话及已索引的照片数量
* `GET /api/sd/list?session=s_0001&page=1&limit=20` — 分页列出照片文件名与字节数
* `GET /api/sd/file?path=/timelapse/s_0001/00001.jpg` — 读取原图。追加 `&thumb=1` 读取缩略图，追加 `&download=1` 以附件形式下载
* `DELETE /api/sd/file?path=...` — 删除单张照片或整个会话目录

---

## 7. 嵌入式手机测试网页 UI 结构（`main_controller/web/index.html`）

采用纯原生 HTML + CSS + JS（暗色高对比、手机单手大按钮、零外网 CDN 依赖，gzip 后 < 15KB），顶部常驻 **「全局状态栏」**（切换任何 Tab 都始终吸顶可见）：
* **实时 XY 步进电机坐标与所在区域**：大字号实时刷新 `X: 120.5 mm | Y: 80.0 mm`、当前归属区域标签（`雨林` / `河流` / `沙漠`）以及归零/运动状态指示
* **双区温湿度** + **摄像头在线状态** + **红色急停按钮**

下方 5 个 Tab：

1. **Tab 1 · 单元测试（Unit Test）**：
   * 逐项硬件自检卡片，每项提供“一键测试按钮 + 实时反馈值 + 人工 PASS/FAIL 标记”：
     * 双 AHT20 读取（分别显示 I2C0 / I2C1 状态与数值）
     * 雨林灯 / 沙漠灯 3 秒 30% PWM 渐亮测试
     * 水泵 2 秒 50% 安全点动测试
     * 鼓风风扇 3 秒 50% 测试
     * 投料舵机开合一次测试
     * X / Y 轴 ±200 步微动测试
     * 摄像头心跳 + TF 卡写入 1 张测试图验证
2. **Tab 2 · XY 运动与校准（Motion & Calib）**：
   * 方向十字键（步长切换 `1 / 10 / 50 mm`）、目标坐标直达、回原点 `(0,0)`。
   * 归零区：「释放电机（手推）」→「锁紧并设为原点」。
   * 校准向导区：原始步数点动（`±100 / ±500 / ±1000 步`）、输入实测毫米自动算 `steps/mm`、轴方向反转开关、一键设当前位置为 `X_MAX / Y_MAX`。
   * **三区坐标划分区**：显示当前 `rain_x_max` / `desert_x_min` 分界线，支持直接输入或移动到位后点击「用当前 X 设为雨林右边界」「用当前 X 设为沙漠左边界」并保存到 NVS。
3. **Tab 3 · 手动执行器（Actuators）**：
   * 雨林灯 / 沙漠灯滑块（0–100%）、风扇滑块（0–100%）、水泵限幅滑块（0–65%）+ 定时喷水按钮（1s / 3s / 5s）、投料舵机角度滑块 + 开关角保存 +「一键投料」。
4. **Tab 4 · 自动温湿度（Auto Climate）**：
   * 自动控温 / 自动加湿总开关、两区目标温湿度输入、雨林喷水坐标点管理（「设为当前 XY」）、脉冲喷水时长与冷却间隔设置。
5. **Tab 5 · 摄像头与延时摄影（Camera & Timelapse）**：
   * 实时 MJPEG 画面开关（默认折叠，点开才拉流省电省带宽）+ 一键抓拍存卡。
   * 延时摄影配置：模式切换（定点巡检 / 原地定时）、间隔秒数、观测点列表（「添加当前 XY 为观测点」）、启动/停止。
   * TF 卡相册浏览器：显示剩余空间、选择会话目录、分页缩略列表、点击预览大图/下载原图/删除。

---

## 8. 分阶段开发与验收计划（给 Codex CLI 的执行顺序）

### Phase 1：主控基础框架 + 引脚与串口单元测试
* **交付**：搭建 `main_controller` PlatformIO 工程、NVS 存储、双 AHT20、执行器驱动、`FastAccelStepper` 运动与 `serial_cli`。
* **验收**：`pio run` 编译零报错；串口命令逐个测通双 AHT20、双灯 PWM、水泵（验证 ≤65% 限幅）、风扇、舵机、XY 点动与归零。

### Phase 2：主控 AP + REST API + 嵌入式测试网页
* **交付**：完成 `embed_web.py`、`web_server.h` 与 5-Tab `web/index.html`（含单元测试页与校准向导）。
* **验收**：手机连 `MicroDominion` 打开 `http://192.168.4.1`，所有传感器每 500ms 刷新，能在网页完成 XY 校准并重启验证 NVS 持久化；急停按钮能在任意状态下立即切断全部功率输出。

### Phase 3：自动温湿度闭环与运动仲裁
* **交付**：完成 `climate.h`、`arbiter.h` 与安全红线（35°C 硬断电、AHT20 断线停灯、脉冲喷水冷却锁）。
* **验收**：人工吹热风触发 ≥35°C 时加热灯立即归零；手动点动期间自动喷水不抢占 XY 控制权。

### Phase 4：视觉节点（TF 卡 + 延时摄影 + 相册下载）与双机联调
* **交付**：搭建 `cam_node` 工程，实现静态 IP 连接主控 AP、心跳注册、SD_MMC 1-bit 读写、双模式延时摄影、分页相册预览与流式下载。
* **验收**：`cam_node` 上电自动连入主控热点并在手机网页显示在线与 TF 卡容量；定点巡检延时能连续完成「移动 → 停稳 → 拍照存卡」流程；手机网页能浏览并下载 TF 卡中的 JPEG 照片且不导致摄像头重启。
