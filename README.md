# Products Design Control

**微观纪元（Micro-Dominion）** 是一套为雨林、河流和沙漠三区生态缸设计的电控系统。两块 ESP32-S3 分工工作。主控板采集雨林和沙漠两区的温湿度，控制加热、喷水、通风、投料和 XY 移动机构。视觉板负责实时图传、抓拍和 TF 卡相册。

例如，要记录同一株植物每天的变化，可以在网页上设定观测点和拍摄间隔。主控将工具头移到观测点，等机构停稳后通知视觉板抓拍。只需固定机位时，也可以让视觉板原地定时拍摄。

> **接线前先核对实物。** [端子图与断电核对表](output/pdf/esp32-terminal-guide.pdf)根据照片推定接线，图中 B1 标为 3.3 V，[原计划](PLAN.md)给 TB6612 的 VM 标为 5 V。两份资料有冲突，核实泵的额定参数、供电和实际走线前，请保持泵电源断开。编译通过不代表整机已经验收。

## 从哪里开始

| 任务 | 入口 |
| --- | --- |
| 调高目标湿度，演示喷头从沙漠移到雨林并自动喷水 | [本机仿真与 APP 调用顺序](main_controller/API.md) · `sh tests/sim/run.sh --serve` |
| 确认双板联机、复测抓拍与断线重连 | [双板通信实测与串口命令](output/双板通信实测.md) |
| 查看现有通信方式和手机 App 方案 | [双板网络与 BLE 评估](PLAN.md#mobile-link) |
| 主控固件、运动和环境控制 | [main_controller](main_controller/) · [主循环](main_controller/src/main.cpp) · [引脚表](main_controller/include/pins.h) |
| 摄像头、抓拍、TF 卡与相册 | [cam_node](cam_node/) · [主循环](cam_node/src/main.cpp) · [摄像头配置](cam_node/include/cam_hw.h) |
| 修改手机和电脑使用的控制台 | [main_controller/web/index.html](main_controller/web/index.html) |
| 单独验证器件 | [sensor_test](sensor_test/) · [speaker_test](speaker_test/) · [cam_test](cam_test/) |
| 查设计目标、接线和器件资料 | [实施计划](PLAN.md) · [接线图](output/pdf/) · [规格书和厂商示例](reference/) |

## 编译与烧录

安装 Git、Python 3 和 PlatformIO Core，确保终端能运行 `pio`。以下命令在仓库根目录执行。首次编译需要联网下载工具链和依赖，无需手工解压 `reference/` 中的库。

```sh
git clone https://github.com/Edmounds/Products-Design-Control.git
cd Products-Design-Control
python3 scripts/init_wifi.py
pio run -d main_controller
pio run -d cam_node
```

脚本在本地创建 `wifi_local.h`，重复执行会保留已有配置。主控和视觉板共用 `MD_WIFI_PASSWORD`，独立摄像头测试使用 `CAM_TEST_PASSWORD`。**如果两人分别烧录同一套设备，先通过私密渠道同步同一个主控密码。** 两台电脑独立生成的密码不同。不要提交配置文件，也不要公开含密码的固件二进制。

| 工程 | 开发板 | PlatformIO 板型 |
| --- | --- | --- |
| `main_controller` | ESP32-S3-DevKitC-1，N16R8 | `esp32-s3-devkitc-1` |
| `cam_node` | Freenove ESP32-S3-WROOM CAM，配 FAT32 TF 卡 | `freenove_esp32_s3_wroom` |

两个工程分别烧录。先用 `pio device list` 确认每块板的端口。两块板同时接电脑时，分别填写实际端口，避免把主控固件写到摄像头上。

```sh
pio run -d main_controller -t upload --upload-port "<主控端口>"
pio run -d cam_node -t upload --upload-port "<视觉板端口>"
```

使用 VS Code 的 PlatformIO 扩展时，先在根目录生成配置，再打开对应的子工程。保留仓库目录结构，两端都需要读取根目录的配置文件。

## 第一次联调

先断开执行器供电。主控建立 `MicroDominion` 热点，运行 `cam_node` 的视觉板自动连接。板间使用 Wi-Fi，不需要另接 UART 信号线。两块板可以分别接电脑 USB 供电和调试。

**电脑不切换 Wi-Fi 也能联调。** 在主控串口以 115200 波特率逐行发送 `status`、`cam ping` 和 `cam result`。确认 `cam.online`、`cam.camera_ok` 和 `cam.sd_ok` 后，发送一次 `test camera`，再用 `status` 核对 `test.camera_http_code` 为 200 且 `cam.photo_count` 增加。这个命令会在卡上新增照片。完整步骤见[双板通信实测](output/双板通信实测.md)。

**使用网页时**，手机或电脑加入同一热点后，打开 [主控控制台](http://192.168.4.1/)。网页的「抓拍存卡」直接访问视觉板，主控串口的 `test camera` 则验证主控能否指挥视觉板。接口使用局域网 HTTP，仅在可信网络内使用。蓝牙控制尚未实现。

| 检查项 | 观察方法 |
| --- | --- |
| 主控是否运行 | 打开 [主控状态](http://192.168.4.1/api/status)，查看 `startup_fault`、`sensors.rain` 和 `sensors.desert`。缺传感器时可查看对应的 `fault`。 |
| 两端是否连通 | 视觉板定期发送心跳，完成抓拍后会提前上报。查看主控的 `cam.online`，再核对 [视觉板状态](http://192.168.4.10/api/status) 中的 `camera_ok`、`sd_ok` 和 `sd_free_mb`。 |
| 图传及相册是否可用 | 分别打开 [MJPEG 实时流](http://192.168.4.10:81/stream) 和 [相册会话列表](http://192.168.4.10:82/api/sd/sessions)。相册走 82 端口，控制 API 走 80 端口。 |
| 无法连网时怎么排查 | 在对应串口以 115200 波特率发送 `status` 和换行。视觉板会输出 `wifi_status` 与 `heartbeat_http`，主控可用 `help` 查看命令。 |

### 单模块排查

各测试工程可单独编译，例如 `pio run -d sensor_test`。**测试接线与整机不同**，不要在连接整机负载时直接运行这些测试固件。

| 工程 | 独立测试 | 整机对应配置 |
| --- | --- | --- |
| `sensor_test` | 单只 AHT20，SDA/SCL 为 GPIO 8/9 | 雨林 1/2，沙漠 42/41 |
| `speaker_test` | MAX98357A，DIN/BCLK/LRC 为 GPIO 4/5/6，启动后自动演示 | 40/39/38，整机的 4/5/6 用于两路灯和风扇 |
| `cam_test` | 连接 `ESP32-CAM-WIFI`，在电脑本地打开 [cam_viewer.html](cam_viewer.html) | `cam_node` 加入主控热点，使用主控内置网页 |

## 协作开发

- **改网页**时编辑 `main_controller/web/index.html`，重新构建并烧录主控。[打包脚本](main_controller/scripts/embed_web.py)自动生成压缩头文件，压缩结果须小于 15,000 字节。
- **改接口**时对照[主控路由](main_controller/include/web_server.h)、[视觉板路由](cam_node/include/cam_server.h)和网页调用。主控返回 HTTP 202 代表命令已排队，用 `GET /api/command?id=<command_id>` 查询进度。`queued` 和 `running` 仍在处理，`completed` 与 `failed` 为终态。参见[主控 API v2](main_controller/API.md)。
- **提交改动**时从 `main` 新建分支，通过 Pull Request 说明修改了哪块板、编译结果和实测步骤。涉及接线时同步更新引脚表和接线说明，注明哪些项目仍待上板验证。
