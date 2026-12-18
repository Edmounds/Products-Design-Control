/*
ESP32                                                          MAX98357
D22                       ->                                     DIN
D15                       ->                                     LRC
D14                       ->                                     BCLK
VIN                       ->                                     VIN
GND                       ->                                     GND
*/

#include "BluetoothA2DPSink.h"
#include <driver/i2s.h> 
BluetoothA2DPSink a2dp_sink;

//-------------------------- I2S 硬件配置 --------------------------
// 1. I2S 引脚（根据你的硬件接线修改，此处为常用推荐引脚）
const i2s_port_t I2S_PORT = I2S_NUM_0; // 使用 I2S 端口 0
i2s_pin_config_t i2s_pins = {
.bck_io_num = 14, // I2S_BCK（时钟线）
.ws_io_num = 15, // I2S_WS（声道选择线 / LRCLK）
.data_out_num = 22, // I2S_DATA（数据线）
.data_in_num = I2S_PIN_NO_CHANGE // 无需输入，设为 “无变化”
};

// 2. I2S 格式配置（A2DP 默认输出 44.1kHz、16 位、立体声）
i2s_config_t i2s_config = {
.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX), // 主机模式 + 发送模式
.sample_rate = 44100, // 采样率（与 A2DP 音频一致）
.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT, // 16 位采样（A2DP 标准）
.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT, // 立体声
.communication_format = I2S_COMM_FORMAT_STAND_I2S, // 标准 I2S 协议
.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1, // 低优先级中断（避免抢占蓝牙）
.dma_buf_count = 2, // DMA 缓冲区数量（2 个足够，减少内存占用）
.dma_buf_len = 256, // 每个缓冲区长度（256 字节，平衡延迟与稳定性）
.use_apll = false // 禁用 APLL 时钟（避免与蓝牙时钟冲突）
};

//-------------------------- 函数声明 --------------------------
void init_i2s_hardware (); // 初始化 I2S 硬件
void audio_data_handler (const uint8_t*, uint32_t); // 音频数据回调处理

void setup () {
Serial.begin (115200);
delay (1000); // 启动延时，确保硬件初始化完成
Serial.println ("=== 初始化 A2DP 蓝牙 + I2S 音频系统 ===");

// 1. 先初始化 I2S 硬件（自主控制，避开库内部冲突）
init_i2s_hardware ();

// 2. 配置 A2DP：设置音频回调，禁用库内部 I2S（用我们自己的 I2S）
a2dp_sink.set_stream_reader (audio_data_handler, false);

// 3. 启动 A2DP 蓝牙服务（设备名可自定义，手机搜索此名称连接）
a2dp_sink.start ("ESP32-Bluetooth-Speaker");
Serial.println ("✅ A2DP 服务启动完成，手机蓝牙搜索：ESP32-Bluetooth-Speaker");
Serial.println ("📌 连接后播放音乐，即可通过 I2S 输出声音");
}

void loop () {
// 主循环无需额外操作，音频处理在回调中异步执行
}

//-------------------------- 函数实现 --------------------------
// 初始化 I2S 硬件（自主控制，稳定性更高）
void init_i2s_hardware () {
// 1. 安装 I2S 驱动
esp_err_t err = i2s_driver_install (I2S_PORT, &i2s_config, 0, NULL);
if (err == ESP_OK) {
Serial.println ("✅ I2S 驱动安装成功");
} else {
Serial.print ("❌ I2S 驱动安装失败，错误码：");
Serial.println (err);
}

// 2. 设置 I2S 引脚
i2s_set_pin (I2S_PORT, &i2s_pins);
Serial.println ("✅ I2S 引脚配置完成");

// 3. 清空 I2S 缓冲区（避免启动时的杂音）
i2s_zero_dma_buffer (I2S_PORT);
}

// 音频数据回调：A2DP 接收的音频数据会自动调用此函数
void audio_data_handler (const uint8_t *audio_data, uint32_t data_len) {
// 仅在数据有效时发送到 I2S（避免空指针）
if (audio_data != NULL && data_len > 0) {
size_t bytes_written; // 记录实际写入 I2S 的字节数
// 阻塞式写入（portMAX_DELAY：无限等待，确保数据不丢失）
i2s_write (I2S_PORT, audio_data, data_len, &bytes_written, portMAX_DELAY);

// （可选）打印调试信息（注释可减少串口干扰）
//static unsigned long last_log = 0;
//if (millis () - last_log > 3000) {
// Serial.print ("📤 发送到 I2S：");
// Serial.print (bytes_written);
// Serial.println ("字节");
// last_log = millis ();
// }
}
}