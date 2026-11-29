
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include <stdint.h>

// ===== 遥控指令（手机地面站 → ESP32）=====
typedef struct {
    float throttle;   // 0.0 ~ 1.0
    float roll;       // -1.0 ~ 1.0
    float pitch;      // -1.0 ~ 1.0
    float yaw;        // -1.0 ~ 1.0
    uint8_t arm;      // 0=锁定，1=请求解锁
} RCCommand_t;

// ===== 遥测数据（ESP32 → 手机地面站）=====
typedef struct {
    float roll;
    float pitch;
    float yaw;
    float voltage;
    uint8_t armed;
    uint8_t protect_triggered;
} Telemetry_t;

// 初始化 Wi-Fi STA，连接 Android 手机热点，启动 HTTP/WebSocket 服务
void WiFi_Init(void);

// 查询 Wi-Fi 连接状态
bool WiFi_Is_Connected(void);

// 获取最近一次有效遥控指令；超时或失联返回 false
bool WiFi_GetRCCommand(RCCommand_t *out);

// 发送遥测数据
void WiFi_SendTelemetry(const Telemetry_t *tlm);

#endif
