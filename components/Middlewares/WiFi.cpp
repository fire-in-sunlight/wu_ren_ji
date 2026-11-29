
#include "WiFi.h"
#include "config.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "WiFi";

// ==================== 全局状态 ====================

static volatile bool g_connected = false;

static SemaphoreHandle_t g_rc_mutex = NULL;

static RCCommand_t g_last_rc = {};
static Telemetry_t g_last_telemetry = {};

static int64_t g_last_rc_time_us = 0;

static httpd_handle_t g_http_server = NULL;

static volatile int g_ws_client_fd = -1;

// ==================== 安全范围限制 ====================

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

// ==================== 清除遥控状态 ====================

static void clear_rc_command(void)
{
    if (g_rc_mutex == NULL) return;

    if (xSemaphoreTake(g_rc_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_last_rc = {};
        g_last_rc_time_us = 0;

        xSemaphoreGive(g_rc_mutex);
    }
}

// ==================== JSON 数据解析 ====================

// 从 JSON 中读取浮点数
static bool json_get_float(const char *json,
                           const char *key,
                           float *value)
{
    char search_key[32];

    snprintf(search_key, sizeof(search_key), "\"%s\"", key);

    const char *pos = strstr(json, search_key);

    if (pos == NULL) return false;

    pos = strchr(pos, ':');

    if (pos == NULL) return false;

    pos++;

    while (*pos == ' ' || *pos == '\t') {
        pos++;
    }

    char *end = NULL;
    float result = strtof(pos, &end);

    if (end == pos || !isfinite(result)) {
        return false;
    }

    *value = result;

    return true;
}

// 从 JSON 中读取整数
static bool json_get_int(const char *json,
                         const char *key,
                         int *value)
{
    float temp;

    if (!json_get_float(json, key, &temp)) {
        return false;
    }

    *value = (int)temp;

    return true;
}

// 解析手机发送的遥控数据
static bool parse_rc_json(const char *json, RCCommand_t *command)
{
    if (json == NULL || command == NULL) {
        return false;
    }

    RCCommand_t temp = {};
    int arm_value = 0;

    if (!json_get_float(json, "throttle", &temp.throttle)) return false;
    if (!json_get_float(json, "roll", &temp.roll)) return false;
    if (!json_get_float(json, "pitch", &temp.pitch)) return false;
    if (!json_get_float(json, "yaw", &temp.yaw)) return false;
    if (!json_get_int(json, "arm", &arm_value)) return false;

    if (arm_value != 0 && arm_value != 1) {
        return false;
    }

    // 限制遥控数据范围
    temp.throttle = clamp_float(temp.throttle, 0.0f, 1.0f);
    temp.roll = clamp_float(temp.roll, -1.0f, 1.0f);
    temp.pitch = clamp_float(temp.pitch, -1.0f, 1.0f);
    temp.yaw = clamp_float(temp.yaw, -1.0f, 1.0f);

    temp.arm = (uint8_t)arm_value;

    *command = temp;

    return true;
}

// ==================== HTML 手机遥控页面 ====================

static const char HTML_PAGE[] = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport"
      content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">

<title>ESP32 无人机地面站</title>

<style>
* {
    box-sizing: border-box;
    -webkit-user-select: none;
    user-select: none;
}

body {
    margin: 0;
    padding: 15px;
    background: #101820;
    color: white;
    font-family: Arial, sans-serif;
    text-align: center;
    touch-action: none;
}

h2 {
    margin: 10px 0;
}

#status {
    margin: 12px;
    color: #ffcc66;
}

.control-area {
    display: flex;
    justify-content: space-around;
    align-items: center;
    margin-top: 35px;
    gap: 15px;
}

.joystick-box {
    width: 42vw;
    max-width: 180px;
}

.joystick {
    width: 100%;
    aspect-ratio: 1;
    border-radius: 50%;
    background: #263746;
    border: 3px solid #607d8b;
    position: relative;
    touch-action: none;
}

.stick {
    width: 35%;
    height: 35%;
    border-radius: 50%;
    background: #00bcd4;
    position: absolute;
    left: 50%;
    top: 50%;
    transform: translate(-50%, -50%);
    pointer-events: none;
}

.label {
    margin-top: 12px;
    color: #b0bec5;
}

#armButton {
    margin-top: 35px;
    padding: 15px 45px;
    border: none;
    border-radius: 10px;
    background: #d32f2f;
    color: white;
    font-size: 18px;
}

#telemetry {
    margin-top: 25px;
    padding: 12px;
    background: #263746;
    border-radius: 10px;
    line-height: 1.8;
}
</style>
</head>

<body>

<h2>ESP32 无人机地面站</h2>

<div id="status">正在连接无人机...</div>

<div class="control-area">

    <div class="joystick-box">
        <div class="joystick" id="leftJoy">
            <div class="stick" id="leftStick"></div>
        </div>
        <div class="label">油门 / 偏航</div>
    </div>

    <div class="joystick-box">
        <div class="joystick" id="rightJoy">
            <div class="stick" id="rightStick"></div>
        </div>
        <div class="label">横滚 / 俯仰</div>
    </div>

</div>

<button id="armButton">请求解锁</button>

<div id="telemetry">
    横滚：0<br>
    俯仰：0<br>
    偏航：0<br>
    电压：0 V<br>
    状态：未解锁
</div>

<script>
let ws = null;
let armedRequest = 0;

let left = { x: 0, y: 1 };
let right = { x: 0, y: 0 };

const statusText = document.getElementById("status");
const armButton = document.getElementById("armButton");
const telemetry = document.getElementById("telemetry");

function connectWS() {
    ws = new WebSocket("ws://" + location.host + "/ws");

    ws.onopen = function() {
        statusText.innerText = "已连接";
        statusText.style.color = "#4caf50";
    };

    ws.onclose = function() {
        statusText.innerText = "连接断开，正在重连...";
        statusText.style.color = "#ff5252";
        armedRequest = 0;
        armButton.innerText = "请求解锁";
        armButton.style.background = "#d32f2f";
        setTimeout(connectWS, 1500);
    };

    ws.onerror = function() {
        ws.close();
    };

    ws.onmessage = function(event) {
        try {
            const data = JSON.parse(event.data);

            telemetry.innerHTML =
                "横滚：" + Number(data.roll).toFixed(2) + "<br>" +
                "俯仰：" + Number(data.pitch).toFixed(2) + "<br>" +
                "偏航：" + Number(data.yaw).toFixed(2) + "<br>" +
                "电压：" + Number(data.voltage).toFixed(2) + " V<br>" +
                "状态：" + (data.armed ? "已解锁" : "已锁定") +
                (data.protect_triggered ? "（保护触发）" : "");
        } catch(e) {
            console.log("遥测解析失败");
        }
    };
}

function setupJoystick(joyId, stickId, state) {
    const joy = document.getElementById(joyId);
    const stick = document.getElementById(stickId);

    let active = false;

    function update(e) {
        const rect = joy.getBoundingClientRect();

        let x = (e.clientX - rect.left - rect.width / 2) /
                (rect.width / 2);

        let y = (e.clientY - rect.top - rect.height / 2) /
                (rect.height / 2);

        const length = Math.sqrt(x*x + y*y);

        if (length > 1) {
            x /= length;
            y /= length;
        }

        state.x = x;
        state.y = y;

        stick.style.left = (50 + x * 35) + "%";
        stick.style.top = (50 + y * 35) + "%";
    }

    function reset() {
        active = false;
        state.x = 0;
        state.y = joyId === "leftJoy" ? 1 : 0;

        stick.style.left = "50%";
        stick.style.top = joyId === "leftJoy" ? "85%" : "50%";
    }

    joy.addEventListener("pointerdown", function(e) {
        active = true;
        joy.setPointerCapture(e.pointerId);
        update(e);
    });

    joy.addEventListener("pointermove", function(e) {
        if (active) update(e);
    });

    joy.addEventListener("pointerup", reset);
    joy.addEventListener("pointercancel", reset);

    reset();
}

setupJoystick("leftJoy", "leftStick", left);
setupJoystick("rightJoy", "rightStick", right);

armButton.addEventListener("click", function() {
    armedRequest = armedRequest ? 0 : 1;

    if (armedRequest) {
        armButton.innerText = "请求锁定";
        armButton.style.background = "#388e3c";
    } else {
        armButton.innerText = "请求解锁";
        armButton.style.background = "#d32f2f";
    }
});

// 每 33ms 发送一次遥控数据，约 30Hz
setInterval(function() {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;

    const command = {
        throttle: (1 - left.y) / 2,
        yaw: left.x,
        roll: right.x,
        pitch: -right.y,
        arm: armedRequest
    };

    ws.send(JSON.stringify(command));
}, 33);

connectWS();
</script>

</body>
</html>
)HTML";

// ==================== WebSocket 遥测发送 ====================

// 在当前 WebSocket 请求上下文中发送遥测
static esp_err_t send_telemetry(httpd_req_t *req)
{
    Telemetry_t tlm = {};

    if (g_rc_mutex == NULL) {
        return ESP_FAIL;
    }

    if (xSemaphoreTake(g_rc_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return ESP_FAIL;
    }

    tlm = g_last_telemetry;

    xSemaphoreGive(g_rc_mutex);

    char json[192];

    int len = snprintf(
        json,
        sizeof(json),
        "{\"roll\":%.3f,\"pitch\":%.3f,\"yaw\":%.3f,"
        "\"voltage\":%.2f,\"armed\":%u,\"protect_triggered\":%u}",
        tlm.roll,
        tlm.pitch,
        tlm.yaw,
        tlm.voltage,
        (unsigned int)tlm.armed,
        (unsigned int)tlm.protect_triggered
    );

    if (len <= 0 || len >= sizeof(json)) {
        return ESP_FAIL;
    }

    httpd_ws_frame_t frame = {};

    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = (uint8_t *)json;
    frame.len = len;

    return httpd_ws_send_frame(req, &frame);
}

// ==================== WebSocket 处理 ====================

static esp_err_t websocket_handler(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);

    // WebSocket 握手请求
    if (req->method == HTTP_GET) {
        g_ws_client_fd = fd;

        ESP_LOGI(TAG, "WebSocket client connected, fd=%d", fd);

        clear_rc_command();

        return ESP_OK;
    }

    httpd_ws_frame_t frame = {};

    // 第一次读取：只获取帧长度和类型
    esp_err_t ret = httpd_ws_recv_frame(req, &frame, 0);

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "WebSocket frame info receive failed");
        return ret;
    }

    // 只处理文本帧
    if (frame.type != HTTPD_WS_TYPE_TEXT) {
        return ESP_OK;
    }

    // 防止异常数据包占用过多内存
    if (frame.len == 0 || frame.len > 255) {
        ESP_LOGW(TAG, "Invalid WebSocket frame length: %d",
                 (int)frame.len);
        return ESP_FAIL;
    }

    char buffer[256] = {};

    frame.payload = (uint8_t *)buffer;

    // 第二次读取：接收实际数据
    ret = httpd_ws_recv_frame(req, &frame, sizeof(buffer) - 1);

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "WebSocket data receive failed");
        return ret;
    }

    buffer[frame.len] = '\0';

    RCCommand_t command = {};

    if (!parse_rc_json(buffer, &command)) {
        ESP_LOGW(TAG, "Invalid RC JSON");
        return ESP_OK;
    }

    // 更新遥控数据
    if (g_rc_mutex != NULL &&
        xSemaphoreTake(g_rc_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {

        g_last_rc = command;
        g_last_rc_time_us = esp_timer_get_time();

        xSemaphoreGive(g_rc_mutex);
    }

    // 收到遥控数据后，顺带回传最新遥测
    send_telemetry(req);

    return ESP_OK;
}

// ==================== HTTP 首页 ====================

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");

    return httpd_resp_send(
        req,
        HTML_PAGE,
        HTTPD_RESP_USE_STRLEN
    );
}

// ==================== 启动 HTTP 服务器 ====================

static void start_http_server(void)
{
    if (g_http_server != NULL) {
        return;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.server_port = 80;
    config.max_uri_handlers = 8;
    config.lru_purge_enable = true;

    esp_err_t ret = httpd_start(&g_http_server, &config);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server start failed: %s",
                 esp_err_to_name(ret));
        g_http_server = NULL;
        return;
    }

    // 注册网页首页
    httpd_uri_t index_uri = {};

    index_uri.uri = "/";
    index_uri.method = HTTP_GET;
    index_uri.handler = index_handler;
    index_uri.user_ctx = NULL;

    ret = httpd_register_uri_handler(g_http_server, &index_uri);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register index URI failed");
    }

    // 注册 WebSocket
    httpd_uri_t ws_uri = {};

    ws_uri.uri = "/ws";
    ws_uri.method = HTTP_GET;
    ws_uri.handler = websocket_handler;
    ws_uri.user_ctx = NULL;
    ws_uri.is_websocket = true;

    ret = httpd_register_uri_handler(g_http_server, &ws_uri);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register WebSocket URI failed");
    }

    ESP_LOGI(TAG, "HTTP server started");
}

// ==================== WiFi 事件回调 ====================

static void wifi_event_handler(void *arg,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    if (base == WIFI_EVENT &&
        event_id == WIFI_EVENT_STA_START) {

        ESP_LOGI(TAG, "Connecting to Android hotspot...");
        esp_wifi_connect();
    }

    else if (base == WIFI_EVENT &&
             event_id == WIFI_EVENT_STA_DISCONNECTED) {

        g_connected = false;
        g_ws_client_fd = -1;

        clear_rc_command();

        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");

        esp_wifi_connect();
    }

    else if (base == IP_EVENT &&
             event_id == IP_EVENT_STA_GOT_IP) {

        ip_event_got_ip_t *evt =
            (ip_event_got_ip_t *)event_data;

        ESP_LOGI(TAG, "Got IP: " IPSTR,
                 IP2STR(&evt->ip_info.ip));

        g_connected = true;

        // 获取 IP 后启动网页服务器
        start_http_server();
    }
}

// ==================== 对外接口 ====================

void WiFi_Init(void)
{
    ESP_LOGI(TAG, "Initializing WiFi...");

    // 1. 创建互斥锁
    g_rc_mutex = xSemaphoreCreateMutex();

    if (g_rc_mutex == NULL) {
        ESP_LOGE(TAG, "RC mutex create failed");
        return;
    }

    // 2. 初始化 NVS
    esp_err_t ret = nvs_flash_init();

    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {

        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    // 3. 初始化 TCP/IP 栈
    ESP_ERROR_CHECK(esp_netif_init());

    ret = esp_event_loop_create_default();

    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ret);
    }

    // 4. 创建 STA 网络接口
    esp_netif_create_default_wifi_sta();

    // 5. 初始化 WiFi 驱动
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 6. 注册 WiFi 事件
    ESP_ERROR_CHECK(
        esp_event_handler_instance_register(
            WIFI_EVENT,
            ESP_EVENT_ANY_ID,
            &wifi_event_handler,
            NULL,
            NULL
        )
    );

    ESP_ERROR_CHECK(
        esp_event_handler_instance_register(
            IP_EVENT,
            IP_EVENT_STA_GOT_IP,
            &wifi_event_handler,
            NULL,
            NULL
        )
    );

    // 7. 配置手机热点
    wifi_config_t wifi_config = {};

    strncpy(
        (char *)wifi_config.sta.ssid,
        WIFI_SSID,
        sizeof(wifi_config.sta.ssid) - 1
    );

    strncpy(
        (char *)wifi_config.sta.password,
        WIFI_PASSWORD,
        sizeof(wifi_config.sta.password) - 1
    );

    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    // 8. 设置 STA 模式
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    ESP_ERROR_CHECK(
        esp_wifi_set_config(WIFI_IF_STA, &wifi_config)
    );

    // 9. 启动 WiFi
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi initialization complete");
    ESP_LOGI(TAG, "Waiting for Android hotspot...");
}

bool WiFi_Is_Connected(void)
{
    return g_connected;
}

bool WiFi_GetRCCommand(RCCommand_t *out)
{
    if (out == NULL || g_rc_mutex == NULL) {
        return false;
    }

    if (xSemaphoreTake(g_rc_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        *out = {};
        return false;
    }

    int64_t now = esp_timer_get_time();

    bool valid =
        g_connected &&
        g_last_rc_time_us > 0 &&
        (now - g_last_rc_time_us <= RC_TIMEOUT_US);

    if (valid) {
        *out = g_last_rc;
    } else {
        // 超时后立即清除遥控状态
        *out = {};
        g_last_rc = {};
        g_last_rc_time_us = 0;
    }

    xSemaphoreGive(g_rc_mutex);

    return valid;
}

void WiFi_SendTelemetry(const Telemetry_t *tlm)
{
    if (tlm == NULL || g_rc_mutex == NULL) {
        return;
    }

    // 保存最新遥测数据
    // 下一次手机发送遥控数据时，通过 WebSocket 回传
    if (xSemaphoreTake(g_rc_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {

        g_last_telemetry = *tlm;

        xSemaphoreGive(g_rc_mutex);
    }
}
