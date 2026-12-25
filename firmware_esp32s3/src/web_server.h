/**
 * @file web_server.h
 * @brief Wi-Fi AP+STA + HTTP 单页 WebUI + WebSocket 10Hz 遥测与遥控/调参/标定服务
 */

#pragma once

#include <stdint.h>
#include "app_shared.h"
#include "hal_inputs.h"

namespace web {

struct WebServerCallbacks {
    void (*on_calib_action)(const char* step_name) = nullptr;
    void (*on_save_nvs)() = nullptr;
    void (*on_config_updated)(const hal::PersistedConfig& cfg, bool save_nvs) = nullptr;
};

class CarWebServer {
public:
    void begin(hal::PersistedConfig* cfg_ref, const WebServerCallbacks& cbs);

    // Core 0 主循环高频调用：处理 HTTP、WebSocket 报文与 10Hz 遥测广播
    void loop(const app::SharedTelemetry& t, uint32_t now_ms);

    const char* ip_address() const { return ip_str_; }

private:
    void handle_ws_message(uint8_t client_num, const char* payload);
    void send_config_snapshot(uint8_t client_num);

    hal::PersistedConfig* cfg_ref_ = nullptr;
    WebServerCallbacks cbs_;
    uint32_t last_broadcast_ms_ = 0;
    char ip_str_[24] = "192.168.4.1";
};

} // namespace web
