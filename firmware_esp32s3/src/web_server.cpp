/**
 * @file web_server.cpp
 * @brief 轻量零 ArduinoJson 依赖的 WebSocket + HTTP 服务实现
 */

#include "web_server.h"
#include "web_ui_html.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace web {

namespace {
constexpr const char* kApSsid = "AckermannCar-S3";
constexpr const char* kApPass = "12345678";

WebServer s_http(80);
WebSocketsServer s_ws(81);
CarWebServer* s_instance = nullptr;

// 极简轻量 JSON 字段提取（无堆碎片，专为扁平控制/调参 JSON 设计）
bool json_find_float(const char* json, const char* key, float& out_val) {
    char pat[32];
    std::snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char* p = std::strstr(json, pat);
    if (!p) return false;
    p += std::strlen(pat);
    while (*p == ' ') ++p;
    char* endp = nullptr;
    float v = std::strtof(p, &endp);
    if (endp == p) return false;
    out_val = v;
    return true;
}

bool json_find_bool(const char* json, const char* key, bool& out_val) {
    char pat[32];
    std::snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char* p = std::strstr(json, pat);
    if (!p) return false;
    p += std::strlen(pat);
    while (*p == ' ') ++p;
    if (std::strncmp(p, "true", 4) == 0 || *p == '1') {
        out_val = true;
        return true;
    }
    if (std::strncmp(p, "false", 5) == 0 || *p == '0') {
        out_val = false;
        return true;
    }
    return false;
}

bool json_find_string(const char* json, const char* key, char* buf, size_t buf_len) {
    char pat[32];
    std::snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char* p = std::strstr(json, pat);
    if (!p) return false;
    p += std::strlen(pat);
    size_t i = 0;
    while (*p && *p != '"' && (i + 1) < buf_len) {
        buf[i++] = *p++;
    }
    buf[i] = '\0';
    return (i > 0);
}
} // namespace

void CarWebServer::begin(hal::PersistedConfig* cfg_ref, const WebServerCallbacks& cbs) {
    cfg_ref_ = cfg_ref;
    cbs_ = cbs;
    s_instance = this;

    // 默认开启 AP 热点模式（免路由器、实车户外直连 192.168.4.1）；
    // 同时保持 WIFI_AP_STA 模式便于将来按需接入局域网
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(kApSsid, kApPass, 6, 0, 4);
    IPAddress ip = WiFi.softAPIP();
    std::snprintf(ip_str_, sizeof(ip_str_), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);

    s_http.on("/", HTTP_GET, []() {
        s_http.send_P(200, "text/html; charset=utf-8", kWebUiHtml);
    });
    s_http.onNotFound([]() {
        s_http.sendHeader("Location", "/", true);
        s_http.send(302, "text/plain", "");
    });
    s_http.begin();

    s_ws.begin();
    s_ws.onEvent([](uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
        if (!s_instance) return;
        if (type == WStype_TEXT && payload && length > 0) {
            s_instance->handle_ws_message(num, reinterpret_cast<const char*>(payload));
        } else if (type == WStype_DISCONNECTED) {
            // 任意客户端断开时若无其他客户端，安全关闭 Web 遥控
            if (s_ws.connectedClients() == 0) {
                portENTER_CRITICAL(&app::g_shared.mux);
                app::g_shared.from_core0.web_rc_enabled = false;
                app::g_shared.from_core0.web_rc_throttle = 0.0f;
                portEXIT_CRITICAL(&app::g_shared.mux);
            }
        }
    });
}

void CarWebServer::send_config_snapshot(uint8_t client_num) {
    if (!cfg_ref_) return;
    char buf[256];
    const auto& s1 = cfg_ref_->sys1;
    const auto& s2 = cfg_ref_->sys2;
    const auto& dsm = cfg_ref_->dsm;
    std::snprintf(
        buf, sizeof(buf),
        "{\"type\":\"cfg\",\"wb\":%.2f,\"expo\":%.2f,\"vmax\":%.2f,\"vrev\":%.2f,"
        "\"acc\":%.2f,\"idle\":%.2f,\"imode\":%u,\"fcap\":%u,\"raeb\":%u}",
        s1.wheelbase_m, s1.steering_expo, s1.max_vehicle_speed_m_s, s1.max_reverse_speed_m_s,
        s2.max_linear_accel_m_s2, s2.idle_target_speed_m_s,
        s2.idle_coast_mode == kin::IdleCoastMode::IDLE_CREEP ? 0U : 1U,
        dsm.enable_front_speed_cap ? 1U : 0U,
        dsm.enable_rear_aeb ? 1U : 0U
    );
    s_ws.sendTXT(client_num, buf);
}

void CarWebServer::handle_ws_message(uint8_t client_num, const char* payload) {
    char cmd[24] = {0};
    if (!json_find_string(payload, "cmd", cmd, sizeof(cmd))) {
        return;
    }

    if (std::strcmp(cmd, "rc") == 0) {
        bool en = false, br = false;
        float th = 0.0f, st = 0.0f;
        json_find_bool(payload, "en", en);
        json_find_float(payload, "th", th);
        json_find_float(payload, "st", st);
        json_find_bool(payload, "br", br);

        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.web_rc_enabled = en;
        app::g_shared.from_core0.web_rc_throttle = kin::clampf(th, -1.0f, 1.0f);
        app::g_shared.from_core0.web_rc_steering_deg = kin::clampf(st, -180.0f, 180.0f);
        app::g_shared.from_core0.web_rc_brake = br;
        app::g_shared.from_core0.web_rc_last_ms = millis();
        portEXIT_CRITICAL(&app::g_shared.mux);
    } else if (std::strcmp(cmd, "estop") == 0) {
        bool on = true;
        json_find_bool(payload, "on", on);
        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.web_estop_latched = on;
        portEXIT_CRITICAL(&app::g_shared.mux);
    } else if (std::strcmp(cmd, "pivot_toggle") == 0) {
        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.pivot_toggle_pending = true;
        portEXIT_CRITICAL(&app::g_shared.mux);
    } else if (std::strcmp(cmd, "clear_fault") == 0) {
        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.clear_fault_pending = true;
        portEXIT_CRITICAL(&app::g_shared.mux);
    } else if (std::strcmp(cmd, "get_cfg") == 0) {
        send_config_snapshot(client_num);
    } else if (std::strcmp(cmd, "calib") == 0) {
        char step[24] = {0};
        if (json_find_string(payload, "step", step, sizeof(step)) && cbs_.on_calib_action) {
            cbs_.on_calib_action(step);
        }
    } else if (std::strcmp(cmd, "save_nvs") == 0) {
        if (cbs_.on_save_nvs) {
            cbs_.on_save_nvs();
        }
    } else if (std::strcmp(cmd, "set_cfg") == 0 && cfg_ref_) {
        float v = 0.0f;
        bool b = false;
        if (json_find_float(payload, "wb", v))    cfg_ref_->sys1.wheelbase_m = kin::clampf(v, 0.20f, 1.50f);
        if (json_find_float(payload, "expo", v))  cfg_ref_->sys1.steering_expo = kin::clampf(v, 0.0f, 0.9f);
        if (json_find_float(payload, "vmax", v))  cfg_ref_->sys1.max_vehicle_speed_m_s = kin::clampf(v, 0.5f, 4.5f);
        if (json_find_float(payload, "vrev", v)) {
            cfg_ref_->sys1.max_reverse_speed_m_s = kin::clampf(v, 0.3f, 2.0f);
            cfg_ref_->dsm.reverse_max_speed_m_s = cfg_ref_->sys1.max_reverse_speed_m_s;
        }
        if (json_find_float(payload, "acc", v))   cfg_ref_->sys2.max_linear_accel_m_s2 = kin::clampf(v, 0.3f, 3.0f);
        if (json_find_float(payload, "idle", v))  cfg_ref_->sys2.idle_target_speed_m_s = kin::clampf(v, 0.1f, 0.8f);
        if (json_find_float(payload, "imode", v)) {
            cfg_ref_->sys2.idle_coast_mode = (v < 0.5f)
                ? kin::IdleCoastMode::IDLE_CREEP
                : kin::IdleCoastMode::COAST_TO_STOP;
        }
        if (json_find_bool(payload, "fcap", b))   cfg_ref_->dsm.enable_front_speed_cap = b;
        if (json_find_bool(payload, "raeb", b))   cfg_ref_->dsm.enable_rear_aeb = b;

        bool save_flag = false;
        json_find_bool(payload, "save", save_flag);
        if (cbs_.on_config_updated) {
            cbs_.on_config_updated(*cfg_ref_, save_flag);
        }
        send_config_snapshot(client_num);
    }
}

void CarWebServer::loop(const app::SharedTelemetry& t, uint32_t now_ms) {
    s_http.handleClient();
    s_ws.loop();

    if ((now_ms - last_broadcast_ms_) < 100U || s_ws.connectedClients() == 0) {
        return; // 10Hz 推流，无连接时零序列化开销
    }
    last_broadcast_ms_ = now_ms;

    char buf[320];
    std::snprintf(
        buf, sizeof(buf),
        "{\"g\":\"%s\",\"kmh\":%.2f,\"lr\":%.1f,\"rr\":%.1f,\"st\":%.1f,\"odo\":%.2f,"
        "\"ta\":%.0f,\"tn\":%.2f,\"ba\":%.0f,\"bn\":%.2f,\"bv\":%.2f,\"bp\":%u,"
        "\"fd\":%.2f,\"rd\":%.2f,\"ltr\":%.1f,\"wrc\":%u,\"fcap\":%u,\"raeb\":%u,"
        "\"pf\":%u,\"ez\":%u,\"lb\":%u,\"ah\":%u}",
        kin::gear_to_string(t.gear),
        t.speed_km_h, t.left_rpm, t.right_rpm, t.steering_deg, t.trip_odometer_m,
        t.throttle_adc_raw, t.throttle_norm, t.brake_adc_raw, t.brake_norm,
        t.battery_v, static_cast<unsigned>(t.battery_pct),
        t.front_ultra_m, t.rear_ultra_m, t.rollover_risk_pct,
        t.web_rc_active ? 1U : 0U,
        t.front_cap_active ? 1U : 0U,
        t.rear_aeb_active ? 1U : 0U,
        t.pedal_fault ? 1U : 0U,
        t.estop_waiting_zero ? 1U : 0U,
        t.low_battery_active ? 1U : 0U,
        t.auto_hold_active ? 1U : 0U
    );
    s_ws.broadcastTXT(buf);
}

} // namespace web
