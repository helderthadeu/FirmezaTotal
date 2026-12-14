#include "web_server.h"
#include "app_bridge.h"

#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <new>

namespace {

constexpr size_t MAX_CONFIG_BODY_BYTES = 1536;
constexpr size_t MAX_WS_PAYLOAD_BYTES = 1024;
constexpr size_t MAX_WS_FRAG_SLOTS = 4;
constexpr uint32_t TELEMETRY_PERIOD_MS = 67; // ~15 Hz
constexpr uint32_t WIFI_RELOAD_DEBOUNCE_MS = 450;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

std::atomic<bool> g_wifiReloadPending{false};
std::atomic<uint32_t> g_wifiReloadRequestMs{0};

bool g_littlefsOk = false;
bool g_mdnsStarted = false;

struct BodyBuffer {
    char data[MAX_CONFIG_BODY_BYTES + 1];
    size_t len;
    bool overflow;
};

struct WsFragSlot {
    bool active;
    uint32_t clientId;
    size_t len;
    bool overflow;
    char data[MAX_WS_PAYLOAD_BYTES + 1];
};

WsFragSlot g_wsFragSlots[MAX_WS_FRAG_SLOTS] = {};

float round1(float v, float fallback = 0.0f) {
    if (!std::isfinite(v)) {
        return fallback;
    }
    return roundf(v * 10.0f) / 10.0f;
}

void copyStrSafe(char *dst, size_t dstSize, const char *src) {
    if (dstSize == 0) {
        return;
    }
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    strncpy(dst, src, dstSize - 1);
    dst[dstSize - 1] = '\0';
}

void sendJsonResponse(AsyncWebServerRequest *request, int statusCode, const JsonDocument &doc) {
    String payload;
    serializeJson(doc, payload);
    AsyncWebServerResponse *response =
        request->beginResponse(statusCode, "application/json; charset=utf-8", payload);
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
}

void sendJsonError(AsyncWebServerRequest *request, int statusCode, const char *message) {
    JsonDocument doc;
    doc["ok"] = false;
    doc["error"] = message;
    sendJsonResponse(request, statusCode, doc);
}

void sendJsonReply(AsyncWebSocketClient *client, const String &payload) {
    if (client != nullptr) {
        if (client->canSend()) {
            client->text(payload);
        }
    } else {
        bridgeSerialWriteLine(payload.c_str());
    }
}

void sendWsAck(AsyncWebSocketClient *client, uint32_t seq, bool ok, const char *cmd,
               const char *errorMsg = nullptr) {
    if (client != nullptr && !client->canSend()) {
        return;
    }
    JsonDocument doc;
    doc["type"] = "ack";
    doc["seq"] = seq;
    doc["ok"] = ok;
    doc["cmd"] = cmd;
    if (!ok && errorMsg != nullptr) {
        doc["error"] = errorMsg;
    }
    String payload;
    serializeJson(doc, payload);
    sendJsonReply(client, payload);
}

bool parseAngleValue(JsonVariantConst val, float &outDeg) {
    if (!val.is<float>() && !val.is<int>()) {
        return false;
    }
    const float deg = val.as<float>();
    if (!std::isfinite(deg) || deg < 0.0f || deg > 180.0f) {
        return false;
    }
    outDeg = deg;
    return true;
}

bool parseOptionalConfigAngle(JsonObjectConst obj, const char *key, AsyncWebServerRequest *request,
                              float &outDeg, bool &outProvided) {
    outProvided = false;
    if (obj[key].isNull()) {
        return true;
    }
    if (!parseAngleValue(obj[key], outDeg)) {
        char msg[80];
        snprintf(msg, sizeof(msg), "servo.%s deve ser numerico entre 0 e 180 graus.", key);
        sendJsonError(request, 400, msg);
        return false;
    }
    outProvided = true;
    return true;
}

void populateTelemetryJson(JsonObject root, const TelemetrySnapshot &snap) {
    const uint32_t nowMs = millis();
    root["ts"] = nowMs;

    JsonObject tof = root["tof"].to<JsonObject>();
    tof["ok"] = snap.tof_ok;
    tof["addr"] = "0x29";
    tof["hz"] = 15;

    JsonArray zonesMm = tof["zones_mm"].to<JsonArray>();
    for (int i = 0; i < 16; ++i) {
        if (snap.tof_zones_mm[i] < 0) {
            zonesMm.add(nullptr);
        } else {
            zonesMm.add(snap.tof_zones_mm[i]);
        }
    }

    JsonArray zonesStatus = tof["zones_status"].to<JsonArray>();
    for (int i = 0; i < 16; ++i) {
        zonesStatus.add(snap.tof_zones_status[i]);
    }

    tof["valid_zones"] = snap.tof_valid_zones;
    tof["min_dist_mm"] = round1(snap.tof_min_dist_mm, 0.0f);
    tof["errors"] = snap.tof_errors;
    tof["recoveries"] = snap.tof_recoveries;
    tof["stale_ms"] = (snap.tof_last_frame_ms > 0 && nowMs >= snap.tof_last_frame_ms)
                          ? (nowMs - snap.tof_last_frame_ms)
                          : 0;

    JsonObject servo = root["servo"].to<JsonObject>();
    servo["enabled"] = snap.servo_enabled;
    servo["ok"] = snap.servo_ok;
    servo["addr"] = "0x40";
    servo["channel"] = 0;
    servo["channel_2"] = 1;
    servo["mirror"] = snap.servo_mirror;
    servo["mode"] = snap.servo_manual_mode ? "manual" : "auto";
    servo["raw_target_deg"] = round1(snap.servo_raw_target_deg, 90.0f);
    servo["current_deg"] = round1(snap.servo_current_deg, 90.0f);
    servo["pulse_us"] = snap.servo_pulse_us;
    servo["ticks"] = snap.servo_ticks;
    servo["raw_target_deg_2"] = round1(snap.servo2_raw_target_deg, 90.0f);
    servo["current_deg_2"] = round1(snap.servo2_current_deg, 90.0f);
    servo["pulse_us_2"] = snap.servo2_pulse_us;
    servo["ticks_2"] = snap.servo2_ticks;
    servo["lockout_ms"] = snap.servo_lockout_ms;

    const ServoCalibrationState cal = bridgeGetServoCalibState();
    const uint8_t activeServo =
        (cal.step == ServoCalibStep::S1_MAX || cal.step == ServoCalibStep::S1_MIN)
            ? 1
            : ((cal.step == ServoCalibStep::S2_MAX || cal.step == ServoCalibStep::S2_MIN) ? 2 : 0);
    const char *targetHeight =
        (cal.step == ServoCalibStep::S1_MAX || cal.step == ServoCalibStep::S2_MAX)
            ? "max"
            : ((cal.step == ServoCalibStep::S1_MIN || cal.step == ServoCalibStep::S2_MIN) ? "min" : "none");

    JsonObject calib = servo["calibration"].to<JsonObject>();
    calib["enabled"] = cal.enabled;
    calib["calibrated"] = cal.calibrated;
    calib["active"] = cal.active;
    calib["step"] = bridgeCalibStepToStr(cal.step);
    calib["step_index"] = static_cast<uint8_t>(cal.step);
    calib["active_servo"] = activeServo;
    calib["target_height"] = targetHeight;
    calib["live_angle_deg"] = round1(cal.live_angle_deg, 90.0f);
    calib["s1_min_deg"] = round1(cal.s1_min_deg, 180.0f);
    calib["s1_max_deg"] = round1(cal.s1_max_deg, 70.0f);
    calib["s2_min_deg"] = round1(cal.s2_min_deg, 90.0f);
    calib["s2_max_deg"] = round1(cal.s2_max_deg, 130.0f);
    calib["draft_s1_max_deg"] = round1(cal.draft_s1_max_deg, 70.0f);
    calib["draft_s1_min_deg"] = round1(cal.draft_s1_min_deg, 180.0f);
    calib["draft_s2_max_deg"] = round1(cal.draft_s2_max_deg, 130.0f);
    calib["draft_s2_min_deg"] = round1(cal.draft_s2_min_deg, 90.0f);

    JsonObject motors = root["motors"].to<JsonObject>();
    motors["enabled"] = snap.motors_enabled;
    motors["speed_a"] = snap.motors_speed_a;
    motors["speed_b"] = snap.motors_speed_b;
    motors["default_speed"] = snap.motors_default_speed;
    motors["kick_active"] = snap.motors_kick_active;
    motors["steer_hold_ms"] = snap.motors_steer_hold_ms;
    motors["steer_max_hold_ms"] = snap.motors_steer_max_hold_ms;
    motors["steer_cutoff"] = snap.motors_steer_cutoff;
    motors["routine"] = bridgeRoutineToStr(snap.motors_routine);

    JsonObject vehicle = root["vehicle"].to<JsonObject>();
    vehicle["speed_calc_enabled"] = snap.vehicle_speed_calc_enabled;
    vehicle["speed_kmh"] = round1(snap.vehicle_speed_kmh, 0.0f);
    vehicle["pulses_total"] = snap.vehicle_pulses_total;

    JsonObject sys = root["system"].to<JsonObject>();
    sys["uptime_ms"] = nowMs;
    sys["rssi_dbm"] = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -50;
    sys["free_heap"] = ESP.getFreeHeap();
    sys["reset_reason"] = bridgeResetReasonToStr(esp_reset_reason());
    sys["latency_ms"] = snap.system_latency_ms;
}

void populateConfigJson(JsonObject root, const SystemConfig &cfg) {
    JsonObject wifi = root["wifi"].to<JsonObject>();
    wifi["ap_ssid"] = cfg.ap_ssid;
    wifi["ap_has_password"] = (strlen(cfg.ap_password) > 0);
    wifi["sta_enabled"] = cfg.sta_enabled;
    wifi["sta_ssid"] = cfg.sta_ssid;
    wifi["sta_has_password"] = (strlen(cfg.sta_password) > 0);

    JsonObject motors = root["motors"].to<JsonObject>();
    motors["default_speed"] = cfg.motor_default_speed;

    JsonObject servo = root["servo"].to<JsonObject>();
    servo["mode"] = cfg.servo_manual_mode ? "manual" : "auto";
    servo["angle_deg"] = round1(cfg.servo_manual_angle_deg, 90.0f);
    servo["angle_deg_2"] = round1(cfg.servo2_manual_angle_deg, 90.0f);
    servo["invert"] = cfg.servo_invert;
    servo["mirror"] = cfg.servo_mirror;
    servo["s1_min_deg"] = round1(cfg.servo1_min_deg, 180.0f);
    servo["s1_max_deg"] = round1(cfg.servo1_max_deg, 70.0f);
    servo["s2_min_deg"] = round1(cfg.servo2_min_deg, 90.0f);
    servo["s2_max_deg"] = round1(cfg.servo2_max_deg, 130.0f);
    servo["calibrated"] = cfg.servo_calibrated;
    servo["calibration_enabled"] = bridgeIsServoCalibEnabled();
}

void applyWifiConfig(const SystemConfig &cfg) {
    WiFi.setSleep(false);

    const bool hasSta = cfg.sta_enabled && (strlen(cfg.sta_ssid) > 0);
    WiFi.mode(hasSta ? WIFI_AP_STA : WIFI_AP);

    IPAddress apIP(192, 168, 4, 1);
    IPAddress netMsk(255, 255, 255, 0);
    WiFi.softAPConfig(apIP, apIP, netMsk);

    const char *apSsid = (strlen(cfg.ap_ssid) > 0) ? cfg.ap_ssid : "FirmezaTotal-AP";
    if (strlen(cfg.ap_password) >= 8) {
        WiFi.softAP(apSsid, cfg.ap_password);
    } else {
        WiFi.softAP(apSsid);
    }

    if (hasSta) {
        const char *staPass = (strlen(cfg.sta_password) > 0) ? cfg.sta_password : nullptr;
        WiFi.begin(cfg.sta_ssid, staPass);
    } else {
        WiFi.disconnect(false, false);
    }

    MDNS.end();
    g_mdnsStarted = MDNS.begin("firmeza");
    if (g_mdnsStarted) {
        MDNS.addService("http", "tcp", 80);
    }
}

void onStatusGet(AsyncWebServerRequest *request) {
    const SystemConfig cfg = bridgeGetConfig();
    const TelemetrySnapshot snap = bridgeGetTelemetry();

    JsonDocument doc;
    populateTelemetryJson(doc.to<JsonObject>(), snap);

    const bool staConnected = (WiFi.status() == WL_CONNECTED);
    doc["ap_ssid"] = (strlen(cfg.ap_ssid) > 0) ? cfg.ap_ssid : "FirmezaTotal-AP";
    doc["ap_ip"] = WiFi.softAPIP().toString();
    doc["sta_connected"] = staConnected;
    doc["sta_ip"] = staConnected ? WiFi.localIP().toString() : "";
    doc["mdns"] = "firmeza.local";
    doc["littlefs_ok"] = g_littlefsOk;
    doc["ws_clients"] = ws.count();

    sendJsonResponse(request, 200, doc);
}

void onConfigGet(AsyncWebServerRequest *request) {
    const SystemConfig cfg = bridgeGetConfig();
    JsonDocument doc;
    populateConfigJson(doc.to<JsonObject>(), cfg);
    sendJsonResponse(request, 200, doc);
}

void onConfigPostBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index,
                      size_t total) {
    if (index == 0) {
        if (request->_tempObject != nullptr) {
            delete static_cast<BodyBuffer *>(request->_tempObject);
            request->_tempObject = nullptr;
        }
        BodyBuffer *newBuf = new (std::nothrow) BodyBuffer();
        if (newBuf == nullptr) {
            return;
        }
        newBuf->len = 0;
        newBuf->overflow = false;
        newBuf->data[0] = '\0';
        request->_tempObject = newBuf;

        request->onDisconnect([request]() {
            if (request->_tempObject != nullptr) {
                delete static_cast<BodyBuffer *>(request->_tempObject);
                request->_tempObject = nullptr;
            }
        });
    }

    BodyBuffer *buf = static_cast<BodyBuffer *>(request->_tempObject);
    if (buf == nullptr) {
        return;
    }

    if (total > MAX_CONFIG_BODY_BYTES || index + len > MAX_CONFIG_BODY_BYTES) {
        buf->overflow = true;
        return;
    }

    if (len > 0 && data != nullptr) {
        memcpy(buf->data + index, data, len);
        if (index + len > buf->len) {
            buf->len = index + len;
        }
        buf->data[buf->len] = '\0';
    }
}

void onConfigPostRequest(AsyncWebServerRequest *request) {
    BodyBuffer *buf = static_cast<BodyBuffer *>(request->_tempObject);
    request->_tempObject = nullptr;

    if (buf == nullptr) {
        sendJsonError(request, 400, "Corpo da requisicao ausente ou sem memoria.");
        return;
    }

    const bool overflow = buf->overflow;
    const size_t bodyLen = buf->len;

    if (overflow) {
        delete buf;
        buf = nullptr;
        sendJsonError(request, 413, "Payload excede o limite de 1536 bytes.");
        return;
    }

    if (bodyLen == 0) {
        delete buf;
        buf = nullptr;
        sendJsonError(request, 400, "Corpo JSON vazio.");
        return;
    }

    JsonDocument doc;
    DeserializationError parseErr = deserializeJson(doc, buf->data, bodyLen);

    delete buf;
    buf = nullptr;

    if (parseErr || !doc.is<JsonObject>()) {
        sendJsonError(request, 400, "Payload JSON invalido.");
        return;
    }

    SystemConfig nextCfg = bridgeGetConfig();
    bool defaultSpeedChanged = false;
    bool servoConfigChanged = false;

    if (!doc["wifi"].isNull()) {
        if (!doc["wifi"].is<JsonObject>()) {
            sendJsonError(request, 400, "Campo 'wifi' deve ser um objeto JSON.");
            return;
        }
        JsonObjectConst wifi = doc["wifi"].as<JsonObjectConst>();

        if (!wifi["ap_ssid"].isNull()) {
            if (!wifi["ap_ssid"].is<const char *>()) {
                sendJsonError(request, 400, "wifi.ap_ssid deve ser uma string.");
                return;
            }
            const char *s = wifi["ap_ssid"].as<const char *>();
            const size_t slen = strlen(s);
            if (slen < 1 || slen > 32) {
                sendJsonError(request, 400, "wifi.ap_ssid deve ter entre 1 e 32 caracteres.");
                return;
            }
            copyStrSafe(nextCfg.ap_ssid, sizeof(nextCfg.ap_ssid), s);
        }

        if (!wifi["ap_password"].isNull()) {
            if (!wifi["ap_password"].is<const char *>()) {
                sendJsonError(request, 400, "wifi.ap_password deve ser uma string.");
                return;
            }
            const char *p = wifi["ap_password"].as<const char *>();
            const size_t plen = strlen(p);
            if (plen > 0 && plen < 8) {
                sendJsonError(request, 400,
                              "wifi.ap_password deve ser vazia (rede aberta) ou ter 8 a 63 caracteres.");
                return;
            }
            if (plen > 63) {
                sendJsonError(request, 400, "wifi.ap_password deve ter no maximo 63 caracteres.");
                return;
            }
            copyStrSafe(nextCfg.ap_password, sizeof(nextCfg.ap_password), p);
        }

        if (!wifi["sta_enabled"].isNull()) {
            if (!wifi["sta_enabled"].is<bool>()) {
                sendJsonError(request, 400, "wifi.sta_enabled deve ser booleano.");
                return;
            }
            nextCfg.sta_enabled = wifi["sta_enabled"].as<bool>();
        }

        if (!wifi["sta_ssid"].isNull()) {
            if (!wifi["sta_ssid"].is<const char *>()) {
                sendJsonError(request, 400, "wifi.sta_ssid deve ser uma string.");
                return;
            }
            const char *s = wifi["sta_ssid"].as<const char *>();
            if (strlen(s) > 32) {
                sendJsonError(request, 400, "wifi.sta_ssid deve ter no maximo 32 caracteres.");
                return;
            }
            copyStrSafe(nextCfg.sta_ssid, sizeof(nextCfg.sta_ssid), s);
        }

        if (!wifi["sta_password"].isNull()) {
            if (!wifi["sta_password"].is<const char *>()) {
                sendJsonError(request, 400, "wifi.sta_password deve ser uma string.");
                return;
            }
            const char *p = wifi["sta_password"].as<const char *>();
            if (strlen(p) > 63) {
                sendJsonError(request, 400, "wifi.sta_password deve ter no maximo 63 caracteres.");
                return;
            }
            copyStrSafe(nextCfg.sta_password, sizeof(nextCfg.sta_password), p);
        }
    }

    if (!doc["motors"].isNull()) {
        if (!doc["motors"].is<JsonObject>()) {
            sendJsonError(request, 400, "Campo 'motors' deve ser um objeto JSON.");
            return;
        }
        JsonObjectConst motors = doc["motors"].as<JsonObjectConst>();
        if (!motors["default_speed"].isNull()) {
            if (!motors["default_speed"].is<int>() && !motors["default_speed"].is<float>()) {
                sendJsonError(request, 400, "motors.default_speed deve ser numerico (0..255).");
                return;
            }
            int spd = static_cast<int>(lroundf(motors["default_speed"].as<float>()));
            if (spd < 0) spd = 0;
            if (spd > 255) spd = 255;
            if (spd != nextCfg.motor_default_speed) {
                nextCfg.motor_default_speed = spd;
                defaultSpeedChanged = true;
            }
        }
    }

    if (!doc["servo"].isNull()) {
        if (!doc["servo"].is<JsonObject>()) {
            sendJsonError(request, 400, "Campo 'servo' deve ser um objeto JSON.");
            return;
        }
        JsonObjectConst servo = doc["servo"].as<JsonObjectConst>();

        if (!servo["mode"].isNull()) {
            if (!servo["mode"].is<const char *>()) {
                sendJsonError(request, 400, "servo.mode deve ser 'auto' ou 'manual'.");
                return;
            }
            const char *modeStr = servo["mode"].as<const char *>();
            if (strcmp(modeStr, "manual") == 0) {
                nextCfg.servo_manual_mode = true;
                servoConfigChanged = true;
            } else if (strcmp(modeStr, "auto") == 0) {
                nextCfg.servo_manual_mode = false;
                servoConfigChanged = true;
            } else {
                sendJsonError(request, 400, "servo.mode deve ser 'auto' ou 'manual'.");
                return;
            }
        }

        float parsedVal = 0.0f;
        bool provided = false;

        if (!parseOptionalConfigAngle(servo, "angle_deg", request, parsedVal, provided)) return;
        if (provided) {
            nextCfg.servo_manual_angle_deg = parsedVal;
            servoConfigChanged = true;
        }

        if (!parseOptionalConfigAngle(servo, "angle_deg_2", request, parsedVal, provided)) return;
        if (provided) {
            nextCfg.servo2_manual_angle_deg = parsedVal;
            servoConfigChanged = true;
        }

        bool endpointsUpdated = false;
        if (!parseOptionalConfigAngle(servo, "s1_min_deg", request, parsedVal, provided)) return;
        if (provided) { nextCfg.servo1_min_deg = parsedVal; endpointsUpdated = true; }
        if (!parseOptionalConfigAngle(servo, "s1_max_deg", request, parsedVal, provided)) return;
        if (provided) { nextCfg.servo1_max_deg = parsedVal; endpointsUpdated = true; }
        if (!parseOptionalConfigAngle(servo, "s2_min_deg", request, parsedVal, provided)) return;
        if (provided) { nextCfg.servo2_min_deg = parsedVal; endpointsUpdated = true; }
        if (!parseOptionalConfigAngle(servo, "s2_max_deg", request, parsedVal, provided)) return;
        if (provided) { nextCfg.servo2_max_deg = parsedVal; endpointsUpdated = true; }
        if (endpointsUpdated) {
            nextCfg.servo_calibrated = true;
        }

        if (!servo["invert"].isNull()) {
            if (!servo["invert"].is<bool>()) {
                sendJsonError(request, 400, "servo.invert deve ser booleano.");
                return;
            }
            nextCfg.servo_invert = servo["invert"].as<bool>();
        }

        if (!servo["mirror"].isNull()) {
            if (!servo["mirror"].is<bool>()) {
                sendJsonError(request, 400, "servo.mirror deve ser booleano.");
                return;
            }
            nextCfg.servo_mirror = servo["mirror"].as<bool>();
        }
    }

    bool wifiChanged = false;
    if (!bridgeUpdateConfig(nextCfg, true, wifiChanged)) {
        sendJsonError(request, 500, "Falha ao salvar configuracoes na NVS.");
        return;
    }

    if (defaultSpeedChanged) {
        MotorCmd cmd{};
        cmd.type = MotorCmdType::CMD_SET_DEFAULT_SPEED;
        cmd.source = MotorCmdSource::HTTP_SRC;
        cmd.speed = static_cast<int16_t>(nextCfg.motor_default_speed);
        bridgeSendMotorCmd(cmd);
    }

    if (servoConfigChanged) {
        bridgeSetServoManualAngles(nextCfg.servo_manual_mode,
                                   nextCfg.servo_manual_angle_deg,
                                   nextCfg.servo2_manual_angle_deg,
                                   true, true);
    }

    if (wifiChanged) {
        webServerRequestWifiReload();
    }

    bridgeEmitEvent("info", "system", "Configuracoes atualizadas na NVS.");

    JsonDocument respDoc;
    JsonObject respRoot = respDoc.to<JsonObject>();
    respRoot["ok"] = true;
    respRoot["wifi_reloading"] = wifiChanged;
    populateConfigJson(respRoot, bridgeGetConfig());
    sendJsonResponse(request, 200, respDoc);
}

void onEstopPost(AsyncWebServerRequest *request) {
    bridgeTriggerEstop(MotorCmdSource::HTTP_SRC);
    JsonDocument doc;
    doc["ok"] = true;
    doc["speed_a"] = 0;
    doc["speed_b"] = 0;
    sendJsonResponse(request, 200, doc);
}

WsFragSlot *findFragSlot(uint32_t clientId, bool createIfMissing) {
    WsFragSlot *freeSlot = nullptr;
    for (size_t i = 0; i < MAX_WS_FRAG_SLOTS; ++i) {
        if (g_wsFragSlots[i].active && g_wsFragSlots[i].clientId == clientId) {
            return &g_wsFragSlots[i];
        }
        if (!g_wsFragSlots[i].active && freeSlot == nullptr) {
            freeSlot = &g_wsFragSlots[i];
        }
    }
    if (createIfMissing && freeSlot != nullptr) {
        freeSlot->active = true;
        freeSlot->clientId = clientId;
        freeSlot->len = 0;
        freeSlot->overflow = false;
        freeSlot->data[0] = '\0';
        return freeSlot;
    }
    return nullptr;
}

void releaseFragSlot(uint32_t clientId) {
    for (size_t i = 0; i < MAX_WS_FRAG_SLOTS; ++i) {
        if (g_wsFragSlots[i].active && g_wsFragSlots[i].clientId == clientId) {
            g_wsFragSlots[i].active = false;
            g_wsFragSlots[i].len = 0;
            g_wsFragSlots[i].overflow = false;
        }
    }
}

void handleJsonCommand(AsyncWebSocketClient *client, MotorCmdSource source,
                       const char *payload, size_t len) {
    if (payload == nullptr || len == 0) {
        return;
    }
    if (client == nullptr) {
        bridgeTouchSerialStream();
    }

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload, len);
    if (err || !doc.is<JsonObject>()) {
        sendWsAck(client, 0, false, "unknown", "JSON invalido.");
        return;
    }

    const char *type = doc["type"].as<const char *>();
    if (type == nullptr) {
        sendWsAck(client, 0, false, "unknown", "Campo 'type' obrigatorio.");
        return;
    }

    const uint32_t seq = doc["seq"].is<uint32_t>() ? doc["seq"].as<uint32_t>() : 0;

    if (strcmp(type, "serial_stream") == 0) {
        if (!doc["enabled"].is<bool>()) {
            sendWsAck(client, seq, false, "serial_stream", "Parametro 'enabled' deve ser booleano.");
            return;
        }
        const bool enabled = doc["enabled"].as<bool>();
        bridgeSetSerialStreamEnabled(enabled);
        sendWsAck(client, seq, true, "serial_stream");
        return;
    }

    if (strcmp(type, "ping") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        } else if (client == nullptr) {
            bridgeSetSerialStreamEnabled(true);
        }
        const uint64_t clientTs = doc["client_ts"].is<uint64_t>()
                                      ? doc["client_ts"].as<uint64_t>()
                                      : static_cast<uint64_t>(doc["client_ts"].as<double>());
        JsonDocument pong;
        pong["type"] = "pong";
        pong["client_ts"] = clientTs;
        pong["server_ts"] = millis();
        String out;
        serializeJson(pong, out);
        sendJsonReply(client, out);
        return;
    }

    if (strcmp(type, "drive") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        }
        if ((!doc["motor_a"].is<int>() && !doc["motor_a"].is<float>()) ||
            (!doc["motor_b"].is<int>() && !doc["motor_b"].is<float>())) {
            sendWsAck(client, seq, false, "drive", "Parametros motor_a e motor_b invalidos.");
            return;
        }

        int a = static_cast<int>(lroundf(doc["motor_a"].as<float>()));
        int b = static_cast<int>(lroundf(doc["motor_b"].as<float>()));
        if (a < -255) a = -255;
        if (a > 255) a = 255;
        if (b < -255) b = -255;
        if (b > 255) b = 255;

        MotorCmd cmd{};
        cmd.type = MotorCmdType::CMD_DRIVE;
        cmd.source = source;
        cmd.motor_a = static_cast<int16_t>(a);
        cmd.motor_b = static_cast<int16_t>(b);
        cmd.seq = seq;

        if (!bridgeSendMotorCmd(cmd)) {
            sendWsAck(client, seq, false, "drive", "Fila de comandos de motor cheia.");
        }
        return;
    }

    if (strcmp(type, "estop") == 0) {
        bridgeTriggerEstop(source);
        sendWsAck(client, seq, true, "estop");
        return;
    }

    if (strcmp(type, "set_default_speed") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        }
        if (!doc["speed"].is<int>() && !doc["speed"].is<float>()) {
            sendWsAck(client, seq, false, "set_default_speed", "Parametro 'speed' invalido.");
            return;
        }
        int spd = static_cast<int>(lroundf(doc["speed"].as<float>()));
        if (spd < 0) spd = 0;
        if (spd > 255) spd = 255;

        MotorCmd cmd{};
        cmd.type = MotorCmdType::CMD_SET_DEFAULT_SPEED;
        cmd.source = source;
        cmd.speed = static_cast<int16_t>(spd);
        cmd.seq = seq;

        const bool sent = bridgeSendMotorCmd(cmd);
        if (sent) {
            SystemConfig cfg = bridgeGetConfig();
            cfg.motor_default_speed = spd;
            bool wifiChanged = false;
            bridgeUpdateConfig(cfg, false, wifiChanged);
        }
        sendWsAck(client, seq, sent, "set_default_speed",
                  sent ? nullptr : "Fila de comandos de motor cheia.");
        return;
    }

    if (strcmp(type, "routine") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        }
        const char *nameStr = doc["name"].as<const char *>();
        if (nameStr == nullptr) {
            sendWsAck(client, seq, false, "routine", "Parametro 'name' obrigatorio.");
            return;
        }

        RoutineName r = RoutineName::NONE;
        if (strcmp(nameStr, "test") == 0) {
            r = RoutineName::TEST;
        } else if (strcmp(nameStr, "rodas") == 0) {
            r = RoutineName::RODAS;
        } else if (strcmp(nameStr, "abort") == 0) {
            r = RoutineName::ABORT;
        } else {
            sendWsAck(client, seq, false, "routine", "Rotina desconhecida.");
            return;
        }

        int spd = (r == RoutineName::RODAS) ? 255 : bridgeGetConfig().motor_default_speed;
        if (!doc["speed"].isNull()) {
            if (!doc["speed"].is<int>() && !doc["speed"].is<float>()) {
                sendWsAck(client, seq, false, "routine", "Parametro 'speed' invalido.");
                return;
            }
            spd = static_cast<int>(lroundf(doc["speed"].as<float>()));
            if (spd < 0) spd = 0;
            if (spd > 255) spd = 255;
        }

        MotorCmd cmd{};
        cmd.type = MotorCmdType::CMD_ROUTINE;
        cmd.source = source;
        cmd.speed = static_cast<int16_t>(spd);
        cmd.routine = r;
        cmd.seq = seq;

        const bool sent = bridgeSendMotorCmd(cmd);
        sendWsAck(client, seq, sent, "routine",
                  sent ? nullptr : "Fila de comandos de motor cheia.");
        return;
    }

    if (strcmp(type, "servo") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        }
        bool hasMirror = false;
        bool mirrorVal = bridgeIsServoMirror();
        if (!doc["mirror"].isNull()) {
            if (!doc["mirror"].is<bool>()) {
                sendWsAck(client, seq, false, "servo", "Parametro 'mirror' deve ser booleano.");
                return;
            }
            hasMirror = true;
            mirrorVal = doc["mirror"].as<bool>();
        }

        if (doc["mode"].isNull() && hasMirror) {
            bridgeSetServoMirror(mirrorVal);
            sendWsAck(client, seq, true, "servo");
            return;
        }

        const char *modeStr = doc["mode"].as<const char *>();
        if (modeStr == nullptr ||
            (strcmp(modeStr, "auto") != 0 && strcmp(modeStr, "manual") != 0)) {
            sendWsAck(client, seq, false, "servo", "Parametro 'mode' deve ser 'auto' ou 'manual'.");
            return;
        }

        const bool manualMode = (strcmp(modeStr, "manual") == 0);
        const SystemConfig cfg = bridgeGetConfig();
        float angle1Deg = cfg.servo_manual_angle_deg;
        float angle2Deg = cfg.servo2_manual_angle_deg;
        bool hasAngle1 = false;
        bool hasAngle2 = false;

        if (!doc["angle_deg"].isNull()) {
            if (!parseAngleValue(doc["angle_deg"], angle1Deg)) {
                sendWsAck(client, seq, false, "servo", "Parametro 'angle_deg' deve estar entre 0 e 180.");
                return;
            }
            hasAngle1 = true;
        }
        if (!doc["angle_deg_2"].isNull()) {
            if (!parseAngleValue(doc["angle_deg_2"], angle2Deg)) {
                sendWsAck(client, seq, false, "servo", "Parametro 'angle_deg_2' deve estar entre 0 e 180.");
                return;
            }
            hasAngle2 = true;
        }

        bridgeSetServoManualAngles(manualMode, angle1Deg, angle2Deg, hasAngle1, hasAngle2);
        if (hasMirror) {
            bridgeSetServoMirror(mirrorVal);
        }
        sendWsAck(client, seq, true, "servo");
        return;
    }

    if (strcmp(type, "servo_calibration") == 0) {
        if (source == MotorCmdSource::WS_SRC) {
            bridgeRecordWsHeartbeat();
        }
        if (!bridgeIsServoCalibEnabled()) {
            sendWsAck(client, seq, false, "servo_calibration",
                      "Servico de calibracao desativado no firmware (ENABLE_SERVO_CALIBRATION=0).");
            return;
        }

        const char *action = doc["action"].as<const char *>();
        if (action == nullptr) {
            sendWsAck(client, seq, false, "servo_calibration", "Parametro 'action' obrigatorio.");
            return;
        }

        if (strcmp(action, "start") == 0) {
            const TelemetrySnapshot snap = bridgeGetTelemetry();
            const bool ok = bridgeServoCalibStart(snap.servo_current_deg, snap.servo2_current_deg);
            if (ok) {
                bridgeEmitEvent("info", "servo", "Calibracao guiada iniciada: ajuste Servo 1 na altura maxima.");
            }
            sendWsAck(client, seq, ok, "servo_calibration",
                      ok ? nullptr : "Falha ao iniciar calibracao.");
            return;
        }

        if (strcmp(action, "set") == 0) {
            float angleDeg = 0.0f;
            if (doc["angle_deg"].isNull() || !parseAngleValue(doc["angle_deg"], angleDeg)) {
                sendWsAck(client, seq, false, "servo_calibration",
                          "Parametro 'angle_deg' deve ser numerico (0..180).");
                return;
            }
            const bool ok = bridgeServoCalibSetAngle(angleDeg);
            sendWsAck(client, seq, ok, "servo_calibration",
                      ok ? nullptr : "Nenhuma calibracao ativa para ajustar angulo.");
            return;
        }

        if (strcmp(action, "confirm") == 0) {
            bool completed = false;
            const bool ok = bridgeServoCalibConfirm(false, completed);
            if (!ok) {
                sendWsAck(client, seq, false, "servo_calibration",
                          "Nenhuma calibracao ativa para confirmar.");
                return;
            }
            if (completed) {
                const ServoCalibrationState cal = bridgeGetServoCalibState();
                bridgeEmitEvent("info", "servo",
                                "Calibracao concluida e salva! S1=[%.1f..%.1f] S2=[%.1f..%.1f]",
                                cal.s1_min_deg, cal.s1_max_deg, cal.s2_min_deg, cal.s2_max_deg);
            } else {
                const ServoCalibrationState cal = bridgeGetServoCalibState();
                bridgeEmitEvent("info", "servo", "Etapa confirmada; avancando para '%s'.",
                                bridgeCalibStepToStr(cal.step));
            }
            sendWsAck(client, seq, true, "servo_calibration");
            return;
        }

        if (strcmp(action, "cancel") == 0) {
            bridgeServoCalibCancel();
            bridgeEmitEvent("warn", "servo", "Calibracao guiada cancelada.");
            sendWsAck(client, seq, true, "servo_calibration");
            return;
        }

        if (strcmp(action, "reset") == 0) {
            const bool ok = bridgeServoCalibReset(false);
            if (ok) {
                bridgeEmitEvent("info", "servo", "Calibracao restaurada para os valores padrao.");
            }
            sendWsAck(client, seq, ok, "servo_calibration",
                      ok ? nullptr : "Falha ao restaurar calibracao.");
            return;
        }

        sendWsAck(client, seq, false, "servo_calibration", "Acao de calibracao desconhecida.");
        return;
    }

    sendWsAck(client, seq, false, type, "Tipo de comando desconhecido.");
}

void onWsEvent(AsyncWebSocket *serverPtr, AsyncWebSocketClient *client, AwsEventType type,
               void *arg, uint8_t *data, size_t len) {
    (void)serverPtr;

    switch (type) {
        case WS_EVT_CONNECT:
            bridgeNotifyWsClientCount(ws.count());
            bridgeRecordWsHeartbeat();
            break;

        case WS_EVT_DISCONNECT: {
            if (client != nullptr) {
                releaseFragSlot(client->id());
            }
            const uint32_t remaining = ws.count();
            bridgeNotifyWsClientCount(remaining);
            if (remaining == 0) {
                MotorCmd stopCmd{};
                stopCmd.type = MotorCmdType::CMD_DRIVE;
                stopCmd.source = MotorCmdSource::WS_SRC;
                stopCmd.motor_a = 0;
                stopCmd.motor_b = 0;
                bridgeSendMotorCmd(stopCmd);
            }
            break;
        }

        case WS_EVT_DATA: {
            if (client == nullptr || arg == nullptr) {
                break;
            }
            AwsFrameInfo *info = static_cast<AwsFrameInfo *>(arg);
            if (info->opcode != WS_TEXT && info->opcode != WS_CONTINUATION) {
                break;
            }

            // Caminho rápido para frames únicos não fragmentados
            if (info->final && info->index == 0 && info->len == len) {
                if (info->opcode == WS_TEXT && len <= MAX_WS_PAYLOAD_BYTES) {
                    handleJsonCommand(client, MotorCmdSource::WS_SRC,
                                      reinterpret_cast<const char *>(data), len);
                } else if (len > MAX_WS_PAYLOAD_BYTES) {
                    sendWsAck(client, 0, false, "ws", "Frame WebSocket excede 1024 bytes.");
                }
                break;
            }

            // Caminho para frames fragmentados simples até MAX_WS_PAYLOAD_BYTES
            WsFragSlot *slot = findFragSlot(client->id(), info->index == 0 && info->opcode == WS_TEXT);
            if (slot == nullptr) {
                break;
            }
            if (info->len > MAX_WS_PAYLOAD_BYTES || info->index + len > MAX_WS_PAYLOAD_BYTES) {
                slot->overflow = true;
            } else if (!slot->overflow && len > 0 && data != nullptr) {
                memcpy(slot->data + info->index, data, len);
                if (info->index + len > slot->len) {
                    slot->len = info->index + len;
                }
                slot->data[slot->len] = '\0';
            }

            if (info->final && (info->index + len) >= info->len) {
                if (!slot->overflow && slot->len > 0) {
                    handleJsonCommand(client, MotorCmdSource::WS_SRC, slot->data, slot->len);
                } else if (slot->overflow) {
                    sendWsAck(client, 0, false, "ws", "Mensagem WebSocket excede 1024 bytes.");
                }
                releaseFragSlot(client->id());
            }
            break;
        }

        case WS_EVT_PONG:
        case WS_EVT_ERROR:
        default:
            break;
    }
}

void vWebTelemetryTask(void *pvParameters) {
    (void)pvParameters;
    esp_task_wdt_add(NULL);

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(TELEMETRY_PERIOD_MS);

    wl_status_t lastStaStatus = WiFi.status();
    IPAddress lastStaIp = (lastStaStatus == WL_CONNECTED) ? WiFi.localIP() : IPAddress(0, 0, 0, 0);
    uint8_t serialTickDivider = 0;

    for (;;) {
        esp_task_wdt_reset();
        ws.cleanupClients();
        bridgeFlushPendingNvs();

        if (g_wifiReloadPending.load() &&
            (millis() - g_wifiReloadRequestMs.load() >= WIFI_RELOAD_DEBOUNCE_MS)) {
            g_wifiReloadPending.store(false);
            const SystemConfig cfg = bridgeGetConfig();
            applyWifiConfig(cfg);
            bridgeEmitEvent("info", "wifi", "Configuracao Wi-Fi recarregada.");
            lastStaStatus = WiFi.status();
            lastStaIp = (lastStaStatus == WL_CONNECTED) ? WiFi.localIP() : IPAddress(0, 0, 0, 0);
        }

        const SystemConfig curCfg = bridgeGetConfig();
        if (curCfg.sta_enabled && strlen(curCfg.sta_ssid) > 0) {
            const wl_status_t curStatus = WiFi.status();
            if (curStatus == WL_CONNECTED) {
                const IPAddress curIp = WiFi.localIP();
                if (lastStaStatus != WL_CONNECTED || curIp != lastStaIp) {
                    lastStaIp = curIp;
                    if (!g_mdnsStarted) {
                        g_mdnsStarted = MDNS.begin("firmeza");
                        if (g_mdnsStarted) {
                            MDNS.addService("http", "tcp", 80);
                        }
                    }
                    bridgeEmitEvent("info", "wifi", "STA conectada em %s (%s)", curCfg.sta_ssid,
                                    curIp.toString().c_str());
                }
            } else if (lastStaStatus == WL_CONNECTED) {
                lastStaIp = IPAddress(0, 0, 0, 0);
                bridgeEmitEvent("warn", "wifi", "Conexao Wi-Fi STA perdida.");
            }
            lastStaStatus = curStatus;
        }

        bool wsActive = (ws.count() > 0 && ws.availableForWriteAll());
        const bool serialActive = bridgeIsSerialStreamActive();

        if (wsActive || serialActive) {
            WebEvent evt{};
            int drained = 0;
            while (drained < 8 && bridgePopEvent(evt)) {
                JsonDocument evtDoc;
                evtDoc["type"] = "event";
                evtDoc["ts"] = evt.ts;
                evtDoc["level"] = evt.level;
                evtDoc["source"] = evt.source;
                evtDoc["message"] = evt.message;

                String payload;
                serializeJson(evtDoc, payload);
                if (wsActive && ws.availableForWriteAll()) {
                    ws.textAll(payload);
                } else {
                    wsActive = false;
                }
                if (serialActive) {
                    bridgeSerialWriteLine(payload.c_str());
                }
                ++drained;

                if (!wsActive && !serialActive) {
                    break;
                }
            }
        }

        const bool sendSerialTelemetry = serialActive && (serialTickDivider == 0);
        if (wsActive || sendSerialTelemetry) {
            const TelemetrySnapshot snap = bridgeGetTelemetry();
            JsonDocument telDoc;
            JsonObject telRoot = telDoc.to<JsonObject>();
            telRoot["type"] = "telemetry";
            populateTelemetryJson(telRoot, snap);

            String payload;
            serializeJson(telDoc, payload);
            if (wsActive && ws.availableForWriteAll()) {
                ws.textAll(payload);
            }
            if (sendSerialTelemetry) {
                bridgeSerialWriteLine(payload.c_str());
            }
        }
        serialTickDivider = static_cast<uint8_t>((serialTickDivider + 1U) % 2U);

        vTaskDelayUntil(&lastWakeTime, periodTicks);
    }
}

} // namespace

void webServerRequestWifiReload() {
    g_wifiReloadRequestMs.store(millis());
    g_wifiReloadPending.store(true);
}

bool webServerHandleSerialJsonLine(const char *line) {
    if (line == nullptr || line[0] == '\0') {
        return false;
    }
    const size_t len = strlen(line);
    if (len > MAX_WS_PAYLOAD_BYTES) {
        bridgeSerialWriteLine("{\"type\":\"ack\",\"seq\":0,\"ok\":false,\"cmd\":\"serial\",\"error\":\"Linha JSON excede 1024 bytes.\"}");
        return true;
    }
    handleJsonCommand(nullptr, MotorCmdSource::SERIAL_SRC, line, len);
    return true;
}

bool webServerInit() {
    g_littlefsOk = LittleFS.begin(false);
    if (!g_littlefsOk) {
        bridgeEmitEvent("warn", "system",
                        "LittleFS nao montado. Execute 'pio run --target uploadfs'.");
    }

    const SystemConfig cfg = bridgeGetConfig();
    applyWifiConfig(cfg);

    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");

    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/api/v1/status", HTTP_GET, onStatusGet);
    server.on("/api/v1/config", HTTP_GET, onConfigGet);
    server.on("/api/v1/config", HTTP_POST, onConfigPostRequest, nullptr, onConfigPostBody);
    server.on("/api/v1/estop", HTTP_POST, onEstopPost);

    if (g_littlefsOk) {
        server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
    }

    server.onNotFound([](AsyncWebServerRequest *request) {
        if (request->method() == HTTP_OPTIONS) {
            request->send(204);
            return;
        }

        if (!g_littlefsOk || !LittleFS.exists("/index.html")) {
            request->send(
                404, "text/html; charset=utf-8",
                "<!DOCTYPE html><html lang='pt-BR'><head><meta charset='utf-8'>"
                "<title>FirmezaTotal - LittleFS pendente</title></head>"
                "<body style='font-family:sans-serif;background:#111;color:#eee;padding:24px'>"
                "<h2>Interface Web nao encontrada no LittleFS</h2>"
                "<p>O firmware esta ativo, mas os arquivos estaticos em <code>web/</code> "
                "ainda nao foram gravados na flash.</p>"
                "<p>Execute: <code>pio run --target uploadfs</code></p>"
                "<p>Endpoints disponiveis: <code>GET /api/v1/status</code>, "
                "<code>GET/POST /api/v1/config</code>, <code>POST /api/v1/estop</code>, "
                "<code>WS /ws</code>.</p></body></html>");
            return;
        }

        if (request->url().startsWith("/api/")) {
            sendJsonError(request, 404, "Endpoint REST nao encontrado.");
            return;
        }

        request->send(404, "text/plain; charset=utf-8", "Recurso nao encontrado.");
    });

    server.begin();

    const BaseType_t taskCreated = xTaskCreatePinnedToCore(
        vWebTelemetryTask, "WebTelemetryTask", 6144, nullptr, 1, nullptr, 0);

    return (taskCreated == pdPASS);
}
