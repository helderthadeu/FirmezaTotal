#include "app_bridge.h"

#include <Preferences.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace {

constexpr const char *NVS_NAMESPACE       = "firmeza";
constexpr const char *DEFAULT_AP_SSID     = "FirmezaTotal-AP";
constexpr int         DEFAULT_MOTOR_SPEED = 100;
constexpr float       DEFAULT_SERVO_ANGLE = 90.0f;

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE configMux    = portMUX_INITIALIZER_UNLOCKED;

std::atomic<bool>     g_servoManualMode{false};
std::atomic<float>    g_servoManualAngleDeg{DEFAULT_SERVO_ANGLE};
std::atomic<bool>     g_servoInverted{true};
std::atomic<bool>     g_servoMirror{true};
std::atomic<uint32_t> g_lastWsHeartbeatMs{0};
std::atomic<uint32_t> g_wsClientCount{0};

QueueHandle_t motorCommandQueue = nullptr;
QueueHandle_t webEventQueue     = nullptr;

SystemConfig      g_config{};
TelemetrySnapshot g_telemetry{};

template <size_t N>
void copyStrSafe(char (&dst)[N], const char *src) {
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, N - 1);
    dst[N - 1] = '\0';
}

int clampSpeed(int val) {
    if (val < 0) {
        return 0;
    }
    if (val > 255) {
        return 255;
    }
    return val;
}

float clampAngle(float deg) {
    if (std::isnan(deg)) {
        return DEFAULT_SERVO_ANGLE;
    }
    if (deg < 0.0f) {
        return 0.0f;
    }
    if (deg > 180.0f) {
        return 180.0f;
    }
    return deg;
}

void initDefaultConfig(SystemConfig &cfg) {
    std::memset(&cfg, 0, sizeof(cfg));
    copyStrSafe(cfg.ap_ssid, DEFAULT_AP_SSID);
    copyStrSafe(cfg.ap_password, "");
    cfg.sta_enabled = false;
    copyStrSafe(cfg.sta_ssid, "");
    copyStrSafe(cfg.sta_password, "");
    cfg.motor_default_speed    = DEFAULT_MOTOR_SPEED;
    cfg.servo_manual_mode      = false;
    cfg.servo_manual_angle_deg = DEFAULT_SERVO_ANGLE;
    cfg.servo_invert           = true;
    cfg.servo_mirror           = true;
}

void sanitizeConfig(SystemConfig &cfg) {
    cfg.ap_ssid[sizeof(cfg.ap_ssid) - 1]           = '\0';
    cfg.ap_password[sizeof(cfg.ap_password) - 1]   = '\0';
    cfg.sta_ssid[sizeof(cfg.sta_ssid) - 1]         = '\0';
    cfg.sta_password[sizeof(cfg.sta_password) - 1] = '\0';

    if (cfg.ap_ssid[0] == '\0') {
        copyStrSafe(cfg.ap_ssid, DEFAULT_AP_SSID);
    }
    cfg.motor_default_speed    = clampSpeed(cfg.motor_default_speed);
    cfg.servo_manual_angle_deg = clampAngle(cfg.servo_manual_angle_deg);
}

void initDefaultTelemetry(TelemetrySnapshot &snap) {
    std::memset(&snap, 0, sizeof(snap));
    for (int i = 0; i < 16; ++i) {
        snap.tof_zones_mm[i]     = -1;
        snap.tof_zones_status[i] = 255;
    }
    snap.tof_min_dist_mm          = 220.0f;
    snap.servo_mirror             = true;
    snap.servo_raw_target_deg     = 170.0f;
    snap.servo_current_deg        = 170.0f;
    snap.servo_pulse_us           = 2299;
    snap.servo_ticks              = 471;
    snap.servo2_current_deg       = 10.0f;
    snap.servo2_pulse_us          = 700;
    snap.servo2_ticks             = 143;
    snap.servo_lockout_ms         = 20;
    snap.motors_default_speed     = DEFAULT_MOTOR_SPEED;
    snap.motors_steer_max_hold_ms = 3000;
    snap.motors_routine           = RoutineName::NONE;
}

}  // namespace

std::atomic<bool> g_estopRequested{false};

bool bridgeInit() {
    if (motorCommandQueue == nullptr) {
        motorCommandQueue = xQueueCreate(8, sizeof(MotorCmd));
    }
    if (webEventQueue == nullptr) {
        webEventQueue = xQueueCreate(12, sizeof(WebEvent));
    }
    if (motorCommandQueue == nullptr || webEventQueue == nullptr) {
        return false;
    }

    SystemConfig cfg{};
    initDefaultConfig(cfg);

    TelemetrySnapshot snap{};
    initDefaultTelemetry(snap);

    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        if (prefs.isKey("ap_ssid")) {
            prefs.getString("ap_ssid", cfg.ap_ssid, sizeof(cfg.ap_ssid));
        }
        if (prefs.isKey("ap_pass")) {
            prefs.getString("ap_pass", cfg.ap_password, sizeof(cfg.ap_password));
        }
        cfg.sta_enabled = prefs.getBool("sta_en", cfg.sta_enabled);
        if (prefs.isKey("sta_ssid")) {
            prefs.getString("sta_ssid", cfg.sta_ssid, sizeof(cfg.sta_ssid));
        }
        if (prefs.isKey("sta_pass")) {
            prefs.getString("sta_pass", cfg.sta_password, sizeof(cfg.sta_password));
        }
        cfg.motor_default_speed    = prefs.getInt("def_spd", cfg.motor_default_speed);
        cfg.servo_manual_mode      = prefs.getBool("srv_man", cfg.servo_manual_mode);
        cfg.servo_manual_angle_deg = prefs.getFloat("srv_ang", cfg.servo_manual_angle_deg);
        cfg.servo_invert           = prefs.getBool("srv_inv", cfg.servo_invert);
        cfg.servo_mirror           = prefs.getBool("srv_mir", cfg.servo_mirror);
        prefs.end();
    }

    sanitizeConfig(cfg);

    portENTER_CRITICAL(&configMux);
    g_config = cfg;
    portEXIT_CRITICAL(&configMux);

    g_servoManualMode.store(cfg.servo_manual_mode);
    g_servoManualAngleDeg.store(cfg.servo_manual_angle_deg);
    g_servoInverted.store(cfg.servo_invert);
    g_servoMirror.store(cfg.servo_mirror);

    snap.motors_default_speed = static_cast<int16_t>(cfg.motor_default_speed);
    snap.servo_manual_mode    = cfg.servo_manual_mode;
    snap.servo_mirror         = cfg.servo_mirror;
    snap.servo2_current_deg   = cfg.servo_mirror ? (180.0f - snap.servo_current_deg) : snap.servo_current_deg;
    snap.servo2_pulse_us      = cfg.servo_mirror ? 700 : snap.servo_pulse_us;
    snap.servo2_ticks         = cfg.servo_mirror ? 143 : snap.servo_ticks;

    portENTER_CRITICAL(&telemetryMux);
    g_telemetry = snap;
    portEXIT_CRITICAL(&telemetryMux);

    return true;
}

SystemConfig bridgeGetConfig() {
    SystemConfig copy{};
    portENTER_CRITICAL(&configMux);
    copy = g_config;
    portEXIT_CRITICAL(&configMux);
    return copy;
}

bool bridgeUpdateConfig(const SystemConfig &nextCfg, bool persistNvs, bool &outWifiChanged) {
    SystemConfig sanitized = nextCfg;
    sanitizeConfig(sanitized);

    portENTER_CRITICAL(&configMux);
    outWifiChanged = (std::strcmp(g_config.ap_ssid, sanitized.ap_ssid) != 0) ||
                     (std::strcmp(g_config.ap_password, sanitized.ap_password) != 0) ||
                     (g_config.sta_enabled != sanitized.sta_enabled) ||
                     (std::strcmp(g_config.sta_ssid, sanitized.sta_ssid) != 0) ||
                     (std::strcmp(g_config.sta_password, sanitized.sta_password) != 0);
    g_config = sanitized;
    portEXIT_CRITICAL(&configMux);

    g_servoManualMode.store(sanitized.servo_manual_mode);
    g_servoManualAngleDeg.store(sanitized.servo_manual_angle_deg);
    g_servoInverted.store(sanitized.servo_invert);
    g_servoMirror.store(sanitized.servo_mirror);

    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.motors_default_speed = static_cast<int16_t>(sanitized.motor_default_speed);
    g_telemetry.servo_manual_mode    = sanitized.servo_manual_mode;
    g_telemetry.servo_mirror         = sanitized.servo_mirror;
    portEXIT_CRITICAL(&telemetryMux);

    if (persistNvs) {
        Preferences prefs;
        if (!prefs.begin(NVS_NAMESPACE, false)) {
            return false;
        }
        prefs.putString("ap_ssid", sanitized.ap_ssid);
        prefs.putString("ap_pass", sanitized.ap_password);
        prefs.putBool("sta_en", sanitized.sta_enabled);
        prefs.putString("sta_ssid", sanitized.sta_ssid);
        prefs.putString("sta_pass", sanitized.sta_password);
        prefs.putInt("def_spd", sanitized.motor_default_speed);
        prefs.putBool("srv_man", sanitized.servo_manual_mode);
        prefs.putFloat("srv_ang", sanitized.servo_manual_angle_deg);
        prefs.putBool("srv_inv", sanitized.servo_invert);
        prefs.putBool("srv_mir", sanitized.servo_mirror);
        prefs.end();
    }

    return true;
}

TelemetrySnapshot bridgeGetTelemetry() {
    TelemetrySnapshot copy{};
    portENTER_CRITICAL(&telemetryMux);
    copy = g_telemetry;
    portEXIT_CRITICAL(&telemetryMux);
    return copy;
}

void bridgeUpdateTofTelemetry(bool ok, const int16_t zonesMm[16], const uint8_t zonesStatus[16],
                              uint8_t validZones, float minDistMm, uint8_t errors,
                              uint32_t recoveries, uint32_t lastFrameMs) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.tof_ok = ok;
    for (int i = 0; i < 16; ++i) {
        g_telemetry.tof_zones_mm[i]     = (zonesMm != nullptr) ? zonesMm[i] : -1;
        g_telemetry.tof_zones_status[i] = (zonesStatus != nullptr) ? zonesStatus[i] : 255;
    }
    g_telemetry.tof_valid_zones   = validZones;
    g_telemetry.tof_min_dist_mm   = minDistMm;
    g_telemetry.tof_errors        = errors;
    g_telemetry.tof_recoveries    = recoveries;
    g_telemetry.tof_last_frame_ms = lastFrameMs;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeUpdateServoTelemetry(bool enabled, bool ok, bool manualMode, bool mirror,
                                float rawTargetDeg, float currentDeg, uint16_t pulseUs,
                                uint16_t ticks, float currentDeg2, uint16_t pulseUs2,
                                uint16_t ticks2, uint16_t lockoutMs) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.servo_enabled        = enabled;
    g_telemetry.servo_ok             = ok;
    g_telemetry.servo_manual_mode    = manualMode;
    g_telemetry.servo_mirror         = mirror;
    g_telemetry.servo_raw_target_deg = rawTargetDeg;
    g_telemetry.servo_current_deg    = currentDeg;
    g_telemetry.servo_pulse_us       = pulseUs;
    g_telemetry.servo_ticks          = ticks;
    g_telemetry.servo2_current_deg   = currentDeg2;
    g_telemetry.servo2_pulse_us      = pulseUs2;
    g_telemetry.servo2_ticks         = ticks2;
    g_telemetry.servo_lockout_ms     = lockoutMs;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeUpdateMotorTelemetry(bool enabled, int16_t speedA, int16_t speedB, int16_t defaultSpeed,
                                bool kickActive, uint32_t steerHoldMs, uint32_t steerMaxHoldMs,
                                bool steerCutoff, RoutineName activeRoutine) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.motors_enabled           = enabled;
    g_telemetry.motors_speed_a           = speedA;
    g_telemetry.motors_speed_b           = speedB;
    g_telemetry.motors_default_speed     = defaultSpeed;
    g_telemetry.motors_kick_active       = kickActive;
    g_telemetry.motors_steer_hold_ms     = steerHoldMs;
    g_telemetry.motors_steer_max_hold_ms = steerMaxHoldMs;
    g_telemetry.motors_steer_cutoff      = steerCutoff;
    g_telemetry.motors_routine           = activeRoutine;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeUpdateVehicleTelemetry(bool enabled, float speedKmh, uint32_t pulsesTotal) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.vehicle_speed_calc_enabled = enabled;
    g_telemetry.vehicle_speed_kmh          = speedKmh;
    g_telemetry.vehicle_pulses_total       = pulsesTotal;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeSetClientLatencyMs(uint32_t latencyMs) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.system_latency_ms = latencyMs;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeTriggerEstop(MotorCmdSource src) {
    g_estopRequested.store(true);
    if (src == MotorCmdSource::WS_SRC) {
        bridgeRecordWsHeartbeat();
    }
    if (motorCommandQueue == nullptr) {
        return;
    }

    MotorCmd cmd{MotorCmdType::CMD_ESTOP, src, 0, 0, 0, RoutineName::ABORT, 0};
    if (xQueueSendToFront(motorCommandQueue, &cmd, 0) != pdTRUE) {
        MotorCmd discarded{};
        xQueueReceive(motorCommandQueue, &discarded, 0);
        xQueueSendToFront(motorCommandQueue, &cmd, 0);
    }
}

bool bridgeSendMotorCmd(const MotorCmd &cmd) {
    if (cmd.source == MotorCmdSource::WS_SRC) {
        bridgeRecordWsHeartbeat();
    }
    if (cmd.type == MotorCmdType::CMD_ESTOP) {
        bridgeTriggerEstop(cmd.source);
        return true;
    }
    if (motorCommandQueue == nullptr) {
        return false;
    }

    if (xQueueSend(motorCommandQueue, &cmd, 0) == pdTRUE) {
        return true;
    }

    if (cmd.type == MotorCmdType::CMD_DRIVE) {
        MotorCmd discarded{};
        if (xQueueReceive(motorCommandQueue, &discarded, 0) == pdTRUE) {
            return xQueueSend(motorCommandQueue, &cmd, 0) == pdTRUE;
        }
    }

    return false;
}

bool bridgeReceiveMotorCmd(MotorCmd &outCmd, TickType_t ticksToWait) {
    if (motorCommandQueue == nullptr) {
        return false;
    }
    return xQueueReceive(motorCommandQueue, &outCmd, ticksToWait) == pdTRUE;
}

void bridgeClearMotorCmdQueue() {
    if (motorCommandQueue != nullptr) {
        xQueueReset(motorCommandQueue);
    }
}

void bridgeRecordWsHeartbeat() {
    g_lastWsHeartbeatMs.store(millis());
}

uint32_t bridgeGetLastWsHeartbeatMs() {
    return g_lastWsHeartbeatMs.load();
}

void bridgeNotifyWsClientCount(uint32_t count) {
    g_wsClientCount.store(count);
}

uint32_t bridgeGetWsClientCount() {
    return g_wsClientCount.load();
}

void bridgeSetServoMode(bool manualMode, float angleDeg) {
    const float clampedAngle = clampAngle(angleDeg);

    g_servoManualMode.store(manualMode);
    g_servoManualAngleDeg.store(clampedAngle);

    portENTER_CRITICAL(&configMux);
    g_config.servo_manual_mode      = manualMode;
    g_config.servo_manual_angle_deg = clampedAngle;
    portEXIT_CRITICAL(&configMux);

    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.servo_manual_mode = manualMode;
    portEXIT_CRITICAL(&telemetryMux);
}

void bridgeSetServoInvert(bool invert) {
    g_servoInverted.store(invert);

    portENTER_CRITICAL(&configMux);
    g_config.servo_invert = invert;
    portEXIT_CRITICAL(&configMux);
}

void bridgeSetServoMirror(bool mirror) {
    g_servoMirror.store(mirror);

    portENTER_CRITICAL(&configMux);
    g_config.servo_mirror = mirror;
    portEXIT_CRITICAL(&configMux);

    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.servo_mirror = mirror;
    portEXIT_CRITICAL(&telemetryMux);
}

bool bridgeIsServoManual() {
    return g_servoManualMode.load();
}

float bridgeGetServoManualAngle() {
    return g_servoManualAngleDeg.load();
}

bool bridgeIsServoInverted() {
    return g_servoInverted.load();
}

bool bridgeIsServoMirror() {
    return g_servoMirror.load();
}

void bridgeEmitEvent(const char *level, const char *source, const char *fmt, ...) {
    if (webEventQueue == nullptr) {
        return;
    }

    WebEvent evt{};
    evt.ts = millis();
    copyStrSafe(evt.level, (level != nullptr) ? level : "info");
    copyStrSafe(evt.source, (source != nullptr) ? source : "system");

    if (fmt != nullptr) {
        va_list args;
        va_start(args, fmt);
        std::vsnprintf(evt.message, sizeof(evt.message), fmt, args);
        va_end(args);
        evt.message[sizeof(evt.message) - 1] = '\0';
    } else {
        evt.message[0] = '\0';
    }

    if (xQueueSend(webEventQueue, &evt, 0) != pdTRUE) {
        WebEvent discarded{};
        if (xQueueReceive(webEventQueue, &discarded, 0) == pdTRUE) {
            xQueueSend(webEventQueue, &evt, 0);
        }
    }
}

bool bridgePopEvent(WebEvent &outEvt) {
    if (webEventQueue == nullptr) {
        return false;
    }
    return xQueueReceive(webEventQueue, &outEvt, 0) == pdTRUE;
}

const char *bridgeRoutineToStr(RoutineName r) {
    switch (r) {
        case RoutineName::TEST:
            return "test";
        case RoutineName::RODAS:
            return "rodas";
        case RoutineName::ABORT:
            return "abort";
        case RoutineName::NONE:
        default:
            return "none";
    }
}

const char *bridgeResetReasonToStr(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:
            return "POWERON";
        case ESP_RST_SW:
            return "SW";
        case ESP_RST_PANIC:
            return "PANIC";
        case ESP_RST_INT_WDT:
            return "INT_WDT";
        case ESP_RST_TASK_WDT:
            return "TASK_WDT";
        case ESP_RST_WDT:
            return "WDT";
        case ESP_RST_BROWNOUT:
            return "BROWNOUT";
        default:
            return "UNKNOWN";
    }
}
