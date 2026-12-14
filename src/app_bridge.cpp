#include "app_bridge.h"

#include <Preferences.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace {

constexpr const char *NVS_NAMESPACE         = "firmeza";
constexpr const char *DEFAULT_AP_SSID       = "FirmezaTotal-AP";
constexpr int         DEFAULT_MOTOR_SPEED   = 100;
constexpr float       DEFAULT_SERVO_ANGLE   = 90.0f;
constexpr float       DEFAULT_S1_MIN_DEG    = 180.0f;
constexpr float       DEFAULT_S1_MAX_DEG    = 70.0f;
constexpr float       DEFAULT_S2_MIN_DEG    = 90.0f;
constexpr float       DEFAULT_S2_MAX_DEG    = 130.0f;
constexpr uint32_t    SERIAL_STREAM_TIMEOUT_MS = 6000;

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE configMux    = portMUX_INITIALIZER_UNLOCKED;

std::atomic<bool>     g_servoManualMode{false};
std::atomic<float>    g_servoManualAngleDeg{DEFAULT_SERVO_ANGLE};
std::atomic<float>    g_servo2ManualAngleDeg{DEFAULT_SERVO_ANGLE};
std::atomic<bool>     g_servoInverted{false};
std::atomic<bool>     g_servoMirror{true};
std::atomic<bool>     g_calibEnabled{true};
std::atomic<bool>     g_calibActive{false};
std::atomic<bool>     g_nvsSavePending{false};
std::atomic<uint32_t> g_lastWsHeartbeatMs{0};
std::atomic<uint32_t> g_wsClientCount{0};
std::atomic<bool>     g_serialStreamEnabled{false};
std::atomic<uint32_t> g_serialStreamLastMs{0};

QueueHandle_t     motorCommandQueue = nullptr;
QueueHandle_t     webEventQueue     = nullptr;
SemaphoreHandle_t g_serialMutex     = nullptr;

SystemConfig          g_config{};
TelemetrySnapshot     g_telemetry{};
ServoCalibrationState g_calib{};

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
    cfg.motor_default_speed     = DEFAULT_MOTOR_SPEED;
    cfg.servo_manual_mode       = false;
    cfg.servo_manual_angle_deg  = DEFAULT_SERVO_ANGLE;
    cfg.servo2_manual_angle_deg = DEFAULT_SERVO_ANGLE;
    cfg.servo_invert            = false;
    cfg.servo_mirror            = true;
    cfg.servo1_min_deg          = DEFAULT_S1_MIN_DEG;
    cfg.servo1_max_deg          = DEFAULT_S1_MAX_DEG;
    cfg.servo2_min_deg          = DEFAULT_S2_MIN_DEG;
    cfg.servo2_max_deg          = DEFAULT_S2_MAX_DEG;
    cfg.servo_calibrated        = false;
}

void sanitizeConfig(SystemConfig &cfg) {
    cfg.ap_ssid[sizeof(cfg.ap_ssid) - 1]           = '\0';
    cfg.ap_password[sizeof(cfg.ap_password) - 1]   = '\0';
    cfg.sta_ssid[sizeof(cfg.sta_ssid) - 1]         = '\0';
    cfg.sta_password[sizeof(cfg.sta_password) - 1] = '\0';

    if (cfg.ap_ssid[0] == '\0') {
        copyStrSafe(cfg.ap_ssid, DEFAULT_AP_SSID);
    }
    cfg.motor_default_speed     = clampSpeed(cfg.motor_default_speed);
    cfg.servo_manual_angle_deg  = clampAngle(cfg.servo_manual_angle_deg);
    cfg.servo2_manual_angle_deg = clampAngle(cfg.servo2_manual_angle_deg);
    cfg.servo1_min_deg          = clampAngle(cfg.servo1_min_deg);
    cfg.servo1_max_deg          = clampAngle(cfg.servo1_max_deg);
    cfg.servo2_min_deg          = clampAngle(cfg.servo2_min_deg);
    cfg.servo2_max_deg          = clampAngle(cfg.servo2_max_deg);
}

void syncCalibLockedFromConfig(const SystemConfig &cfg) {
    g_calib.calibrated       = cfg.servo_calibrated;
    g_calib.s1_min_deg       = cfg.servo1_min_deg;
    g_calib.s1_max_deg       = cfg.servo1_max_deg;
    g_calib.s2_min_deg       = cfg.servo2_min_deg;
    g_calib.s2_max_deg       = cfg.servo2_max_deg;
    if (!g_calib.active) {
        g_calib.draft_s1_max_deg = cfg.servo1_max_deg;
        g_calib.draft_s1_min_deg = cfg.servo1_min_deg;
        g_calib.draft_s2_max_deg = cfg.servo2_max_deg;
        g_calib.draft_s2_min_deg = cfg.servo2_min_deg;
    }
}

bool writeConfigToNvs(const SystemConfig &cfg) {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    prefs.putString("ap_ssid", cfg.ap_ssid);
    prefs.putString("ap_pass", cfg.ap_password);
    prefs.putBool("sta_en", cfg.sta_enabled);
    prefs.putString("sta_ssid", cfg.sta_ssid);
    prefs.putString("sta_pass", cfg.sta_password);
    prefs.putInt("def_spd", cfg.motor_default_speed);
    prefs.putBool("srv_man", cfg.servo_manual_mode);
    prefs.putFloat("srv_ang", cfg.servo_manual_angle_deg);
    prefs.putFloat("srv2_ang", cfg.servo2_manual_angle_deg);
    prefs.putBool("srv_inv", cfg.servo_invert);
    prefs.putBool("srv_mir", cfg.servo_mirror);
    prefs.putFloat("s1_min", cfg.servo1_min_deg);
    prefs.putFloat("s1_max", cfg.servo1_max_deg);
    prefs.putFloat("s2_min", cfg.servo2_min_deg);
    prefs.putFloat("s2_max", cfg.servo2_max_deg);
    prefs.putBool("srv_cal", cfg.servo_calibrated);
    prefs.end();
    return true;
}

void initDefaultTelemetry(TelemetrySnapshot &snap) {
    std::memset(&snap, 0, sizeof(snap));
    for (int i = 0; i < 16; ++i) {
        snap.tof_zones_mm[i]     = -1;
        snap.tof_zones_status[i] = 255;
    }
    snap.tof_min_dist_mm          = 50.0f;
    snap.servo_mirror             = true;
    snap.servo_raw_target_deg     = DEFAULT_S1_MIN_DEG;
    snap.servo_current_deg        = DEFAULT_S1_MIN_DEG;
    snap.servo_pulse_us           = 2400;
    snap.servo_ticks              = 491;
    snap.servo2_raw_target_deg    = DEFAULT_S2_MIN_DEG;
    snap.servo2_current_deg       = DEFAULT_S2_MIN_DEG;
    snap.servo2_pulse_us          = 1500;
    snap.servo2_ticks             = 307;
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
    if (g_serialMutex == nullptr) {
        g_serialMutex = xSemaphoreCreateMutex();
    }
    if (motorCommandQueue == nullptr || webEventQueue == nullptr || g_serialMutex == nullptr) {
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
        if (prefs.isKey("sta_en")) {
            cfg.sta_enabled = prefs.getBool("sta_en", cfg.sta_enabled);
        }
        if (prefs.isKey("sta_ssid")) {
            prefs.getString("sta_ssid", cfg.sta_ssid, sizeof(cfg.sta_ssid));
        }
        if (prefs.isKey("sta_pass")) {
            prefs.getString("sta_pass", cfg.sta_password, sizeof(cfg.sta_password));
        }
        if (prefs.isKey("def_spd")) {
            cfg.motor_default_speed = prefs.getInt("def_spd", cfg.motor_default_speed);
        }
        if (prefs.isKey("srv_man")) {
            cfg.servo_manual_mode = prefs.getBool("srv_man", cfg.servo_manual_mode);
        }
        if (prefs.isKey("srv_ang")) {
            cfg.servo_manual_angle_deg = prefs.getFloat("srv_ang", cfg.servo_manual_angle_deg);
        }
        if (prefs.isKey("srv2_ang")) {
            cfg.servo2_manual_angle_deg = prefs.getFloat("srv2_ang", cfg.servo2_manual_angle_deg);
        }
        if (prefs.isKey("srv_inv")) {
            cfg.servo_invert = prefs.getBool("srv_inv", cfg.servo_invert);
        }
        if (prefs.isKey("srv_mir")) {
            cfg.servo_mirror = prefs.getBool("srv_mir", cfg.servo_mirror);
        }
        if (prefs.isKey("s1_min")) {
            cfg.servo1_min_deg = prefs.getFloat("s1_min", cfg.servo1_min_deg);
        }
        if (prefs.isKey("s1_max")) {
            cfg.servo1_max_deg = prefs.getFloat("s1_max", cfg.servo1_max_deg);
        }
        if (prefs.isKey("s2_min")) {
            cfg.servo2_min_deg = prefs.getFloat("s2_min", cfg.servo2_min_deg);
        }
        if (prefs.isKey("s2_max")) {
            cfg.servo2_max_deg = prefs.getFloat("s2_max", cfg.servo2_max_deg);
        }
        if (prefs.isKey("srv_cal")) {
            cfg.servo_calibrated = prefs.getBool("srv_cal", cfg.servo_calibrated);
        }
        prefs.end();
    }

    sanitizeConfig(cfg);

    portENTER_CRITICAL(&configMux);
    g_config = cfg;
    std::memset(&g_calib, 0, sizeof(g_calib));
    g_calib.enabled        = g_calibEnabled.load();
    g_calib.active         = false;
    g_calib.step           = ServoCalibStep::IDLE;
    g_calib.live_angle_deg = DEFAULT_SERVO_ANGLE;
    syncCalibLockedFromConfig(g_config);
    portEXIT_CRITICAL(&configMux);

    g_servoManualMode.store(cfg.servo_manual_mode);
    g_servoManualAngleDeg.store(cfg.servo_manual_angle_deg);
    g_servo2ManualAngleDeg.store(cfg.servo2_manual_angle_deg);
    g_servoInverted.store(cfg.servo_invert);
    g_servoMirror.store(cfg.servo_mirror);
    g_calibActive.store(false);

    snap.motors_default_speed  = static_cast<int16_t>(cfg.motor_default_speed);
    snap.servo_manual_mode     = cfg.servo_manual_mode;
    snap.servo_mirror          = cfg.servo_mirror;
    snap.servo_raw_target_deg  = cfg.servo1_min_deg;
    snap.servo_current_deg     = cfg.servo1_min_deg;
    snap.servo2_raw_target_deg = cfg.servo2_min_deg;
    snap.servo2_current_deg    = cfg.servo2_min_deg;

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
    syncCalibLockedFromConfig(g_config);
    portEXIT_CRITICAL(&configMux);

    g_servoManualMode.store(sanitized.servo_manual_mode);
    g_servoManualAngleDeg.store(sanitized.servo_manual_angle_deg);
    g_servo2ManualAngleDeg.store(sanitized.servo2_manual_angle_deg);
    g_servoInverted.store(sanitized.servo_invert);
    g_servoMirror.store(sanitized.servo_mirror);

    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.motors_default_speed = static_cast<int16_t>(sanitized.motor_default_speed);
    g_telemetry.servo_manual_mode    = sanitized.servo_manual_mode;
    g_telemetry.servo_mirror         = sanitized.servo_mirror;
    portEXIT_CRITICAL(&telemetryMux);

    if (persistNvs) {
        return writeConfigToNvs(sanitized);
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
                                uint16_t ticks, float rawTargetDeg2, float currentDeg2,
                                uint16_t pulseUs2, uint16_t ticks2, uint16_t lockoutMs) {
    portENTER_CRITICAL(&telemetryMux);
    g_telemetry.servo_enabled         = enabled;
    g_telemetry.servo_ok              = ok;
    g_telemetry.servo_manual_mode     = manualMode;
    g_telemetry.servo_mirror          = mirror;
    g_telemetry.servo_raw_target_deg  = rawTargetDeg;
    g_telemetry.servo_current_deg     = currentDeg;
    g_telemetry.servo_pulse_us        = pulseUs;
    g_telemetry.servo_ticks           = ticks;
    g_telemetry.servo2_raw_target_deg = rawTargetDeg2;
    g_telemetry.servo2_current_deg    = currentDeg2;
    g_telemetry.servo2_pulse_us       = pulseUs2;
    g_telemetry.servo2_ticks          = ticks2;
    g_telemetry.servo_lockout_ms      = lockoutMs;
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
    bridgeSetServoManualAngles(manualMode, angleDeg, g_servo2ManualAngleDeg.load(), true, false);
}

void bridgeSetServoManualAngles(bool manualMode, float angle1Deg, float angle2Deg,
                                bool updateAngle1, bool updateAngle2) {
    const float clamped1 = clampAngle(angle1Deg);
    const float clamped2 = clampAngle(angle2Deg);

    g_servoManualMode.store(manualMode);
    if (updateAngle1) {
        g_servoManualAngleDeg.store(clamped1);
    }
    if (updateAngle2) {
        g_servo2ManualAngleDeg.store(clamped2);
    }

    portENTER_CRITICAL(&configMux);
    g_config.servo_manual_mode = manualMode;
    if (updateAngle1) {
        g_config.servo_manual_angle_deg = clamped1;
    }
    if (updateAngle2) {
        g_config.servo2_manual_angle_deg = clamped2;
    }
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

float bridgeGetServo2ManualAngle() {
    return g_servo2ManualAngleDeg.load();
}

bool bridgeIsServoInverted() {
    return g_servoInverted.load();
}

bool bridgeIsServoMirror() {
    return g_servoMirror.load();
}

void bridgeSetServoCalibEnabled(bool enabled) {
    g_calibEnabled.store(enabled);
    portENTER_CRITICAL(&configMux);
    g_calib.enabled = enabled;
    if (!enabled) {
        g_calib.active = false;
        g_calib.step   = ServoCalibStep::IDLE;
    }
    portEXIT_CRITICAL(&configMux);
    if (!enabled) {
        g_calibActive.store(false);
    }
}

bool bridgeIsServoCalibEnabled() {
    return g_calibEnabled.load();
}

bool bridgeIsServoCalibActive() {
    return g_calibActive.load();
}

ServoCalibrationState bridgeGetServoCalibState() {
    ServoCalibrationState copy{};
    portENTER_CRITICAL(&configMux);
    copy = g_calib;
    portEXIT_CRITICAL(&configMux);
    return copy;
}

bool bridgeServoCalibStart(float currentDeg1, float currentDeg2) {
    if (!g_calibEnabled.load()) {
        return false;
    }
    const float clamped1 = clampAngle(currentDeg1);
    const float clamped2 = clampAngle(currentDeg2);

    portENTER_CRITICAL(&configMux);
    g_calib.active           = true;
    g_calib.step             = ServoCalibStep::S1_MAX;
    g_calib.draft_s1_max_deg = clamped1;
    g_calib.draft_s1_min_deg = g_config.servo1_min_deg;
    g_calib.draft_s2_max_deg = clamped2;
    g_calib.draft_s2_min_deg = g_config.servo2_min_deg;
    g_calib.live_angle_deg   = clamped1;
    portEXIT_CRITICAL(&configMux);

    g_calibActive.store(true);
    return true;
}

bool bridgeServoCalibSetAngle(float angleDeg) {
    if (!g_calibEnabled.load() || !g_calibActive.load()) {
        return false;
    }
    const float clamped = clampAngle(angleDeg);
    bool updated = false;

    portENTER_CRITICAL(&configMux);
    if (g_calib.active) {
        g_calib.live_angle_deg = clamped;
        switch (g_calib.step) {
            case ServoCalibStep::S1_MAX:
                g_calib.draft_s1_max_deg = clamped;
                updated = true;
                break;
            case ServoCalibStep::S1_MIN:
                g_calib.draft_s1_min_deg = clamped;
                updated = true;
                break;
            case ServoCalibStep::S2_MAX:
                g_calib.draft_s2_max_deg = clamped;
                updated = true;
                break;
            case ServoCalibStep::S2_MIN:
                g_calib.draft_s2_min_deg = clamped;
                updated = true;
                break;
            default:
                break;
        }
    }
    portEXIT_CRITICAL(&configMux);

    return updated;
}

bool bridgeServoCalibConfirm(bool persistImmediately, bool &outCompleted) {
    outCompleted = false;
    if (!g_calibEnabled.load() || !g_calibActive.load()) {
        return false;
    }

    SystemConfig cfgToSave{};
    bool ok = false;

    portENTER_CRITICAL(&configMux);
    if (g_calib.active) {
        const float live = clampAngle(g_calib.live_angle_deg);
        switch (g_calib.step) {
            case ServoCalibStep::S1_MAX:
                g_calib.draft_s1_max_deg = live;
                g_calib.step             = ServoCalibStep::S1_MIN;
                g_calib.live_angle_deg   = g_calib.draft_s1_min_deg;
                ok = true;
                break;

            case ServoCalibStep::S1_MIN:
                g_calib.draft_s1_min_deg = live;
                g_calib.step             = ServoCalibStep::S2_MAX;
                g_calib.live_angle_deg   = g_calib.draft_s2_max_deg;
                ok = true;
                break;

            case ServoCalibStep::S2_MAX:
                g_calib.draft_s2_max_deg = live;
                g_calib.step             = ServoCalibStep::S2_MIN;
                g_calib.live_angle_deg   = g_calib.draft_s2_min_deg;
                ok = true;
                break;

            case ServoCalibStep::S2_MIN:
                g_calib.draft_s2_min_deg = live;
                g_config.servo1_max_deg  = g_calib.draft_s1_max_deg;
                g_config.servo1_min_deg  = g_calib.draft_s1_min_deg;
                g_config.servo2_max_deg  = g_calib.draft_s2_max_deg;
                g_config.servo2_min_deg  = g_calib.draft_s2_min_deg;
                g_config.servo_calibrated = true;
                g_calib.active           = false;
                g_calib.step             = ServoCalibStep::IDLE;
                syncCalibLockedFromConfig(g_config);
                cfgToSave    = g_config;
                outCompleted = true;
                ok           = true;
                break;

            default:
                break;
        }
    }
    portEXIT_CRITICAL(&configMux);

    if (outCompleted) {
        g_calibActive.store(false);
        if (persistImmediately) {
            writeConfigToNvs(cfgToSave);
        } else {
            g_nvsSavePending.store(true);
        }
    }
    return ok;
}

bool bridgeServoCalibCancel() {
    bool wasActive = false;
    portENTER_CRITICAL(&configMux);
    wasActive      = g_calib.active;
    g_calib.active = false;
    g_calib.step   = ServoCalibStep::IDLE;
    syncCalibLockedFromConfig(g_config);
    portEXIT_CRITICAL(&configMux);
    g_calibActive.store(false);
    return wasActive;
}

bool bridgeServoCalibReset(bool persistImmediately) {
    if (!g_calibEnabled.load()) {
        return false;
    }
    SystemConfig cfgToSave{};

    portENTER_CRITICAL(&configMux);
    g_calib.active            = false;
    g_calib.step              = ServoCalibStep::IDLE;
    g_config.servo1_min_deg   = DEFAULT_S1_MIN_DEG;
    g_config.servo1_max_deg   = DEFAULT_S1_MAX_DEG;
    g_config.servo2_min_deg   = DEFAULT_S2_MIN_DEG;
    g_config.servo2_max_deg   = DEFAULT_S2_MAX_DEG;
    g_config.servo_calibrated = false;
    syncCalibLockedFromConfig(g_config);
    cfgToSave = g_config;
    portEXIT_CRITICAL(&configMux);

    g_calibActive.store(false);
    if (persistImmediately) {
        writeConfigToNvs(cfgToSave);
    } else {
        g_nvsSavePending.store(true);
    }
    return true;
}

void bridgeFlushPendingNvs() {
    if (!g_nvsSavePending.exchange(false)) {
        return;
    }
    const SystemConfig cfgCopy = bridgeGetConfig();
    writeConfigToNvs(cfgCopy);
}

const char *bridgeCalibStepToStr(ServoCalibStep step) {
    switch (step) {
        case ServoCalibStep::S1_MAX:
            return "s1_max";
        case ServoCalibStep::S1_MIN:
            return "s1_min";
        case ServoCalibStep::S2_MAX:
            return "s2_max";
        case ServoCalibStep::S2_MIN:
            return "s2_min";
        case ServoCalibStep::IDLE:
        default:
            return "idle";
    }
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

bool bridgeLockSerial(TickType_t timeoutTicks) {
    if (g_serialMutex == nullptr) {
        return false;
    }
    return xSemaphoreTake(g_serialMutex, timeoutTicks) == pdTRUE;
}

void bridgeUnlockSerial() {
    if (g_serialMutex != nullptr) {
        xSemaphoreGive(g_serialMutex);
    }
}

bool bridgeSerialWriteLine(const char *line) {
    if (line == nullptr || g_serialMutex == nullptr) {
        return false;
    }
    const size_t len = std::strlen(line);
    if (xSemaphoreTake(g_serialMutex, pdMS_TO_TICKS(40)) != pdTRUE) {
        return false;
    }
    bool sent = false;
    // Evita bloquear o Core 0 caso o host USB não esteja drenando o buffer TX.
    if (Serial.availableForWrite() >= static_cast<int>(len + 2)) {
        Serial.println(line);
        sent = true;
    }
    xSemaphoreGive(g_serialMutex);
    return sent;
}

void bridgeSetSerialStreamEnabled(bool enabled) {
    g_serialStreamEnabled.store(enabled);
    if (enabled) {
        g_serialStreamLastMs.store(millis());
    }
}

void bridgeTouchSerialStream() {
    g_serialStreamLastMs.store(millis());
}

bool bridgeIsSerialStreamActive() {
    if (!g_serialStreamEnabled.load()) {
        return false;
    }
    return (millis() - g_serialStreamLastMs.load()) <= SERIAL_STREAM_TIMEOUT_MS;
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
