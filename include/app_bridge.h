#pragma once

#include <Arduino.h>
#include <atomic>
#include <cstdint>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

enum class MotorCmdSource : uint8_t {
    SERIAL_SRC = 0,
    WS_SRC     = 1,
    HTTP_SRC   = 2
};

enum class MotorCmdType : uint8_t {
    CMD_DRIVE             = 0,
    CMD_SET_DEFAULT_SPEED = 1,
    CMD_ROUTINE           = 2,
    CMD_CENTER            = 3,
    CMD_ESTOP             = 4
};

enum class RoutineName : uint8_t {
    NONE  = 0,
    TEST  = 1,
    RODAS = 2,
    ABORT = 3
};

struct MotorCmd {
    MotorCmdType   type;
    MotorCmdSource source;
    int16_t        motor_a;
    int16_t        motor_b;
    int16_t        speed;
    RoutineName    routine;
    uint32_t       seq;
};

struct SystemConfig {
    char  ap_ssid[33];
    char  ap_password[65];
    bool  sta_enabled;
    char  sta_ssid[33];
    char  sta_password[65];
    int   motor_default_speed;
    bool  servo_manual_mode;
    float servo_manual_angle_deg;
    bool  servo_invert;
    bool  servo_mirror;
};

struct TelemetrySnapshot {
    bool     tof_ok;
    int16_t  tof_zones_mm[16];     // -1 representa null (zona inválida)
    uint8_t  tof_zones_status[16];
    uint8_t  tof_valid_zones;
    float    tof_min_dist_mm;
    uint8_t  tof_errors;
    uint32_t tof_recoveries;
    uint32_t tof_last_frame_ms;

    bool     servo_enabled;
    bool     servo_ok;
    bool     servo_manual_mode;
    bool     servo_mirror;
    float    servo_raw_target_deg;
    float    servo_current_deg;
    uint16_t servo_pulse_us;
    uint16_t servo_ticks;
    float    servo2_current_deg;
    uint16_t servo2_pulse_us;
    uint16_t servo2_ticks;
    uint16_t servo_lockout_ms;

    bool        motors_enabled;
    int16_t     motors_speed_a;
    int16_t     motors_speed_b;
    int16_t     motors_default_speed;
    bool        motors_kick_active;
    uint32_t    motors_steer_hold_ms;
    uint32_t    motors_steer_max_hold_ms;
    bool        motors_steer_cutoff;
    RoutineName motors_routine;

    bool     vehicle_speed_calc_enabled;
    float    vehicle_speed_kmh;
    uint32_t vehicle_pulses_total;

    uint32_t system_latency_ms;
};

struct WebEvent {
    uint32_t ts;
    char     level[8];
    char     source[12];
    char     message[144];
};

extern std::atomic<bool> g_estopRequested;

bool bridgeInit();

SystemConfig bridgeGetConfig();
bool bridgeUpdateConfig(const SystemConfig &nextCfg, bool persistNvs, bool &outWifiChanged);

TelemetrySnapshot bridgeGetTelemetry();
void bridgeUpdateTofTelemetry(bool ok, const int16_t zonesMm[16], const uint8_t zonesStatus[16],
                              uint8_t validZones, float minDistMm, uint8_t errors,
                              uint32_t recoveries, uint32_t lastFrameMs);
void bridgeUpdateServoTelemetry(bool enabled, bool ok, bool manualMode, bool mirror,
                                float rawTargetDeg, float currentDeg, uint16_t pulseUs,
                                uint16_t ticks, float currentDeg2, uint16_t pulseUs2,
                                uint16_t ticks2, uint16_t lockoutMs);
void bridgeUpdateMotorTelemetry(bool enabled, int16_t speedA, int16_t speedB, int16_t defaultSpeed,
                                bool kickActive, uint32_t steerHoldMs, uint32_t steerMaxHoldMs,
                                bool steerCutoff, RoutineName activeRoutine);
void bridgeUpdateVehicleTelemetry(bool enabled, float speedKmh, uint32_t pulsesTotal);
void bridgeSetClientLatencyMs(uint32_t latencyMs);

void bridgeTriggerEstop(MotorCmdSource src);
bool bridgeSendMotorCmd(const MotorCmd &cmd);
bool bridgeReceiveMotorCmd(MotorCmd &outCmd, TickType_t ticksToWait);
void bridgeClearMotorCmdQueue();

void     bridgeRecordWsHeartbeat();
uint32_t bridgeGetLastWsHeartbeatMs();
void     bridgeNotifyWsClientCount(uint32_t count);
uint32_t bridgeGetWsClientCount();

void  bridgeSetServoMode(bool manualMode, float angleDeg);
void  bridgeSetServoInvert(bool invert);
void  bridgeSetServoMirror(bool mirror);
bool  bridgeIsServoManual();
float bridgeGetServoManualAngle();
bool  bridgeIsServoInverted();
bool  bridgeIsServoMirror();

void bridgeEmitEvent(const char *level, const char *source, const char *fmt, ...);
bool bridgePopEvent(WebEvent &outEvt);

const char *bridgeRoutineToStr(RoutineName r);
const char *bridgeResetReasonToStr(esp_reset_reason_t reason);
