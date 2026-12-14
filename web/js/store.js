/**
 * Store reativo central da interface web FirmezaTotal.
 * Mantém estado de conexão, telemetria canônica, histórico temporal e logs.
 */

import { HW_CONSTANTS } from './protocol.js';

const MAX_HISTORY_POINTS = 120;
const MAX_LOG_ENTRIES = 150;
const FPS_WINDOW_MS = 2000;

/**
 * Cria um frame de telemetria padrão com todos os campos esperados pelos widgets.
 */
export function createDefaultTelemetry() {
  return {
    type: 'telemetry',
    ts: 0,
    tof: {
      ok: true,
      addr: HW_CONSTANTS.I2C_TOF_ADDR,
      hz: HW_CONSTANTS.TOF_HZ,
      zones_mm: Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(null),
      zones_status: Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(255),
      valid_zones: 0,
      min_dist_mm: HW_CONSTANTS.TOF_MAX_DIST_MM,
      errors: 0,
      recoveries: 0,
      stale_ms: 0,
    },
    servo: {
      enabled: true,
      ok: true,
      addr: HW_CONSTANTS.I2C_PCA_ADDR,
      channel: HW_CONSTANTS.SERVO_CHANNEL,
      channel_2: HW_CONSTANTS.SERVO_CHANNEL_2,
      mirror: HW_CONSTANTS.SERVO_2_MIRROR,
      mode: 'auto',
      raw_target_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
      current_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
      pulse_us: 2400,
      ticks: 491,
      raw_target_deg_2: HW_CONSTANTS.SERVO_2_MIN_DEG,
      current_deg_2: HW_CONSTANTS.SERVO_2_MIN_DEG,
      pulse_us_2: 1500,
      ticks_2: 307,
      lockout_ms: HW_CONSTANTS.SERVO_FIXED_DELAY_MS,
      calibration: {
        enabled: true,
        calibrated: false,
        active: false,
        step: 'idle',
        step_index: 0,
        active_servo: 0,
        target_height: 'none',
        live_angle_deg: 90,
        s1_min_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
        s1_max_deg: HW_CONSTANTS.SERVO_1_MAX_DEG,
        s2_min_deg: HW_CONSTANTS.SERVO_2_MIN_DEG,
        s2_max_deg: HW_CONSTANTS.SERVO_2_MAX_DEG,
        draft_s1_max_deg: HW_CONSTANTS.SERVO_1_MAX_DEG,
        draft_s1_min_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
        draft_s2_max_deg: HW_CONSTANTS.SERVO_2_MAX_DEG,
        draft_s2_min_deg: HW_CONSTANTS.SERVO_2_MIN_DEG,
      },
    },
    motors: {
      enabled: true,
      speed_a: 0,
      speed_b: 0,
      default_speed: HW_CONSTANTS.MOTOR_DEFAULT_SPEED,
      kick_active: false,
      steer_hold_ms: 0,
      steer_max_hold_ms: HW_CONSTANTS.MOTOR_STEER_MAX_HOLD_MS,
      steer_cutoff: false,
      routine: 'none',
    },
    vehicle: {
      speed_calc_enabled: false,
      speed_kmh: 0,
      pulses_total: 0,
    },
    system: {
      uptime_ms: 0,
      rssi_dbm: -48,
      free_heap: 248000,
      reset_reason: 'POWERON',
      latency_ms: 0,
    },
  };
}

function formatLogTime(date = new Date()) {
  const hh = String(date.getHours()).padStart(2, '0');
  const mm = String(date.getMinutes()).padStart(2, '0');
  const ss = String(date.getSeconds()).padStart(2, '0');
  const ms = String(date.getMilliseconds()).padStart(3, '0');
  return `${hh}:${mm}:${ss}.${ms}`;
}

export function createStore() {
  const listeners = new Set();
  const frameTimestamps = [];
  let nextLogId = 1;

  let state = {
    connection: {
      mode: 'simulator',
      status: 'disconnected',
      url: HW_CONSTANTS.WS_DEFAULT_URL,
      fps: 0,
      latencyMs: 0,
      lastFrameAt: 0,
    },
    telemetry: createDefaultTelemetry(),
    history: [],
    ui: {
      driveLatchMode: false,
      keyboardEnabled: true,
      simPanelOpen: true,
    },
    logs: [],
  };

  function notify() {
    for (const listener of [...listeners]) {
      listener(state);
    }
  }

  function computeFps(nowMs) {
    frameTimestamps.push(nowMs);
    const cutoff = nowMs - FPS_WINDOW_MS;
    while (frameTimestamps.length > 0 && frameTimestamps[0] < cutoff) {
      frameTimestamps.shift();
    }
    if (frameTimestamps.length < 2) {
      return 0;
    }
    const spanMs = frameTimestamps[frameTimestamps.length - 1] - frameTimestamps[0];
    if (spanMs <= 0) {
      return 0;
    }
    return Math.round(((frameTimestamps.length - 1) * 1000 / spanMs) * 10) / 10;
  }

  return {
    getState() {
      return state;
    },

    subscribe(listener) {
      if (typeof listener !== 'function') {
        return () => {};
      }
      listeners.add(listener);
      return () => {
        listeners.delete(listener);
      };
    },

    applyTelemetry(frame) {
      if (!frame || typeof frame !== 'object') {
        return;
      }

      const nowMs = Date.now();
      const prev = state.telemetry;

      const nextTof = {
        ...prev.tof,
        ...(frame.tof || {}),
        zones_mm: Array.isArray(frame.tof?.zones_mm)
          ? [...frame.tof.zones_mm]
          : prev.tof.zones_mm,
        zones_status: Array.isArray(frame.tof?.zones_status)
          ? [...frame.tof.zones_status]
          : prev.tof.zones_status,
      };

      const nextServo = {
        ...prev.servo,
        ...(frame.servo || {}),
        calibration: {
          ...prev.servo.calibration,
          ...(frame.servo?.calibration || {}),
        },
      };

      const nextTelemetry = {
        ...prev,
        type: frame.type || prev.type,
        ts: typeof frame.ts === 'number' ? frame.ts : nowMs,
        tof: nextTof,
        servo: nextServo,
        motors: { ...prev.motors, ...(frame.motors || {}) },
        vehicle: { ...prev.vehicle, ...(frame.vehicle || {}) },
        system: { ...prev.system, ...(frame.system || {}) },
      };

      const fps = computeFps(nowMs);
      const historyPoint = {
        t: nextTelemetry.ts || nowMs,
        distMm: nextTelemetry.tof.min_dist_mm,
        servoDeg: nextTelemetry.servo.current_deg,
        servo2Deg: nextTelemetry.servo.current_deg_2,
        speedA: nextTelemetry.motors.speed_a,
        speedB: nextTelemetry.motors.speed_b,
        speedKmh: nextTelemetry.vehicle.speed_kmh,
      };

      const nextHistory = [...state.history, historyPoint];
      if (nextHistory.length > MAX_HISTORY_POINTS) {
        nextHistory.splice(0, nextHistory.length - MAX_HISTORY_POINTS);
      }

      state = {
        ...state,
        connection: {
          ...state.connection,
          fps,
          lastFrameAt: nowMs,
        },
        telemetry: nextTelemetry,
        history: nextHistory,
      };

      notify();
    },

    setConnectionState(patch) {
      if (!patch || typeof patch !== 'object') {
        return;
      }

      const nextConnection = {
        ...state.connection,
        ...patch,
      };

      // Ao desconectar, limpa janela de FPS para não manter taxa antiga congelada na UI.
      if (nextConnection.status === 'disconnected' && patch.fps === undefined) {
        nextConnection.fps = 0;
        frameTimestamps.length = 0;
      }

      state = {
        ...state,
        connection: nextConnection,
      };

      notify();
    },

    setUiConfig(patch) {
      if (!patch || typeof patch !== 'object') {
        return;
      }
      state = {
        ...state,
        ui: {
          ...state.ui,
          ...patch,
        },
      };
      notify();
    },

    addLog(level, source, message) {
      const entry = {
        id: nextLogId++,
        time: formatLogTime(),
        level: level || 'info',
        source: source || 'SYS',
        message: String(message ?? ''),
      };

      const nextLogs = [...state.logs, entry];
      if (nextLogs.length > MAX_LOG_ENTRIES) {
        nextLogs.splice(0, nextLogs.length - MAX_LOG_ENTRIES);
      }

      state = {
        ...state,
        logs: nextLogs,
      };

      notify();
    },

    clearLogs() {
      state = {
        ...state,
        logs: [],
      };
      notify();
    },
  };
}
