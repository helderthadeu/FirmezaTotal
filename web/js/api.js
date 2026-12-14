/**
 * Cliente HTTP REST e persistência local de configurações do sistema FirmezaTotal.
 * Suporta ESP32 NVS (/api/v1/config, /api/v1/status, /api/v1/estop) e fallback localStorage.
 */

import { HW_CONSTANTS, clamp } from './protocol.js';

const LOCAL_CONFIG_STORAGE_KEY = 'firmeza_system_config_v1';
const HTTP_TIMEOUT_MS = 3000;
const PROBE_TIMEOUT_MS = 1000;

export function createDefaultSystemConfig() {
  return {
    wifi: {
      ap_ssid: 'FirmezaTotal-AP',
      ap_has_password: false,
      sta_enabled: false,
      sta_ssid: '',
      sta_has_password: false,
    },
    motors: {
      default_speed: HW_CONSTANTS.MOTOR_DEFAULT_SPEED,
    },
    servo: {
      mode: 'auto',
      angle_deg: 90,
      angle_deg_2: 90,
      invert: HW_CONSTANTS.INVERT_SERVO_DIRECTION,
      mirror: HW_CONSTANTS.SERVO_2_MIRROR,
      s1_min_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
      s1_max_deg: HW_CONSTANTS.SERVO_1_MAX_DEG,
      s2_min_deg: HW_CONSTANTS.SERVO_2_MIN_DEG,
      s2_max_deg: HW_CONSTANTS.SERVO_2_MAX_DEG,
      calibrated: false,
      calibration_enabled: true,
    },
  };
}

function createTimeoutSignal(timeoutMs) {
  if (typeof AbortSignal !== 'undefined' && typeof AbortSignal.timeout === 'function') {
    return { signal: AbortSignal.timeout(timeoutMs), cleanup: () => {} };
  }
  const controller = new AbortController();
  const timerId = setTimeout(() => controller.abort(), timeoutMs);
  return {
    signal: controller.signal,
    cleanup: () => clearTimeout(timerId),
  };
}

function getSafeLocationFallback() {
  if (typeof window !== 'undefined' && window.location) {
    if (window.location.origin && window.location.origin !== 'null') {
      return window.location.origin;
    }
  }
  return 'http://192.168.4.1';
}

export function wsUrlToHttpBase(wsUrl) {
  const fallback = getSafeLocationFallback();
  if (typeof wsUrl !== 'string' || !wsUrl.trim()) {
    return fallback;
  }

  try {
    const parsed = new URL(wsUrl.trim());
    if (parsed.protocol === 'ws:') {
      return `http://${parsed.host}`;
    }
    if (parsed.protocol === 'wss:') {
      return `https://${parsed.host}`;
    }
    if (parsed.protocol === 'http:' || parsed.protocol === 'https:') {
      return `${parsed.protocol}//${parsed.host}`;
    }
    return fallback;
  } catch {
    return fallback;
  }
}

export async function probeLocalEsp32Origin() {
  if (
    typeof window === 'undefined' ||
    !window.location ||
    !window.location.protocol.startsWith('http') ||
    window.location.hostname === '127.0.0.1' ||
    window.location.hostname === 'localhost'
  ) {
    return { detected: false };
  }

  const { signal, cleanup } = createTimeoutSignal(PROBE_TIMEOUT_MS);
  try {
    const res = await fetch('/api/v1/status', {
      method: 'GET',
      cache: 'no-store',
      signal,
    });
    if (!res.ok) {
      return { detected: false };
    }
    const status = await res.json();
    const wsProtocol = window.location.protocol === 'https:' ? 'wss://' : 'ws://';
    const wsUrl = `${wsProtocol}${window.location.host}/ws`;
    return { detected: true, wsUrl, status };
  } catch {
    return { detected: false };
  } finally {
    cleanup();
  }
}

function normalizeSystemConfig(raw) {
  const defaults = createDefaultSystemConfig();
  const src = raw && typeof raw === 'object' ? raw : {};
  const srcWifi = src.wifi && typeof src.wifi === 'object' ? src.wifi : {};
  const srcMotors = src.motors && typeof src.motors === 'object' ? src.motors : {};
  const srcServo = src.servo && typeof src.servo === 'object' ? src.servo : {};

  const apSsid =
    typeof srcWifi.ap_ssid === 'string' && srcWifi.ap_ssid.length > 0
      ? srcWifi.ap_ssid.slice(0, 32)
      : defaults.wifi.ap_ssid;

  const staSsid =
    typeof srcWifi.sta_ssid === 'string'
      ? srcWifi.sta_ssid.slice(0, 32)
      : defaults.wifi.sta_ssid;

  const servoMode = srcServo.mode === 'manual' ? 'manual' : 'auto';
  const defaultSpeed = clamp(
    Math.round(srcMotors.default_speed ?? defaults.motors.default_speed),
    0,
    HW_CONSTANTS.MOTOR_PWM_MAX
  );
  const angleDeg = clamp(
    Number(srcServo.angle_deg ?? defaults.servo.angle_deg),
    HW_CONSTANTS.SERVO_ABS_MIN_DEG,
    HW_CONSTANTS.SERVO_ABS_MAX_DEG
  );
  const angleDeg2 = clamp(
    Number(srcServo.angle_deg_2 ?? defaults.servo.angle_deg_2),
    HW_CONSTANTS.SERVO_ABS_MIN_DEG,
    HW_CONSTANTS.SERVO_ABS_MAX_DEG
  );
  const clampCalAngle = (val, fallback) =>
    clamp(Number(val ?? fallback), HW_CONSTANTS.SERVO_ABS_MIN_DEG, HW_CONSTANTS.SERVO_ABS_MAX_DEG);

  return {
    wifi: {
      ap_ssid: apSsid,
      ap_has_password: Boolean(srcWifi.ap_has_password),
      sta_enabled: Boolean(srcWifi.sta_enabled),
      sta_ssid: staSsid,
      sta_has_password: Boolean(srcWifi.sta_has_password),
    },
    motors: {
      default_speed: defaultSpeed,
    },
    servo: {
      mode: servoMode,
      angle_deg: angleDeg,
      angle_deg_2: angleDeg2,
      invert: typeof srcServo.invert === 'boolean' ? srcServo.invert : defaults.servo.invert,
      mirror: typeof srcServo.mirror === 'boolean' ? srcServo.mirror : defaults.servo.mirror,
      s1_min_deg: clampCalAngle(srcServo.s1_min_deg, defaults.servo.s1_min_deg),
      s1_max_deg: clampCalAngle(srcServo.s1_max_deg, defaults.servo.s1_max_deg),
      s2_min_deg: clampCalAngle(srcServo.s2_min_deg, defaults.servo.s2_min_deg),
      s2_max_deg: clampCalAngle(srcServo.s2_max_deg, defaults.servo.s2_max_deg),
      calibrated: Boolean(srcServo.calibrated),
      calibration_enabled:
        typeof srcServo.calibration_enabled === 'boolean'
          ? srcServo.calibration_enabled
          : defaults.servo.calibration_enabled,
    },
  };
}

export function loadLocalSimConfig() {
  try {
    if (typeof localStorage === 'undefined') {
      return createDefaultSystemConfig();
    }
    const raw = localStorage.getItem(LOCAL_CONFIG_STORAGE_KEY);
    if (!raw) {
      return createDefaultSystemConfig();
    }
    return normalizeSystemConfig(JSON.parse(raw));
  } catch {
    return createDefaultSystemConfig();
  }
}

export function saveLocalSimConfig(cfg) {
  const normalized = normalizeSystemConfig(cfg);
  try {
    if (typeof localStorage !== 'undefined') {
      localStorage.setItem(LOCAL_CONFIG_STORAGE_KEY, JSON.stringify(normalized));
    }
  } catch {
    // Ignora falhas de acesso ao localStorage em contextos restritos
  }
  return normalized;
}

async function fetchJsonWithTimeout(url, options = {}, timeoutMs = HTTP_TIMEOUT_MS) {
  const { signal, cleanup } = createTimeoutSignal(timeoutMs);
  try {
    const res = await fetch(url, {
      cache: 'no-store',
      ...options,
      signal,
    });
    const text = await res.text();
    let data = {};
    if (text) {
      try {
        data = JSON.parse(text);
      } catch {
        data = { raw: text };
      }
    }
    if (!res.ok) {
      const msg = data?.error || data?.message || `HTTP ${res.status} (${res.statusText || 'erro'})`;
      throw new Error(msg);
    }
    return data;
  } finally {
    cleanup();
  }
}

export async function getSystemConfig({ mode, wsUrl, simulator, store, forceHttp = false } = {}) {
  if (mode === 'websocket' || forceHttp) {
    const base = wsUrlToHttpBase(wsUrl);
    const data = await fetchJsonWithTimeout(`${base}/api/v1/config`, { method: 'GET' });
    return {
      source: 'esp32',
      config: normalizeSystemConfig(data),
    };
  }

  const localCfg = loadLocalSimConfig();
  const state = store?.getState?.();
  const hasLiveTelemetry = Boolean(state?.connection?.lastFrameAt > 0);
  const simCfg = simulator?.getSimConfig?.();

  if (hasLiveTelemetry && state?.telemetry) {
    if (typeof state.telemetry.motors?.default_speed === 'number') {
      localCfg.motors.default_speed = clamp(
        Math.round(state.telemetry.motors.default_speed),
        0,
        HW_CONSTANTS.MOTOR_PWM_MAX
      );
    }
    if (state.telemetry.servo?.mode === 'manual' || state.telemetry.servo?.mode === 'auto') {
      localCfg.servo.mode = state.telemetry.servo.mode;
    }
    if (typeof state.telemetry.servo?.mirror === 'boolean') {
      localCfg.servo.mirror = state.telemetry.servo.mirror;
    }
    if (
      localCfg.servo.mode === 'manual' &&
      typeof state.telemetry.servo?.raw_target_deg === 'number'
    ) {
      localCfg.servo.angle_deg = clamp(
        state.telemetry.servo.raw_target_deg,
        HW_CONSTANTS.SERVO_ABS_MIN_DEG,
        HW_CONSTANTS.SERVO_ABS_MAX_DEG
      );
    }
    if (
      localCfg.servo.mode === 'manual' &&
      typeof state.telemetry.servo?.raw_target_deg_2 === 'number'
    ) {
      localCfg.servo.angle_deg_2 = clamp(
        state.telemetry.servo.raw_target_deg_2,
        HW_CONSTANTS.SERVO_ABS_MIN_DEG,
        HW_CONSTANTS.SERVO_ABS_MAX_DEG
      );
    }
    const cal = state.telemetry.servo?.calibration;
    if (cal && typeof cal === 'object') {
      if (typeof cal.s1_min_deg === 'number') localCfg.servo.s1_min_deg = cal.s1_min_deg;
      if (typeof cal.s1_max_deg === 'number') localCfg.servo.s1_max_deg = cal.s1_max_deg;
      if (typeof cal.s2_min_deg === 'number') localCfg.servo.s2_min_deg = cal.s2_min_deg;
      if (typeof cal.s2_max_deg === 'number') localCfg.servo.s2_max_deg = cal.s2_max_deg;
      if (typeof cal.calibrated === 'boolean') localCfg.servo.calibrated = cal.calibrated;
      if (typeof cal.enabled === 'boolean') localCfg.servo.calibration_enabled = cal.enabled;
    }
  }

  if (simulator?.isRunning?.() && typeof simCfg?.servoInvert === 'boolean') {
    localCfg.servo.invert = simCfg.servoInvert;
  }
  if (simulator?.isRunning?.() && typeof simCfg?.servoMirror === 'boolean') {
    localCfg.servo.mirror = simCfg.servoMirror;
  }

  return {
    source: 'local',
    config: normalizeSystemConfig(localCfg),
  };
}

function validateAndMergeLocalPayload(prevConfig, payload) {
  const src = payload && typeof payload === 'object' ? payload : {};
  const wifi = src.wifi && typeof src.wifi === 'object' ? src.wifi : {};
  const motors = src.motors && typeof src.motors === 'object' ? src.motors : {};
  const servo = src.servo && typeof src.servo === 'object' ? src.servo : {};

  const apSsid =
    wifi.ap_ssid !== undefined ? String(wifi.ap_ssid).trim() : prevConfig.wifi.ap_ssid;
  if (apSsid.length < 1 || apSsid.length > 32) {
    throw new Error('SSID do SoftAP deve ter entre 1 e 32 caracteres.');
  }

  let apHasPassword = prevConfig.wifi.ap_has_password;
  if (wifi.clear_ap_password === true || wifi.ap_password === '') {
    apHasPassword = false;
  } else if (wifi.ap_password !== undefined) {
    const apPass = String(wifi.ap_password);
    if (apPass.length < 8 || apPass.length > 63) {
      throw new Error('Senha do SoftAP deve ser vazia (rede aberta) ou ter 8 a 63 caracteres.');
    }
    apHasPassword = true;
  }

  const staEnabled =
    wifi.sta_enabled !== undefined ? Boolean(wifi.sta_enabled) : prevConfig.wifi.sta_enabled;
  const staSsid =
    wifi.sta_ssid !== undefined ? String(wifi.sta_ssid).trim() : prevConfig.wifi.sta_ssid;
  if (staSsid.length > 32) {
    throw new Error('SSID da rede Wi-Fi (STA) deve ter no máximo 32 caracteres.');
  }
  if (staEnabled && staSsid.length < 1) {
    throw new Error('Informe o SSID da rede Wi-Fi (STA) quando o modo STA estiver ativado.');
  }

  let staHasPassword = prevConfig.wifi.sta_has_password;
  if (wifi.clear_sta_password === true || wifi.sta_password === '') {
    staHasPassword = false;
  } else if (wifi.sta_password !== undefined) {
    const staPass = String(wifi.sta_password);
    if (staPass.length < 8 || staPass.length > 63) {
      throw new Error('Senha da rede Wi-Fi (STA) deve ser vazia ou ter 8 a 63 caracteres.');
    }
    staHasPassword = true;
  }

  let defaultSpeed = prevConfig.motors.default_speed;
  if (motors.default_speed !== undefined) {
    const spd = Number(motors.default_speed);
    if (!Number.isFinite(spd) || spd < 0 || spd > 255) {
      throw new Error('Velocidade padrão deve estar entre 0 e 255.');
    }
    defaultSpeed = Math.round(spd);
  }

  let servoMode = prevConfig.servo.mode;
  if (servo.mode !== undefined) {
    if (servo.mode !== 'auto' && servo.mode !== 'manual') {
      throw new Error('Modo do servo inválido (use "auto" ou "manual").');
    }
    servoMode = servo.mode;
  }

  let servoInvert = prevConfig.servo.invert;
  if (servo.invert !== undefined) {
    servoInvert = Boolean(servo.invert);
  }

  let servoMirror = prevConfig.servo.mirror;
  if (servo.mirror !== undefined) {
    servoMirror = Boolean(servo.mirror);
  }

  let servoAngle = prevConfig.servo.angle_deg;
  if (servo.angle_deg !== undefined) {
    const ang = Number(servo.angle_deg);
    if (!Number.isFinite(ang) || ang < 0 || ang > 180) {
      throw new Error('Ângulo do Servo 1 deve estar entre 0 e 180 graus.');
    }
    servoAngle = ang;
  }

  let servoAngle2 = prevConfig.servo.angle_deg_2;
  if (servo.angle_deg_2 !== undefined) {
    const ang2 = Number(servo.angle_deg_2);
    if (!Number.isFinite(ang2) || ang2 < 0 || ang2 > 180) {
      throw new Error('Ângulo do Servo 2 deve estar entre 0 e 180 graus.');
    }
    servoAngle2 = ang2;
  }

  const readEndpoint = (val, prevVal, label) => {
    if (val === undefined) return { val: prevVal, changed: false };
    const n = Number(val);
    if (!Number.isFinite(n) || n < 0 || n > 180) {
      throw new Error(`${label} deve estar entre 0 e 180 graus.`);
    }
    return { val: n, changed: true };
  };

  const s1Min = readEndpoint(servo.s1_min_deg, prevConfig.servo.s1_min_deg, 'S1 mínimo');
  const s1Max = readEndpoint(servo.s1_max_deg, prevConfig.servo.s1_max_deg, 'S1 máximo');
  const s2Min = readEndpoint(servo.s2_min_deg, prevConfig.servo.s2_min_deg, 'S2 mínimo');
  const s2Max = readEndpoint(servo.s2_max_deg, prevConfig.servo.s2_max_deg, 'S2 máximo');
  const calibrated =
    servo.calibrated !== undefined
      ? Boolean(servo.calibrated)
      : prevConfig.servo.calibrated || s1Min.changed || s1Max.changed || s2Min.changed || s2Max.changed;

  return {
    wifi: {
      ap_ssid: apSsid,
      ap_has_password: apHasPassword,
      sta_enabled: staEnabled,
      sta_ssid: staSsid,
      sta_has_password: staHasPassword,
    },
    motors: {
      default_speed: defaultSpeed,
    },
    servo: {
      mode: servoMode,
      angle_deg: servoAngle,
      angle_deg_2: servoAngle2,
      invert: servoInvert,
      mirror: servoMirror,
      s1_min_deg: s1Min.val,
      s1_max_deg: s1Max.val,
      s2_min_deg: s2Min.val,
      s2_max_deg: s2Max.val,
      calibrated,
      calibration_enabled: prevConfig.servo.calibration_enabled,
    },
  };
}

export async function saveSystemConfig({ mode, wsUrl, simulator, store } = {}, payload = {}) {
  if (mode === 'websocket') {
    const base = wsUrlToHttpBase(wsUrl);
    const data = await fetchJsonWithTimeout(`${base}/api/v1/config`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    return {
      source: 'esp32',
      config: normalizeSystemConfig(data),
      wifiReloading: Boolean(data?.wifi_reloading),
    };
  }

  const prev = loadLocalSimConfig();
  const validated = validateAndMergeLocalPayload(prev, payload);
  const nextConfig = saveLocalSimConfig(validated);
  simulator?.applySystemConfig?.(nextConfig);

  return {
    source: 'local',
    config: nextConfig,
    wifiReloading: false,
  };
}

export async function getNetworkStatus({ mode, wsUrl } = {}) {
  if (mode === 'websocket') {
    const base = wsUrlToHttpBase(wsUrl);
    const data = await fetchJsonWithTimeout(`${base}/api/v1/status`, { method: 'GET' });
    const net = data?.network && typeof data.network === 'object' ? data.network : data;
    return {
      ap_ssid: net?.ap_ssid || 'FirmezaTotal-AP',
      ap_ip: net?.ap_ip || '192.168.4.1',
      sta_connected: Boolean(net?.sta_connected),
      sta_ip: net?.sta_ip || '--',
      mdns: net?.mdns || 'firmeza.local',
      ws_clients: Number(net?.ws_clients ?? 0),
      littlefs_ok: net?.littlefs_ok !== undefined ? Boolean(net.littlefs_ok) : true,
    };
  }

  return {
    ap_ssid: loadLocalSimConfig().wifi.ap_ssid,
    ap_ip: '192.168.4.1 (Sim)',
    sta_connected: false,
    sta_ip: '--',
    mdns: 'firmeza.local',
    ws_clients: 0,
    littlefs_ok: true,
  };
}

export function triggerHttpEstopFallback({ mode, wsUrl } = {}) {
  if (mode !== 'websocket') {
    return;
  }
  const base = wsUrlToHttpBase(wsUrl);
  fetch(`${base}/api/v1/estop`, {
    method: 'POST',
    keepalive: true,
  }).catch(() => {});
}
