/**
 * Simulador digital twin fiel ao firmware src/main.cpp do FirmezaTotal.
 * Emite telemetria a 15 Hz e executa sub-steps para kick-start (80 ms),
 * proteção térmica de direção (3000 ms), encoder e rotinas assíncronas.
 */

import {
  HW_CONSTANTS,
  angleToPulseUs,
  clamp,
  computeCalibratedServoAngle,
  computeLockoutMs,
  distanceToNormalizedHeight,
  isValidToFStatus,
  pulseUsToTicks,
  robustMinDistance,
} from './protocol.js';

const TELEMETRY_INTERVAL_MS = 1000 / HW_CONSTANTS.TOF_HZ; // ~66.67 ms (15 Hz)
const SUBSTEP_INTERVAL_MS = 20;
const MAX_ENCODER_SPEED_KMH = 12.5;
const WHEEL_CIRCUMFERENCE_M = Math.PI * 0.065;
const PULSES_PER_REV = 20;

export function createSimulator({ onTelemetry, onEvent } = {}) {
  let telemetryCallback = typeof onTelemetry === 'function' ? onTelemetry : () => {};
  let eventCallback = typeof onEvent === 'function' ? onEvent : () => {};

  let simConfig = {
    scenario: 'wave',
    obstacleDistMm: HW_CONSTANTS.TOF_GROUND_REF_MM,
    obstacleCol: 1,
    obstacleRow: 1,
    simulateEncoder: false,
    servoInvert: HW_CONSTANTS.INVERT_SERVO_DIRECTION,
    servoMirror: HW_CONSTANTS.SERVO_2_MIRROR,
  };

  let running = false;
  let telemetryTimer = null;
  let substepTimer = null;
  let startedAtMs = 0;
  let lastSubstepAtMs = 0;

  // Estado dos servos (faixas calibradas independentes + manual independente)
  let servoMode = 'auto';
  let manualTargetDeg1 = 90;
  let manualTargetDeg2 = 90;
  let rawTargetDeg1 = HW_CONSTANTS.SERVO_1_MIN_DEG;
  let rawTargetDeg2 = HW_CONSTANTS.SERVO_2_MIN_DEG;
  let currentDeg1 = HW_CONSTANTS.SERVO_1_MIN_DEG;
  let currentDeg2 = HW_CONSTANTS.SERVO_2_MIN_DEG;
  let filteredHeight = 0;
  let hasFirstServoReading = false;

  let calibState = {
    enabled: true,
    calibrated: false,
    active: false,
    step: 'idle',
    live_angle_deg: 90,
    s1_min_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
    s1_max_deg: HW_CONSTANTS.SERVO_1_MAX_DEG,
    s2_min_deg: HW_CONSTANTS.SERVO_2_MIN_DEG,
    s2_max_deg: HW_CONSTANTS.SERVO_2_MAX_DEG,
    draft_s1_max_deg: HW_CONSTANTS.SERVO_1_MAX_DEG,
    draft_s1_min_deg: HW_CONSTANTS.SERVO_1_MIN_DEG,
    draft_s2_max_deg: HW_CONSTANTS.SERVO_2_MAX_DEG,
    draft_s2_min_deg: HW_CONSTANTS.SERVO_2_MIN_DEG,
  };

  // Estado dos motores (ESP32 MotorController)
  let speedA = 0;
  let speedB = 0;
  let targetSpeedA = 0;
  let defaultSpeed = HW_CONSTANTS.MOTOR_DEFAULT_SPEED;
  let kickActive = false;
  let kickRemainingMs = 0;
  let steerHoldMs = 0;
  let steerCutoff = false;

  // Estado de rotinas assíncronas ('none' | 'test' | 'rodas')
  let activeRoutine = 'none';
  let routineSteps = [];
  let routineStepIdx = 0;
  let routineStepElapsedMs = 0;

  // Estado do encoder simulado
  let speedKmh = 0;
  let pulseRemainder = 0;
  let pulsesTotal = 0;

  // Último frame ToF calculado
  let lastTof = {
    zones_mm: Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(null),
    zones_status: Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(255),
    valid_zones: 0,
    min_dist_mm: HW_CONSTANTS.TOF_MAX_DIST_MM,
  };

  function emitEvent(level, source, message) {
    eventCallback(level, source, message);
  }

  function applyMotorATarget(nextTarget) {
    const clamped = clamp(Math.round(nextTarget), -255, 255);
    const absTarget = Math.abs(clamped);

    // Replica MotorController::setMotorA: pulso de kick-start apenas na partida a partir de 0
    // quando o alvo é positivo/negativo abaixo de MOTOR_A_KICK_SPEED (180 PWM).
    if (
      HW_CONSTANTS.MOTOR_A_KICK_MS > 0 &&
      speedA === 0 &&
      !kickActive &&
      absTarget > 0 &&
      absTarget < HW_CONSTANTS.MOTOR_A_KICK_SPEED
    ) {
      kickActive = true;
      kickRemainingMs = HW_CONSTANTS.MOTOR_A_KICK_MS;
      targetSpeedA = clamped;
      speedA = clamped > 0 ? HW_CONSTANTS.MOTOR_A_KICK_SPEED : -HW_CONSTANTS.MOTOR_A_KICK_SPEED;
      return;
    }

    if (clamped === 0) {
      kickActive = false;
      kickRemainingMs = 0;
      targetSpeedA = 0;
      speedA = 0;
      return;
    }

    targetSpeedA = clamped;
    if (!kickActive) {
      speedA = clamped;
    }
  }

  function applyMotorBManual(nextB) {
    const clamped = clamp(Math.round(nextB), -255, 255);

    if (clamped === 0) {
      // Zerar Motor B reabilita o canal após corte térmico.
      steerCutoff = false;
      steerHoldMs = 0;
      speedB = 0;
      return;
    }

    if (steerCutoff) {
      // Mantém bloqueado até o operador enviar motor_b === 0 ou E-STOP.
      speedB = 0;
      return;
    }

    speedB = clamped;
  }

  function stopAllMotors(resetSteerCutoff = true) {
    kickActive = false;
    kickRemainingMs = 0;
    targetSpeedA = 0;
    speedA = 0;
    speedB = 0;
    steerHoldMs = 0;
    if (resetSteerCutoff) {
      steerCutoff = false;
    }
  }

  function cancelRoutine(silent = false) {
    if (activeRoutine === 'none') {
      return;
    }
    const prevName = activeRoutine;
    activeRoutine = 'none';
    routineSteps = [];
    routineStepIdx = 0;
    routineStepElapsedMs = 0;
    stopAllMotors(true);
    if (!silent) {
      emitEvent('warn', 'MOTOR', `Rotina '${prevName}' abortada. Motores parados (A=0, B=0).`);
    }
  }

  function startRoutine(name, requestedSpeed) {
    cancelRoutine(true);

    if (name === 'test') {
      const spd = clamp(Math.round(requestedSpeed ?? defaultSpeed), 0, 255);
      const steer = HW_CONSTANTS.MOTOR_STEERING_SPEED;
      activeRoutine = 'test';
      routineSteps = [
        { durationMs: 3000, a: spd, b: 0, msg: `[Motor TEST] 1/5 Frente (A=+${spd}, B=0) por 3 s...` },
        { durationMs: 3000, a: -spd, b: 0, msg: `[Motor TEST] 2/5 Re (A=-${spd}, B=0) por 3 s...` },
        { durationMs: 500, a: 0, b: 0, msg: '[Motor TEST] 3/5 Parando (A=0, B=0)...' },
        { durationMs: 1000, a: 0, b: steer, msg: `[Motor TEST] 4/5 Direita (A=0, B=+${steer}) por 1.0 s...` },
        { durationMs: 500, a: 0, b: 0, msg: '[Motor TEST] Centralizando direcao (B=0)...' },
        { durationMs: 1000, a: 0, b: -steer, msg: `[Motor TEST] 5/5 Esquerda (A=0, B=-${steer}) por 1.0 s...` },
      ];
      emitEvent(
        'info',
        'MOTOR',
        `[Motor TEST] Iniciando rotina (tracao=${spd}, direcao=${steer}).`
      );
    } else if (name === 'rodas') {
      const spd = clamp(Math.round(requestedSpeed ?? HW_CONSTANTS.MOTOR_STEERING_SPEED), 0, 255);
      activeRoutine = 'rodas';
      routineSteps = [
        { durationMs: 800, a: 0, b: spd, msg: `[Rodas TEST] 1/4 Motor B POSITIVO (+${spd}) por 0.8 s` },
        { durationMs: 1500, a: 0, b: 0, msg: '[Rodas TEST] 2/4 Motor B DESLIGADO (0) por 1.5 s' },
        { durationMs: 800, a: 0, b: -spd, msg: `[Rodas TEST] 3/4 Motor B NEGATIVO (-${spd}) por 0.8 s` },
        { durationMs: 1500, a: 0, b: 0, msg: '[Rodas TEST] 4/4 Motor B DESLIGADO (0) por 1.5 s' },
      ];
      emitEvent('info', 'MOTOR', `[Rodas TEST] Iniciando teste de direcao no Motor B (PWM=${spd}).`);
    } else {
      return;
    }

    routineStepIdx = 0;
    routineStepElapsedMs = 0;
    steerCutoff = false;
    steerHoldMs = 0;

    const first = routineSteps[0];
    applyMotorATarget(first.a);
    speedB = first.b;
    emitEvent('info', 'MOTOR', first.msg);
  }

  function stepSubPhysics(nowMs) {
    const dtMs = Math.max(0, nowMs - lastSubstepAtMs);
    lastSubstepAtMs = nowMs;
    if (dtMs === 0) {
      return;
    }

    // 1. Kick-start do Motor A (80 ms)
    if (kickActive) {
      kickRemainingMs -= dtMs;
      if (kickRemainingMs <= 0) {
        kickActive = false;
        kickRemainingMs = 0;
        speedA = targetSpeedA;
      }
    }

    // 2. Rotinas sequenciais ou proteção térmica do Motor B
    if (activeRoutine !== 'none' && routineSteps.length > 0) {
      routineStepElapsedMs += dtMs;
      while (activeRoutine !== 'none' && routineStepIdx < routineSteps.length) {
        const currentStep = routineSteps[routineStepIdx];
        if (routineStepElapsedMs < currentStep.durationMs) {
          break;
        }
        routineStepElapsedMs -= currentStep.durationMs;
        routineStepIdx += 1;

        if (routineStepIdx >= routineSteps.length) {
          const finishedName = activeRoutine;
          activeRoutine = 'none';
          routineSteps = [];
          routineStepIdx = 0;
          routineStepElapsedMs = 0;
          stopAllMotors(true);
          const doneMsg =
            finishedName === 'rodas'
              ? '[Rodas TEST] Teste das rodas encerrado (A=0, B=0).'
              : '[Motor TEST] Rotina encerrada. Motores parados (A=0, B=0).';
          emitEvent('info', 'MOTOR', doneMsg);
          break;
        }

        const nextStep = routineSteps[routineStepIdx];
        applyMotorATarget(nextStep.a);
        speedB = nextStep.b;
        emitEvent('info', 'MOTOR', nextStep.msg);
      }
    } else if (speedB !== 0) {
      // Proteção térmica apenas em modo manual (não rotina).
      steerHoldMs += dtMs;
      if (steerHoldMs >= HW_CONSTANTS.MOTOR_STEER_MAX_HOLD_MS) {
        steerHoldMs = HW_CONSTANTS.MOTOR_STEER_MAX_HOLD_MS;
        speedB = 0;
        steerCutoff = true;
        emitEvent(
          'warn',
          'MOTOR',
          'Direção desenergizada por proteção térmica (timeout 3000 ms).'
        );
      }
    } else if (!steerCutoff) {
      steerHoldMs = 0;
    }

    // 3. Simulação do encoder e velocidade com inércia suave
    if (simConfig.simulateEncoder) {
      const dtSec = dtMs / 1000;
      const targetKmh = (Math.abs(speedA) / HW_CONSTANTS.MOTOR_PWM_MAX) * MAX_ENCODER_SPEED_KMH;
      const alpha = 1 - Math.exp(-dtSec / 0.35);
      speedKmh += (targetKmh - speedKmh) * alpha;
      if (speedA === 0 && speedKmh < 0.05) {
        speedKmh = 0;
      }

      const distanceM = (speedKmh / 3.6) * dtSec;
      const pulses = (distanceM / WHEEL_CIRCUMFERENCE_M) * PULSES_PER_REV + pulseRemainder;
      const wholePulses = Math.floor(pulses);
      pulseRemainder = pulses - wholePulses;
      pulsesTotal += wholePulses;
    } else {
      speedKmh = 0;
      pulseRemainder = 0;
    }
  }

  function generateToFFrame(elapsedMs) {
    const zonesMm = Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(null);
    const zonesStatus = Array(HW_CONSTANTS.TOF_ZONE_COUNT).fill(255);
    const tSec = elapsedMs / 1000;

    if (simConfig.scenario === 'wave') {
      // Oscila ao redor da altura do solo (25 mm), entre ~6 mm e ~44 mm.
      const baseDist = 25 + 18 * Math.sin(tSec * 1.15);
      const centerCol = 1.5 + 1.5 * Math.sin(tSec * 0.7);
      const centerRow = 1.5 + 0.65 * Math.cos(tSec * 0.9);

      for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) {
          const idx = r * 4 + c;
          const d2 = (r - centerRow) * (r - centerRow) + (c - centerCol) * (c - centerCol);
          const gradient = Math.round(d2 * 1.8);
          const jitter = Math.round(Math.sin(tSec * 5 + idx));
          zonesMm[idx] = Math.max(0, Math.round(baseDist + gradient + jitter));
          zonesStatus[idx] = idx % 2 === 0 ? 5 : 9;
        }
      }
      // Simula 1 ponto de borda ocasionalmente sem retorno (convertido para TOF_MAX_DIST_MM=50).
      const dropIdx = Math.floor(tSec) % HW_CONSTANTS.TOF_ZONE_COUNT;
      zonesMm[dropIdx] = null;
      zonesStatus[dropIdx] = 255;
    } else if (simConfig.scenario === 'manual') {
      const centerR = simConfig.obstacleRow;
      const centerC = simConfig.obstacleCol;
      const centerDist = Math.round(simConfig.obstacleDistMm);

      for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) {
          const idx = r * 4 + c;
          const d2 = (r - centerR) * (r - centerR) + (c - centerC) * (c - centerC);
          zonesMm[idx] = Math.max(0, Math.round(centerDist + Math.min(6, d2 * 1.2)));
          zonesStatus[idx] = (r + c) % 2 === 0 ? 5 : 9;
        }
      }
    } else if (simConfig.scenario === 'noise') {
      // 1 pixel ruidoso muito próximo (5 mm) sobre solo plano a 25 mm (rejeitado pela média aparada).
      for (let i = 0; i < HW_CONSTANTS.TOF_ZONE_COUNT; i++) {
        zonesMm[i] = HW_CONSTANTS.TOF_GROUND_REF_MM;
        zonesStatus[i] = 5;
      }
      const noisyIdx = Math.floor(tSec * 2) % HW_CONSTANTS.TOF_ZONE_COUNT;
      zonesMm[noisyIdx] = 5;
      zonesStatus[noisyIdx] = 5;
    } else if (simConfig.scenario === 'clear') {
      // Depressão / sem retorno abaixo do sensor (> 50 mm ou ausentes) -> 50.0 mm.
      zonesMm[5] = 75;
      zonesStatus[5] = 5;
      zonesMm[10] = 90;
      zonesStatus[10] = 9;
    }

    const zoneDists = [];
    let validCount = 0;
    for (let i = 0; i < HW_CONSTANTS.TOF_ZONE_COUNT; i++) {
      const d = zonesMm[i];
      if (d !== null && isValidToFStatus(zonesStatus[i])) {
        validCount++;
        zoneDists.push(
          clamp(d, HW_CONSTANTS.TOF_MIN_DIST_MM, HW_CONSTANTS.TOF_MAX_DIST_MM)
        );
      } else {
        zoneDists.push(HW_CONSTANTS.TOF_MAX_DIST_MM);
      }
    }

    const minDistMm = Number(robustMinDistance(zoneDists).toFixed(1));
    lastTof = {
      zones_mm: zonesMm,
      zones_status: zonesStatus,
      valid_zones: validCount,
      min_dist_mm: minDistMm,
    };
  }

  function stepServo() {
    if (calibState.active) {
      if (calibState.step === 's1_max' || calibState.step === 's1_min') {
        rawTargetDeg1 = calibState.live_angle_deg;
        currentDeg1 = rawTargetDeg1;
      } else if (calibState.step === 's2_max' || calibState.step === 's2_min') {
        rawTargetDeg2 = calibState.live_angle_deg;
        currentDeg2 = rawTargetDeg2;
      }
      return;
    }

    if (servoMode === 'manual') {
      rawTargetDeg1 = manualTargetDeg1;
      rawTargetDeg2 = manualTargetDeg2;
      currentDeg1 = rawTargetDeg1;
      currentDeg2 = rawTargetDeg2;
      return;
    }

    const rawH = distanceToNormalizedHeight(lastTof.min_dist_mm, simConfig.servoInvert);
    if (!hasFirstServoReading) {
      filteredHeight = rawH;
      hasFirstServoReading = true;
    } else {
      filteredHeight =
        HW_CONSTANTS.SERVO_SMOOTH_ALPHA * rawH +
        (1 - HW_CONSTANTS.SERVO_SMOOTH_ALPHA) * filteredHeight;
    }

    rawTargetDeg1 = computeCalibratedServoAngle(rawH, calibState.s1_min_deg, calibState.s1_max_deg);
    rawTargetDeg2 = computeCalibratedServoAngle(rawH, calibState.s2_min_deg, calibState.s2_max_deg);
    currentDeg1 = computeCalibratedServoAngle(filteredHeight, calibState.s1_min_deg, calibState.s1_max_deg);
    currentDeg2 = computeCalibratedServoAngle(filteredHeight, calibState.s2_min_deg, calibState.s2_max_deg);
  }

  function buildCalibTelemetry() {
    const stepMeta = {
      idle: { idx: 0, servo: 0, height: 'none' },
      s1_max: { idx: 1, servo: 1, height: 'max' },
      s1_min: { idx: 2, servo: 1, height: 'min' },
      s2_max: { idx: 3, servo: 2, height: 'max' },
      s2_min: { idx: 4, servo: 2, height: 'min' },
    }[calibState.step] || { idx: 0, servo: 0, height: 'none' };

    return {
      enabled: calibState.enabled,
      calibrated: calibState.calibrated,
      active: calibState.active,
      step: calibState.step,
      step_index: stepMeta.idx,
      active_servo: stepMeta.servo,
      target_height: stepMeta.height,
      live_angle_deg: Number(calibState.live_angle_deg.toFixed(1)),
      s1_min_deg: Number(calibState.s1_min_deg.toFixed(1)),
      s1_max_deg: Number(calibState.s1_max_deg.toFixed(1)),
      s2_min_deg: Number(calibState.s2_min_deg.toFixed(1)),
      s2_max_deg: Number(calibState.s2_max_deg.toFixed(1)),
      draft_s1_max_deg: Number(calibState.draft_s1_max_deg.toFixed(1)),
      draft_s1_min_deg: Number(calibState.draft_s1_min_deg.toFixed(1)),
      draft_s2_max_deg: Number(calibState.draft_s2_max_deg.toFixed(1)),
      draft_s2_min_deg: Number(calibState.draft_s2_min_deg.toFixed(1)),
    };
  }

  function buildTelemetryFrame(nowMs) {
    const uptimeMs = running ? nowMs - startedAtMs : 0;
    const pulseUs = angleToPulseUs(currentDeg1);
    const ticks = pulseUsToTicks(pulseUs);
    const pulseUs2 = angleToPulseUs(currentDeg2);
    const ticks2 = pulseUsToTicks(pulseUs2);
    const lockoutMs = computeLockoutMs(speedKmh, simConfig.simulateEncoder);

    return {
      type: 'telemetry',
      ts: Date.now(),
      tof: {
        ok: true,
        addr: HW_CONSTANTS.I2C_TOF_ADDR,
        hz: HW_CONSTANTS.TOF_HZ,
        zones_mm: [...lastTof.zones_mm],
        zones_status: [...lastTof.zones_status],
        valid_zones: lastTof.valid_zones,
        min_dist_mm: lastTof.min_dist_mm,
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
        mirror: simConfig.servoMirror,
        mode: calibState.active ? 'manual' : servoMode,
        raw_target_deg: Number(rawTargetDeg1.toFixed(1)),
        current_deg: Number(currentDeg1.toFixed(1)),
        pulse_us: pulseUs,
        ticks,
        raw_target_deg_2: Number(rawTargetDeg2.toFixed(1)),
        current_deg_2: Number(currentDeg2.toFixed(1)),
        pulse_us_2: pulseUs2,
        ticks_2: ticks2,
        lockout_ms: lockoutMs,
        calibration: buildCalibTelemetry(),
      },
      motors: {
        enabled: true,
        speed_a: speedA,
        speed_b: speedB,
        default_speed: defaultSpeed,
        kick_active: kickActive,
        steer_hold_ms: Math.round(steerHoldMs),
        steer_max_hold_ms: HW_CONSTANTS.MOTOR_STEER_MAX_HOLD_MS,
        steer_cutoff: steerCutoff,
        routine: activeRoutine,
      },
      vehicle: {
        speed_calc_enabled: simConfig.simulateEncoder,
        speed_kmh: Number(speedKmh.toFixed(2)),
        pulses_total: pulsesTotal,
      },
      system: {
        uptime_ms: Math.round(uptimeMs),
        rssi_dbm: -48,
        free_heap: 248000,
        reset_reason: 'SIMULATOR',
        latency_ms: 1,
      },
    };
  }

  function tickTelemetry() {
    const nowMs = performance.now();
    stepSubPhysics(nowMs);
    generateToFFrame(nowMs - startedAtMs);
    stepServo();
    telemetryCallback(buildTelemetryFrame(nowMs));
  }

  return {
    start() {
      if (running) {
        return;
      }
      running = true;
      startedAtMs = performance.now();
      lastSubstepAtMs = startedAtMs;

      substepTimer = setInterval(() => {
        stepSubPhysics(performance.now());
      }, SUBSTEP_INTERVAL_MS);

      telemetryTimer = setInterval(tickTelemetry, TELEMETRY_INTERVAL_MS);
      tickTelemetry();
    },

    stop() {
      if (!running) {
        return;
      }
      running = false;
      if (substepTimer !== null) {
        clearInterval(substepTimer);
        substepTimer = null;
      }
      if (telemetryTimer !== null) {
        clearInterval(telemetryTimer);
        telemetryTimer = null;
      }
      cancelRoutine(true);
      stopAllMotors(true);
    },

    isRunning() {
      return running;
    },

    setCallbacks({ onTelemetry: nextOnTelemetry, onEvent: nextOnEvent } = {}) {
      if (typeof nextOnTelemetry === 'function') {
        telemetryCallback = nextOnTelemetry;
      }
      if (typeof nextOnEvent === 'function') {
        eventCallback = nextOnEvent;
      }
    },

    getSimConfig() {
      return { ...simConfig };
    },

    setSimConfig(patch) {
      if (!patch || typeof patch !== 'object') {
        return;
      }
      const allowedScenarios = ['wave', 'manual', 'noise', 'clear'];
      if (patch.scenario && allowedScenarios.includes(patch.scenario)) {
        simConfig.scenario = patch.scenario;
      }
      if (patch.obstacleDistMm !== undefined) {
        simConfig.obstacleDistMm = clamp(Number(patch.obstacleDistMm), 0, 100);
      }
      if (patch.obstacleCol !== undefined) {
        simConfig.obstacleCol = clamp(Math.round(Number(patch.obstacleCol)), 0, 3);
      }
      if (patch.obstacleRow !== undefined) {
        simConfig.obstacleRow = clamp(Math.round(Number(patch.obstacleRow)), 0, 3);
      }
      if (patch.simulateEncoder !== undefined) {
        simConfig.simulateEncoder = Boolean(patch.simulateEncoder);
      }
      if (typeof patch.servoInvert === 'boolean') {
        simConfig.servoInvert = patch.servoInvert;
      }
      if (typeof patch.servoMirror === 'boolean') {
        simConfig.servoMirror = patch.servoMirror;
      }
    },

    applySystemConfig(cfg) {
      if (!cfg || typeof cfg !== 'object') {
        return;
      }
      if (cfg.motors && cfg.motors.default_speed !== undefined) {
        defaultSpeed = clamp(Math.round(cfg.motors.default_speed), 0, HW_CONSTANTS.MOTOR_PWM_MAX);
      }
      if (cfg.servo && (cfg.servo.mode === 'manual' || cfg.servo.mode === 'auto')) {
        servoMode = cfg.servo.mode;
      }
      if (cfg.servo && cfg.servo.angle_deg !== undefined) {
        manualTargetDeg1 = clamp(
          Number(cfg.servo.angle_deg),
          HW_CONSTANTS.SERVO_ABS_MIN_DEG,
          HW_CONSTANTS.SERVO_ABS_MAX_DEG
        );
      }
      if (cfg.servo && cfg.servo.angle_deg_2 !== undefined) {
        manualTargetDeg2 = clamp(
          Number(cfg.servo.angle_deg_2),
          HW_CONSTANTS.SERVO_ABS_MIN_DEG,
          HW_CONSTANTS.SERVO_ABS_MAX_DEG
        );
      }
      if (cfg.servo && typeof cfg.servo.invert === 'boolean') {
        simConfig.servoInvert = cfg.servo.invert;
      }
      if (cfg.servo && typeof cfg.servo.mirror === 'boolean') {
        simConfig.servoMirror = cfg.servo.mirror;
      }
      if (cfg.servo) {
        const clampCal = (v, fb) =>
          v !== undefined
            ? clamp(Number(v), HW_CONSTANTS.SERVO_ABS_MIN_DEG, HW_CONSTANTS.SERVO_ABS_MAX_DEG)
            : fb;
        calibState.s1_min_deg = clampCal(cfg.servo.s1_min_deg, calibState.s1_min_deg);
        calibState.s1_max_deg = clampCal(cfg.servo.s1_max_deg, calibState.s1_max_deg);
        calibState.s2_min_deg = clampCal(cfg.servo.s2_min_deg, calibState.s2_min_deg);
        calibState.s2_max_deg = clampCal(cfg.servo.s2_max_deg, calibState.s2_max_deg);
        if (typeof cfg.servo.calibrated === 'boolean') {
          calibState.calibrated = cfg.servo.calibrated;
        }
        if (!calibState.active) {
          calibState.draft_s1_max_deg = calibState.s1_max_deg;
          calibState.draft_s1_min_deg = calibState.s1_min_deg;
          calibState.draft_s2_max_deg = calibState.s2_max_deg;
          calibState.draft_s2_min_deg = calibState.s2_min_deg;
        }
      }
    },

    handleCommand(cmd) {
      if (!cmd || typeof cmd !== 'object') {
        return;
      }

      if (running) {
        stepSubPhysics(performance.now());
      }

      switch (cmd.type) {
        case 'estop':
          cancelRoutine(true);
          stopAllMotors(true);
          emitEvent('warn', 'MOTOR', '[Motor] PARADO (E-STOP) | A=0, B=0');
          break;

        case 'drive':
          // Comando manual durante rotina não interrompe sem abort, ou encerra se desejar;
          // respeita padrão do firmware ignorando drive manual enquanto rotina está rodando,
          // exceto stop explícito (0, 0) caso queira segurança extra.
          if (activeRoutine !== 'none') {
            if (cmd.motor_a === 0 && cmd.motor_b === 0) {
              cancelRoutine(false);
            }
            return;
          }
          applyMotorATarget(cmd.motor_a ?? 0);
          applyMotorBManual(cmd.motor_b ?? 0);
          break;

        case 'set_default_speed':
          defaultSpeed = clamp(Math.round(cmd.speed ?? HW_CONSTANTS.MOTOR_DEFAULT_SPEED), 0, 255);
          emitEvent('info', 'MOTOR', `[Motor] Velocidade padrao: ${defaultSpeed}`);
          break;

        case 'routine':
          if (cmd.name === 'abort') {
            cancelRoutine(false);
          } else if (cmd.name === 'test' || cmd.name === 'rodas') {
            startRoutine(cmd.name, cmd.speed);
          }
          break;

        case 'servo':
          if (typeof cmd.mirror === 'boolean') {
            simConfig.servoMirror = cmd.mirror;
          }
          if (cmd.mode === 'manual') {
            servoMode = 'manual';
            if (cmd.angle_deg !== undefined && Number.isFinite(Number(cmd.angle_deg))) {
              manualTargetDeg1 = clamp(
                Number(cmd.angle_deg),
                HW_CONSTANTS.SERVO_ABS_MIN_DEG,
                HW_CONSTANTS.SERVO_ABS_MAX_DEG
              );
            }
            if (cmd.angle_deg_2 !== undefined && Number.isFinite(Number(cmd.angle_deg_2))) {
              manualTargetDeg2 = clamp(
                Number(cmd.angle_deg_2),
                HW_CONSTANTS.SERVO_ABS_MIN_DEG,
                HW_CONSTANTS.SERVO_ABS_MAX_DEG
              );
            }
          } else if (cmd.mode === 'auto') {
            servoMode = 'auto';
          }
          break;

        case 'servo_calibration': {
          if (!calibState.enabled) break;
          if (cmd.action === 'start') {
            calibState.active = true;
            calibState.step = 's1_max';
            calibState.draft_s1_max_deg = currentDeg1;
            calibState.draft_s1_min_deg = calibState.s1_min_deg;
            calibState.draft_s2_max_deg = currentDeg2;
            calibState.draft_s2_min_deg = calibState.s2_min_deg;
            calibState.live_angle_deg = currentDeg1;
            emitEvent('info', 'SERVO', 'Calibracao guiada iniciada: ajuste Servo 1 na altura maxima.');
          } else if (cmd.action === 'set' && calibState.active) {
            const ang = clamp(
              Number(cmd.angle_deg ?? calibState.live_angle_deg),
              HW_CONSTANTS.SERVO_ABS_MIN_DEG,
              HW_CONSTANTS.SERVO_ABS_MAX_DEG
            );
            calibState.live_angle_deg = ang;
            if (calibState.step === 's1_max') calibState.draft_s1_max_deg = ang;
            else if (calibState.step === 's1_min') calibState.draft_s1_min_deg = ang;
            else if (calibState.step === 's2_max') calibState.draft_s2_max_deg = ang;
            else if (calibState.step === 's2_min') calibState.draft_s2_min_deg = ang;
          } else if (cmd.action === 'confirm' && calibState.active) {
            if (calibState.step === 's1_max') {
              calibState.draft_s1_max_deg = calibState.live_angle_deg;
              calibState.step = 's1_min';
              calibState.live_angle_deg = calibState.draft_s1_min_deg;
              emitEvent('info', 'SERVO', 'Etapa 1/4 salva; ajuste Servo 1 na altura minima.');
            } else if (calibState.step === 's1_min') {
              calibState.draft_s1_min_deg = calibState.live_angle_deg;
              calibState.step = 's2_max';
              calibState.live_angle_deg = calibState.draft_s2_max_deg;
              emitEvent('info', 'SERVO', 'Etapa 2/4 salva; ajuste Servo 2 na altura maxima.');
            } else if (calibState.step === 's2_max') {
              calibState.draft_s2_max_deg = calibState.live_angle_deg;
              calibState.step = 's2_min';
              calibState.live_angle_deg = calibState.draft_s2_min_deg;
              emitEvent('info', 'SERVO', 'Etapa 3/4 salva; ajuste Servo 2 na altura minima.');
            } else if (calibState.step === 's2_min') {
              calibState.draft_s2_min_deg = calibState.live_angle_deg;
              calibState.s1_max_deg = calibState.draft_s1_max_deg;
              calibState.s1_min_deg = calibState.draft_s1_min_deg;
              calibState.s2_max_deg = calibState.draft_s2_max_deg;
              calibState.s2_min_deg = calibState.draft_s2_min_deg;
              calibState.calibrated = true;
              calibState.active = false;
              calibState.step = 'idle';
              emitEvent(
                'info',
                'SERVO',
                `Calibracao concluida! S1=[${calibState.s1_min_deg.toFixed(1)}..${calibState.s1_max_deg.toFixed(1)}] S2=[${calibState.s2_min_deg.toFixed(1)}..${calibState.s2_max_deg.toFixed(1)}]`
              );
            }
          } else if (cmd.action === 'cancel') {
            calibState.active = false;
            calibState.step = 'idle';
            emitEvent('warn', 'SERVO', 'Calibracao guiada cancelada.');
          } else if (cmd.action === 'reset') {
            calibState.active = false;
            calibState.step = 'idle';
            calibState.s1_min_deg = HW_CONSTANTS.SERVO_1_MIN_DEG;
            calibState.s1_max_deg = HW_CONSTANTS.SERVO_1_MAX_DEG;
            calibState.s2_min_deg = HW_CONSTANTS.SERVO_2_MIN_DEG;
            calibState.s2_max_deg = HW_CONSTANTS.SERVO_2_MAX_DEG;
            calibState.draft_s1_max_deg = calibState.s1_max_deg;
            calibState.draft_s1_min_deg = calibState.s1_min_deg;
            calibState.draft_s2_max_deg = calibState.s2_max_deg;
            calibState.draft_s2_min_deg = calibState.s2_min_deg;
            calibState.calibrated = false;
            emitEvent('info', 'SERVO', 'Calibracao restaurada para o padrao.');
          }
          break;
        }

        case 'ping':
          break;

        default:
          break;
      }
    },
  };
}
