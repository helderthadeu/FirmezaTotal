/**
 * Protocolo de comunicação, constantes de hardware e funções matemáticas
 * compartilhadas entre o firmware ESP32 (src/main.cpp) e a interface web.
 */

export const HW_CONSTANTS = Object.freeze({
  I2C_TOF_ADDR: '0x29',
  I2C_PCA_ADDR: '0x40',
  TOF_GRID_SIZE: 4,
  TOF_ZONE_COUNT: 16,
  TOF_HZ: 15,
  TOF_GROUND_REF_MM: 25,
  TOF_MIN_DIST_MM: 0,
  TOF_MAX_DIST_MM: 50,
  TOF_DISPLAY_MAX_MM: 1200,
  TOF_MIN_ACTIVE_ZONES: 2,
  TOF_VALID_STATUSES: Object.freeze([5, 6, 9, 10]),
  TOF_MAX_ERRORS: 5,
  TOF_STALE_MS: 1500,

  SERVO_CHANNEL: 0,
  SERVO_CHANNEL_2: 1,
  SERVO_2_MIRROR: true,
  SERVO_1_MIN_DEG: 180,
  SERVO_1_MAX_DEG: 70,
  SERVO_2_MIN_DEG: 90,
  SERVO_2_MAX_DEG: 130,
  SERVO_FREQ_HZ: 50,
  SERVO_MIN_US: 600,
  SERVO_MAX_US: 2400,
  SERVO_ABS_MIN_DEG: 0,
  SERVO_ABS_MAX_DEG: 180,
  SERVO_MIN_ANGLE_DEG: 10,
  SERVO_MAX_ANGLE_DEG: 170,
  SERVO_SMOOTH_ALPHA: 0.85,
  INVERT_SERVO_DIRECTION: false,
  SERVO_FIXED_DELAY_MS: 20,

  MOTOR_PWM_MAX: 255,
  MOTOR_DEFAULT_SPEED: 100,
  MOTOR_A_KICK_SPEED: 180,
  MOTOR_A_KICK_MS: 80,
  MOTOR_STEERING_SPEED: 255,
  MOTOR_STEER_MAX_HOLD_MS: 3000,

  WS_DEFAULT_URL: 'ws://192.168.4.1/ws',
  DEADMAN_INTERVAL_MS: 200,
  DEADMAN_TIMEOUT_MS: 500,
  SERIAL_BAUD: 115200,
});

/**
 * Limita um número ao intervalo fechado [min, max].
 * Valores não finitos retornam `min` para evitar propagação de NaN na malha de controle.
 */
export function clamp(val, min, max) {
  const num = Number(val);
  if (!Number.isFinite(num)) return min;
  if (num < min) return min;
  if (num > max) return max;
  return num;
}

/**
 * Verifica se o target_status do VL53L5CX representa uma medição confiável.
 */
export function isValidToFStatus(status) {
  return HW_CONSTANTS.TOF_VALID_STATUSES.includes(status);
}

/**
 * Calcula o ângulo do Servo 2 a partir do Servo 1 (espelhado 180° - angle ou sincronizado).
 */
export function computeServo2Angle(angleDeg, mirror = HW_CONSTANTS.SERVO_2_MIRROR) {
  const clamped = clamp(
    Number(angleDeg),
    HW_CONSTANTS.SERVO_ABS_MIN_DEG,
    HW_CONSTANTS.SERVO_ABS_MAX_DEG
  );
  return mirror ? HW_CONSTANTS.SERVO_ABS_MAX_DEG - clamped : clamped;
}

/**
 * Converte ângulo absoluto (0..180 deg) em largura de pulso (us) do PCA9685.
 */
export function angleToPulseUs(angleDeg) {
  const clamped = clamp(
    angleDeg,
    HW_CONSTANTS.SERVO_ABS_MIN_DEG,
    HW_CONSTANTS.SERVO_ABS_MAX_DEG
  );
  return Math.round(
    HW_CONSTANTS.SERVO_MIN_US +
      (clamped / HW_CONSTANTS.SERVO_ABS_MAX_DEG) *
        (HW_CONSTANTS.SERVO_MAX_US - HW_CONSTANTS.SERVO_MIN_US)
  );
}

/**
 * Converte largura de pulso (us) para ticks de 12 bits (4096) em período de 20 ms (50 Hz).
 */
export function pulseUsToTicks(pulseUs) {
  const periodUs = 1000000 / HW_CONSTANTS.SERVO_FREQ_HZ;
  return Math.round((Number(pulseUs) * 4096) / periodUs);
}

/**
 * Calcula o intervalo de lockout/delay entre atualizações do servo em função da velocidade.
 */
export function computeLockoutMs(speedKmh, speedCalcEnabled) {
  if (speedCalcEnabled) {
    return clamp(Math.round(500 - 4.5 * Number(speedKmh || 0)), 20, 500);
  }
  return HW_CONSTANTS.SERVO_FIXED_DELAY_MS;
}

/**
 * Replica exatamente MatrixToFSensor::robustMinDistance de src/main.cpp:
 * - Espera os 16 pontos (com pontos ausentes substituídos por TOF_MAX_DIST_MM).
 * - Ordena cópia crescente e calcula a média aparada das zonas centrais (2..13 em 16),
 *   descartando 2 outliers baixos e 2 altos.
 */
export function robustMinDistance(zoneDistsMm) {
  if (!zoneDistsMm || zoneDistsMm.length === 0) {
    return HW_CONSTANTS.TOF_MAX_DIST_MM;
  }

  const sorted = [...zoneDistsMm].sort((a, b) => a - b);
  const count = sorted.length;
  if (count >= 6) {
    let sum = 0;
    const end = count - 2;
    for (let i = 2; i < end; i++) {
      sum += sorted[i];
    }
    return sum / (end - 2);
  }

  if (count === 1) {
    return sorted[0];
  }

  let sum = 0;
  for (let i = 1; i < count; i++) {
    sum += sorted[i];
  }
  return sum / (count - 1);
}

/**
 * Mapeia distância filtrada (0..50 mm) para altura normalizada 0..1 (0 = altura mínima / perto, 1 = altura máxima / longe).
 */
export function distanceToNormalizedHeight(distMm, invert = HW_CONSTANTS.INVERT_SERVO_DIRECTION) {
  const spanDist = HW_CONSTANTS.TOF_MAX_DIST_MM - HW_CONSTANTS.TOF_MIN_DIST_MM;
  let h = clamp((Number(distMm) - HW_CONSTANTS.TOF_MIN_DIST_MM) / spanDist, 0, 1);
  if (invert) {
    h = 1 - h;
  }
  return h;
}

/**
 * Interpola o ângulo independente de um servo entre seus pontos calibrados de altura mínima e máxima.
 */
export function computeCalibratedServoAngle(normHeight, minDeg, maxDeg) {
  const h = clamp(Number(normHeight), 0, 1);
  const aMin = clamp(Number(minDeg), HW_CONSTANTS.SERVO_ABS_MIN_DEG, HW_CONSTANTS.SERVO_ABS_MAX_DEG);
  const aMax = clamp(Number(maxDeg), HW_CONSTANTS.SERVO_ABS_MIN_DEG, HW_CONSTANTS.SERVO_ABS_MAX_DEG);
  return clamp(aMin + h * (aMax - aMin), HW_CONSTANTS.SERVO_ABS_MIN_DEG, HW_CONSTANTS.SERVO_ABS_MAX_DEG);
}

/**
 * Mapeia distância filtrada (0..220 mm) para ângulo útil do servo (10..170 deg),
 * respeitando INVERT_SERVO_DIRECTION.
 */
export function distanceToTargetAngle(distMm) {
  const h = distanceToNormalizedHeight(distMm, HW_CONSTANTS.INVERT_SERVO_DIRECTION);
  return (
    HW_CONSTANTS.SERVO_MIN_ANGLE_DEG +
    h * (HW_CONSTANTS.SERVO_MAX_ANGLE_DEG - HW_CONSTANTS.SERVO_MIN_ANGLE_DEG)
  );
}

export function buildDriveCmd(motorA, motorB, seq = 0) {
  return {
    type: 'drive',
    motor_a: clamp(Math.round(motorA), -HW_CONSTANTS.MOTOR_PWM_MAX, HW_CONSTANTS.MOTOR_PWM_MAX),
    motor_b: clamp(Math.round(motorB), -HW_CONSTANTS.MOTOR_PWM_MAX, HW_CONSTANTS.MOTOR_PWM_MAX),
    seq,
  };
}

export function buildEstopCmd() {
  return { type: 'estop' };
}

export function buildDefaultSpeedCmd(speed) {
  return {
    type: 'set_default_speed',
    speed: clamp(Math.round(speed), 0, HW_CONSTANTS.MOTOR_PWM_MAX),
  };
}

export function buildRoutineCmd(name, speed = HW_CONSTANTS.MOTOR_DEFAULT_SPEED) {
  return {
    type: 'routine',
    name,
    speed: clamp(Math.round(speed), 0, HW_CONSTANTS.MOTOR_PWM_MAX),
  };
}

export function buildServoCmd(mode, angleDeg = HW_CONSTANTS.SERVO_MAX_ANGLE_DEG, mirror, angleDeg2) {
  const cmd = {
    type: 'servo',
    mode,
  };
  if (angleDeg !== undefined && angleDeg !== null && Number.isFinite(Number(angleDeg))) {
    cmd.angle_deg = clamp(
      Number(angleDeg),
      HW_CONSTANTS.SERVO_ABS_MIN_DEG,
      HW_CONSTANTS.SERVO_ABS_MAX_DEG
    );
  }
  if (angleDeg2 !== undefined && angleDeg2 !== null && Number.isFinite(Number(angleDeg2))) {
    cmd.angle_deg_2 = clamp(
      Number(angleDeg2),
      HW_CONSTANTS.SERVO_ABS_MIN_DEG,
      HW_CONSTANTS.SERVO_ABS_MAX_DEG
    );
  }
  if (typeof mirror === 'boolean') {
    cmd.mirror = mirror;
  }
  return cmd;
}

export function buildServoCalibCmd(action, angleDeg) {
  const cmd = {
    type: 'servo_calibration',
    action,
  };
  if (angleDeg !== undefined && angleDeg !== null && Number.isFinite(Number(angleDeg))) {
    cmd.angle_deg = clamp(
      Number(angleDeg),
      HW_CONSTANTS.SERVO_ABS_MIN_DEG,
      HW_CONSTANTS.SERVO_ABS_MAX_DEG
    );
  }
  return cmd;
}

export function buildPingCmd(clientTs = Date.now()) {
  return {
    type: 'ping',
    client_ts: clientTs,
  };
}

export function buildSerialStreamCmd(enabled = true) {
  return {
    type: 'serial_stream',
    enabled: Boolean(enabled),
  };
}

/**
 * Traduz um objeto de comando canônico para linha ASCII compatível com
 * handleMotorCommand() em src/main.cpp. Retorna null se não houver equivalente Serial.
 */
export function cmdToSerialLine(cmdObj) {
  if (!cmdObj || typeof cmdObj.type !== 'string') {
    return null;
  }

  switch (cmdObj.type) {
    case 'estop':
      return 'x\n';

    case 'drive': {
      const a = clamp(Math.round(cmdObj.motor_a), -255, 255);
      const b = clamp(Math.round(cmdObj.motor_b), -255, 255);
      if (a === 0 && b === 0) {
        return 'x\n';
      }
      return `m ${a} ${b}\n`;
    }

    case 'set_default_speed': {
      const speed = clamp(Math.round(cmdObj.speed), 0, 255);
      return `v ${speed}\n`;
    }

    case 'routine': {
      if (cmdObj.name === 'test') {
        const speed = clamp(Math.round(cmdObj.speed ?? HW_CONSTANTS.MOTOR_DEFAULT_SPEED), 0, 255);
        return `t ${speed}\n`;
      }
      if (cmdObj.name === 'rodas') {
        const speed = clamp(Math.round(cmdObj.speed ?? HW_CONSTANTS.MOTOR_STEERING_SPEED), 0, 255);
        return `tr ${speed}\n`;
      }
      if (cmdObj.name === 'abort') {
        return 'x\n';
      }
      return null;
    }

    case 'servo_calibration': {
      switch (cmdObj.action) {
        case 'start':
          return 'cal start\n';
        case 'set':
          if (cmdObj.angle_deg !== undefined && Number.isFinite(Number(cmdObj.angle_deg))) {
            return `cal ${Number(cmdObj.angle_deg).toFixed(1)}\n`;
          }
          return null;
        case 'confirm':
          return 'cal ok\n';
        case 'cancel':
          return 'cal cancel\n';
        case 'reset':
          return 'cal reset\n';
        default:
          return null;
      }
    }

    default:
      return null;
  }
}
