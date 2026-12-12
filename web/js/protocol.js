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
  TOF_MIN_DIST_MM: 0,
  TOF_MAX_DIST_MM: 220,
  TOF_DISPLAY_MAX_MM: 1200,
  TOF_MIN_ACTIVE_ZONES: 2,
  TOF_VALID_STATUSES: Object.freeze([5, 6, 9, 10]),
  TOF_MAX_ERRORS: 5,
  TOF_STALE_MS: 1500,

  SERVO_CHANNEL: 0,
  SERVO_CHANNEL_2: 1,
  SERVO_2_MIRROR: true,
  SERVO_FREQ_HZ: 50,
  SERVO_MIN_US: 600,
  SERVO_MAX_US: 2400,
  SERVO_ABS_MIN_DEG: 0,
  SERVO_ABS_MAX_DEG: 180,
  SERVO_MIN_ANGLE_DEG: 10,
  SERVO_MAX_ANGLE_DEG: 170,
  SERVO_SMOOTH_ALPHA: 0.85,
  INVERT_SERVO_DIRECTION: true,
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
 * - Exige ao menos TOF_MIN_ACTIVE_ZONES zonas válidas (rejeita pixel único ruidoso).
 * - Ordena cópia crescente e calcula a média das zonas 1..min(count,4)-1 para
 *   descartar o outlier mais próximo mantendo alta responsividade.
 */
export function robustMinDistance(validDistsMm) {
  if (!validDistsMm || validDistsMm.length < HW_CONSTANTS.TOF_MIN_ACTIVE_ZONES) {
    return HW_CONSTANTS.TOF_MAX_DIST_MM;
  }

  const sorted = [...validDistsMm].sort((a, b) => a - b);
  const count = sorted.length;
  if (count === 1) {
    return sorted[0];
  }

  const end = Math.min(count, 4);
  let sum = 0;
  for (let i = 1; i < end; i++) {
    sum += sorted[i];
  }
  return sum / (end - 1);
}

/**
 * Mapeia distância filtrada (0..220 mm) para ângulo útil do servo (10..170 deg),
 * respeitando INVERT_SERVO_DIRECTION.
 */
export function distanceToTargetAngle(distMm) {
  const spanDist = HW_CONSTANTS.TOF_MAX_DIST_MM - HW_CONSTANTS.TOF_MIN_DIST_MM;
  let t = clamp((HW_CONSTANTS.TOF_MAX_DIST_MM - Number(distMm)) / spanDist, 0, 1);
  if (HW_CONSTANTS.INVERT_SERVO_DIRECTION) {
    t = 1 - t;
  }
  return (
    HW_CONSTANTS.SERVO_MIN_ANGLE_DEG +
    t * (HW_CONSTANTS.SERVO_MAX_ANGLE_DEG - HW_CONSTANTS.SERVO_MIN_ANGLE_DEG)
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

export function buildServoCmd(mode, angleDeg = HW_CONSTANTS.SERVO_MAX_ANGLE_DEG, mirror) {
  const cmd = {
    type: 'servo',
    mode,
    angle_deg: clamp(
      Number(angleDeg),
      HW_CONSTANTS.SERVO_ABS_MIN_DEG,
      HW_CONSTANTS.SERVO_ABS_MAX_DEG
    ),
  };
  if (typeof mirror === 'boolean') {
    cmd.mirror = mirror;
  }
  return cmd;
}

export function buildPingCmd(clientTs = Date.now()) {
  return {
    type: 'ping',
    client_ts: clientTs,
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

    default:
      return null;
  }
}
