/**
 * Camada de abstração de transporte da interface web FirmezaTotal.
 * Suporta Simulador Local (15 Hz), WebSocket (/ws) e WebSerial (115200 bps).
 */

import { triggerHttpEstopFallback } from './api.js';
import {
  HW_CONSTANTS,
  angleToPulseUs,
  buildDriveCmd,
  buildEstopCmd,
  buildPingCmd,
  clamp,
  cmdToSerialLine,
  computeServo2Angle,
  pulseUsToTicks,
} from './protocol.js';

const DRIVE_THROTTLE_MS = 40;
const WS_PING_INTERVAL_MS = 1000;

export function createTransport({ store, simulator }) {
  let activeMode = store.getState().connection.mode || 'simulator';
  let cmdSeq = 0;

  // Controle de envio de drive (deduplicação + throttle + deadman)
  let lastSentDrive = { a: 0, b: 0 };
  let lastLoggedDrive = { a: 0, b: 0 };
  let lastDriveSentAt = 0;
  let trailingDriveTimer = null;
  let pendingTrailingDrive = null;

  // Estado WebSocket
  let ws = null;
  let wsPingTimer = null;
  let wsDeadmanTimer = null;
  let wsHadError = false;

  // Estado WebSerial
  let serialPort = null;
  let serialReader = null;
  let serialWriter = null;
  let serialReadableClosed = null;
  let serialWritableClosed = null;
  let serialStopRequested = false;

  // Conecta eventos do simulador ao store apenas quando o modo ativo for 'simulator'.
  if (simulator && typeof simulator.setCallbacks === 'function') {
    simulator.setCallbacks({
      onTelemetry: (frame) => {
        if (activeMode === 'simulator') {
          store.applyTelemetry(frame);
        }
      },
      onEvent: (level, source, message) => {
        if (activeMode === 'simulator') {
          store.addLog(level, source, message);
        }
      },
    });
  }

  function clearDriveTimers() {
    if (trailingDriveTimer !== null) {
      clearTimeout(trailingDriveTimer);
      trailingDriveTimer = null;
    }
    pendingTrailingDrive = null;
  }

  function clearWsTimers() {
    if (wsPingTimer !== null) {
      clearInterval(wsPingTimer);
      wsPingTimer = null;
    }
    if (wsDeadmanTimer !== null) {
      clearInterval(wsDeadmanTimer);
      wsDeadmanTimer = null;
    }
  }

  function resetDriveTracking() {
    clearDriveTimers();
    lastSentDrive = { a: 0, b: 0 };
    lastLoggedDrive = { a: 0, b: 0 };
    lastDriveSentAt = 0;
  }

  function isConnected() {
    return store.getState().connection.status === 'connected';
  }

  function logCommand(cmd) {
    if (!cmd || cmd.type === 'ping') {
      return;
    }
    if (cmd.type === 'drive') {
      if (cmd.motor_a === lastLoggedDrive.a && cmd.motor_b === lastLoggedDrive.b) {
        return;
      }
      lastLoggedDrive = { a: cmd.motor_a, b: cmd.motor_b };
      store.addLog('cmd', 'CMD', `drive A=${cmd.motor_a} B=${cmd.motor_b}`);
      return;
    }
    if (cmd.type === 'set_default_speed') {
      store.addLog('cmd', 'CMD', `set_default_speed=${cmd.speed}`);
      return;
    }
    if (cmd.type === 'routine') {
      store.addLog('cmd', 'CMD', `routine=${cmd.name} speed=${cmd.speed ?? 0}`);
      return;
    }
    if (cmd.type === 'servo') {
      const mirrorText = typeof cmd.mirror === 'boolean' ? ` mirror=${cmd.mirror}` : '';
      store.addLog('cmd', 'CMD', `servo mode=${cmd.mode} angle=${cmd.angle_deg}${mirrorText}`);
      return;
    }
    store.addLog('cmd', 'CMD', cmd.type);
  }

  function dispatchRaw(cmd) {
    if (activeMode === 'simulator') {
      if (!simulator || !simulator.isRunning()) {
        return false;
      }
      simulator.handleCommand(cmd);
      return true;
    }

    if (activeMode === 'websocket') {
      if (!ws || ws.readyState !== WebSocket.OPEN) {
        return false;
      }
      ws.send(JSON.stringify(cmd));
      return true;
    }

    if (activeMode === 'webserial') {
      if (!serialWriter) {
        return false;
      }
      const line = cmdToSerialLine(cmd);
      if (line === null) {
        store.addLog(
          'warn',
          'SERIAL',
          `Comando '${cmd.type}' não possui equivalente no firmware Serial atual.`
        );
        return false;
      }
      serialWriter.write(line).catch((err) => {
        store.addLog('error', 'SERIAL', `Falha ao enviar serial: ${err?.message || err}`);
      });
      return true;
    }

    return false;
  }

  function sendCommand(cmd) {
    if (!cmd || typeof cmd !== 'object') {
      return false;
    }
    if (!isConnected()) {
      if (cmd.type !== 'ping') {
        store.addLog('warn', 'TRANSPORT', `Comando '${cmd.type}' ignorado: desconectado.`);
      }
      return false;
    }

    const ok = dispatchRaw(cmd);
    if (ok) {
      logCommand(cmd);
    }
    return ok;
  }

  function handleWsMessage(rawData) {
    let msg;
    try {
      msg = JSON.parse(rawData);
    } catch {
      store.addLog('warn', 'WS', `Payload JSON inválido: ${String(rawData).slice(0, 120)}`);
      return;
    }

    if (!msg || typeof msg !== 'object') {
      return;
    }

    switch (msg.type) {
      case 'telemetry':
        store.applyTelemetry(msg);
        break;

      case 'event':
        store.addLog(msg.level || 'info', msg.source || 'ESP32', msg.message || '');
        break;

      case 'pong': {
        const clientTs = Number(msg.client_ts);
        if (Number.isFinite(clientTs) && clientTs > 0) {
          const rtt = Math.max(0, Date.now() - clientTs);
          store.setConnectionState({ latencyMs: rtt });
        }
        break;
      }

      case 'ack':
        if (msg.ok === false) {
          store.addLog('warn', 'ACK', msg.message || `Comando rejeitado: ${msg.cmd || '?'}`);
        } else if (msg.message) {
          store.addLog('info', 'ACK', msg.message);
        }
        break;

      default:
        break;
    }
  }

  function parseSerialLine(line) {
    const lower = line.toLowerCase();
    let level = 'info';
    if (lower.includes('falhou') || lower.includes('erro') || lower.includes('brownout')) {
      level = 'error';
    } else if (
      lower.includes('aviso') ||
      lower.includes('abortado') ||
      lower.includes('protecao') ||
      lower.includes('proteção')
    ) {
      level = 'warn';
    }
    store.addLog(level, 'ESP32', line);

    const prev = store.getState().telemetry;

    // Ex: "[Motor] FRENTE | A=+100, B=+0" ou "[Motor] Status: A=+100, B=-255 | Vel padrao=100"
    const motorMatch = line.match(/\bA=([+-]?\d+)\s*,\s*B=([+-]?\d+)/i);
    if (motorMatch) {
      const speedA = clamp(parseInt(motorMatch[1], 10), -255, 255);
      const speedB = clamp(parseInt(motorMatch[2], 10), -255, 255);
      const defMatch = line.match(/Vel\s+padrao=(\d+)/i);
      const defaultSpeed = defMatch
        ? clamp(parseInt(defMatch[1], 10), 0, 255)
        : prev.motors.default_speed;

      store.applyTelemetry({
        ts: Date.now(),
        motors: {
          ...prev.motors,
          speed_a: speedA,
          speed_b: speedB,
          default_speed: defaultSpeed,
        },
      });
    }

    // Ex: "Dist: 110 mm (zonas: 4/16) | Angulo: 90.0 deg | Vel: OFF"
    const distMatch = line.match(
      /Dist:\s*([\d.]+)\s*mm\s*\(zonas:\s*(\d+)\/\d+\)\s*\|\s*Angulo:\s*([\d.]+)\s*deg/i
    );
    if (distMatch) {
      const minDist = Number(distMatch[1]);
      const validZones = parseInt(distMatch[2], 10);
      const angleDeg = Number(distMatch[3]);
      const pulseUs = angleToPulseUs(angleDeg);
      const mirror = prev.servo?.mirror !== false;
      const angleDeg2 = computeServo2Angle(angleDeg, mirror);
      const pulseUs2 = angleToPulseUs(angleDeg2);
      store.applyTelemetry({
        ts: Date.now(),
        tof: {
          ...prev.tof,
          min_dist_mm: Number.isFinite(minDist) ? minDist : prev.tof.min_dist_mm,
          valid_zones: Number.isFinite(validZones) ? validZones : prev.tof.valid_zones,
        },
        servo: {
          ...prev.servo,
          raw_target_deg: Number.isFinite(angleDeg) ? angleDeg : prev.servo.raw_target_deg,
          current_deg: Number.isFinite(angleDeg) ? angleDeg : prev.servo.current_deg,
          pulse_us: pulseUs,
          ticks: pulseUsToTicks(pulseUs),
          current_deg_2: Number.isFinite(angleDeg2) ? angleDeg2 : prev.servo.current_deg_2,
          pulse_us_2: pulseUs2,
          ticks_2: pulseUsToTicks(pulseUs2),
        },
      });
    }

    // Ex: "Target: 90.0 deg | Speed: 4.5 km/h | Lockout: 480 ms"
    const targetMatch = line.match(
      /Target:\s*([\d.]+)\s*deg\s*\|\s*Speed:\s*([\d.]+|OFF)(?:\s*km\/h)?\s*\|\s*(?:Lockout|Delay):\s*(\d+)\s*ms/i
    );
    if (targetMatch) {
      const angleDeg = Number(targetMatch[1]);
      const speedRaw = targetMatch[2];
      const lockoutMs = parseInt(targetMatch[3], 10);
      const speedCalcEnabled = speedRaw.toUpperCase() !== 'OFF';
      const speedKmh = speedCalcEnabled ? Number(speedRaw) : 0;
      const pulseUs = angleToPulseUs(angleDeg);
      const mirror = prev.servo?.mirror !== false;
      const angleDeg2 = computeServo2Angle(angleDeg, mirror);
      const pulseUs2 = angleToPulseUs(angleDeg2);

      store.applyTelemetry({
        ts: Date.now(),
        servo: {
          ...prev.servo,
          current_deg: Number.isFinite(angleDeg) ? angleDeg : prev.servo.current_deg,
          pulse_us: pulseUs,
          ticks: pulseUsToTicks(pulseUs),
          current_deg_2: Number.isFinite(angleDeg2) ? angleDeg2 : prev.servo.current_deg_2,
          pulse_us_2: pulseUs2,
          ticks_2: pulseUsToTicks(pulseUs2),
          lockout_ms: Number.isFinite(lockoutMs) ? lockoutMs : prev.servo.lockout_ms,
        },
        vehicle: {
          ...prev.vehicle,
          speed_calc_enabled: speedCalcEnabled,
          speed_kmh: Number.isFinite(speedKmh) ? speedKmh : 0,
        },
      });
    }
  }

  async function startSerialReadLoop() {
    let buffer = '';
    try {
      while (!serialStopRequested && serialReader) {
        const { value, done } = await serialReader.read();
        if (done) {
          break;
        }
        if (value) {
          buffer += value;
          const lines = buffer.split(/\r?\n/);
          buffer = lines.pop() ?? '';
          for (const rawLine of lines) {
            const trimmed = rawLine.trim();
            if (trimmed.length > 0) {
              parseSerialLine(trimmed);
            }
          }
        }
      }
    } catch (err) {
      if (!serialStopRequested) {
        store.addLog('error', 'SERIAL', `Leitura serial encerrada: ${err?.message || err}`);
        store.setConnectionState({ status: 'error' });
      }
    }
  }

  async function cleanupCurrentTransport() {
    resetDriveTracking();
    clearWsTimers();

    if (simulator && simulator.isRunning()) {
      simulator.stop();
    }

    if (ws) {
      const currentWs = ws;
      ws = null;
      currentWs.onopen = null;
      currentWs.onmessage = null;
      currentWs.onerror = null;
      currentWs.onclose = null;
      if (
        currentWs.readyState === WebSocket.OPEN ||
        currentWs.readyState === WebSocket.CONNECTING
      ) {
        currentWs.close(1000, 'Client disconnect');
      }
    }

    if (serialPort || serialReader || serialWriter) {
      serialStopRequested = true;
      try {
        if (serialReader) {
          await serialReader.cancel().catch(() => {});
          serialReader.releaseLock();
          serialReader = null;
        }
      } catch {
        serialReader = null;
      }

      if (serialReadableClosed) {
        await serialReadableClosed.catch(() => {});
        serialReadableClosed = null;
      }

      try {
        if (serialWriter) {
          await serialWriter.close().catch(() => {});
          serialWriter.releaseLock();
          serialWriter = null;
        }
      } catch {
        serialWriter = null;
      }

      if (serialWritableClosed) {
        await serialWritableClosed.catch(() => {});
        serialWritableClosed = null;
      }

      try {
        if (serialPort) {
          await serialPort.close().catch(() => {});
          serialPort = null;
        }
      } catch {
        serialPort = null;
      }
      serialStopRequested = false;
    }
  }

  return {
    async connect(mode, options = {}) {
      const prevStatus = store.getState().connection.status;
      await cleanupCurrentTransport();

      activeMode = mode || 'simulator';

      if (activeMode === 'simulator') {
        if (!simulator) {
          store.setConnectionState({ mode: 'simulator', status: 'error' });
          store.addLog('error', 'TRANSPORT', 'Instância do simulador indisponível.');
          return false;
        }
        simulator.start();
        store.setConnectionState({
          mode: 'simulator',
          status: 'connected',
          latencyMs: 1,
        });
        store.addLog('info', 'TRANSPORT', 'Conectado ao Simulador Local (15 Hz).');
        return true;
      }

      if (activeMode === 'websocket') {
        const url = options.url || store.getState().connection.url || HW_CONSTANTS.WS_DEFAULT_URL;
        wsHadError = false;
        store.setConnectionState({
          mode: 'websocket',
          status: 'connecting',
          url,
          latencyMs: 0,
        });
        store.addLog('info', 'WS', `Conectando a ${url}...`);

        const socket = new WebSocket(url);
        ws = socket;

        socket.onopen = () => {
          if (ws !== socket) return;
          store.setConnectionState({ status: 'connected' });
          store.addLog('info', 'WS', `Conectado via WebSocket (${url}).`);

          // Medição periódica de RTT via ping/pong.
          wsPingTimer = setInterval(() => {
            if (ws === socket && socket.readyState === WebSocket.OPEN) {
              socket.send(JSON.stringify(buildPingCmd(Date.now())));
            }
          }, WS_PING_INTERVAL_MS);

          // Deadman keepalive: mantém movimento ativo no firmware enquanto houver comando != 0.
          wsDeadmanTimer = setInterval(() => {
            if (
              ws === socket &&
              socket.readyState === WebSocket.OPEN &&
              (lastSentDrive.a !== 0 || lastSentDrive.b !== 0)
            ) {
              socket.send(
                JSON.stringify(buildDriveCmd(lastSentDrive.a, lastSentDrive.b, ++cmdSeq))
              );
            }
          }, HW_CONSTANTS.DEADMAN_INTERVAL_MS);
        };

        socket.onmessage = (event) => {
          if (ws !== socket) return;
          handleWsMessage(event.data);
        };

        socket.onerror = () => {
          if (ws !== socket) return;
          wsHadError = true;
          store.setConnectionState({ status: 'error' });
          store.addLog('error', 'WS', `Falha de comunicação WebSocket com ${url}.`);
        };

        socket.onclose = (event) => {
          if (ws !== socket) return;
          clearWsTimers();
          ws = null;
          resetDriveTracking();
          store.setConnectionState({
            status: wsHadError ? 'error' : 'disconnected',
          });
          store.addLog(
            wsHadError ? 'warn' : 'info',
            'WS',
            `WebSocket encerrado (code=${event.code}${event.reason ? `, ${event.reason}` : ''}).`
          );
        };

        return true;
      }

      if (activeMode === 'webserial') {
        if (typeof navigator === 'undefined' || !('serial' in navigator)) {
          store.setConnectionState({ mode: 'webserial', status: 'error', latencyMs: 0 });
          store.addLog(
            'error',
            'SERIAL',
            'WebSerial requer Chrome/Edge via HTTPS ou localhost.'
          );
          return false;
        }

        store.setConnectionState({
          mode: 'webserial',
          status: 'connecting',
          latencyMs: 0,
        });

        try {
          serialPort = await navigator.serial.requestPort();
          await serialPort.open({ baudRate: options.baudRate || HW_CONSTANTS.SERIAL_BAUD });

          serialStopRequested = false;

          const textDecoder = new TextDecoderStream();
          serialReadableClosed = serialPort.readable.pipeTo(textDecoder.writable);
          serialReader = textDecoder.readable.getReader();

          const textEncoder = new TextEncoderStream();
          serialWritableClosed = textEncoder.readable.pipeTo(serialPort.writable);
          serialWriter = textEncoder.writable.getWriter();

          store.setConnectionState({ status: 'connected' });
          store.addLog(
            'info',
            'SERIAL',
            `Porta serial conectada (${options.baudRate || HW_CONSTANTS.SERIAL_BAUD} bps).`
          );

          startSerialReadLoop();
          return true;
        } catch (err) {
          await cleanupCurrentTransport();
          const isCancelled = err?.name === 'NotFoundError' || err?.name === 'AbortError';
          store.setConnectionState({ status: isCancelled ? 'disconnected' : 'error' });
          store.addLog(
            isCancelled ? 'info' : 'error',
            'SERIAL',
            isCancelled
              ? 'Seleção de porta serial cancelada pelo usuário.'
              : `Erro ao abrir porta serial: ${err?.message || err}`
          );
          return false;
        }
      }

      if (prevStatus === 'connected') {
        store.setConnectionState({ status: 'disconnected' });
      }
      store.addLog('error', 'TRANSPORT', `Modo de transporte desconhecido: ${activeMode}`);
      return false;
    },

    async disconnect() {
      const wasActive =
        store.getState().connection.status === 'connected' ||
        store.getState().connection.status === 'connecting';

      await cleanupCurrentTransport();
      store.setConnectionState({ status: 'disconnected' });

      if (wasActive) {
        store.addLog('info', 'TRANSPORT', `Desconectado (${activeMode}).`);
      }
    },

    sendCommand,

    sendDrive(motorA, motorB) {
      const a = clamp(Math.round(motorA), -HW_CONSTANTS.MOTOR_PWM_MAX, HW_CONSTANTS.MOTOR_PWM_MAX);
      const b = clamp(Math.round(motorB), -HW_CONSTANTS.MOTOR_PWM_MAX, HW_CONSTANTS.MOTOR_PWM_MAX);

      // Stop imediato (0, 0) nunca é bloqueado por throttle ou deduplicação.
      if (a === 0 && b === 0) {
        clearDriveTimers();
        lastSentDrive = { a: 0, b: 0 };
        lastDriveSentAt = Date.now();
        return sendCommand(buildDriveCmd(0, 0, ++cmdSeq));
      }

      if (a === lastSentDrive.a && b === lastSentDrive.b && pendingTrailingDrive === null) {
        return false;
      }

      const now = Date.now();
      const elapsed = now - lastDriveSentAt;

      if (elapsed >= DRIVE_THROTTLE_MS) {
        clearDriveTimers();
        lastSentDrive = { a, b };
        lastDriveSentAt = now;
        return sendCommand(buildDriveCmd(a, b, ++cmdSeq));
      }

      // Agenda envio pendente ao fim da janela de 40 ms para não perder a última direção.
      pendingTrailingDrive = { a, b };
      if (trailingDriveTimer === null) {
        trailingDriveTimer = setTimeout(() => {
          trailingDriveTimer = null;
          const next = pendingTrailingDrive;
          pendingTrailingDrive = null;
          if (!next) return;
          if (next.a === lastSentDrive.a && next.b === lastSentDrive.b) return;
          lastSentDrive = { a: next.a, b: next.b };
          lastDriveSentAt = Date.now();
          sendCommand(buildDriveCmd(next.a, next.b, ++cmdSeq));
        }, DRIVE_THROTTLE_MS - elapsed);
      }

      return true;
    },

    triggerEstop() {
      resetDriveTracking();
      const sent = sendCommand(buildEstopCmd());
      if (activeMode === 'websocket') {
        triggerHttpEstopFallback({
          mode: activeMode,
          wsUrl: store.getState().connection.url,
        });
      }
      store.addLog('warn', 'SAFETY', 'PARADA DE EMERGÊNCIA acionada');
      return sent;
    },

    getMode() {
      return activeMode;
    },

    isConnected() {
      return isConnected();
    },
  };
}
