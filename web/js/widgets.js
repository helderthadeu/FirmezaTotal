const VALID_TOF_STATUSES = new Set([5, 6, 9, 10]);
const TOF_GROUND_REF_MM = 25;
const TOF_ACTIVE_MAX_MM = 50;
const CHART_DIST_MAX_MM = 60;
const CHART_MAX_POINTS = 120;
const STEER_DEFAULT_MAX_HOLD_MS = 3000;

function clamp(val, min, max) {
  return Math.max(min, Math.min(max, val));
}

function isFiniteNum(v) {
  return typeof v === 'number' && Number.isFinite(v);
}

function formatUptime(msOrSec, isSeconds = false) {
  const totalSec = Math.max(0, Math.floor(isSeconds ? msOrSec : msOrSec / 1000));
  const h = String(Math.floor(totalSec / 3600)).padStart(2, '0');
  const m = String(Math.floor((totalSec % 3600) / 60)).padStart(2, '0');
  const s = String(totalSec % 60).padStart(2, '0');
  return `${h}:${m}:${s}`;
}

function formatLogTime(entry) {
  const raw = entry?.ts ?? entry?.timestamp ?? entry?.time;
  if (typeof raw === 'string' && raw.trim().length > 0) {
    return raw.trim();
  }
  if (isFiniteNum(raw)) {
    const d = new Date(raw > 1e11 ? raw : raw);
    const hh = String(d.getHours()).padStart(2, '0');
    const mm = String(d.getMinutes()).padStart(2, '0');
    const ss = String(d.getSeconds()).padStart(2, '0');
    return `${hh}:${mm}:${ss}`;
  }
  return '--:--:--';
}

function getThermalColors(distMm) {
  if (distMm <= 15) {
    const t = clamp(distMm / 15, 0, 1);
    const alpha = (0.44 - t * 0.12).toFixed(2);
    return {
      bg: `rgba(239, 68, 68, ${alpha})`,
      border: 'rgba(248, 113, 113, 0.72)'
    };
  }
  if (distMm <= 30) {
    return {
      bg: 'rgba(245, 158, 11, 0.28)',
      border: 'rgba(251, 191, 36, 0.65)'
    };
  }
  if (distMm <= TOF_ACTIVE_MAX_MM) {
    return {
      bg: 'rgba(6, 182, 212, 0.24)',
      border: 'rgba(16, 185, 129, 0.58)'
    };
  }
  return {
    bg: 'rgba(30, 58, 95, 0.34)',
    border: 'rgba(59, 130, 246, 0.34)'
  };
}

function ensureCanvasSize(canvas) {
  if (!canvas) return null;
  const rect = canvas.getBoundingClientRect();
  if (rect.width <= 0 || rect.height <= 0) return null;

  const dpr = window.devicePixelRatio || 1;
  const targetW = Math.max(1, Math.round(rect.width * dpr));
  const targetH = Math.max(1, Math.round(rect.height * dpr));

  if (canvas.width !== targetW || canvas.height !== targetH) {
    canvas.width = targetW;
    canvas.height = targetH;
  }

  const ctx = canvas.getContext('2d');
  if (!ctx) return null;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  return {
    ctx,
    width: rect.width,
    height: rect.height
  };
}

export function createWidgets() {
  const dom = {
    // Topbar
    connBadge: document.getElementById('conn-badge'),
    connLatency: document.getElementById('conn-latency'),
    connFps: document.getElementById('conn-fps'),
    btnToggleSim: document.getElementById('btn-toggle-sim'),

    // Sim drawer
    simDrawer: document.getElementById('sim-drawer'),
    valSimDist: document.getElementById('val-sim-dist'),
    valSimCol: document.getElementById('val-sim-col'),
    valSimRow: document.getElementById('val-sim-row'),

    // Motors & Drive
    valDefaultSpeed: document.getElementById('val-default-speed'),
    barMotorA: document.getElementById('bar-motor-a'),
    valMotorA: document.getElementById('val-motor-a'),
    badgeKickA: document.getElementById('badge-kick-a'),
    barMotorB: document.getElementById('bar-motor-b'),
    valMotorB: document.getElementById('val-motor-b'),
    barSteerHold: document.getElementById('bar-steer-hold'),
    valSteerHold: document.getElementById('val-steer-hold'),
    badgeRoutineState: document.getElementById('badge-routine-state'),

    // ToF
    badgeTofStatus: document.getElementById('badge-tof-status'),
    tofGrid: document.getElementById('tof-grid'),
    valTofMinDist: document.getElementById('val-tof-min-dist'),
    valTofValidZones: document.getElementById('val-tof-valid-zones'),
    valTofRecoveries: document.getElementById('val-tof-recoveries'),
    barTofProximity: document.getElementById('bar-tof-proximity'),

    // Servo
    badgeServoStatus: document.getElementById('badge-servo-status'),
    canvasServoGauge: document.getElementById('canvas-servo-gauge'),
    valServoAngle: document.getElementById('val-servo-angle'),
    valServo2Angle: document.getElementById('val-servo2-angle'),
    valServoTarget: document.getElementById('val-servo-target'),
    valServoPulse: document.getElementById('val-servo-pulse'),
    valServoTicks: document.getElementById('val-servo-ticks'),
    valServo2Pulse: document.getElementById('val-servo2-pulse'),
    valServo2Ticks: document.getElementById('val-servo2-ticks'),
    valServoLockout: document.getElementById('val-servo-lockout'),
    btnServoAuto: document.getElementById('btn-servo-auto'),
    btnServoManual: document.getElementById('btn-servo-manual'),
    toggleServoMirror: document.getElementById('toggle-servo-mirror'),
    badgeServoCalib: document.getElementById('badge-servo-calib'),
    valServo1Range: document.getElementById('val-servo1-range'),
    valServo2Range: document.getElementById('val-servo2-range'),
    btnOpenCalib: document.getElementById('btn-open-calib'),
    servoManualControls: document.getElementById('servo-manual-controls'),
    valServoManualInput: document.getElementById('val-servo-manual-input'),
    valServo2ManualInput: document.getElementById('val-servo2-manual-input'),

    // Modal de Calibração
    calibModal: document.getElementById('calib-modal'),
    calibSteps: Array.from(document.querySelectorAll('[data-calib-step]')),
    calibCards: Array.from(document.querySelectorAll('[data-calib-card]')),
    calibInstruction: document.getElementById('calib-instruction'),
    calibControlLabel: document.getElementById('calib-control-label'),
    calibSlider: document.getElementById('calib-slider'),
    calibInput: document.getElementById('calib-input'),
    valCalibS1Max: document.getElementById('val-calib-s1-max'),
    valCalibS1Min: document.getElementById('val-calib-s1-min'),
    valCalibS2Max: document.getElementById('val-calib-s2-max'),
    valCalibS2Min: document.getElementById('val-calib-s2-min'),
    btnCalibConfirm: document.getElementById('btn-calib-confirm'),

    // Telemetry & System
    canvasTelemetryChart: document.getElementById('canvas-telemetry-chart'),
    valVehicleSpeed: document.getElementById('val-vehicle-speed'),
    badgeEncoderState: document.getElementById('badge-encoder-state'),
    valSysUptime: document.getElementById('val-sys-uptime'),
    valSysHeap: document.getElementById('val-sys-heap'),
    valSysReset: document.getElementById('val-sys-reset'),
    valSysI2c: document.getElementById('val-sys-i2c'),

    // Logs
    selectLogFilter: document.getElementById('select-log-filter'),
    logList: document.getElementById('log-list')
  };

  // Cria as 16 células do #tof-grid (se vazio) e guarda referências para atualização O(1)
  const tofCells = [];
  if (dom.tofGrid) {
    if (dom.tofGrid.children.length === 0) {
      const frag = document.createDocumentFragment();
      for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) {
          const cell = document.createElement('div');
          cell.className = 'tof-cell tof-cell--invalid';
          cell.setAttribute('role', 'gridcell');
          cell.dataset.row = String(r);
          cell.dataset.col = String(c);

          const top = document.createElement('div');
          top.className = 'tof-cell-top';

          const coord = document.createElement('span');
          coord.className = 'tof-cell-coord';
          coord.textContent = `L${r}C${c}`;

          const statusEl = document.createElement('span');
          statusEl.className = 'tof-cell-status';
          statusEl.textContent = 'S:--';

          top.appendChild(coord);
          top.appendChild(statusEl);

          const valWrap = document.createElement('div');
          valWrap.className = 'tof-cell-val';

          const distEl = document.createElement('span');
          distEl.className = 'tof-cell-dist';
          distEl.textContent = '---';

          const unitEl = document.createElement('span');
          unitEl.className = 'tof-cell-unit';
          unitEl.textContent = '';

          valWrap.appendChild(distEl);
          valWrap.appendChild(unitEl);

          cell.appendChild(top);
          cell.appendChild(valWrap);
          frag.appendChild(cell);

          tofCells.push({ cell, statusEl, distEl, unitEl });
        }
      }
      dom.tofGrid.appendChild(frag);
    } else {
      Array.from(dom.tofGrid.children).forEach((cell) => {
        tofCells.push({
          cell,
          statusEl: cell.querySelector('.tof-cell-status'),
          distEl: cell.querySelector('.tof-cell-dist'),
          unitEl: cell.querySelector('.tof-cell-unit')
        });
      });
    }
  }

  let lastState = null;
  let lastLogSignature = '';
  let lastTelemetryMirror = null;
  let lastRenderedCalibStep = null;
  let lastRenderedCalibAngle = null;

  function updateBidirBar(barEl, valEl, rawPwm, type) {
    const pwm = isFiniteNum(rawPwm) ? clamp(Math.round(rawPwm), -255, 255) : 0;

    if (barEl) {
      const pct = (Math.abs(pwm) / 255) * 50;
      if (pwm >= 0) {
        barEl.style.left = '50%';
        barEl.style.width = `${pct.toFixed(2)}%`;
      } else {
        barEl.style.left = `${(50 - pct).toFixed(2)}%`;
        barEl.style.width = `${pct.toFixed(2)}%`;
      }

      if (pwm === 0) {
        barEl.style.backgroundColor = '#475569';
      } else if (type === 'traction') {
        barEl.style.backgroundColor = pwm > 0 ? '#10b981' : '#f59e0b';
      } else {
        barEl.style.backgroundColor = pwm > 0 ? '#00d4ff' : '#818cf8';
      }
    }

    if (valEl) {
      const sign = pwm > 0 ? '+' : '';
      valEl.textContent = `${sign}${pwm} PWM`;
    }
  }

  function renderSimDrawer(state) {
    if (!dom.simDrawer) return;
    const isSim = state?.connection?.mode === 'simulator';
    const isOpen = Boolean(state?.ui?.simPanelOpen);
    const shouldShow = isSim && isOpen;

    dom.simDrawer.hidden = !shouldShow;
    dom.simDrawer.classList.toggle('hidden', !shouldShow);

    if (dom.btnToggleSim) {
      dom.btnToggleSim.classList.toggle('is-active', shouldShow);
      dom.btnToggleSim.disabled = !isSim;
    }

    const sim = state?.simulator || state?.sim;
    if (sim) {
      if (dom.valSimDist && isFiniteNum(sim.distMm ?? sim.dist_mm)) {
        dom.valSimDist.textContent = `${Math.round(sim.distMm ?? sim.dist_mm)} mm`;
      }
      if (dom.valSimCol && isFiniteNum(sim.col)) {
        dom.valSimCol.textContent = `C${sim.col}`;
      }
      if (dom.valSimRow && isFiniteNum(sim.row)) {
        dom.valSimRow.textContent = `L${sim.row}`;
      }
    }
  }

  function renderConnection(state) {
    const conn = state?.connection;
    const sys = state?.telemetry?.system || state?.system;
    if (!conn) return;

    if (dom.connBadge && (conn.mode || conn.status)) {
      const modeMap = {
        simulator: 'SIMULADOR',
        websocket: 'WEBSOCKET',
        webserial: 'WEBSERIAL'
      };
      const statusMap = {
        connected: 'CONECTADO',
        connecting: 'CONECTANDO...',
        disconnected: 'DESCONECTADO',
        error: 'ERRO',
        active: 'ATIVO'
      };
      const modeLabel = modeMap[conn.mode] || String(conn.mode || 'SISTEMA').toUpperCase();
      const rawStatus = conn.status || (conn.connected ? 'connected' : 'disconnected');
      const statusLabel = statusMap[rawStatus] || String(rawStatus).toUpperCase();
      dom.connBadge.textContent = `${modeLabel} • ${statusLabel}`;

      dom.connBadge.className = 'badge';
      if (rawStatus === 'error') {
        dom.connBadge.classList.add('badge-danger');
      } else if (rawStatus === 'connecting') {
        dom.connBadge.classList.add('badge-warn');
      } else if (conn.mode === 'simulator' && (rawStatus === 'connected' || rawStatus === 'active')) {
        dom.connBadge.classList.add('badge-sim');
      } else if (rawStatus === 'connected' || rawStatus === 'active') {
        dom.connBadge.classList.add('badge-ok');
      } else {
        dom.connBadge.classList.add('badge-neutral');
      }
    }

    const latency = conn.latencyMs ?? sys?.latency_ms;
    if (dom.connLatency && latency !== undefined) {
      dom.connLatency.textContent = isFiniteNum(latency)
        ? `${Math.round(latency)} ms`
        : '-- ms';
    }

    if (dom.connFps && conn.fps !== undefined) {
      dom.connFps.textContent = isFiniteNum(conn.fps)
        ? `${conn.fps.toFixed(1)} Hz`
        : '-- Hz';
    }
  }

  function renderMotors(state) {
    const tel = state?.telemetry || state || {};
    const motors = tel.motors || {};
    const pwmA = motors.speed_a ?? motors.a_pwm ?? motors.motorA ?? motors.pwmA ?? motors.a ?? 0;
    const pwmB = motors.speed_b ?? motors.b_pwm ?? motors.motorB ?? motors.pwmB ?? motors.b ?? 0;

    updateBidirBar(dom.barMotorA, dom.valMotorA, pwmA, 'traction');
    updateBidirBar(dom.barMotorB, dom.valMotorB, pwmB, 'steering');

    if (dom.badgeKickA) {
      const kickActive = Boolean(motors.kick_active ?? motors.a_kick ?? motors.kickA ?? motors.kickActive);
      dom.badgeKickA.classList.toggle('is-active', kickActive);
    }

    if (dom.valDefaultSpeed && isFiniteNum(motors.default_speed ?? motors.defaultSpeed)) {
      dom.valDefaultSpeed.textContent = String(Math.round(motors.default_speed ?? motors.defaultSpeed));
    }

    const maxHoldMs = isFiniteNum(motors.steer_max_hold_ms ?? motors.steerMaxHoldMs)
      ? (motors.steer_max_hold_ms ?? motors.steerMaxHoldMs)
      : STEER_DEFAULT_MAX_HOLD_MS;
    const holdMs = isFiniteNum(motors.steer_hold_ms ?? motors.steerHoldMs)
      ? Math.max(0, motors.steer_hold_ms ?? motors.steerHoldMs)
      : 0;
    const cutoff = Boolean(motors.steer_cutoff ?? motors.steerCutoff);

    if (dom.barSteerHold) {
      const pct = maxHoldMs > 0 ? clamp((holdMs / maxHoldMs) * 100, 0, 100) : 0;
      dom.barSteerHold.style.width = `${pct.toFixed(1)}%`;
      dom.barSteerHold.classList.toggle('is-cutoff', cutoff);
      const track = dom.barSteerHold.parentElement;
      if (track) track.classList.toggle('steer-hold-alert', cutoff);
    }

    if (dom.valSteerHold) {
      const holdSec = (holdMs / 1000).toFixed(1);
      const maxSec = (maxHoldMs / 1000).toFixed(1);
      dom.valSteerHold.textContent = cutoff
        ? `${holdSec}s / ${maxSec}s (CORTE)`
        : `${holdSec}s / ${maxSec}s`;
      dom.valSteerHold.classList.toggle('is-cutoff', cutoff);
    }

    if (dom.badgeRoutineState && (motors.routine !== undefined || motors.routine_state !== undefined)) {
      const rawRoutine = String(motors.routine_state ?? motors.routine ?? 'none').toLowerCase();
      const labelMap = {
        none: 'MANUAL',
        manual: 'MANUAL',
        test: 'ROTINA t',
        rodas: 'TESTE tr',
        running: 'EM EXECUÇÃO',
        estop: 'E-STOP',
        aborted: 'ABORTADA'
      };
      dom.badgeRoutineState.textContent = labelMap[rawRoutine] || rawRoutine.toUpperCase();
      dom.badgeRoutineState.className = 'badge';
      if (rawRoutine === 'test' || rawRoutine === 'rodas' || rawRoutine === 'running') {
        dom.badgeRoutineState.classList.add('badge-warn');
      } else if (rawRoutine === 'estop' || rawRoutine === 'aborted') {
        dom.badgeRoutineState.classList.add('badge-danger');
      } else {
        dom.badgeRoutineState.classList.add('badge-neutral');
      }
    }
  }

  function renderToF(state) {
    const tel = state?.telemetry || state || {};
    const tof = tel.tof || {};
    const zones = Array.isArray(tof.zones) ? tof.zones : [];
    const zonesMm = Array.isArray(tof.zones_mm)
      ? tof.zones_mm
      : (Array.isArray(tof.distances) ? tof.distances : null);
    const zonesStatus = Array.isArray(tof.zones_status)
      ? tof.zones_status
      : (Array.isArray(tof.statuses) ? tof.statuses : null);
    const minDistRaw = tof.min_dist_mm ?? tof.minDistMm;
    const minDist = isFiniteNum(minDistRaw) ? minDistRaw : null;

    let computedValidCount = 0;

    for (let i = 0; i < tofCells.length; i++) {
      const slot = tofCells[i];
      const z = zones[i];

      let dist = null;
      let status = null;
      let isValid = false;

      if (z && typeof z === 'object') {
        const rawDist = z.dist_mm ?? z.distMm ?? z.distance ?? z.d;
        const rawStatus = z.status ?? z.target_status ?? z.s;
        const nbTargets = z.nb_target ?? z.nb_target_detected;

        status = isFiniteNum(rawStatus) ? rawStatus : null;
        const statusOk = z.valid === true || (status !== null && VALID_TOF_STATUSES.has(status));
        const targetOk = nbTargets === undefined || nbTargets > 0;

        if (rawDist !== null && rawDist !== undefined && isFiniteNum(rawDist) && statusOk && targetOk) {
          dist = Math.max(0, Math.round(rawDist));
          isValid = true;
        }
      } else if (zonesMm) {
        const rawDist = zonesMm[i];
        const rawStatus = zonesStatus ? zonesStatus[i] : 5;
        status = isFiniteNum(rawStatus) ? rawStatus : null;
        if (rawDist !== null && rawDist !== undefined && isFiniteNum(rawDist) && (status === null || VALID_TOF_STATUSES.has(status))) {
          dist = Math.max(0, Math.round(rawDist));
          isValid = true;
        }
      }

      if (slot.statusEl) {
        slot.statusEl.textContent = (status !== null && status !== 255) ? `S:${status}` : 'S:--';
      }

      if (isValid) {
        computedValidCount++;
        const colors = getThermalColors(dist);
        const isNearest =
          minDist !== null &&
          minDist <= TOF_ACTIVE_MAX_MM &&
          Math.abs(dist - minDist) <= 4;

        slot.cell.classList.remove('tof-cell--invalid');
        slot.cell.classList.toggle('tof-cell--nearest', isNearest);
        slot.cell.style.backgroundColor = colors.bg;
        slot.cell.style.borderColor = isNearest ? '#ffffff' : colors.border;

        if (slot.distEl) slot.distEl.textContent = String(dist);
        if (slot.unitEl) slot.unitEl.textContent = 'mm';
      } else {
        slot.cell.classList.add('tof-cell--invalid');
        slot.cell.classList.remove('tof-cell--nearest');
        slot.cell.style.backgroundColor = '';
        slot.cell.style.borderColor = '';

        if (slot.distEl) slot.distEl.textContent = '---';
        if (slot.unitEl) slot.unitEl.textContent = '';
      }
    }

    const validZones = isFiniteNum(tof.valid_zones ?? tof.validZones)
      ? (tof.valid_zones ?? tof.validZones)
      : computedValidCount;

    if (dom.valTofMinDist) {
      dom.valTofMinDist.textContent = minDist !== null ? `${Math.round(minDist)} mm` : '-- mm';
    }
    if (dom.valTofValidZones) {
      dom.valTofValidZones.textContent = `${validZones} / 16`;
    }
    if (dom.valTofRecoveries && isFiniteNum(tof.recoveries ?? tof.i2c_recoveries)) {
      dom.valTofRecoveries.textContent = String(tof.recoveries ?? tof.i2c_recoveries);
    }

    if (dom.barTofProximity) {
      if (minDist !== null) {
        const clamped = clamp(minDist, 0, TOF_ACTIVE_MAX_MM);
        const pct = ((TOF_ACTIVE_MAX_MM - clamped) / TOF_ACTIVE_MAX_MM) * 100;
        dom.barTofProximity.style.width = `${pct.toFixed(1)}%`;
      } else {
        dom.barTofProximity.style.width = '0%';
      }
    }

    if (dom.badgeTofStatus && (tof.status !== undefined || tof.ok !== undefined || tof.initialized !== undefined)) {
      const ok = tof.ok ?? tof.initialized ?? (tof.status === 'ok' || tof.status === 'online');
      dom.badgeTofStatus.className = `badge ${ok ? 'badge-ok' : 'badge-danger'}`;
      dom.badgeTofStatus.textContent = ok ? 'ONLINE' : 'FALHA / RECUP.';
    }
  }

  function renderServoGauge(state) {
    const tel = state?.telemetry || state || {};
    const servo = tel.servo || {};
    const currentDeg = clamp(
      isFiniteNum(servo.current_deg ?? servo.currentDeg) ? (servo.current_deg ?? servo.currentDeg) : 90,
      0,
      180
    );
    const mirror = servo.mirror !== undefined ? Boolean(servo.mirror) : true;
    const rawDeg2 = servo.current_deg_2 ?? servo.currentDeg2;
    const currentDeg2 = clamp(
      isFiniteNum(rawDeg2) ? rawDeg2 : (mirror ? 180 - currentDeg : currentDeg),
      0,
      180
    );
    const targetRaw = servo.raw_target_deg ?? servo.rawTargetDeg ?? servo.target_deg ?? servo.targetDeg;
    const targetDeg = isFiniteNum(targetRaw) ? clamp(targetRaw, 0, 180) : null;

    // Atualiza readouts DOM quando disponíveis (Servo 1 CH0 e Servo 2 CH1)
    if (dom.valServoAngle) {
      dom.valServoAngle.textContent = `${currentDeg.toFixed(1)}°`;
    }
    if (dom.valServo2Angle) {
      dom.valServo2Angle.textContent = `${currentDeg2.toFixed(1)}°`;
    }
    if (dom.valServoTarget) {
      dom.valServoTarget.textContent = targetDeg !== null ? `${targetDeg.toFixed(1)}°` : '--°';
    }
    const pulseUs1 = isFiniteNum(servo.pulse_us ?? servo.pulseUs)
      ? (servo.pulse_us ?? servo.pulseUs)
      : Math.round(600 + (currentDeg / 180) * 1800);
    if (dom.valServoPulse) {
      dom.valServoPulse.textContent = `${Math.round(pulseUs1)} µs`;
    }
    if (dom.valServoTicks) {
      const ticks1 = isFiniteNum(servo.ticks) ? servo.ticks : Math.round((pulseUs1 * 4096) / 20000);
      dom.valServoTicks.textContent = String(ticks1);
    }

    const pulseUs2 = isFiniteNum(servo.pulse_us_2 ?? servo.pulseUs2)
      ? (servo.pulse_us_2 ?? servo.pulseUs2)
      : Math.round(600 + (currentDeg2 / 180) * 1800);
    if (dom.valServo2Pulse) {
      dom.valServo2Pulse.textContent = `${Math.round(pulseUs2)} µs`;
    }
    if (dom.valServo2Ticks) {
      const ticks2 = isFiniteNum(servo.ticks_2 ?? servo.ticks2)
        ? (servo.ticks_2 ?? servo.ticks2)
        : Math.round((pulseUs2 * 4096) / 20000);
      dom.valServo2Ticks.textContent = String(ticks2);
    }

    if (dom.valServoLockout && isFiniteNum(servo.lockout_ms ?? servo.lockoutMs)) {
      dom.valServoLockout.textContent = `${Math.round(servo.lockout_ms ?? servo.lockoutMs)} ms`;
    }
    if (dom.badgeServoStatus && (servo.status !== undefined || servo.ok !== undefined || servo.initialized !== undefined)) {
      const ok = servo.ok ?? servo.initialized ?? (servo.status === 'ok' || servo.status === 'active');
      dom.badgeServoStatus.className = `badge ${ok ? 'badge-ok' : 'badge-danger'}`;
      dom.badgeServoStatus.textContent = ok ? 'ATIVO' : 'OFFLINE';
    }
    if (servo.mode !== undefined) {
      const isManual = servo.mode === 'manual';
      if (dom.btnServoAuto) dom.btnServoAuto.classList.toggle('is-active', !isManual);
      if (dom.btnServoManual) dom.btnServoManual.classList.toggle('is-active', isManual);
      if (dom.servoManualControls) dom.servoManualControls.classList.toggle('is-disabled', !isManual);
    }
    if (dom.toggleServoMirror && servo.mirror !== undefined && mirror !== lastTelemetryMirror) {
      lastTelemetryMirror = mirror;
      dom.toggleServoMirror.checked = mirror;
    }
    if (dom.valServoManualInput && isFiniteNum(servo.manual_deg ?? servo.manualDeg)) {
      dom.valServoManualInput.textContent = `${Math.round(servo.manual_deg ?? servo.manualDeg)}°`;
    }

    const cal = servo.calibration || {};
    const calibEnabled = cal.enabled !== false;
    if (dom.badgeServoCalib) {
      if (!calibEnabled) {
        dom.badgeServoCalib.className = 'badge badge-neutral';
        dom.badgeServoCalib.textContent = 'DESATIVADO';
      } else if (cal.active) {
        dom.badgeServoCalib.className = 'badge badge-warn';
        dom.badgeServoCalib.textContent = `ETAPA ${cal.step_index || 1}/4`;
      } else if (cal.calibrated) {
        dom.badgeServoCalib.className = 'badge badge-ok';
        dom.badgeServoCalib.textContent = 'CALIBRADO';
      } else {
        dom.badgeServoCalib.className = 'badge badge-neutral';
        dom.badgeServoCalib.textContent = 'PADRÃO';
      }
    }
    if (dom.btnOpenCalib) {
      dom.btnOpenCalib.disabled = !calibEnabled;
      dom.btnOpenCalib.textContent = cal.active ? 'Calibrando...' : 'Calibrar';
    }
    if (dom.valServo1Range) {
      const s1Min = isFiniteNum(cal.s1_min_deg) ? cal.s1_min_deg : 180;
      const s1Max = isFiniteNum(cal.s1_max_deg) ? cal.s1_max_deg : 70;
      dom.valServo1Range.textContent = `S1: ${s1Min.toFixed(0)}°→${s1Max.toFixed(0)}°`;
    }
    if (dom.valServo2Range) {
      const s2Min = isFiniteNum(cal.s2_min_deg) ? cal.s2_min_deg : 90;
      const s2Max = isFiniteNum(cal.s2_max_deg) ? cal.s2_max_deg : 130;
      dom.valServo2Range.textContent = `S2: ${s2Min.toFixed(0)}°→${s2Max.toFixed(0)}°`;
    }

    if (dom.calibModal && !dom.calibModal.hidden) {
      const stepIdx = isFiniteNum(cal.step_index) ? cal.step_index : 0;
      for (const pill of dom.calibSteps) {
        const pillStep = Number(pill.dataset.calibStep);
        pill.classList.toggle('is-active', cal.active && pillStep === stepIdx);
        pill.classList.toggle('is-done', cal.active && pillStep < stepIdx);
      }
      for (const card of dom.calibCards) {
        const cardStep = Number(card.dataset.calibCard);
        card.classList.toggle('is-active', cal.active && cardStep === stepIdx);
      }

      const stepTexts = {
        1: {
          label: 'Servo 1 (CH0) — Altura Máxima',
          instr: 'Etapa 1/4: Ajuste o ângulo do Servo 1 (CH0) até a suspensão atingir a ALTURA MÁXIMA e clique em Confirmar.',
          btn: 'Confirmar e Avançar',
        },
        2: {
          label: 'Servo 1 (CH0) — Altura Mínima',
          instr: 'Etapa 2/4: Ajuste o ângulo do Servo 1 (CH0) até a suspensão atingir a ALTURA MÍNIMA e clique em Confirmar.',
          btn: 'Confirmar e Avançar',
        },
        3: {
          label: 'Servo 2 (CH1) — Altura Máxima',
          instr: 'Etapa 3/4: Ajuste o ângulo do Servo 2 (CH1) até a suspensão atingir a ALTURA MÁXIMA e clique em Confirmar.',
          btn: 'Confirmar e Avançar',
        },
        4: {
          label: 'Servo 2 (CH1) — Altura Mínima',
          instr: 'Etapa 4/4: Ajuste o ângulo do Servo 2 (CH1) até a suspensão atingir a ALTURA MÍNIMA e clique em Salvar.',
          btn: 'Confirmar e Salvar',
        },
      };
      const meta = stepTexts[stepIdx] || {
        label: 'Aguardando início da calibração...',
        instr: 'Iniciando serviço de calibração no controlador...',
        btn: 'Confirmar',
      };
      if (dom.calibControlLabel) dom.calibControlLabel.textContent = meta.label;
      if (dom.calibInstruction) dom.calibInstruction.textContent = meta.instr;
      if (dom.btnCalibConfirm) {
        dom.btnCalibConfirm.textContent = meta.btn;
        dom.btnCalibConfirm.disabled = !cal.active;
      }

      const dS1Max = isFiniteNum(cal.draft_s1_max_deg) ? cal.draft_s1_max_deg : (cal.s1_max_deg ?? 10);
      const dS1Min = isFiniteNum(cal.draft_s1_min_deg) ? cal.draft_s1_min_deg : (cal.s1_min_deg ?? 170);
      const dS2Max = isFiniteNum(cal.draft_s2_max_deg) ? cal.draft_s2_max_deg : (cal.s2_max_deg ?? 170);
      const dS2Min = isFiniteNum(cal.draft_s2_min_deg) ? cal.draft_s2_min_deg : (cal.s2_min_deg ?? 10);
      if (dom.valCalibS1Max) dom.valCalibS1Max.textContent = `${Number(dS1Max).toFixed(1)}°`;
      if (dom.valCalibS1Min) dom.valCalibS1Min.textContent = `${Number(dS1Min).toFixed(1)}°`;
      if (dom.valCalibS2Max) dom.valCalibS2Max.textContent = `${Number(dS2Max).toFixed(1)}°`;
      if (dom.valCalibS2Min) dom.valCalibS2Min.textContent = `${Number(dS2Min).toFixed(1)}°`;

      if (cal.active && isFiniteNum(cal.live_angle_deg)) {
        const stepChanged = stepIdx !== lastRenderedCalibStep;
        const angleChanged = cal.live_angle_deg !== lastRenderedCalibAngle;
        const userEditing =
          document.activeElement === dom.calibInput || document.activeElement === dom.calibSlider;
        if (stepChanged || (angleChanged && !userEditing)) {
          lastRenderedCalibStep = stepIdx;
          lastRenderedCalibAngle = cal.live_angle_deg;
          if (dom.calibSlider) dom.calibSlider.value = String(cal.live_angle_deg);
          if (dom.calibInput) dom.calibInput.value = String(cal.live_angle_deg);
        }
      }
    } else {
      lastRenderedCalibStep = null;
      lastRenderedCalibAngle = null;
    }

    const surface = ensureCanvasSize(dom.canvasServoGauge);
    if (!surface) return;

    const { ctx, width, height } = surface;
    ctx.clearRect(0, 0, width, height);

    const cx = width / 2;
    const cy = height - 20;
    const radius = Math.max(36, Math.min((width - 68) / 2, height - 54));
    const degToRad = (deg) => Math.PI + (deg / 180) * Math.PI;

    // Legenda compacta nos cantos superiores
    ctx.font = '700 10px "JetBrains Mono", Consolas, monospace';
    ctx.textBaseline = 'top';
    ctx.textAlign = 'left';
    ctx.fillStyle = '#00d4ff';
    ctx.fillText('● S1 CH0', 10, 8);
    ctx.textAlign = 'right';
    ctx.fillStyle = '#c084fc';
    const s2Label = cal.calibrated ? 'S2 CH1 (CAL) ●' : (mirror ? 'S2 CH1 (ESP) ●' : 'S2 CH1 (SIN) ●');
    ctx.fillText(s2Label, width - 10, 8);

    // Arco de fundo total 0°..180°
    ctx.beginPath();
    ctx.arc(cx, cy, radius, degToRad(0), degToRad(180), false);
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 14;
    ctx.lineCap = 'round';
    ctx.stroke();

    // Arco destacando faixa útil 10°..170°
    ctx.beginPath();
    ctx.arc(cx, cy, radius, degToRad(10), degToRad(170), false);
    ctx.strokeStyle = 'rgba(0, 212, 255, 0.24)';
    ctx.lineWidth = 14;
    ctx.lineCap = 'butt';
    ctx.stroke();

    // Arco de deflexão atual do Servo 1 a partir do centro (90°)
    if (Math.abs(currentDeg - 90) > 0.5) {
      const aStart = degToRad(Math.min(90, currentDeg));
      const aEnd = degToRad(Math.max(90, currentDeg));
      ctx.beginPath();
      ctx.arc(cx, cy, radius, aStart, aEnd, false);
      ctx.strokeStyle = 'rgba(16, 185, 129, 0.55)';
      ctx.lineWidth = 14;
      ctx.stroke();
    }

    // Marcações de ticks em 0°, 45°, 90°, 135°, 180°
    const ticks = [0, 45, 90, 135, 180];
    ctx.font = '600 11px "JetBrains Mono", Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';

    for (const deg of ticks) {
      const a = degToRad(deg);
      const rIn = radius - 11;
      const rOut = radius + 10;
      const rTxt = radius + 22;

      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * rIn, cy + Math.sin(a) * rIn);
      ctx.lineTo(cx + Math.cos(a) * rOut, cy + Math.sin(a) * rOut);
      ctx.strokeStyle = deg === 90 ? '#94a3b8' : '#475569';
      ctx.lineWidth = deg === 90 ? 2 : 1.5;
      ctx.stroke();

      ctx.fillStyle = '#94a3b8';
      ctx.fillText(`${deg}°`, cx + Math.cos(a) * rTxt, cy + Math.sin(a) * rTxt);
    }

    // Linha guia tracejada para servo.raw_target_deg (Servo 1)
    if (targetDeg !== null) {
      const ta = degToRad(targetDeg);
      ctx.save();
      ctx.beginPath();
      ctx.setLineDash([5, 4]);
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(ta) * (radius - 2), cy + Math.sin(ta) * (radius - 2));
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.restore();
    }

    // Ponteiro do Servo 2 (CH1) em roxo
    const c2a = degToRad(currentDeg2);
    ctx.save();
    ctx.shadowColor = 'rgba(168, 85, 247, 0.65)';
    ctx.shadowBlur = 10;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(c2a) * (radius - 8), cy + Math.sin(c2a) * (radius - 8));
    ctx.strokeStyle = '#a855f7';
    ctx.lineWidth = 3;
    ctx.lineCap = 'round';
    ctx.stroke();
    ctx.restore();

    // Ponteiro sólido com brilho para Servo 1 (CH0)
    const ca = degToRad(currentDeg);
    ctx.save();
    ctx.shadowColor = 'rgba(0, 212, 255, 0.75)';
    ctx.shadowBlur = 12;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(ca) * (radius - 4), cy + Math.sin(ca) * (radius - 4));
    ctx.strokeStyle = '#00d4ff';
    ctx.lineWidth = 3.5;
    ctx.lineCap = 'round';
    ctx.stroke();
    ctx.restore();

    // Pivô central
    ctx.beginPath();
    ctx.arc(cx, cy, 6.5, 0, Math.PI * 2);
    ctx.fillStyle = '#0f172a';
    ctx.fill();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = '#00d4ff';
    ctx.stroke();

    // Valores centrais em graus (S1 e S2)
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.font = '800 18px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#f8fafc';
    ctx.fillText(`S1 ${currentDeg.toFixed(1)}°`, cx, cy - radius * 0.48);
    ctx.font = '700 13px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#c084fc';
    ctx.fillText(`S2 ${currentDeg2.toFixed(1)}°`, cx, cy - radius * 0.27);
  }

  function renderTelemetryChart(state) {
    const surface = ensureCanvasSize(dom.canvasTelemetryChart);
    if (!surface) return;

    const { ctx, width, height } = surface;
    ctx.clearRect(0, 0, width, height);

    const pad = { top: 28, right: 44, bottom: 18, left: 46 };
    const pw = Math.max(40, width - pad.left - pad.right);
    const ph = Math.max(40, height - pad.top - pad.bottom);

    const distToY = (mm) => pad.top + ph - (clamp(mm, 0, CHART_DIST_MAX_MM) / CHART_DIST_MAX_MM) * ph;
    const degToY = (deg) => pad.top + ph - (clamp(deg, 0, 180) / 180) * ph;

    // Legenda no topo do canvas
    ctx.font = '600 11px system-ui, -apple-system, sans-serif';
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'left';

    const legendY = 12;
    ctx.fillStyle = '#00d4ff';
    ctx.fillRect(pad.left, legendY - 2, 14, 3);
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText('Distância ToF (mm)', pad.left + 19, legendY);

    const servoLegendX = pad.left + 145;
    ctx.fillStyle = '#10b981';
    ctx.fillRect(servoLegendX, legendY - 2, 14, 3);
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText('Servo 1 (°)', servoLegendX + 19, legendY);

    const servo2LegendX = pad.left + 245;
    ctx.fillStyle = '#a855f7';
    ctx.fillRect(servo2LegendX, legendY - 2, 14, 3);
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText('Servo 2 (°)', servo2LegendX + 19, legendY);

    // Grid horizontal leve (0..60 mm)
    const gridSteps = [0, 10, 20, 30, 40, 50, 60];
    ctx.font = '500 10px "JetBrains Mono", Consolas, monospace';
    for (const mm of gridSteps) {
      const y = distToY(mm);
      ctx.beginPath();
      ctx.moveTo(pad.left, y);
      ctx.lineTo(pad.left + pw, y);
      ctx.strokeStyle = 'rgba(51, 65, 85, 0.45)';
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.fillStyle = '#64748b';
      ctx.textAlign = 'right';
      ctx.fillText(`${mm}`, pad.left - 6, y);
    }

    // Eixo direito (0°, 90°, 180°)
    const rightTicks = [0, 90, 180];
    for (const deg of rightTicks) {
      const y = degToY(deg);
      ctx.fillStyle = '#34d399';
      ctx.textAlign = 'left';
      ctx.fillText(`${deg}°`, pad.left + pw + 6, y);
    }

    // Linha de referência do solo plano (25 mm)
    const yGround = distToY(TOF_GROUND_REF_MM);
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([3, 4]);
    ctx.moveTo(pad.left, yGround);
    ctx.lineTo(pad.left + pw, yGround);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.restore();

    ctx.fillStyle = '#7dd3fc';
    ctx.textAlign = 'left';
    ctx.fillText('25 mm (solo)', pad.left + 4, yGround - 8);

    // Linha tracejada de referência no teto da faixa ativa (50 mm)
    const yMax = distToY(TOF_ACTIVE_MAX_MM);
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([6, 4]);
    ctx.moveTo(pad.left, yMax);
    ctx.lineTo(pad.left + pw, yMax);
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.78)';
    ctx.lineWidth = 1.25;
    ctx.stroke();
    ctx.restore();

    ctx.fillStyle = '#fbbf24';
    ctx.textAlign = 'right';
    ctx.fillText('50 mm', pad.left + pw - 4, yMax - 8);

    const history = Array.isArray(state?.history) ? state.history.slice(-CHART_MAX_POINTS) : [];
    if (history.length === 0) {
      ctx.font = '600 12px system-ui, sans-serif';
      ctx.fillStyle = '#64748b';
      ctx.textAlign = 'center';
      ctx.fillText('Aguardando amostras de telemetria...', pad.left + pw / 2, pad.top + ph / 2);
      return;
    }

    const denom = Math.max(1, CHART_MAX_POINTS - 1);
    const offset = CHART_MAX_POINTS - history.length;
    const idxToX = (i) => pad.left + ((offset + i) / denom) * pw;

    // Série 1: distMm (gradiente ciano/âmbar)
    const distGrad = ctx.createLinearGradient(0, pad.top, 0, pad.top + ph);
    distGrad.addColorStop(0, '#00d4ff');
    distGrad.addColorStop(0.65, '#00d4ff');
    distGrad.addColorStop(1, '#f59e0b');

    ctx.save();
    ctx.beginPath();
    let drawingDist = false;
    for (let i = 0; i < history.length; i++) {
      const pt = history[i];
      const d = pt?.distMm ?? pt?.dist_mm;
      if (!isFiniteNum(d)) {
        drawingDist = false;
        continue;
      }
      const x = idxToX(i);
      const y = distToY(d);
      if (!drawingDist) {
        ctx.moveTo(x, y);
        drawingDist = true;
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.strokeStyle = distGrad;
    ctx.lineWidth = 2.2;
    ctx.lineJoin = 'round';
    ctx.stroke();
    ctx.restore();

    // Série 2: servoDeg (verde esmeralda)
    ctx.save();
    ctx.beginPath();
    let drawingServo = false;
    for (let i = 0; i < history.length; i++) {
      const pt = history[i];
      const deg = pt?.servoDeg ?? pt?.servo_deg;
      if (!isFiniteNum(deg)) {
        drawingServo = false;
        continue;
      }
      const x = idxToX(i);
      const y = degToY(deg);
      if (!drawingServo) {
        ctx.moveTo(x, y);
        drawingServo = true;
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.strokeStyle = '#10b981';
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.stroke();
    ctx.restore();

    // Série 3: servo2Deg (roxo tracejado)
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash([4, 3]);
    let drawingServo2 = false;
    for (let i = 0; i < history.length; i++) {
      const pt = history[i];
      const deg2 = pt?.servo2Deg ?? pt?.servo2_deg;
      if (!isFiniteNum(deg2)) {
        drawingServo2 = false;
        continue;
      }
      const x = idxToX(i);
      const y = degToY(deg2);
      if (!drawingServo2) {
        ctx.moveTo(x, y);
        drawingServo2 = true;
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.strokeStyle = '#a855f7';
    ctx.lineWidth = 1.75;
    ctx.lineJoin = 'round';
    ctx.stroke();
    ctx.restore();
  }

  function renderSystemAndSpeed(state) {
    const tel = state?.telemetry || state || {};
    const vehicle = tel.vehicle || tel.speed || {};
    const sys = tel.system || {};

    const speedVal =
      vehicle.speed_kmh ??
      vehicle.speedKmh ??
      sys.speed_kmh ??
      state?.speedKmh;

    if (dom.valVehicleSpeed && isFiniteNum(speedVal)) {
      dom.valVehicleSpeed.textContent = `${speedVal.toFixed(1)} km/h`;
    }

    const encFlag = vehicle.speed_calc_enabled ?? vehicle.encoder_enabled ?? vehicle.encoderEnabled ?? vehicle.active ?? sys.encoder_enabled;
    if (dom.badgeEncoderState && encFlag !== undefined) {
      dom.badgeEncoderState.className = `badge ${encFlag ? 'badge-ok' : 'badge-neutral'}`;
      dom.badgeEncoderState.textContent = encFlag ? 'ENCODER ON' : 'OFF';
    }

    if (dom.valSysUptime) {
      if (isFiniteNum(sys.uptime_ms ?? sys.uptimeMs)) {
        dom.valSysUptime.textContent = formatUptime(sys.uptime_ms ?? sys.uptimeMs, false);
      } else if (isFiniteNum(sys.uptime_s ?? sys.uptimeS)) {
        dom.valSysUptime.textContent = formatUptime(sys.uptime_s ?? sys.uptimeS, true);
      }
    }

    if (dom.valSysHeap) {
      const heap = sys.free_heap ?? sys.freeHeap ?? sys.heap_bytes;
      if (isFiniteNum(heap)) {
        dom.valSysHeap.textContent = `${(heap / 1024).toFixed(1)} KB`;
      }
    }

    if (dom.valSysReset && (sys.reset_reason ?? sys.resetReason)) {
      dom.valSysReset.textContent = String(sys.reset_reason ?? sys.resetReason);
    }

    if (dom.valSysI2c && (sys.i2c_status !== undefined || sys.i2c_ok !== undefined || sys.i2c_freq_khz !== undefined)) {
      if (typeof sys.i2c_status === 'string') {
        dom.valSysI2c.textContent = sys.i2c_status;
      } else {
        const freq = isFiniteNum(sys.i2c_freq_khz) ? `${sys.i2c_freq_khz} kHz` : '100 kHz';
        const ok = sys.i2c_ok ?? true;
        dom.valSysI2c.textContent = ok ? `OK (${freq})` : 'ERRO I2C';
      }
    }
  }

  function renderLogs(state) {
    if (!dom.logList) return;

    const filter = dom.selectLogFilter?.value || state?.ui?.logFilter || 'all';
    const logs = Array.isArray(state?.logs) ? state.logs : [];

    const filtered = logs.filter((entry) => {
      const lvl = String(entry?.level || 'info').toLowerCase();
      if (filter === 'all') return true;
      if (filter === 'warn') return lvl === 'warn' || lvl === 'error';
      return lvl === filter;
    });

    const lastEntry = filtered[filtered.length - 1];
    const sig = `${filter}:${filtered.length}:${lastEntry?.id ?? ''}:${lastEntry?.ts ?? lastEntry?.timestamp ?? ''}:${lastEntry?.msg ?? lastEntry?.message ?? lastEntry?.text ?? ''}`;
    if (sig === lastLogSignature) return;
    lastLogSignature = sig;

    const el = dom.logList;
    const wasNearBottom = el.scrollHeight - el.scrollTop - el.clientHeight < 28;
    const prevScrollTop = el.scrollTop;

    el.textContent = '';

    if (filtered.length === 0) {
      const empty = document.createElement('div');
      empty.className = 'log-empty';
      empty.textContent = 'Nenhum evento para o filtro selecionado.';
      el.appendChild(empty);
      return;
    }

    const frag = document.createDocumentFragment();
    for (const entry of filtered) {
      const lvlRaw = String(entry?.level || 'info').toLowerCase();
      const lvlClass = ['info', 'warn', 'error', 'cmd'].includes(lvlRaw) ? lvlRaw : 'info';

      const row = document.createElement('div');
      row.className = 'log-entry';

      const timeSpan = document.createElement('span');
      timeSpan.className = 'log-time';
      timeSpan.textContent = formatLogTime(entry);

      const badgeSpan = document.createElement('span');
      badgeSpan.className = `log-badge log-badge--${lvlClass}`;
      badgeSpan.textContent = lvlRaw.toUpperCase();

      const srcSpan = document.createElement('span');
      srcSpan.className = 'log-source';
      srcSpan.textContent = entry?.source ? `[${entry.source}]` : '';

      const msgSpan = document.createElement('span');
      msgSpan.className = 'log-msg';
      msgSpan.textContent = String(entry?.msg ?? entry?.message ?? entry?.text ?? '');

      row.appendChild(timeSpan);
      row.appendChild(badgeSpan);
      row.appendChild(srcSpan);
      row.appendChild(msgSpan);
      frag.appendChild(row);
    }

    el.appendChild(frag);

    if (wasNearBottom) {
      el.scrollTop = el.scrollHeight;
    } else {
      el.scrollTop = prevScrollTop;
    }
  }

  function resize() {
    ensureCanvasSize(dom.canvasServoGauge);
    ensureCanvasSize(dom.canvasTelemetryChart);
    if (lastState) {
      renderServoGauge(lastState);
      renderTelemetryChart(lastState);
    }
  }

  function render(state) {
    lastState = state || {};
    renderSimDrawer(lastState);
    renderConnection(lastState);
    renderMotors(lastState);
    renderToF(lastState);
    renderServoGauge(lastState);
    renderTelemetryChart(lastState);
    renderSystemAndSpeed(lastState);
    renderLogs(lastState);
  }

  // Inicializa dimensões HiDPI dos canvases no startup
  resize();

  return { render, resize };
}
