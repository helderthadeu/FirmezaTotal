/**
 * Ponto de entrada e controlador de interações do Cockpit Web FirmezaTotal.
 * Integra store, simulador, transporte, widgets Canvas/DOM, joystick 2D,
 * teclado (WASD/Setas), rotinas, servo e modal de conexão.
 */

import {
  getNetworkStatus,
  getSystemConfig,
  probeLocalEsp32Origin,
  saveSystemConfig,
} from './api.js';
import {
  HW_CONSTANTS,
  buildDefaultSpeedCmd,
  buildRoutineCmd,
  buildServoCalibCmd,
  buildServoCmd,
  clamp,
} from './protocol.js';
import { createStore } from './store.js';
import { createSimulator } from './simulator.js';
import { createTransport } from './transport.js';
import { createWidgets } from './widgets.js';

function initApp() {
  const store = createStore();
  const simulator = createSimulator();
  const transport = createTransport({ store, simulator });
  const widgets = createWidgets();

  // Referências DOM de interação
  const el = {
    btnToggleSim: document.getElementById('btn-toggle-sim'),
    btnOpenConfig: document.getElementById('btn-open-config'),
    btnOpenConn: document.getElementById('btn-open-conn'),
    btnEstopTop: document.getElementById('btn-estop-top'),

    // Simulador
    simScenario: document.getElementById('select-sim-scenario'),
    simDist: document.getElementById('slider-sim-dist'),
    valSimDist: document.getElementById('val-sim-dist'),
    simCol: document.getElementById('slider-sim-col'),
    valSimCol: document.getElementById('val-sim-col'),
    simRow: document.getElementById('slider-sim-row'),
    valSimRow: document.getElementById('val-sim-row'),
    simEncoder: document.getElementById('toggle-sim-encoder'),

    // Condução
    joystickZone: document.getElementById('joystick-zone'),
    joystickKnob: document.getElementById('joystick-knob'),
    btnDriveW: document.getElementById('btn-drive-w'),
    btnDriveS: document.getElementById('btn-drive-s'),
    btnDriveA: document.getElementById('btn-drive-a'),
    btnDriveD: document.getElementById('btn-drive-d'),
    btnDriveC: document.getElementById('btn-drive-c'),
    btnEstopMain: document.getElementById('btn-estop-main'),
    sliderDefaultSpeed: document.getElementById('slider-default-speed'),
    valDefaultSpeed: document.getElementById('val-default-speed'),
    toggleLatchMode: document.getElementById('toggle-latch-mode'),

    // Rotinas
    btnRoutineTest: document.getElementById('btn-routine-test'),
    btnRoutineRodas: document.getElementById('btn-routine-rodas'),
    btnRoutineAbort: document.getElementById('btn-routine-abort'),

    // Servo
    btnServoAuto: document.getElementById('btn-servo-auto'),
    btnServoManual: document.getElementById('btn-servo-manual'),
    toggleServoMirror: document.getElementById('toggle-servo-mirror'),
    sliderServoAngle: document.getElementById('slider-servo-angle'),
    valServoManualInput: document.getElementById('val-servo-manual-input'),
    sliderServo2Angle: document.getElementById('slider-servo2-angle'),
    valServo2ManualInput: document.getElementById('val-servo2-manual-input'),
    servoPresetBtns: Array.from(document.querySelectorAll('[data-servo-preset]')),

    // Calibração guiada dos servos
    btnOpenCalib: document.getElementById('btn-open-calib'),
    calibModal: document.getElementById('calib-modal'),
    calibSlider: document.getElementById('calib-slider'),
    calibInput: document.getElementById('calib-input'),
    calibDeltaBtns: Array.from(document.querySelectorAll('[data-calib-delta]')),
    btnCalibConfirm: document.getElementById('btn-calib-confirm'),
    btnCalibCancel: document.getElementById('btn-calib-cancel'),
    btnCalibReset: document.getElementById('btn-calib-reset'),

    // Logs
    selectLogFilter: document.getElementById('select-log-filter'),
    btnClearLogs: document.getElementById('btn-clear-logs'),

    // Modal de Conexão
    connModal: document.getElementById('conn-modal'),
    radioModeSim: document.getElementById('radio-mode-sim'),
    radioModeWs: document.getElementById('radio-mode-ws'),
    radioModeSerial: document.getElementById('radio-mode-serial'),
    inputWsUrl: document.getElementById('input-ws-url'),
    connModalHint: document.getElementById('conn-modal-hint'),
    btnConnApply: document.getElementById('btn-conn-apply'),
    btnConnClose: document.getElementById('btn-conn-close'),

    // Modal de Configurações
    configModal: document.getElementById('config-modal'),
    cfgNetSummary: document.getElementById('cfg-net-summary'),
    cfgApSsid: document.getElementById('cfg-ap-ssid'),
    cfgApPass: document.getElementById('cfg-ap-pass'),
    cfgApClearPass: document.getElementById('cfg-ap-clear-pass'),
    cfgStaEnabled: document.getElementById('cfg-sta-enabled'),
    cfgStaSsid: document.getElementById('cfg-sta-ssid'),
    cfgStaPass: document.getElementById('cfg-sta-pass'),
    cfgDefaultSpeed: document.getElementById('cfg-default-speed'),
    cfgServoMode: document.getElementById('cfg-servo-mode'),
    cfgServoInvert: document.getElementById('cfg-servo-invert'),
    cfgServoMirror: document.getElementById('cfg-servo-mirror'),
    cfgFeedback: document.getElementById('cfg-feedback'),
    btnCfgReload: document.getElementById('btn-cfg-reload'),
    btnCfgClose: document.getElementById('btn-cfg-close'),
    btnCfgSave: document.getElementById('btn-cfg-save'),
  };

  // Estado local de entrada do usuário
  const activeKeys = new Set();
  const activeDpad = new Set();
  let joystickActive = false;
  let joystickPointerId = null;
  let currentDriveCmd = { a: 0, b: 0 };

  // Renderização coalescida por frame para manter 60fps suaves na UI
  let calibSeenActive = false;
  let renderScheduled = false;
  function scheduleRender() {
    if (renderScheduled) return;
    renderScheduled = true;
    window.requestAnimationFrame(() => {
      renderScheduled = false;
      const state = store.getState();
      const calActive = Boolean(state?.telemetry?.servo?.calibration?.active);
      if (el.calibModal && !el.calibModal.hidden) {
        if (calActive) {
          calibSeenActive = true;
        } else if (calibSeenActive) {
          calibSeenActive = false;
          el.calibModal.hidden = true;
        }
      }
      widgets.render(state);
    });
  }

  store.subscribe(scheduleRender);

  window.addEventListener('resize', () => {
    widgets.resize();
    widgets.render(store.getState());
  });

  function getDefaultSpeed() {
    const raw = el.sliderDefaultSpeed
      ? Number(el.sliderDefaultSpeed.value)
      : store.getState().telemetry.motors.default_speed;
    return clamp(Math.round(Number.isFinite(raw) ? raw : HW_CONSTANTS.MOTOR_DEFAULT_SPEED), 0, 255);
  }

  function isLatchMode() {
    return Boolean(store.getState().ui.driveLatchMode);
  }

  function setJoystickKnobVisual(dxPx, dyPx) {
    if (!el.joystickKnob) return;
    el.joystickKnob.style.transform = `translate(${dxPx.toFixed(1)}px, ${dyPx.toFixed(1)}px)`;
  }

  function resetJoystickVisual() {
    if (!el.joystickKnob) return;
    el.joystickKnob.style.transform = 'translate(0px, 0px)';
  }

  function syncDpadActiveClasses(a, b) {
    if (el.btnDriveW) el.btnDriveW.classList.toggle('is-active', a > 0);
    if (el.btnDriveS) el.btnDriveS.classList.toggle('is-active', a < 0);
    if (el.btnDriveA) el.btnDriveA.classList.toggle('is-active', b < 0);
    if (el.btnDriveD) el.btnDriveD.classList.toggle('is-active', b > 0);
  }

  function applyDrive(motorA, motorB) {
    currentDriveCmd = { a: motorA, b: motorB };
    syncDpadActiveClasses(motorA, motorB);
    transport.sendDrive(motorA, motorB);
  }

  function computeDigitalDriveFromInputs() {
    const forward = activeKeys.has('forward') || activeDpad.has('forward');
    const backward = activeKeys.has('backward') || activeDpad.has('backward');
    const left = activeKeys.has('left') || activeDpad.has('left');
    const right = activeKeys.has('right') || activeDpad.has('right');

    const defaultSpd = getDefaultSpeed();
    let motorA = 0;
    if (forward && !backward) motorA = defaultSpd;
    else if (backward && !forward) motorA = -defaultSpd;

    let motorB = 0;
    if (left && !right) motorB = -HW_CONSTANTS.MOTOR_STEERING_SPEED;
    else if (right && !left) motorB = HW_CONSTANTS.MOTOR_STEERING_SPEED;

    return { motorA, motorB, hasInput: forward || backward || left || right };
  }

  function updateDigitalDrive() {
    if (joystickActive) return;
    const { motorA, motorB, hasInput } = computeDigitalDriveFromInputs();

    if (isLatchMode() && !hasInput) {
      // Em modo Cruise/Latch, soltar a tecla/botão mantém o último estado.
      return;
    }
    applyDrive(motorA, motorB);
  }

  function triggerEmergencyStop() {
    activeKeys.clear();
    activeDpad.clear();
    joystickActive = false;
    joystickPointerId = null;
    resetJoystickVisual();
    currentDriveCmd = { a: 0, b: 0 };
    syncDpadActiveClasses(0, 0);
    transport.triggerEstop();
  }

  function centerSteeringOnly() {
    activeKeys.delete('left');
    activeKeys.delete('right');
    activeDpad.delete('left');
    activeDpad.delete('right');

    if (isLatchMode()) {
      applyDrive(currentDriveCmd.a, 0);
    } else {
      const { motorA } = computeDigitalDriveFromInputs();
      applyDrive(motorA, 0);
    }
  }

  // ------------------------------------------------------------------
  // Joystick Virtual 2D (Pointer Events para mouse + touch)
  // ------------------------------------------------------------------
  function updateJoystickFromPointer(clientX, clientY) {
    if (!el.joystickZone) return;
    const rect = el.joystickZone.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    const maxRadius = Math.max(24, rect.width / 2 - 22);

    let dx = clientX - cx;
    let dy = clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxRadius) {
      const scale = maxRadius / dist;
      dx *= scale;
      dy *= scale;
    }

    setJoystickKnobVisual(dx, dy);

    const nx = dx / maxRadius; // -1 (esq) .. +1 (dir)
    const ny = dy / maxRadius; // -1 (cima) .. +1 (baixo)

    const deadzoneY = 0.14;
    const deadzoneX = 0.18;

    let motorA = 0;
    if (Math.abs(ny) > deadzoneY) {
      const normY = (Math.abs(ny) - deadzoneY) / (1 - deadzoneY);
      motorA = Math.round(Math.sign(-ny) * normY * getDefaultSpeed());
    }

    let motorB = 0;
    if (Math.abs(nx) > deadzoneX) {
      const normX = (Math.abs(nx) - deadzoneX) / (1 - deadzoneX);
      motorB = Math.round(Math.sign(nx) * normX * HW_CONSTANTS.MOTOR_STEERING_SPEED);
    }

    applyDrive(motorA, motorB);
  }

  if (el.joystickZone) {
    el.joystickZone.addEventListener('pointerdown', (e) => {
      if (e.button !== undefined && e.button !== 0) return;
      e.preventDefault();
      joystickActive = true;
      joystickPointerId = e.pointerId;
      try {
        el.joystickZone.setPointerCapture(e.pointerId);
      } catch (_) {
        // Ignora caso pointer capture não seja suportado
      }
      updateJoystickFromPointer(e.clientX, e.clientY);
    });

    el.joystickZone.addEventListener('pointermove', (e) => {
      if (!joystickActive || e.pointerId !== joystickPointerId) return;
      e.preventDefault();
      updateJoystickFromPointer(e.clientX, e.clientY);
    });

    const releaseJoystick = (e) => {
      if (!joystickActive || e.pointerId !== joystickPointerId) return;
      joystickActive = false;
      joystickPointerId = null;
      resetJoystickVisual();
      if (!isLatchMode()) {
        applyDrive(0, 0);
      }
    };

    el.joystickZone.addEventListener('pointerup', releaseJoystick);
    el.joystickZone.addEventListener('pointercancel', releaseJoystick);
  }

  // ------------------------------------------------------------------
  // Botões D-Pad & Ações de Direção
  // ------------------------------------------------------------------
  const holdButtons = [
    { btn: el.btnDriveW, dir: 'forward' },
    { btn: el.btnDriveS, dir: 'backward' },
    { btn: el.btnDriveA, dir: 'left' },
    { btn: el.btnDriveD, dir: 'right' },
  ];

  for (const { btn, dir } of holdButtons) {
    if (!btn) continue;
    btn.addEventListener('pointerdown', (e) => {
      if (e.button !== undefined && e.button !== 0) return;
      e.preventDefault();
      if (isLatchMode()) {
        const defaultSpd = getDefaultSpeed();
        if (dir === 'forward') applyDrive(defaultSpd, currentDriveCmd.b);
        else if (dir === 'backward') applyDrive(-defaultSpd, currentDriveCmd.b);
        else if (dir === 'left') applyDrive(currentDriveCmd.a, -HW_CONSTANTS.MOTOR_STEERING_SPEED);
        else if (dir === 'right') applyDrive(currentDriveCmd.a, HW_CONSTANTS.MOTOR_STEERING_SPEED);
        return;
      }
      activeDpad.add(dir);
      try {
        btn.setPointerCapture(e.pointerId);
      } catch (_) {
        // Ignora
      }
      updateDigitalDrive();
    });

    const releaseDpad = (e) => {
      if (!activeDpad.has(dir)) return;
      e.preventDefault();
      activeDpad.delete(dir);
      updateDigitalDrive();
    };

    btn.addEventListener('pointerup', releaseDpad);
    btn.addEventListener('pointercancel', releaseDpad);
  }

  if (el.btnDriveC) {
    el.btnDriveC.addEventListener('click', () => {
      centerSteeringOnly();
    });
  }

  if (el.btnEstopTop) {
    el.btnEstopTop.addEventListener('click', triggerEmergencyStop);
  }
  if (el.btnEstopMain) {
    el.btnEstopMain.addEventListener('click', triggerEmergencyStop);
  }

  // ------------------------------------------------------------------
  // Atalhos de Teclado (WASD / Setas / C / Espaço / X)
  // ------------------------------------------------------------------
  function isTypingTarget(target) {
    if (!target || typeof target.matches !== 'function') return false;
    if (target.matches('textarea, select')) return true;
    if (target.matches('input')) {
      const type = String(target.type || 'text').toLowerCase();
      return type !== 'range' && type !== 'checkbox' && type !== 'radio';
    }
    return false;
  }

  function mapKeyToDir(key) {
    switch (key.toLowerCase()) {
      case 'w':
      case 'arrowup':
        return 'forward';
      case 's':
      case 'arrowdown':
        return 'backward';
      case 'a':
      case 'arrowleft':
        return 'left';
      case 'd':
      case 'arrowright':
        return 'right';
      default:
        return null;
    }
  }

  window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') {
      if (el.calibModal && !el.calibModal.hidden) {
        closeCalibModal(true);
        return;
      }
      if (el.configModal && !el.configModal.hidden) {
        closeConfigModal();
        return;
      }
      if (el.connModal && !el.connModal.hidden) {
        closeConnModal();
        return;
      }
    }

    if (isTypingTarget(e.target)) return;
    if (
      (el.connModal && !el.connModal.hidden) ||
      (el.configModal && !el.configModal.hidden) ||
      (el.calibModal && !el.calibModal.hidden)
    ) {
      return;
    }

    const lower = e.key.toLowerCase();
    if (e.code === 'Space' || lower === 'x') {
      e.preventDefault();
      triggerEmergencyStop();
      return;
    }

    if (lower === 'c') {
      e.preventDefault();
      centerSteeringOnly();
      return;
    }

    const dir = mapKeyToDir(e.key);
    if (!dir) return;

    e.preventDefault();
    if (e.repeat && activeKeys.has(dir)) return;

    if (isLatchMode()) {
      const defaultSpd = getDefaultSpeed();
      if (dir === 'forward') applyDrive(defaultSpd, currentDriveCmd.b);
      else if (dir === 'backward') applyDrive(-defaultSpd, currentDriveCmd.b);
      else if (dir === 'left') applyDrive(currentDriveCmd.a, -HW_CONSTANTS.MOTOR_STEERING_SPEED);
      else if (dir === 'right') applyDrive(currentDriveCmd.a, HW_CONSTANTS.MOTOR_STEERING_SPEED);
      return;
    }

    activeKeys.add(dir);
    updateDigitalDrive();
  });

  window.addEventListener('keyup', (e) => {
    const dir = mapKeyToDir(e.key);
    if (!dir) return;
    if (activeKeys.has(dir)) {
      activeKeys.delete(dir);
      updateDigitalDrive();
    }
  });

  // Segurança: se a aba perder foco durante condução sem Cruise, libera teclas e para motores
  window.addEventListener('blur', () => {
    if (activeKeys.size > 0 || activeDpad.size > 0 || joystickActive) {
      activeKeys.clear();
      activeDpad.clear();
      joystickActive = false;
      joystickPointerId = null;
      resetJoystickVisual();
      if (!isLatchMode()) {
        applyDrive(0, 0);
      }
    }
  });

  // ------------------------------------------------------------------
  // Velocidade padrão e modo Cruise/Latch
  // ------------------------------------------------------------------
  if (el.sliderDefaultSpeed) {
    const syncSpeedReadout = () => {
      const spd = getDefaultSpeed();
      if (el.valDefaultSpeed) {
        el.valDefaultSpeed.textContent = String(spd);
      }
    };

    el.sliderDefaultSpeed.addEventListener('input', () => {
      syncSpeedReadout();
      transport.sendCommand(buildDefaultSpeedCmd(getDefaultSpeed()));
      if (!isLatchMode() && (activeKeys.size > 0 || activeDpad.size > 0)) {
        updateDigitalDrive();
      }
    });
  }

  if (el.toggleLatchMode) {
    el.toggleLatchMode.addEventListener('change', () => {
      const latched = Boolean(el.toggleLatchMode.checked);
      store.setUiConfig({ driveLatchMode: latched });
      store.addLog('info', 'UI', latched ? 'Modo Cruise (travar comando) ativado.' : 'Modo Dead-man (segurar para dirigir) ativado.');
      if (!latched && activeKeys.size === 0 && activeDpad.size === 0 && !joystickActive) {
        applyDrive(0, 0);
      }
    });
  }

  // ------------------------------------------------------------------
  // Rotinas de Teste de Hardware
  // ------------------------------------------------------------------
  if (el.btnRoutineTest) {
    el.btnRoutineTest.addEventListener('click', () => {
      activeKeys.clear();
      activeDpad.clear();
      transport.sendCommand(buildRoutineCmd('test', getDefaultSpeed()));
    });
  }

  if (el.btnRoutineRodas) {
    el.btnRoutineRodas.addEventListener('click', () => {
      activeKeys.clear();
      activeDpad.clear();
      transport.sendCommand(buildRoutineCmd('rodas', HW_CONSTANTS.MOTOR_STEERING_SPEED));
    });
  }

  if (el.btnRoutineAbort) {
    el.btnRoutineAbort.addEventListener('click', () => {
      transport.sendCommand(buildRoutineCmd('abort', 0));
    });
  }

  // ------------------------------------------------------------------
  // Controles dos Servos (Automático ToF vs Manual Independente + Calibração)
  // ------------------------------------------------------------------
  function getManualServoAngle() {
    const raw = el.sliderServoAngle ? Number(el.sliderServoAngle.value) : 90;
    return clamp(Math.round(Number.isFinite(raw) ? raw : 90), 0, 180);
  }

  function getManualServo2Angle() {
    const raw = el.sliderServo2Angle ? Number(el.sliderServo2Angle.value) : 90;
    return clamp(Math.round(Number.isFinite(raw) ? raw : 90), 0, 180);
  }

  function syncManualServoDisplay(deg1, deg2) {
    if (deg1 !== undefined && deg1 !== null) {
      if (el.sliderServoAngle) {
        el.sliderServoAngle.value = String(deg1);
      }
      if (el.valServoManualInput) {
        el.valServoManualInput.textContent = `${deg1}°`;
      }
    }
    if (deg2 !== undefined && deg2 !== null) {
      if (el.sliderServo2Angle) {
        el.sliderServo2Angle.value = String(deg2);
      }
      if (el.valServo2ManualInput) {
        el.valServo2ManualInput.textContent = `${deg2}°`;
      }
    }
  }

  if (el.btnServoAuto) {
    el.btnServoAuto.addEventListener('click', () => {
      transport.sendCommand(buildServoCmd('auto', getManualServoAngle(), undefined, getManualServo2Angle()));
    });
  }

  if (el.btnServoManual) {
    el.btnServoManual.addEventListener('click', () => {
      const deg1 = getManualServoAngle();
      const deg2 = getManualServo2Angle();
      syncManualServoDisplay(deg1, deg2);
      transport.sendCommand(buildServoCmd('manual', deg1, undefined, deg2));
    });
  }

  if (el.toggleServoMirror) {
    el.toggleServoMirror.addEventListener('change', () => {
      const mirror = Boolean(el.toggleServoMirror.checked);
      const currentMode =
        store.getState().telemetry?.servo?.mode === 'manual' ? 'manual' : 'auto';
      const deg1 =
        currentMode === 'manual'
          ? getManualServoAngle()
          : clamp(
              Math.round(store.getState().telemetry?.servo?.current_deg ?? 90),
              0,
              180
            );
      transport.sendCommand(buildServoCmd(currentMode, deg1, mirror));
      store.addLog(
        'info',
        'UI',
        mirror
          ? 'Servo 2 (CH1) em modo espelhado (180° − Servo 1).'
          : 'Servo 2 (CH1) em modo sincronizado (mesmo ângulo do Servo 1).'
      );
    });
  }

  if (el.sliderServoAngle) {
    el.sliderServoAngle.addEventListener('input', () => {
      const deg1 = getManualServoAngle();
      const deg2 = getManualServo2Angle();
      syncManualServoDisplay(deg1, deg2);
      transport.sendCommand(buildServoCmd('manual', deg1, undefined, deg2));
    });
  }

  if (el.sliderServo2Angle) {
    el.sliderServo2Angle.addEventListener('input', () => {
      const deg1 = getManualServoAngle();
      const deg2 = getManualServo2Angle();
      syncManualServoDisplay(deg1, deg2);
      transport.sendCommand(buildServoCmd('manual', deg1, undefined, deg2));
    });
  }

  for (const presetBtn of el.servoPresetBtns) {
    presetBtn.addEventListener('click', () => {
      const deg1 = clamp(Number(presetBtn.dataset.servoPreset), 0, 180);
      if (!Number.isFinite(deg1)) return;
      const mirror = el.toggleServoMirror ? Boolean(el.toggleServoMirror.checked) : true;
      const deg2 = mirror ? 180 - deg1 : deg1;
      syncManualServoDisplay(deg1, deg2);
      transport.sendCommand(buildServoCmd('manual', deg1, undefined, deg2));
    });
  }

  // ------------------------------------------------------------------
  // Modal de Calibração Guiada dos Servos
  // ------------------------------------------------------------------
  function getCalibLiveAngle() {
    const raw = el.calibInput ? Number(el.calibInput.value) : Number(el.calibSlider?.value ?? 90);
    return clamp(Math.round((Number.isFinite(raw) ? raw : 90) * 10) / 10, 0, 180);
  }

  function applyCalibLiveAngle(deg) {
    const clamped = clamp(Math.round(Number(deg) * 10) / 10, 0, 180);
    if (el.calibSlider) el.calibSlider.value = String(clamped);
    if (el.calibInput) el.calibInput.value = String(clamped);
    transport.sendCommand(buildServoCalibCmd('set', clamped));
  }

  function openCalibModal() {
    if (!el.calibModal) return;
    const cal = store.getState().telemetry?.servo?.calibration;
    if (cal && cal.enabled === false) {
      store.addLog('warn', 'SERVO', 'Serviço de calibração desativado no firmware (ENABLE_SERVO_CALIBRATION=0).');
      return;
    }
    calibSeenActive = false;
    el.calibModal.hidden = false;
    if (!cal?.active) {
      transport.sendCommand(buildServoCalibCmd('start'));
    } else {
      calibSeenActive = true;
    }
    widgets.render(store.getState());
  }

  function closeCalibModal(sendCancel = false) {
    if (!el.calibModal) return;
    if (sendCancel && store.getState().telemetry?.servo?.calibration?.active) {
      transport.sendCommand(buildServoCalibCmd('cancel'));
    }
    calibSeenActive = false;
    el.calibModal.hidden = true;
  }

  if (el.btnOpenCalib) {
    el.btnOpenCalib.addEventListener('click', openCalibModal);
  }
  if (el.btnCalibCancel) {
    el.btnCalibCancel.addEventListener('click', () => closeCalibModal(true));
  }
  if (el.calibModal) {
    el.calibModal.addEventListener('click', (e) => {
      if (e.target === el.calibModal) closeCalibModal(true);
    });
  }
  if (el.calibSlider) {
    el.calibSlider.addEventListener('input', () => {
      applyCalibLiveAngle(el.calibSlider.value);
    });
  }
  if (el.calibInput) {
    el.calibInput.addEventListener('input', () => {
      const val = Number(el.calibInput.value);
      if (!Number.isFinite(val)) return;
      const clamped = clamp(Math.round(val * 10) / 10, 0, 180);
      if (el.calibSlider) el.calibSlider.value = String(clamped);
      transport.sendCommand(buildServoCalibCmd('set', clamped));
    });
  }
  for (const deltaBtn of el.calibDeltaBtns) {
    deltaBtn.addEventListener('click', () => {
      const delta = Number(deltaBtn.dataset.calibDelta);
      if (!Number.isFinite(delta)) return;
      applyCalibLiveAngle(getCalibLiveAngle() + delta);
    });
  }
  if (el.btnCalibConfirm) {
    el.btnCalibConfirm.addEventListener('click', () => {
      transport.sendCommand(buildServoCalibCmd('confirm'));
    });
  }
  if (el.btnCalibReset) {
    el.btnCalibReset.addEventListener('click', () => {
      transport.sendCommand(buildServoCalibCmd('reset'));
      calibSeenActive = false;
      if (el.calibModal) el.calibModal.hidden = true;
    });
  }

  // ------------------------------------------------------------------
  // Gaveta do Simulador
  // ------------------------------------------------------------------
  function syncSimReadouts() {
    const cfg = simulator.getSimConfig();
    if (el.simScenario) el.simScenario.value = cfg.scenario;
    if (el.simDist) el.simDist.value = String(cfg.obstacleDistMm);
    if (el.valSimDist) el.valSimDist.textContent = `${Math.round(cfg.obstacleDistMm)} mm`;
    if (el.simCol) el.simCol.value = String(cfg.obstacleCol);
    if (el.valSimCol) el.valSimCol.textContent = `C${cfg.obstacleCol}`;
    if (el.simRow) el.simRow.value = String(cfg.obstacleRow);
    if (el.valSimRow) el.valSimRow.textContent = `L${cfg.obstacleRow}`;
    if (el.simEncoder) el.simEncoder.checked = Boolean(cfg.simulateEncoder);
  }

  if (el.btnToggleSim) {
    el.btnToggleSim.addEventListener('click', () => {
      const isOpen = Boolean(store.getState().ui.simPanelOpen);
      store.setUiConfig({ simPanelOpen: !isOpen });
    });
  }

  if (el.simScenario) {
    el.simScenario.addEventListener('change', () => {
      simulator.setSimConfig({ scenario: el.simScenario.value });
      syncSimReadouts();
      store.addLog('info', 'SIM', `Cenário alterado para '${el.simScenario.value}'.`);
    });
  }

  const onSimSliderChange = () => {
    const patch = {
      scenario: 'manual',
      obstacleDistMm: el.simDist ? Number(el.simDist.value) : HW_CONSTANTS.TOF_GROUND_REF_MM,
      obstacleCol: el.simCol ? Number(el.simCol.value) : 1,
      obstacleRow: el.simRow ? Number(el.simRow.value) : 1,
    };
    simulator.setSimConfig(patch);
    syncSimReadouts();
  };

  if (el.simDist) el.simDist.addEventListener('input', onSimSliderChange);
  if (el.simCol) el.simCol.addEventListener('input', onSimSliderChange);
  if (el.simRow) el.simRow.addEventListener('input', onSimSliderChange);

  if (el.simEncoder) {
    el.simEncoder.addEventListener('change', () => {
      const enabled = Boolean(el.simEncoder.checked);
      simulator.setSimConfig({ simulateEncoder: enabled });
      store.addLog('info', 'SIM', enabled ? 'Encoder simulado ativado (lockout dinâmico).' : 'Encoder simulado desativado (lockout fixo 20 ms).');
    });
  }

  // ------------------------------------------------------------------
  // Console de Logs
  // ------------------------------------------------------------------
  if (el.selectLogFilter) {
    el.selectLogFilter.addEventListener('change', scheduleRender);
  }
  if (el.btnClearLogs) {
    el.btnClearLogs.addEventListener('click', () => {
      store.clearLogs();
    });
  }

  // ------------------------------------------------------------------
  // Modal de Conexão
  // ------------------------------------------------------------------
  function getSelectedConnMode() {
    if (el.radioModeWs?.checked) return 'websocket';
    if (el.radioModeSerial?.checked) return 'webserial';
    return 'simulator';
  }

  function updateModalHint() {
    const mode = getSelectedConnMode();
    if (el.inputWsUrl) {
      el.inputWsUrl.disabled = mode !== 'websocket';
    }
    if (!el.connModalHint) return;
    if (mode === 'simulator') {
      el.connModalHint.textContent = 'Simulador local ativo a 15 Hz. Emula VL53L5CX, PCA9685 e Motor Shield L293D sem hardware.';
    } else if (mode === 'websocket') {
      el.connModalHint.textContent = 'Conecta via Wi-Fi ao servidor WebSocket embarcado no ESP32 (padrão SoftAP ws://192.168.4.1/ws).';
    } else {
      const hasSerial = typeof navigator !== 'undefined' && 'serial' in navigator;
      el.connModalHint.textContent = hasSerial
        ? 'WebSerial disponível. Ao aplicar, selecione a porta COM/USB do ESP32 (115200 baud).'
        : 'Este navegador não expõe navigator.serial. Use Chrome ou Edge via localhost ou HTTPS.';
    }
  }

  function openConnModal() {
    if (!el.connModal) return;
    const { mode, url } = store.getState().connection;
    if (el.radioModeSim) el.radioModeSim.checked = mode === 'simulator';
    if (el.radioModeWs) el.radioModeWs.checked = mode === 'websocket';
    if (el.radioModeSerial) el.radioModeSerial.checked = mode === 'webserial';
    if (el.inputWsUrl && url) el.inputWsUrl.value = url;
    updateModalHint();
    el.connModal.hidden = false;
  }

  function closeConnModal() {
    if (!el.connModal) return;
    el.connModal.hidden = true;
  }

  if (el.btnOpenConn) el.btnOpenConn.addEventListener('click', openConnModal);
  if (el.btnConnClose) el.btnConnClose.addEventListener('click', closeConnModal);
  if (el.connModal) {
    el.connModal.addEventListener('click', (e) => {
      if (e.target === el.connModal) closeConnModal();
    });
  }

  for (const radio of [el.radioModeSim, el.radioModeWs, el.radioModeSerial]) {
    if (radio) radio.addEventListener('change', updateModalHint);
  }

  if (el.btnConnApply) {
    el.btnConnApply.addEventListener('click', async () => {
      const mode = getSelectedConnMode();
      const url = el.inputWsUrl ? el.inputWsUrl.value.trim() : HW_CONSTANTS.WS_DEFAULT_URL;
      closeConnModal();
      await transport.connect(mode, { url });
    });
  }

  // ------------------------------------------------------------------
  // Modal de Configurações do Sistema
  // ------------------------------------------------------------------
  function syncDefaultSpeedUi(speed) {
    const clamped = clamp(Math.round(Number(speed)), 0, HW_CONSTANTS.MOTOR_PWM_MAX);
    if (el.sliderDefaultSpeed) {
      el.sliderDefaultSpeed.value = String(clamped);
    }
    if (el.valDefaultSpeed) {
      el.valDefaultSpeed.textContent = String(clamped);
    }
  }

  function setCfgFeedback(message, kind = 'info') {
    if (!el.cfgFeedback) return;
    el.cfgFeedback.textContent = message;
    el.cfgFeedback.classList.toggle('cfg-feedback-ok', kind === 'ok');
    el.cfgFeedback.classList.toggle('cfg-feedback-err', kind === 'err');
  }

  function renderNetSummary(net) {
    if (!el.cfgNetSummary) return;
    const apIpText = net?.ap_ip || '--';
    const staText = net?.sta_connected
      ? `Conectado (${net?.sta_ip || '--'})`
      : 'Desconectado';
    const mdnsText = net?.mdns || 'firmeza.local';

    el.cfgNetSummary.textContent = '';
    const items = [
      ['AP IP: ', apIpText],
      ['STA: ', staText],
      ['mDNS: ', mdnsText],
    ];
    for (const [label, val] of items) {
      const span = document.createElement('span');
      span.textContent = label;
      const strong = document.createElement('strong');
      strong.textContent = val;
      span.appendChild(strong);
      el.cfgNetSummary.appendChild(span);
    }
  }

  function populateConfigForm(config) {
    const wifi = config?.wifi || {};
    const motors = config?.motors || {};
    const servo = config?.servo || {};

    if (el.cfgApSsid) {
      el.cfgApSsid.value = wifi.ap_ssid || 'FirmezaTotal-AP';
    }
    if (el.cfgApPass) {
      el.cfgApPass.value = '';
      el.cfgApPass.placeholder = wifi.ap_has_password
        ? 'Senha salva (vazio mantém atual)'
        : 'Mín. 8 chars (vazio mantém/aberto)';
    }
    if (el.cfgApClearPass) {
      el.cfgApClearPass.checked = false;
    }
    if (el.cfgStaEnabled) {
      el.cfgStaEnabled.checked = Boolean(wifi.sta_enabled);
    }
    if (el.cfgStaSsid) {
      el.cfgStaSsid.value = wifi.sta_ssid || '';
    }
    if (el.cfgStaPass) {
      el.cfgStaPass.value = '';
      el.cfgStaPass.placeholder = wifi.sta_has_password
        ? 'Senha salva (vazio mantém atual)'
        : 'Mín. 8 chars (vazio mantém atual)';
    }
    if (el.cfgDefaultSpeed) {
      el.cfgDefaultSpeed.value = String(
        clamp(Math.round(motors.default_speed ?? HW_CONSTANTS.MOTOR_DEFAULT_SPEED), 0, 255)
      );
    }
    if (el.cfgServoMode) {
      el.cfgServoMode.value = servo.mode === 'manual' ? 'manual' : 'auto';
    }
    if (el.cfgServoInvert) {
      el.cfgServoInvert.checked = servo.invert !== false;
    }
    if (el.cfgServoMirror) {
      el.cfgServoMirror.checked = servo.mirror !== false;
    }
  }

  async function loadConfigModalData() {
    const { mode, url } = store.getState().connection;
    setCfgFeedback('Carregando configurações...', 'info');
    if (el.btnCfgReload) el.btnCfgReload.disabled = true;
    if (el.btnCfgSave) el.btnCfgSave.disabled = true;

    try {
      const [cfgRes, netRes] = await Promise.all([
        getSystemConfig({ mode, wsUrl: url, simulator, store }),
        getNetworkStatus({ mode, wsUrl: url }),
      ]);
      populateConfigForm(cfgRes.config);
      renderNetSummary(netRes);
      setCfgFeedback(
        cfgRes.source === 'esp32'
          ? 'Configurações carregadas do ESP32 (NVS).'
          : 'Configurações carregadas do armazenamento local (Simulador).',
        'info'
      );
    } catch (err) {
      setCfgFeedback(`Erro ao carregar configurações: ${err?.message || err}`, 'err');
    } finally {
      if (el.btnCfgReload) el.btnCfgReload.disabled = false;
      if (el.btnCfgSave) el.btnCfgSave.disabled = false;
    }
  }

  function openConfigModal() {
    if (!el.configModal) return;
    el.configModal.hidden = false;
    loadConfigModalData();
  }

  function closeConfigModal() {
    if (!el.configModal) return;
    el.configModal.hidden = true;
  }

  if (el.btnOpenConfig) el.btnOpenConfig.addEventListener('click', openConfigModal);
  if (el.btnCfgClose) el.btnCfgClose.addEventListener('click', closeConfigModal);
  if (el.btnCfgReload) el.btnCfgReload.addEventListener('click', loadConfigModalData);
  if (el.configModal) {
    el.configModal.addEventListener('click', (e) => {
      if (e.target === el.configModal) closeConfigModal();
    });
  }

  if (el.cfgApClearPass) {
    el.cfgApClearPass.addEventListener('change', () => {
      if (el.cfgApClearPass.checked && el.cfgApPass) {
        el.cfgApPass.value = '';
      }
    });
  }

  if (el.cfgApPass) {
    el.cfgApPass.addEventListener('input', () => {
      if (el.cfgApPass.value.length > 0 && el.cfgApClearPass) {
        el.cfgApClearPass.checked = false;
      }
    });
  }

  if (el.btnCfgSave) {
    el.btnCfgSave.addEventListener('click', async () => {
      const apSsid = el.cfgApSsid ? el.cfgApSsid.value.trim() : '';
      const apPass = el.cfgApPass ? el.cfgApPass.value : '';
      const clearApPass = Boolean(el.cfgApClearPass?.checked);
      const staEnabled = Boolean(el.cfgStaEnabled?.checked);
      const staSsid = el.cfgStaSsid ? el.cfgStaSsid.value.trim() : '';
      const staPass = el.cfgStaPass ? el.cfgStaPass.value : '';
      const rawSpeed = el.cfgDefaultSpeed ? Number(el.cfgDefaultSpeed.value) : NaN;
      const servoMode = el.cfgServoMode?.value === 'manual' ? 'manual' : 'auto';
      const servoInvert = Boolean(el.cfgServoInvert?.checked);
      const servoMirror = Boolean(el.cfgServoMirror?.checked);

      if (apSsid.length < 1 || apSsid.length > 32) {
        setCfgFeedback('Informe um SSID do SoftAP válido (1 a 32 caracteres).', 'err');
        return;
      }
      if (!clearApPass && apPass.length > 0 && (apPass.length < 8 || apPass.length > 63)) {
        setCfgFeedback('A senha do SoftAP deve ter entre 8 e 63 caracteres.', 'err');
        return;
      }
      if (staEnabled && (staSsid.length < 1 || staSsid.length > 32)) {
        setCfgFeedback('Informe um SSID da rede Wi-Fi (STA) válido (1 a 32 caracteres).', 'err');
        return;
      }
      if (staSsid.length > 32) {
        setCfgFeedback('O SSID da rede Wi-Fi (STA) deve ter no máximo 32 caracteres.', 'err');
        return;
      }
      if (staPass.length > 0 && (staPass.length < 8 || staPass.length > 63)) {
        setCfgFeedback('A senha da rede Wi-Fi (STA) deve ter entre 8 e 63 caracteres.', 'err');
        return;
      }
      if (!Number.isFinite(rawSpeed) || rawSpeed < 0 || rawSpeed > 255) {
        setCfgFeedback('A velocidade padrão deve ser um número entre 0 e 255.', 'err');
        return;
      }

      const defaultSpeed = Math.round(rawSpeed);
      const wifiPayload = {
        ap_ssid: apSsid,
        sta_enabled: staEnabled,
        sta_ssid: staSsid,
      };
      if (clearApPass) {
        wifiPayload.ap_password = '';
      } else if (apPass.length > 0) {
        wifiPayload.ap_password = apPass;
      }
      if (staPass.length > 0) {
        wifiPayload.sta_password = staPass;
      }

      const payload = {
        wifi: wifiPayload,
        motors: { default_speed: defaultSpeed },
        servo: { mode: servoMode, invert: servoInvert, mirror: servoMirror },
      };

      const { mode, url } = store.getState().connection;
      setCfgFeedback('Salvando configurações...', 'info');
      el.btnCfgSave.disabled = true;

      try {
        const res = await saveSystemConfig({ mode, wsUrl: url, simulator, store }, payload);
        const appliedSpeed = res.config?.motors?.default_speed ?? defaultSpeed;
        syncDefaultSpeedUi(appliedSpeed);
        populateConfigForm(res.config);

        if (mode === 'webserial') {
          transport.sendCommand(buildDefaultSpeedCmd(appliedSpeed));
        }

        if (!res.wifiReloading) {
          getNetworkStatus({ mode, wsUrl: url })
            .then(renderNetSummary)
            .catch(() => {});
        }

        const logMsg =
          res.source === 'esp32'
            ? `Configurações salvas no ESP32 (AP=${apSsid}, Vel=${appliedSpeed}, Servo=${servoMode}, Inv=${servoInvert}, Mir=${servoMirror}).`
            : `Configurações locais salvas (AP=${apSsid}, Vel=${appliedSpeed}, Servo=${servoMode}, Inv=${servoInvert}, Mir=${servoMirror}).`;
        store.addLog('info', 'CONFIG', logMsg);

        if (res.wifiReloading) {
          setCfgFeedback(
            'Configurações salvas no ESP32! O Wi-Fi está reiniciando com os novos parâmetros; reconecte se o IP ou SSID mudar.',
            'ok'
          );
        } else {
          setCfgFeedback(
            res.source === 'esp32'
              ? 'Configurações salvas na NVS do ESP32 com sucesso.'
              : 'Configurações salvas localmente e aplicadas ao simulador.',
            'ok'
          );
        }
      } catch (err) {
        setCfgFeedback(`Falha ao salvar: ${err?.message || err}`, 'err');
      } finally {
        el.btnCfgSave.disabled = false;
      }
    });
  }

  // ------------------------------------------------------------------
  // Boot inicial
  // ------------------------------------------------------------------
  syncSimReadouts();
  syncManualServoDisplay(90, 90);
  widgets.resize();
  widgets.render(store.getState());

  (async () => {
    try {
      const localRes = await getSystemConfig({ mode: 'simulator', simulator, store });
      simulator.applySystemConfig(localRes.config);
      syncDefaultSpeedUi(localRes.config?.motors?.default_speed ?? HW_CONSTANTS.MOTOR_DEFAULT_SPEED);
      if (localRes.config?.servo?.angle_deg !== undefined || localRes.config?.servo?.angle_deg_2 !== undefined) {
        syncManualServoDisplay(
          localRes.config?.servo?.angle_deg !== undefined ? Math.round(localRes.config.servo.angle_deg) : 90,
          localRes.config?.servo?.angle_deg_2 !== undefined ? Math.round(localRes.config.servo.angle_deg_2) : 90
        );
      }
    } catch {
      // Mantém defaults caso localStorage esteja indisponível
    }

    const probePromise = probeLocalEsp32Origin();
    await transport.connect('simulator');

    try {
      const probe = await probePromise;
      if (probe?.detected && probe.wsUrl) {
        const wsOk = await transport.connect('websocket', { url: probe.wsUrl });
        if (wsOk) {
          const espRes = await getSystemConfig({
            mode: 'websocket',
            wsUrl: probe.wsUrl,
            forceHttp: true,
          });
          syncDefaultSpeedUi(
            espRes.config?.motors?.default_speed ?? HW_CONSTANTS.MOTOR_DEFAULT_SPEED
          );
          store.addLog('info', 'CONFIG', 'ESP32 detectado na origem local; configurações sincronizadas.');
        }
      }
    } catch {
      // Permanece no simulador local se o probe ou carga HTTP falhar
    }
  })();
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', initApp, { once: true });
} else {
  initApp();
}
