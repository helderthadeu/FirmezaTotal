---
description: "Especificação das interfaces de comunicação, protocolo WebSocket/REST/Serial e sincronização FreeRTOS entre o firmware ESP32 FirmezaTotal e a aplicação web."
trigger: always_on
---

# Especificação de Interfaces Firmware <-> Web (FirmezaTotal)

Este documento define o contrato canônico de comunicação, os endpoints HTTP/WebSocket, as estruturas FreeRTOS de sincronização e o mapeamento de compatibilidade serial entre o firmware ESP32 (`src/main.cpp`) e a aplicação web (`web/`).

---

## 1. Arquitetura de Conectividade ESP32 <-> Web

| Camada | Especificação | Observações Operacionais |
| :--- | :--- | :--- |
| **Wi-Fi SoftAP (Padrão)** | SSID `FirmezaTotal-AP`, IP `192.168.4.1/24` | Canal padrão 1/6, sem dependência de roteador externo em campo. |
| **Wi-Fi STA (Opcional)** | Configurável via `/api/v1/config` (NVS/Preferences) | Modo `WIFI_AP_STA` quando habilitado; fallback automático para AP isolado se falhar associação. |
| **mDNS** | Hostname `firmeza.local` (`http://firmeza.local`) | Ativo em AP e STA para descoberta sem IP fixo. |
| **HTTP Estático (Porta 80)** | `AsyncWebServer` servindo `web/` via `LittleFS` ou `PROGMEM` | **100% offline-ready**: proibido depender de CDNs externos (JS/CSS/fontes locais em `web/`). |
| **WebSocket Full-Duplex** | `ws://<ip>/ws` (padrão `ws://192.168.4.1/ws`) | Canal primário: telemetria a **15 Hz** (~66 ms) e comandos de controle em tempo real. |
| **USB WebSerial (Fallback)** | `115200` baud, `8N1` | Compatível com `vMotorSerialTask` (`Serial` UART0) para bancada, diagnóstico e controle sem Wi-Fi. |

---

## 2. Contrato WebSocket JSON v1 (`ws://<ip>/ws`)

Todos os payloads são objetos JSON UTF-8 contendo obrigatoriamente o campo discriminador `"type"`.

### 2.1 Mensagens ESP32 -> Web

#### A) `telemetry` (15 Hz — schema canônico)

```json
{
  "type": "telemetry",
  "ts": 124580,
  "tof": {
    "ok": true,
    "addr": "0x29",
    "hz": 15,
    "zones_mm": [210, 195, 180, null, 205, 160, 142, 190, 215, 155, 138, 185, 220, 200, 175, 212],
    "zones_status": [5, 5, 5, 255, 5, 6, 5, 5, 5, 5, 9, 5, 5, 5, 10, 5],
    "valid_zones": 15,
    "min_dist_mm": 145.0,
    "errors": 0,
    "recoveries": 0,
    "stale_ms": 18
  },
  "servo": {
    "enabled": true,
    "ok": true,
    "addr": "0x40",
    "channel": 0,
    "channel_2": 1,
    "mirror": true,
    "mode": "auto",
    "raw_target_deg": 124.5,
    "current_deg": 124.5,
    "pulse_us": 1845,
    "ticks": 377,
    "raw_target_deg_2": 55.5,
    "current_deg_2": 55.5,
    "pulse_us_2": 1155,
    "ticks_2": 236,
    "lockout_ms": 20,
    "calibration": {
      "enabled": true,
      "calibrated": false,
      "active": false,
      "step": "idle",
      "step_index": 0,
      "active_servo": 0,
      "target_height": "none",
      "live_angle_deg": 90.0,
      "s1_min_deg": 180.0,
      "s1_max_deg": 70.0,
      "s2_min_deg": 90.0,
      "s2_max_deg": 130.0
    }
  },
  "motors": {
    "enabled": true,
    "speed_a": 100,
    "speed_b": 0,
    "default_speed": 100,
    "kick_active": false,
    "steer_hold_ms": 0,
    "steer_max_hold_ms": 3000,
    "steer_cutoff": false,
    "routine": "none"
  },
  "vehicle": {
    "speed_calc_enabled": false,
    "speed_kmh": 0.0,
    "pulses_total": 0
  },
  "system": {
    "uptime_ms": 124580,
    "rssi_dbm": -52,
    "free_heap": 198432,
    "reset_reason": "POWERON",
    "latency_ms": 12
  }
}
```

Regras de preenchimento do schema `telemetry`:
- `ts`: `millis()` (`uptime_ms`) no instante da geração do frame.
- `tof.addr`: constante `"0x29"` (`VL53L5CX_ADDR`); `hz`: `15`.
- `tof.zones_mm`: array fixo de **16** elementos (`int | null`). Zonas com status inválido (`status` fora de `{5, 6, 9, 10}`) ou `nb_target_detected == 0` devem enviar `null`.
- `tof.zones_status`: array fixo de **16** `uint8` (`target_status[0..15]`).
- `tof.valid_zones`: contagem de zonas válidas (`0..16`); referência de corte mínimo `TOF_MIN_ACTIVE_ZONES = 2`.
- `tof.min_dist_mm`: saída da média aparada sobre os 16 pontos (`robustMinDistance()`), com zonas ausentes substituídas por `TOF_MAX_DIST_MM = 50.0` (referência de solo `25.0 mm`, faixa `[0.0, 50.0]`).
- `servo.addr`: `"0x40"` (`PCA9685_ADDR`); `channel`: `0` (`TARGET_SERVO_CHANNEL`); `channel_2`: `1` (`TARGET_SERVO_CHANNEL_2`).
- `servo.enabled` / `motors.enabled` / `vehicle.speed_calc_enabled`: refletem `ENABLE_SERVO`, `ENABLE_MOTORS`, `ENABLE_SPEED_CALC`.
- `servo.mode`: `"auto"` | `"manual"`; `servo.mirror`: booleano; em modo `"auto"`, cada servo interpola independentemente a altura normalizada (`0..1`) entre `s1_min_deg..s1_max_deg` e `s2_min_deg..s2_max_deg` definidos pelo serviço de calibração (`ENABLE_SERVO_CALIBRATION`).
- `servo.pulse_us` / `pulse_us_2` e `servo.ticks` / `ticks_2`: calculados segundo `SERVO_MIN_US = 600`, `SERVO_MAX_US = 2400`, `SERVO_FREQ = 50` Hz (12 bits `0..4095`).
- `servo.lockout_ms`: `SERVO_FIXED_DELAY_MS` (`20`) quando `ENABLE_SPEED_CALC == 0`, ou lockout dinâmico `20..500 ms` quando `ENABLE_SPEED_CALC == 1`.
- `motors.speed_a` / `speed_b`: `-255..255`; `default_speed`: `0..255` (`MOTOR_DEFAULT_SPEED = 100`).
- `motors.kick_active`: `true` durante o pulso de partida `MOTOR_A_KICK_MS = 80` (`MOTOR_A_KICK_SPEED = 180`).
- `motors.steer_max_hold_ms`: `3000` (`MOTOR_STEER_MAX_HOLD_MS`); `steer_cutoff`: `true` quando `checkSteeringTimeout()` desenergizou o Motor B.
- `motors.routine`: `"none"` | `"test"` | `"rodas"`.

#### B) `event` (Assíncrono sob demanda)

```json
{
  "type": "event",
  "ts": 124610,
  "level": "warn",
  "source": "tof",
  "message": "ToF: recuperando modulo (#1) | motivo: sem novos frames (stale)"
}
```
- `level`: `"info"` | `"warn"` | `"error"`.
- `source`: ex. `"tof"`, `"servo"`, `"motors"`, `"wifi"`, `"system"`.

#### C) `pong` (Resposta imediata a `ping`)

```json
{
  "type": "pong",
  "client_ts": 1730000123456,
  "server_ts": 124650
}
```

#### D) `ack` (Confirmação de comando recebido)

```json
{
  "type": "ack",
  "seq": 42,
  "ok": true,
  "cmd": "drive"
}
```
Em caso de falha, inclui `"ok": false` e `"error": "<motivo>"` (campo `error` opcional e omitido quando `ok == true`).

---

### 2.2 Mensagens Web -> ESP32

| `type` | Payload JSON | Faixas / Valores Válidos | Comportamento Esperado |
| :--- | :--- | :--- | :--- |
| `drive` | `{"type":"drive","motor_a":120,"motor_b":-255,"seq":42}` | `motor_a`, `motor_b`: `-255..255`; `seq`: `uint32` | Atualiza tração (A) e direção (B) na fila de motores; realimenta o timer do Dead-Man Switch. |
| `estop` | `{"type":"estop"}` | — | **Prioridade máxima**: seta flag atômica `estopRequested`, aborta rotina ativa e força `motorCtrl.stop()` (`A=0, B=0`). |
| `set_default_speed` | `{"type":"set_default_speed","speed":140}` | `speed`: `0..255` | Chama `motorCtrl.setDefaultSpeed(speed)` e responde `ack`. |
| `routine` | `{"type":"routine","name":"test","speed":100}` | `name`: `"test"` \| `"rodas"` \| `"abort"`; `speed`: `0..255` | Inicia rotina não-bloqueante equivalente a `t`/`tr` ou aborta rotina em andamento (`"abort"`). |
| `servo` | `{"type":"servo","mode":"manual","angle_deg":90.0,"angle_deg_2":90.0,"mirror":true}` | `mode`: `"auto"` \| `"manual"`; `angle_deg`, `angle_deg_2`: `0..180`; `mirror` (opcional): `bool` | Em `"auto"`, `vSensorTask` volta a alimentar `angleQueue`; em `"manual"`, fixa `angle_deg` (Servo 1) e `angle_deg_2` (Servo 2) independentemente. |
| `servo_calibration` | `{"type":"servo_calibration","action":"start"\|"set"\|"confirm"\|"cancel"\|"reset","angle_deg":90.0}` | `action`: string; `angle_deg` (`0..180` quando `action=="set"`) | Controla a calibração guiada de 4 etapas (`s1_max` -> `s1_min` -> `s2_max` -> `s2_min`) quando `ENABLE_SERVO_CALIBRATION == 1`. |
| `ping` | `{"type":"ping","client_ts":1730000123456}` | `client_ts`: inteiro ms | Responde imediatamente com `pong` e renova heartbeat do Dead-Man Switch. |

---

## 3. Endpoints HTTP REST Complementares

Todos os endpoints respondem `application/json; charset=utf-8` com `Cache-Control: no-store`.

| Método e Rota | Finalidade | Request / Response |
| :--- | :--- | :--- |
| `GET /api/v1/status` | Snapshot JSON completo para polling, boot inicial ou diagnóstico sem WebSocket. | Retorna objeto compatível com o frame `telemetry` acrescido de metadados de rede (`ap_ssid`, `ap_ip`, `sta_connected`, `sta_ip`, `mdns`). |
| `GET /api/v1/config` | Lê configuração persistida/atual do sistema. | Retorna `{"wifi":{"ap_ssid":"FirmezaTotal-AP","sta_enabled":false,"sta_ssid":""},"motors":{"default_speed":100},"servo":{"mode":"auto","angle_deg":90,"angle_deg_2":90,"invert":false,"mirror":true,"s1_min_deg":180,"s1_max_deg":70,"s2_min_deg":90,"s2_max_deg":130,"calibrated":false,"calibration_enabled":true}}`. |
| `POST /api/v1/config` | Atualiza parâmetros de Wi-Fi STA/AP, `default_speed`, `servo.mode`, ângulos manuais, `invert`, `mirror` e limites `s1_min_deg`..`s2_max_deg`. | Aceita JSON parcial ou completo com os campos acima; aplica em runtime e persiste em NVS (`Preferences`), retornando `200 OK` com a config efetiva. Alteração de credenciais Wi-Fi pode agendar reconexão/restart controlado. |
| `POST /api/v1/estop` | Parada de emergência redundante via HTTP (fallback caso o WebSocket esteja congestionado). | Sem body obrigatório; aciona `estopRequested = true` imediatamente e retorna `200 OK` com `{"ok":true,"speed_a":0,"speed_b":0}`. |

---

## 4. Interfaces Internas C++ / FreeRTOS para Futura Integração em `src/main.cpp`

A camada web será adicionada ao firmware preservando determinismo de barramento I2C e proteção contra watchdog (`WDT_TIMEOUT_SECONDS = 20`).

### 4.1 Isolamento de Núcleos (Core Pinning)

| Núcleo | Componentes / Tasks | Justificativa |
| :--- | :--- | :--- |
| **Core 0** | Stack Wi-Fi (`lwIP`), `AsyncWebServer`, `AsyncWebSocket`, mDNS, Task de broadcast `telemetry` (15 Hz) | Isola interrupções de RF, alocação de buffers TCP/JSON e I/O de rede para não bloquear o barramento I2C. |
| **Core 1** | `vSensorTask`, `vServoTask`, `MotorControlTask` (evolução de `vMotorSerialTask`), `vSpeedCalculationTask`, barramento I2C (`100 kHz` com `i2cMutex`) | Mantém leitura do VL53L5CX (15 Hz), escrita no PCA9685 e proteção de motores determinísticas e sem jitter; evita timeout do `TWDT`. |

> **Regra de I2C**: Nenhuma callback HTTP/WS do Core 0 pode chamar `Wire`, `tofSensor` ou `servoCtrl` diretamente. Toda leitura vai via `TelemetrySnapshot` e todo comando de servo vai via `ServoOverrideState` / `angleQueue`.

### 4.2 `TelemetrySnapshot` Thread-Safe

Estrutura compartilhada sem bloqueio de I/O entre Core 1 (produtores) e Core 0 (consumidor REST/WS):
- **Mecanismo**: struct plana `TelemetrySnapshot` protegida por `portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED` (`taskENTER_CRITICAL` / `taskEXIT_CRITICAL` apenas para cópia de memória em microssegundos) **ou** `xQueueOverwrite` em fila de 1 elemento (`sizeof(TelemetrySnapshot)`).
- **Produtores (Core 1)**:
  - `MatrixToFSensor` (`vSensorTask`): atualiza `zones_mm[16]`, `zones_status[16]`, `valid_zones`, `min_dist_mm`, `errors`, `recoveries`, `lastFrameMs`.
  - `ServoController` (`vServoTask`): atualiza `ok`, `mode`, `raw_target_deg`, `current_deg`, `pulse_us`, `ticks`, `lockout_ms`.
  - `MotorController` (`MotorControlTask`): atualiza `speed_a`, `speed_b`, `default_speed`, `kick_active`, `steer_hold_ms`, `steer_cutoff`, `routine`.
  - `vSpeedCalculationTask`: atualiza `currentVehicleSpeedKmH` e contador atômico de pulsos totais.
- **Consumidor (Core 0)**: lê uma cópia local consistente a 15 Hz para serializar o frame `telemetry` e responder `GET /api/v1/status`.

### 4.3 `MotorCommandQueue` e `estopRequested`

Unifica comandos vindos de `Serial` (`vMotorSerialTask`) e `AsyncWebSocket` / HTTP em uma única task consumidora dona exclusiva de `motorCtrl` no Core 1:
- **Fila**: `QueueHandle_t motorCommandQueue = xQueueCreate(8, sizeof(MotorCmd));`
- **Tipos de comando (`MotorCmd`)**: `CMD_DRIVE(motor_a, motor_b, seq, source)`, `CMD_SET_DEFAULT_SPEED(speed)`, `CMD_ROUTINE(name, speed)`, `CMD_CENTER`, `CMD_ESTOP`.
- **Prioridade Máxima de Emergência**:
  - `std::atomic<bool> estopRequested{false};`
  - Ao receber `estop` via WS ou `POST /api/v1/estop`, a callback marca `estopRequested.store(true)` imediatamente e envia `CMD_ESTOP` com `xQueueSendToFront` (ou notificação direta `xTaskNotifyGive`).
  - A task consumidora verifica `estopRequested` a cada ciclo (inclusive dentro de `motorTestDelayMs`), executa `motorCtrl.stop()`, limpa rotinas ativas e zera a fila pendente.
  - Em rotinas (`test` / `rodas`), substituir o loop bloqueante de `checkMotorAbortSerial()` por checagem conjunta de `Serial` + `estopRequested` + `motorCommandQueue` a cada passo de `50 ms` com `esp_task_wdt_reset()`.

### 4.4 `ServoOverrideState` (`AUTO` vs `MANUAL`)

Controla a arbitragem entre o mapeamento automático do VL53L5CX e o controle manual pela interface web:
- Estado protegido por `std::atomic` ou mutex dedicado:
  - `mode`: `ServoMode::AUTO` (padrão) ou `ServoMode::MANUAL`.
  - `manualAngleDeg`: último ângulo solicitado pelo usuário (`0.0f..180.0f`).
- **Comportamento**:
  - Em `AUTO`: `vSensorTask` continua publicando em `angleQueue` via `xQueueOverwrite`; `vServoTask` aplica suavização (`SERVO_SMOOTH_ALPHA = 0.85f`) e envia ao PCA9685.
  - Em `MANUAL`: `vSensorTask` continua atualizando o `TelemetrySnapshot` do ToF normalmente (telemetria visual permanece viva na UI), mas não sobrescreve o alvo do servo (ou `vServoTask` ignora `angleQueue` e aplica `manualAngleDeg` diretamente ao PCA9685).

### 4.5 Dead-Man Switch e Proteção Térmica

| Proteção | Timeout | Gatilho | Ação |
| :--- | :--- | :--- | :--- |
| **Dead-Man Switch (WebSocket)** | `500 ms` | Ausência de pacote `drive` ou `ping` com cliente WS ativo em condução, **ou** evento `WS_EVT_DISCONNECT` do cliente controlador | Força `motorCtrl.stop()` (`A=0, B=0`), aborta movimento remoto e emite `event` (`level: "warn"`, `source: "motors"`). |
| **Proteção Térmica da Direção** | `3000 ms` (`MOTOR_STEER_MAX_HOLD_MS`) | `currentSpeedB != 0` contínuo no Motor B (`checkSteeringTimeout()`) | Chama `motorCtrl.centerSteering()` (`B=0`), marca `steer_cutoff = true` na telemetria e emite `event` de proteção. |

---

## 5. Compatibilidade com Protocolo Serial Atual (`115200` baud)

Quando a interface web operar em fallback **USB WebSerial** (`115200` baud, `8N1`), deve traduzir as ações da UI diretamente para os comandos já implementados em `handleMotorCommand()` de `vMotorSerialTask`:

| Ação Web | Comando Serial Equivalente | Observação em `src/main.cpp` |
| :--- | :--- | :--- |
| `drive(A, B)` | `m <A> <B>\n` | `A` e `B` inteiros em `-255..255`. |
| `estop` | `x\n` | Equivalente a `0\n` ou `stop\n`; durante rotinas de teste, enviar `'x'`, `'0'` ou `' '` aborta imediatamente (`checkMotorAbortSerial`). |
| `center` | `c\n` | Centraliza direção (`motorCtrl.centerSteering()`, `B=0`). |
| `set_default_speed(s)` | `v <s>\n` | Define `defaultSpeed` (`0..255`). |
| `routine(test, s)` | `t <s>\n` | Omissão de `s` usa `defaultSpeed`. |
| `routine(rodas, s)` | `tr <s>\n` | Omissão de `s` usa `MOTOR_STEERING_SPEED` (`255`). |
| `status` | `p\n` | Imprime `[Motor] Status: A=..., B=... \| Vel padrao=...`. |

Comandos auxiliares preservados para console serial: `w [0-255]`, `s [0-255]`, `a [0-255]`, `d [0-255]`, `ma <-255..255>`, `mb <-255..255>`, `cal [start|<0..180>|ok|cancel|reset|status]` (quando `ENABLE_SERVO_CALIBRATION == 1`), `h` / `?`.

---

## 6. Dependências PlatformIO & Estado de Implementação

### 6.1 `platformio.ini` (Implementado e Ativo)

Bibliotecas configuradas em `lib_deps`:
- `esp32async/ESPAsyncWebServer @ ^3.12.1` (servidor HTTP + WebSocket assíncrono no Core 0)
- `esp32async/AsyncTCP @ ^3.6.1` (camada TCP assíncrona para ESP32)
- `bblanchon/ArduinoJson @ ^7.4.3` (serialização/deserialização v1 de telemetria, config e comandos)
- `LittleFS` (nativo do framework Arduino-ESP32 servindo `web/` offline)

Configuração de build/particionamento ativa em `platformio.ini`:
- `[platformio] data_dir = web`
- `board_build.filesystem = littlefs`
- `board_build.partitions = default.csv`

Módulos implementados no firmware:
- `include/app_bridge.h` + `src/app_bridge.cpp`: `TelemetrySnapshot`, `MotorCommandQueue`, `g_estopRequested`, `ServoOverrideState`, `webEventQueue`, persistência NVS (`Preferences` namespace `"firmeza"`).
- `include/web_server.h` + `src/web_server.cpp`: Wi-Fi SoftAP/STA, mDNS `firmeza.local`, LittleFS, endpoints REST `/api/v1/*`, WebSocket `/ws` e `WebTelemetryTask` (15 Hz) no Core 0.

### 6.2 Nota Técnica — `src/main.cpp` (`SERVO_MAX_ANGLE_DEG`) — Resolvido

> **Resolvido na integração**: Em `src/main.cpp`, `#define SERVO_MAX_ANGLE_DEG` foi corrigido de `1700.0f` para `170.0f`, alinhado à faixa útil `10.0f..170.0f` (`160°`, ~`8°/cm` em `20 cm`), e `INVERT_SERVO_DIRECTION` agora é consultado dinamicamente em runtime via `bridgeIsServoInverted()`.
