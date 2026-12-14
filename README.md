# FirmezaTotal

Sistema embarcado para ESP32 (`esp32dev`, Arduino + FreeRTOS) que integra sensoriamento de distância por matriz Time-of-Flight (**VL53L5CX** 4x4), acionamento de **dois servos sincronizados/espelhados** via **PCA9685**, controle de tração e direção via **Motor Shield L293D/L293DD**, e um **cockpit web 100% offline** gravado em **LittleFS** (`web/`) com telemetria a **15 Hz** por WebSocket, API HTTP REST e fallback via **USB WebSerial**.

---

## Principais Funcionalidades

- **Sensoriamento ToF 4x4 a 15 Hz (`VL53L5CX` @ `0x29`)**:
  - Leitura das 16 zonas de distância, filtrando apenas medições válidas (`target_status` em `{5, 6, 9, 10}` e `nb_target_detected > 0`).
  - Média aparada sobre os 16 pontos (`robustMinDistance()`, descartando 2 outliers baixos e 2 altos — `vals[2..13]`) com zonas ausentes substituídas por `TOF_MAX_DIST_MM = 50.0 mm` (referência de solo `25.0 mm`, diagnóstico `TOF_MIN_ACTIVE_ZONES = 2`).
  - Recuperação automática de módulo e barramento I2C (`i2cBusRecover`) após 5 erros consecutivos (`TOF_MAX_ERRORS`) ou 1500 ms sem novos frames (`TOF_STALE_MS`), com backoff exponencial progressivo até `12000 ms` (`TOF_MAX_STALE_BACKOFF_MS`) e `TOF_I2C_MAX_PACKET_SIZE = 128`.
- **Controle Duplo e Calibração Independente dos Servos (`PCA9685` @ `0x40`)**:
  - Acionamento simultâneo dos canais **0** (Servo 1) e **1** (Servo 2) sob um único lock do barramento I2C.
  - Mapeamento contínuo da faixa ativa **`0..50 mm`** (referência de solo `25 mm`) para altura normalizada (`0..1`), filtro exponencial EMA (`SERVO_SMOOTH_ALPHA = 0.85`) e interpolação independente entre limites calibrados (`S1: 180°..70°` = `2,2°/mm`, `S2: 90°..130°` = `0,8°/mm`).
  - Serviço de calibração guiada em 4 etapas (`ENABLE_SERVO_CALIBRATION = 1`: `s1_max` -> `s1_min` -> `s2_max` -> `s2_min`) acessível via cockpit web ou Serial (`cal`), além de controle manual independente (`angle_deg` e `angle_deg_2`), espelhamento opcional (`servo.mirror`, padrão `true`), inversão configurável (`servo.invert`, padrão `false`) e detecção automática de reset de prescaler no PCA9685.
- **Tração e Direção DC (`Motor Shield L293D/L293DD`)**:
  - Canal A para tração traseira (PWM 400 Hz, com pulso de partida *kick-start* de `180 PWM` por `80 ms` para vencer o atrito estático).
  - Canal B para atuador DC de direção dianteira, com **proteção térmica automática** após `3000 ms` contínuos em *hold*.
  - Rotinas de diagnóstico não-bloqueantes (`t`/`test` e `tr`/`rodas`), **Dead-Man Switch** de `500 ms` no WebSocket e **E-Stop atômico** (`g_estopRequested`).
- **Estimativa de Velocidade e Lockout Dinâmico (`ENABLE_SPEED_CALC`)**:
  - Quando desativado (`0`, padrão), o servo opera com delay de lockout fixo em `20 ms`.
  - Quando ativado (`1`), calcula a velocidade em `km/h` pelo modelo longitudinal de aceleração do Motor A (`SPEED_CALC_SOURCE_MOTOR = 1`) ou por encoder ótico no `GPIO 34` (`SPEED_CALC_SOURCE_ENCODER = 0`), ajustando dinamicamente o lockout entre `500 ms` (parado) e `20 ms` (alta velocidade).
- **Cockpit Web Offline + Persistência NVS**:
  - Interface web responsiva servida diretamente da flash do ESP32 (`LittleFS`), sem dependência de CDNs externas.
  - Modos de operação: **Wi-Fi WebSocket** (`ws://192.168.4.1/ws` ou `firmeza.local`), **USB WebSerial** (`115200` baud) e **Simulador Local** (*Digital Twin* fiel ao firmware).
  - Configurações de SoftAP, Wi-Fi STA, velocidade padrão e parâmetros do servo persistidas na NVS do ESP32 (`Preferences`, namespace `"firmeza"`).

---

## Arquitetura Dual-Core (FreeRTOS) e Watchdog

O firmware isola a pilha de rede das tarefas de tempo real e do barramento I2C entre os dois núcleos do ESP32:

| Núcleo | Tarefas / Componentes | Stack / Prioridade | Responsabilidade |
| :--- | :--- | :--- | :--- |
| **Core 1** | `vSensorTask` | `8192 B` / Prio `1` | Inicialização, leitura a 15 Hz e recuperação do VL53L5CX; publica ângulo filtrado em `angleQueue` (modo `auto`) e atualiza `TelemetrySnapshot`. |
| **Core 1** | `vServoTask` | `4096 B` / Prio `2` | Reconexão do PCA9685, arbitragem `AUTO`/`MANUAL`, escrita atômica nos canais 0 e 1, cálculo de `pulse_us`/`ticks` e aplicação de lockout. |
| **Core 1** | `vMotorControlTask` | `4096 B` / Prio `1` | Dona exclusiva do `MotorController`; processa `g_estopRequested`, Serial (`115200`), `motorCommandQueue`, Dead-Man Switch (500 ms) e timeout térmico (3000 ms). |
| **Core 1** | `vSpeedCalculationTask` | `4096 B` / Prio `1` | Opcional (`ENABLE_SPEED_CALC = 1`); integra velocidade estimada do Motor A (20 Hz) ou pulsos do encoder (`GPIO 34`, 250 ms). |
| **Core 0** | `AsyncWebServer` + `AsyncWebSocket` + `vWebTelemetryTask` | `6144 B` / Prio `1` | Wi-Fi SoftAP/STA, mDNS (`firmeza.local`), LittleFS, endpoints REST `/api/v1/*`, `/ws` e broadcast de telemetria (~15 Hz / `67 ms`), eventos assíncronos e reload Wi-Fi (debounce `450 ms`). |

### Sincronização e Confiabilidade

- **Ponte Core 0 <-> Core 1 (`include/app_bridge.h`, `src/app_bridge.cpp`)**:
  - `TelemetrySnapshot` e `SystemConfig` protegidos por spinlocks (`portMUX_TYPE` `telemetryMux` e `configMux`) para cópia rápida sem bloquear I/O.
  - `motorCommandQueue` (`8` slots `MotorCmd`): unifica comandos vindos do WebSocket, HTTP e Serial; `CMD_ESTOP` é inserido na frente da fila via `xQueueSendToFront`.
  - `webEventQueue` (`12` slots `WebEvent`): fila de eventos assíncronos (`info`, `warn`, `error`) drenada pelo `vWebTelemetryTask` para os clientes WebSocket.
  - **Regra de I2C**: Nenhuma callback HTTP/WS do Core 0 acessa `Wire`, `tofSensor` ou `servoCtrl` diretamente; o barramento I2C (`100 kHz`) pertence exclusivamente ao Core 1 sob `i2cMutex`.
- **Task Watchdog Timer (TWDT)**: configurado para **`20 s`** (`WDT_TIMEOUT_SECONDS = 20`, margem >2× acima do upload de firmware do VL53L5CX + gravação LittleFS/NVS), com reset explícito em todos os loops de espera e rotinas.
- **Diagnóstico de Reset**: verifica `esp_reset_reason()` no boot, alertando explicitamente em caso de `ESP_RST_BROWNOUT` ou `ESP_RST_TASK_WDT` e reportando o motivo na telemetria.

---

## Hardware Necessário e Ligações Elétricas

### Componentes

- Placa **ESP32** compatível com o ambiente `esp32dev`.
- Sensor de distância ToF **VL53L5CX** (matriz 4x4, endereço I2C `0x29`).
- Driver PWM **PCA9685** de 16 canais e 12 bits (endereço I2C `0x40`).
- **Dois servos** compatíveis com sinal PWM de `50 Hz` (`600..2400 µs`).
- **ESP8266 Motor Shield (DOIT NodeMCU ESP-12E L293D/L293DD)** conectado via jumpers.
- Fonte externa dedicada de **`5 V` a `6 V`** para os servos (`V+`/`GND` do PCA9685), dimensionada para o pico simultâneo dos dois servos.
- Bateria/fonte dedicada para os motores DC (`VM`/`GND` do Motor Shield).
- *(Opcional)* Encoder ótico no `GPIO 34` com resistor pull-up externo de `10 kΩ` para `3V3` (quando `ENABLE_SPEED_CALC = 1` e `SPEED_CALC_SOURCE = SPEED_CALC_SOURCE_ENCODER`).
- Cabos/jumpers garantindo **GND comum** entre ESP32, sensores, driver PWM, Motor Shield e fontes.

### Conexões I2C (`100 kHz`)

| Sinal | Pino ESP32 | Dispositivos no Barramento | Observação |
| :--- | :--- | :--- | :--- |
| `SDA` | `GPIO 21` | `VL53L5CX (0x29)` e `PCA9685 (0x40)` | Pull-ups I2C para `3V3`; clock de `100 kHz` para maior imunidade a ruído. |
| `SCL` | `GPIO 22` | `VL53L5CX (0x29)` e `PCA9685 (0x40)` | Recuperação automática por 9 pulsos de clock + STOP (`i2cBusRecover`). |
| `LPn` *(opcional)* | `TOF_LPN_PIN` (`-1`) | `VL53L5CX` | Desabilitado por padrão (`-1`); pode ser associado a um GPIO para reset por hardware. |
| `GND` | `GND` | Todos os módulos | Referência comum obrigatória. |

### Servos no PCA9685 (`0x40`)

- **Canal `0` (`TARGET_SERVO_CHANNEL`)**: Servo 1 (principal).
- **Canal `1` (`TARGET_SERVO_CHANNEL_2`)**: Servo 2 (por padrão espelhado: `180° - ângulo` do Servo 1; configurável na interface web).
- **Sinal PWM**: `50 Hz` (`SERVO_FREQ`), largura de pulso de `600 µs` (`0°`) a `2400 µs` (`180°`), resolução de 12 bits (`0..4095` ticks), oscilador interno configurado em `27 MHz`.
- **Alimentação dos servos**: conecte uma fonte externa regulada de `5 V` a `6 V` nos bornes `V+` / `GND` do PCA9685 (nunca alimente os servos pelo regulador `3V3` do ESP32 para evitar resets por *brownout*).

### Conexões do Motor Shield (ESP8266 L293D/L293DD via jumpers)

> **Importante:** **Não encaixe** o ESP32 diretamente no soquete do Motor Shield do ESP8266, pois a pinagem é incompatível e pode causar curto-circuito. Utilize jumpers apenas para os sinais necessários.

#### Sinais de controle (ESP32 -> Motor Shield)

Mapeamento validado na bancada para a placa **DOIT L293DD preta** (com `CA`/`CB` cruzados em relação a `PWMA`/`PWMB`):

| Função no Firmware | Canal / Pino no Shield | Pino ESP32 | Canal LEDC (`400 Hz`, 8 bits) |
| :--- | :--- | :--- | :--- |
| **Motor A** — Tração traseira (Velocidade) | `D2` (`PWMB`) | `GPIO 27` | Canal LEDC `0` |
| **Motor A** — Tração traseira (Sentido) | `D3` (`CA`) | `GPIO 26` | Digital (`HIGH` = frente, `LOW` = ré) |
| **Motor B** — Direção dianteira (Velocidade) | `D1` (`PWMA`) | `GPIO 25` | Canal LEDC `1` |
| **Motor B** — Direção dianteira (Lado) | `D4` (`CB`) | `GPIO 33` | Digital (`LOW` = esquerda, `HIGH` = direita) |

> Evite `GPIO 21`/`GPIO 22` (barramento I2C) e `GPIO 34–39` (pinos somente entrada sem pull-up interno; `GPIO 34` é reservado ao encoder).

#### Alimentação e ligações dos motores DC

- **GND comum**: interligue um pino `GND` do Motor Shield ao `GND` do ESP32 e das demais fontes (todos os `GND` do shield são ligados internamente).
- **Alimentação lógica do shield (`3V3` e `VIN`)**: esta versão do shield não possui regulador interno. Interligue o `3V3` do ESP32 ao `3V3` do shield (para alimentar o circuito inversor de direção) e mantenha `VIN` alimentado com `5 V` separados (ou feche o jumper `VM-VIN` apenas quando `VM <= 9 V`, ex.: `7,2 V` regulados; mantenha o pino `VIN` do ESP32 desconectado do shield).
- **Motores DC (`VM` / `GND`)**: conecte a bateria/fonte dos motores nos bornes `VM` (`+`) e `GND` (`-`) do shield.
- **Jumper `VM-VIN`**: **remova o jumper `VM-VIN`** se `VM` for maior que `9 V` (ex.: `12 V`), alimentando `VIN` do shield separadamente com `5 V` e mantendo o `VIN` do ESP32 isolado.
- **Saídas dos motores**:
  - **Bornes de tração (`PWMB`/`CA`)**: motor DC de tração traseira (frente e ré).
  - **Bornes de direção (`PWMA`/`CB`)**: atuador DC de direção dianteira de 2 fios (não é motor de passo nem servo de 3 fios; não conectar ao PCA9685).

---

## Lógica de Sensoriamento ToF, Servos e Velocidade

### 1. Aquisição e Filtragem ToF (`MatrixToFSensor`)

- Resolução `4x4` (`16` zonas) a `15 Hz`, com `TOF_I2C_MAX_PACKET_SIZE = 128` para acelerar transações no ESP32.
- Zonas válidas exigem `nb_target_detected[i] > 0` e `target_status[i]` em `{5, 6, 9, 10}`. Zonas inválidas são publicadas como `null` (`-1` internamente) e substituídas por `TOF_MAX_DIST_MM = 50.0 mm` no cálculo de altura.
- As leituras válidas são limitadas à faixa ativa `[0.0, 50.0] mm` (sensor montado a ~`25.0 mm` do solo plano, `TOF_GROUND_REF_MM`).
- `robustMinDistance()` ordena os 16 pontos em ordem crescente e calcula a **média aparada das 12 zonas centrais (`vals[2..13]`)**, descartando 2 outliers baixos e 2 outliers altos.

### 2. Mapeamento Altura -> Ângulos Independentes e Calibração

- Normalização linear na faixa de `50 mm` (`0.0..50.0 mm`):
  - `rawH = clamp((measuredDistMm - 0.0) / 50.0, 0.0, 1.0)`
  - Se `bridgeIsServoInverted()` for `true` (`false` por padrão): `rawH = 1.0 - rawH`.
- Suavização exponencial (EMA):
  - `filteredHeight = 0.85 * rawH + 0.15 * filteredHeight` (`SERVO_SMOOTH_ALPHA = 0.85`).
- **Interpolação independente por servo (`lerpClampedAngle`)**: cada canal interpola `filteredHeight` (`0..1`) entre seus próprios limites calibrados:
  - **Servo 1 (CH0)**: padrão `180.0°` (`s1_min_deg`) até `70.0°` (`s1_max_deg`) — `2,2°/mm`.
  - **Servo 2 (CH1)**: padrão `90.0°` (`s2_min_deg`) até `130.0°` (`s2_max_deg`) — `0,8°/mm`.
- **Calibração guiada em 4 etapas (`ENABLE_SERVO_CALIBRATION = 1`)**: percorre `s1_max` -> `s1_min` -> `s2_max` -> `s2_min` via cockpit web (`servo_calibration`) ou Serial (`cal`), salvando os novos limites na NVS (`s1_min`, `s1_max`, `s2_min`, `s2_max`, `srv_cal`).
- Modo **Manual**: `vSensorTask` continua lendo o ToF e atualizando a telemetria na UI normalmente; `vServoTask` aplica independentemente `angle_deg` (Servo 1) e `angle_deg_2` (Servo 2, ou `180° - angle_deg` quando espelhado).

### 3. Estimativa de Velocidade e Lockout do Servo

Quando `ENABLE_SPEED_CALC == 0` (padrão atual), o delay de lockout entre atualizações do servo é fixo em `20 ms` (`SERVO_FIXED_DELAY_MS`). Quando `ENABLE_SPEED_CALC == 1`:

- **Lockout dinâmico**: `delayMs = clamp(500 - (int)(4.5f * speedKmh), 20, 500)`.
- **Fonte 1 — Modelo longitudinal do Motor A (`SPEED_CALC_SOURCE_MOTOR = 1`, padrão quando habilitado)**:
  - Amostragem a `20 Hz` (`50 ms`).
  - Zona morta `45 PWM`, velocidade máxima estimada `12.5 km/h` em `PWM = 255`, constantes de tempo `tau_accel = 0.45 s`, `tau_decel = 0.30 s` e `tau_reverse_brake = 0.15 s`, zerando abaixo de `0.05 km/h`.
- **Fonte 2 — Encoder ótico (`SPEED_CALC_SOURCE_ENCODER = 0`)**:
  - Interrupção de borda de subida no `GPIO 34` com debounce de `200 µs`, `20` pulsos/revolução, diâmetro da roda `0.065 m` (`65 mm`) e janela de cálculo de `250 ms`.

---

## Controle de Motores, Proteções e Protocolo Serial (`115200` baud)

### Mecanismos de Proteção

| Proteção | Parâmetro / Limite | Comportamento |
| :--- | :--- | :--- |
| **Kick-Start (Motor A)** | `180 PWM` por `80 ms` (`MOTOR_A_KICK_MS`) | Aplicado apenas na partida a partir de `0` quando o alvo absoluto é `< 180`; monitora `g_estopRequested` a cada `20 ms`. |
| **Proteção Térmica (Motor B)** | `3000 ms` (`MOTOR_STEER_MAX_HOLD_MS`) | Se o Motor B permanecer energizado continuamente por 3 s, `checkSteeringTimeout()` centraliza (`B=0`), ativa `steer_cutoff = true` e exige zerar ou inverter o sentido antes de reenergizar. |
| **Dead-Man Switch (WebSocket)** | `500 ms` | Se o último comando ativo veio do WebSocket e passar > 500 ms sem `drive`/`ping` (ou se todos os clientes desconectarem), força `motorCtrl.stop()` e emite evento `warn`. |
| **E-Stop Atômico** | `g_estopRequested` | Acionado via Serial (`x`, `0`, `stop`, `Espaço`), WebSocket (`estop`) ou HTTP (`POST /api/v1/estop`); interrompe rotinas, limpa `motorCommandQueue` e zera `A=0, B=0`. |

### Comandos via Monitor Serial (`115200` baud, terminados por Enter)

| Comando | Argumentos | Ação |
| :--- | :--- | :--- |
| `w [0-255]` | Opcional (usa `defaultSpeed`) | Move para frente (`Motor A = +spd`, centraliza `B = 0`). |
| `s [0-255]` | Opcional (usa `defaultSpeed`) | Move para trás (`Motor A = -spd`, centraliza `B = 0`). |
| `a [0-255]` | Opcional (padrão `255`) | Esterça à esquerda (`Motor B = -spd`). |
| `d [0-255]` | Opcional (padrão `255`) | Esterça à direita (`Motor B = +spd`). |
| `c` | — | Centraliza direção (`Motor B = 0`). |
| `x` \| `0` \| `stop` | — | E-Stop: para ambos os motores (`A = 0, B = 0`) e limpa fila/rotinas. |
| `v <0-255>` | Obrigatório | Define `defaultSpeed` da tração (`Motor A`). |
| `ma <-255..255>` | Obrigatório | Controla apenas o Motor A. |
| `mb <-255..255>` | Obrigatório | Controla apenas o Motor B. |
| `m <A> <B>` | Obrigatórios (`-255..255`) | Controla simultaneamente Motor A e Motor B. |
| `t` \| `test [spd]` | Opcional (usa `defaultSpeed`) | Executa rotina completa em 5 etapas: frente `3 s` -> ré `3 s` -> para `0,5 s` -> direita `1 s` -> centro `0,5 s` -> esquerda `1 s` -> para. |
| `tr` \| `rodas [spd]` | Opcional (padrão `255`) | Executa rotina isolada de direção em 4 etapas: `+spd` `0,8 s` -> desligado `1,5 s` -> `-spd` `0,8 s` -> desligado `1,5 s`. |
| `cal [cmd]` | `start`, `<0..180>`, `ok`, `cancel`, `reset`, `status` | Controla a calibração guiada de 4 etapas dos servos (quando `ENABLE_SERVO_CALIBRATION == 1`). |
| `p` | — | Imprime status atual (`A`, `B` e `Vel padrao`). |
| `h` \| `?` | — | Exibe a lista de comandos no Serial. |

> Durante as rotinas `t` ou `tr`, enviar `'x'`, `'0'` ou `' '` (Espaço) pelo Serial — ou `estop` / `routine: "abort"` via Web — aborta imediatamente em ciclos de `50 ms`.

---

## Interface Web (Cockpit), Conectividade e APIs

O diretório `web/` contém uma aplicação modular **ES Modules** pura (HTML5, CSS3, Canvas 2D), sem frameworks externos ou CDNs, gravada na partição **LittleFS** do ESP32.

### Modos de Conexão e Acesso

1. **Wi-Fi SoftAP (Padrão)**: conecte-se à rede **`FirmezaTotal-AP`** (aberta por padrão; configurável) e acesse `http://192.168.4.1` ou `http://firmeza.local` (mDNS). WebSocket em `ws://192.168.4.1/ws`.
2. **Wi-Fi STA (Opcional)**: habilitável no modal **Configurações** (`WIFI_AP_STA`), permitindo acesso simultâneo pela rede local sem perder o SoftAP.
3. **USB WebSerial (Fallback com JSON bidirecional)**: disponível na barra **Conexão** (`115200` baud) para controle, calibração e telemetria a 15 Hz via cabo USB sem Wi-Fi (`webServerHandleSerialJsonLine`). Requer navegador baseado em Chromium em contexto seguro (`localhost` ou HTTPS).
4. **Simulador Local (*Digital Twin* Offline)**: simula o VL53L5CX, filtro EMA, PCA9685 duplo, L293D (com kick-start e corte térmico de 3 s), rotinas e encoder a 15 Hz, com cenários `Onda Automática (C0↔C3)`, `Obstáculo Manual`, `Ruído 1 Pixel` e `Caminho Livre`.

### Painéis do Cockpit

- **Controle do Veículo**: joystick 2D (mouse/touch), D-pad (`W`/`A`/`S`/`D`/`C`), atalhos de teclado (`WASD`, Setas, `C`, `Espaço`/`X`), modo *Cruise* (travar comando), slider de velocidade padrão, medidores bidirecionais de PWM (com badge de *Kick-Start*), barra de proteção térmica da direção e botões de rotinas (`t`, `tr`, `Abortar`).
- **Sensor ToF 4x4**: grade térmica 4x4 com distância em `mm` e status por célula, distância mínima aparada, contagem de zonas válidas, recuperações I2C e barra de proximidade (`0–50 mm`, referência de solo `25 mm`).
- **Ação dos Servos**: mostrador semicircular Canvas para Servo 1 (CH0) e Servo 2 (CH1), exibição de ângulos, `pulse_us`, `ticks`, alvo bruto de ambos os servos e lockout; alternância `Automático ToF` / `Manual` (ângulos independentes para Servo 1 e Servo 2), assistente de calibração guiada em 4 etapas, switch de espelhamento, slider `0°–180°` e presets (`45°`, `75°`, `90°`, `105°`, `135°`).
- **Telemetria Temporal & Sistema**: gráfico histórico (últimos `120` pontos) de distância ToF e ângulo do servo, velocidade (`km/h`), uptime, heap livre, motivo do último reset e clock I2C.
- **Console de Eventos e Comandos**: log em tempo real (até `150` entradas) com filtro por `Todos`, `Comandos`, `Alertas / Erros` e `Informativos`.
- **Modais de Conexão e Configurações**: troca entre Simulador / WebSocket / WebSerial e edição de SoftAP, STA, velocidade padrão, modo inicial, inversão e espelhamento dos servos (salvos na NVS via `/api/v1/config` ou em `localStorage` no modo Simulador).

### Resumo dos Endpoints HTTP REST e WebSocket

- **HTTP REST (porta `80`, `Cache-Control: no-store`)**:
  - `GET /api/v1/status` — snapshot completo de telemetria + estado de rede (`ap_ssid`, `ap_ip`, `sta_connected`, `sta_ip`, `mdns`, `littlefs_ok`, `ws_clients`).
  - `GET /api/v1/config` — lê configuração atual da NVS/runtime (`wifi`, `motors.default_speed`, `servo`).
  - `POST /api/v1/config` — atualiza parcialmente ou totalmente as configurações, persiste na NVS e agenda reload Wi-Fi se credenciais mudarem (payload máximo `1536` bytes).
  - `POST /api/v1/estop` — parada de emergência redundante via HTTP (`speed_a = 0, speed_b = 0`).
- **WebSocket (`ws://<ip>/ws`, payload máximo `1024` bytes)**:
  - **ESP32 -> Web**: `telemetry` (~15 Hz, incluindo `servo.raw_target_deg_2` e `servo.calibration`), `event` (`info`/`warn`/`error`), `pong`, `ack`.
  - **Web -> ESP32**: `drive`, `estop`, `set_default_speed`, `routine` (`test` | `rodas` | `abort`), `servo` (`mode`, `angle_deg`, `angle_deg_2`, `mirror`), `servo_calibration` (`start` | `set` | `confirm` | `cancel` | `reset`), `ping`.

> A especificação canônica completa de schemas JSON, faixas de valores e garantias FreeRTOS está documentada em [web-firmware-interfaces.md](file:///c:/Projetos/FirmezaTotal/.agents/rules/web-firmware-interfaces.md).

---

## Requisitos de Software, Compilação e Execução

### Pré-requisitos

- **Windows, Linux ou macOS**.
- **Visual Studio Code** com a extensão **PlatformIO IDE** (ou PlatformIO Core CLI `pio`).
- Driver USB adequado para a placa ESP32 (ex.: CP210x / CH340) e cabo USB de dados.

### Dependências (`platformio.ini`)

Instaladas automaticamente pelo PlatformIO durante a compilação:

- `adafruit/Adafruit PWM Servo Driver Library @ ^3.0.1`
- `sparkfun/SparkFun VL53L5CX Arduino Library @ ^1.0.3`
- `esp32async/AsyncTCP @ ^3.6.1`
- `esp32async/ESPAsyncWebServer @ ^3.12.1`
- `bblanchon/ArduinoJson @ ^7.4.3`

### Compilar e Gravar no ESP32

1. Clone ou abra o repositório na pasta raiz (`FirmezaTotal`).
2. Conecte o ESP32 via USB.
3. Compile o firmware:

   ```bash
   pio run
   ```

4. Grave **tanto o firmware quanto o sistema de arquivos `LittleFS` (`web/`)**:

   ```bash
   pio run --target upload
   pio run --target uploadfs
   ```

   Se houver mais de uma porta serial conectada, especifique a porta com `--upload-port`:

   ```bash
   pio run --target upload --upload-port COM3
   pio run --target uploadfs --upload-port COM3
   ```

5. Abra o monitor serial a `115200` baud:

   ```bash
   pio device monitor --baud 115200
   ```

### Testar o Cockpit Localmente sem ESP32 (Modo Simulador)

Como o cockpit usa ES Modules (`<script type="module">`), sirva a pasta `web/` por HTTP local em vez de abrir `index.html` via `file://`:

```bash
cd web
python -m http.server 8080
```

Depois acesse `http://localhost:8080` no navegador. O cockpit inicia automaticamente no modo **Simulador** (ou permite conectar via **WebSerial** / **WebSocket** a um ESP32).

---

## Estrutura do Projeto

```text
FirmezaTotal/
├── platformio.ini                       # Config PlatformIO (esp32dev, LittleFS data_dir=web, lib_deps)
├── README.md                            # Documentação principal do projeto
├── FirmezaTotal - Projeto de Hardware.pptx  # Apresentação de hardware do projeto
├── include/
│   ├── README                           # Documentação dos headers e arquitetura da ponte
│   ├── app_bridge.h                     # Contratos FreeRTOS Core 0 <-> Core 1, NVS e TelemetrySnapshot
│   └── web_server.h                     # Interface de inicialização do servidor HTTP/WS e reload Wi-Fi
├── src/
│   ├── main.cpp                         # Firmware principal (ToF, PCA9685, Motor Shield, tasks Core 1)
│   ├── app_bridge.cpp                   # Implementação da ponte thread-safe, filas e Preferences (NVS)
│   └── web_server.cpp                   # AsyncWebServer, LittleFS, REST /api/v1/*, /ws e tarefa Core 0
├── web/                                 # Aplicação web offline gravada no LittleFS
│   ├── index.html                       # Estrutura do cockpit, painéis e modais
│   ├── favicon.svg                      # Ícone da aplicação
│   ├── css/
│   │   └── styles.css                   # Tema escuro responsivo, grid do cockpit e componentes UI
│   └── js/
│       ├── app.js                       # Controlador principal, joystick 2D, teclado, eventos e modais
│       ├── api.js                       # Cliente HTTP REST (/api/v1/*) e fallback localStorage
│       ├── protocol.js                  # Constantes de hardware e builders/parsers JSON <-> Serial
│       ├── simulator.js                 # Simulador Digital Twin 15 Hz fiel ao firmware
│       ├── store.js                     # Store reativo de telemetria, histórico (120 pts) e logs (150)
│       ├── transport.js                 # Abstração Simulador / WebSocket / WebSerial com throttle/deadman
│       └── widgets.js                   # Renderizadores DOM e Canvas 2D (ToF 4x4, gauge duplo, gráfico)
├── lib/
│   └── README                           # Guia de bibliotecas privadas e inventário de dependências
└── test/
    └── README                           # Guia de testes unitários e de bancada (PlatformIO Test Runner)
```

---

## Parâmetros e Flags de Compilação (`src/main.cpp`)

| Macro | Valor Padrão | Descrição |
| :--- | :--- | :--- |
| `I2C_SDA_PIN` / `I2C_SCL_PIN` | `21` / `22` | Pinos do barramento I2C. |
| `I2C_CLOCK_SPEED` | `100000UL` | Frequência do barramento I2C (`100 kHz`). |
| `VL53L5CX_ADDR` / `PCA9685_ADDR` | `0x29` / `0x40` | Endereços I2C do sensor ToF e do driver PWM. |
| `TOF_MAX_ERRORS` / `TOF_STALE_MS` | `5` / `1500` | Limites antes de acionar `recover()` no VL53L5CX (backoff máximo `TOF_MAX_STALE_BACKOFF_MS = 12000` ms). |
| `TOF_I2C_MAX_PACKET_SIZE` | `128` | Tamanho de pacote I2C no ESP32 (reduz transações no upload do VL53L5CX). |
| `TOF_GROUND_REF_MM` | `25.0f` | Altura nominal de referência do sensor em relação ao solo plano (`mm`). |
| `TOF_MIN_DIST_MM` / `TOF_MAX_DIST_MM` | `0.0f` / `50.0f` | Faixa ativa simétrica de altura da suspensão (`mm`). |
| `TOF_MIN_ACTIVE_ZONES` | `2` | Mínimo de referência para diagnósticos de zonas válidas. |
| `ENABLE_SERVO` | `1` | Ativa (`1`) ou desativa (`0`) o PCA9685 e `vServoTask`. |
| `ENABLE_SERVO_CALIBRATION` | `1` | Ativa (`1`) ou desativa (`0`) o serviço de calibração guiada dos servos. |
| `ENABLE_MOTORS` | `1` | Ativa (`1`) ou desativa (`0`) o Motor Shield e `vMotorControlTask`. |
| `ENABLE_SPEED_CALC` | `0` | Ativa (`1`) cálculo de velocidade e lockout dinâmico `20..500 ms`. |
| `SPEED_CALC_SOURCE` | `SPEED_CALC_SOURCE_MOTOR` (`1`) | Seleciona estimativa pelo Motor A (`1`) ou encoder no `GPIO 34` (`0`). |
| `ENABLE_RESULTS_PRINT` | `0` | Habilita prints periódicos da matriz 4x4 e ângulos no Serial (`300 ms`). |
| `SERVO_MIN_ANGLE_DEG` / `SERVO_MAX_ANGLE_DEG` | `10.0f` / `170.0f` | Faixa de referência padrão (na operação atual cada servo usa seus limites calibrados `s1_min..s1_max` e `s2_min..s2_max`). |
| `SERVO_MIN_US` / `SERVO_MAX_US` | `600` / `2400` | Limites de pulso PWM a `50 Hz` (`SERVO_FREQ`). |
| `SERVO_SMOOTH_ALPHA` | `0.85f` | Fator do filtro EMA aplicado à altura normalizada. |
| `MOTOR_DEFAULT_SPEED` | `100` | Velocidade padrão inicial da tração (`0..255`). |
| `MOTOR_A_KICK_SPEED` / `MOTOR_A_KICK_MS` | `180` / `80` | Pulso de partida do Motor A ao sair do repouso. |
| `MOTOR_STEER_MAX_HOLD_MS` | `3000` | Timeout térmico de proteção do Motor B (`0` desativa). |
| `WDT_TIMEOUT_SECONDS` | `20` | Timeout do Task Watchdog Timer. |

---

## Comportamento durante a Inicialização

No `setup()`, o firmware executa em ordem:

1. Inicializa `Serial` (`115200` baud), verifica `esp_reset_reason()` e inicia `Wire` em `100 kHz`.
2. Cria `i2cMutex`, `serialMutex`, `angleQueue` e inicializa a ponte/NVS (`bridgeInit()`).
3. Executa `i2cScan()` (esperado listar `0x29` e `0x40`).
4. Tenta inicializar o VL53L5CX até `3` vezes (`BOOT_INIT_RETRIES`, realizando upload de firmware interno e `i2cBusRecover` em caso de falha). Se falhar, delega novas tentativas à `vSensorTask`.
5. Se `ENABLE_SERVO == 1`, tenta inicializar o PCA9685 até `3` vezes; se falhar, delega reconexão periódica à `vServoTask`.
6. Se `ENABLE_MOTORS == 1`, inicializa os pinos e canais LEDC do Motor Shield, aplica `default_speed` salvo na NVS e imprime o menu de comandos seriais.
7. Configura o TWDT (`20 s`), cria as tasks no **Core 1** (`vServoTask`, `vMotorControlTask`, `vSensorTask` e opcionalmente `vSpeedCalculationTask`) e chama `webServerInit()` (que monta LittleFS, sobe SoftAP/STA, mDNS `firmeza.local`, REST/WS e cria `vWebTelemetryTask` no **Core 0**).

---

## Solução de Problemas

- **Página exibindo *"Interface Web nao encontrada no LittleFS"* (`404`)**: o firmware subiu, mas os arquivos de `web/` não foram gravados na flash. Execute `pio run --target uploadfs`.
- **`AVISO: ESP32 reiniciou por BROWNOUT`**: queda de tensão na alimentação durante pico de corrente dos servos ou motores. Use fonte externa dedicada (`5–6 V`) para `V+` do PCA9685 e garanta `GND` comum com o ESP32.
- **`ToF: sem ACK em 0x29` ou falha em `sensor.begin()`**: confira `SDA = GPIO 21`, `SCL = GPIO 22`, alimentação `3V3` estável do módulo VL53L5CX e qualidade dos jumpers.
- **`PCA9685 reset detectado (queda de tensao); reinicializando.`**: o prescaler do PCA9685 voltou ao padrão por brownout no driver PWM; verifique capacitância/corrente da fonte dos servos.
- **Servos não se movem**: verifique se `ENABLE_SERVO` está em `1`, se os servos estão nos canais `0` e `1` do PCA9685, se há `5–6 V` em `V+` e se o cockpit não está travado em modo **Manual** em um ângulo fixo.
- **Direção (Motor B) para após 3 segundos**: comportamento esperado da proteção térmica (`MOTOR_STEER_MAX_HOLD_MS = 3000`). Solte o comando (`B = 0`) ou inverta a direção para rearmar.
- **WebSerial não aparece ou falha no navegador**: a Web Serial API exige navegador baseado em Chromium (Chrome/Edge) e contexto seguro (`http://localhost` ou `https://`), além do monitor serial do PlatformIO estar fechado para liberar a porta COM.
- **Biblioteca VL53L5X/dependências não encontradas**: confirme conexão à internet na primeira compilação do PlatformIO para baixar os pacotes listados em `platformio.ini`.

---

## Licença

Nenhuma licença foi definida para este projeto até o momento.
