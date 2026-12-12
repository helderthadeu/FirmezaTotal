# FirmezaTotal

Firmware para ESP32 que acompanha objetos com um sensor de distancia ToF VL53L5X e aciona dois servos sincronizados (com suporte a espelhamento) por meio de um controlador PCA9685.

## Principais funcionalidades

- Leitura de distancia em uma matriz de 4x4 zonas do VL53L5X.
- Identificacao do objeto valido mais proximo, considerando os status de medicao 5 e 9.
- Ignora objetos a 1 metro ou mais.
- Conversao da coluna detectada em um angulo de servo:
  - coluna 0: 45 graus
  - coluna 1: 75 graus
  - coluna 2: 105 graus
  - coluna 3: 135 graus
- Controle de dois servos de 0 a 180 graus usando o PCA9685 nos canais 0 (Servo 1) e 1 (Servo 2, espelhado por padrao via `180° - angulo`).
- Comunicacao I2C compartilhada com mutex do FreeRTOS.
- Tarefas independentes para leitura do sensor e acionamento do servo, fixadas no core 1 do ESP32.
- Delay de bloqueio ajustado pela velocidade do veiculo, de 500 ms parado a 20 ms em velocidades altas.
- Mensagens de inicializacao, deteccao e falha de hardware no monitor serial.

> **Estado atual da telemetria:** a variavel `currentVehicleSpeedKmH` existe para receber a velocidade do veiculo, mas ainda e inicializada e mantida em `0 km/h`. A integracao CAN ou outra fonte de telemetria precisa ser implementada separadamente.

## Hardware necessario

- Placa ESP32 compativel com o ambiente `esp32dev`.
- Sensor de distancia VL53L5X.
- Driver PWM PCA9685.
- Dois servos compativeis com sinal de 50 Hz.
- ESP8266 Motor Shield (NodeMCU ESP-12E L293D/L293DD), conectado por jumpers (opcional para tracao com motores DC).
- Fonte de alimentacao adequada para o servo e bateria/fonte dedicada para os motores DC (`VM`).
- Cabos/jumpers para conexao I2C, sinais do Motor Shield e GND comum entre os modulos.

### Conexoes I2C

| Sinal | ESP32 |
| --- | --- |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| GND | GND comum |

O firmware usa a frequencia I2C de 100 kHz para maior imunidade a ruido na protoboard. O PCA9685 deve estar no endereco `0x40`, que e o endereco padrao usado pelo codigo. O endereco do VL53L5X depende da placa/modulo utilizado e deve estar configurado para nao conflitar no barramento.

Os servos devem ser conectados aos canais **0** (Servo 1) e **1** (Servo 2) do PCA9685. Por padrao, o Servo 2 opera espelhado (`180° - angulo` do Servo 1, configuravel na interface web). A alimentacao dos servos deve ser fornecida por uma fonte externa adequada (`5 V` a `6 V` nos bornes `V+` / `GND` do PCA9685) dimensionada para o pico de corrente simultaneo dos dois servos, mantendo o GND comum ao ESP32.

### Conexoes do Motor Shield (ESP8266 L293D via jumpers)

> **Importante:** nao encaixe o ESP32 diretamente no soquete do Motor Shield do ESP8266, pois a pinagem e diferente e pode causar curto-circuito. Utilize jumpers para conectar apenas os pinos necessarios.

#### Sinais de controle (ESP32 -> Motor Shield)

> Mapeamento validado na bancada para esta placa DOIT L293DD preta (com `CA`/`CB` cruzados em relacao a `PWMA`/`PWMB`):

| Funcao no firmware | Pino no Motor Shield | ESP32 |
| --- | --- | --- |
| Tracao traseira — Velocidade (`Motor A`) | `D2` (`PWMB`) | `GPIO 27` |
| Tracao traseira — Direcao (`Motor A`) | `D3` (`CA`) | `GPIO 26` |
| Direcao dianteira — Velocidade (`Motor B`) | `D1` (`PWMA`) | `GPIO 25` |
| Direcao dianteira — Lado (`Motor B`) | `D4` (`CB`) | `GPIO 33` |

> Evite `GPIO 21`/`GPIO 22` (barramento I2C) e `GPIO 34-39` (somente entrada; `GPIO 34` e reservado para o encoder quando `ENABLE_SPEED_CALC` estiver ativo).

#### Alimentacao e motores DC

- **GND comum:** interligue um pino `GND` do Motor Shield ao `GND` do ESP32 e das demais fontes. Todos os pinos `GND` do shield sao interligados internamente; uma vez estabelecido o `GND` comum, os demais pinos `GND` nao precisam ser ligados.
- **Alimentacao logica do shield (`3V3` e `VIN`):** esta versao do shield nao possui regulador interno. Interligue o pino `3V3` do ESP32 ao pino `3V3` do shield (para alimentar o circuito inversor de direcao) e mantenha `VIN` alimentado com `5 V` separados (ou feche o jumper `VM-VIN` apenas quando `VM <= 9 V`, ex.: `7,2 V` regulados; mantenha o pino `VIN` do ESP32 desconectado do shield).
- **Motores DC (`VM` / `GND`):** ligue a bateria/fonte dos motores nos bornes `VM` (`+`) e `GND` (`-`) do shield.
- **Jumper `VM-VIN`:** **remova o jumper `VM-VIN`** se `VM` for maior que `9 V` (ex.: `12 V`), alimentando `VIN` do shield separadamente com `5 V` e mantendo o `VIN` do ESP32 isolado.
- **Saidas dos motores (conforme ligacao atual na bancada):**
  - **Bornes de tracao (`PWMB`/`CA`):** motor DC de tracao traseira (frente e re).
  - **Bornes de direcao (`PWMA`/`CB`):** motor DC de direcao dianteira (atuador de 2 fios, vermelho e preto; nao e motor de passo nem servo de 3 fios, portanto nao deve ser ligado ao PCA9685).
  - **Servos de 3 fios (se utilizados):** conectados nos canais 0 (Servo 1) e 1 (Servo 2) do PCA9685.

#### Comandos de teste dos motores via Serial

Com `ENABLE_MOTORS = 1`, o monitor serial (115200 baud) aceita comandos manuais (`w`, `s`, `a`, `d`, `c`, `x`, `ma`, `mb`, `m`, `v`, `p`, `h`) e duas rotinas de teste:

- `t` ou `test [0-255]`: rotina completa usando o Canal A para tracao (padrao PWM `100`, com pulso breve de partida `MOTOR_A_KICK_MS` de `80 ms` em `180` para vencer o atrito estatico no chao: frente 3 s, re 3 s, para 0,5 s) e o Canal B para direcao (padrao PWM `255`: direita 1 s, centro 0,5 s, esquerda 1 s e encerra).
- `tr` ou `rodas [0-255]`: teste isolado das rodas dianteiras no Canal B (pulso positivo 0,8 s, pausa 1,5 s para observar retorno ao centro, pulso negativo 0,8 s, pausa 1,5 s e encerra; padrao PWM `255`).
- **Parada de emergencia e protecao termica:** enviar `x`, `0` ou `Espaco` interrompe imediatamente as rotinas `t` e `tr`; em comandos manuais de direcao (`a`/`d`/`mb`/`m`), o Motor B e desenergizado automaticamente apos `3 s` (`MOTOR_STEER_MAX_HOLD_MS`) para evitar aquecimento em *stall*.

## Requisitos de software

- Windows, Linux ou macOS.
- Visual Studio Code.
- Extensao PlatformIO IDE.
- Driver USB da placa ESP32, quando necessario.
- Cabo USB capaz de transmitir dados.

As bibliotecas abaixo sao instaladas automaticamente pelo PlatformIO:

- `SparkFun VL53L5CX Arduino Library` `^1.0.3`
- `Adafruit PWM Servo Driver Library` `^3.0.1`
- `esp32async/AsyncTCP` `^3.6.1`
- `esp32async/ESPAsyncWebServer` `^3.12.1`
- `bblanchon/ArduinoJson` `^7.4.3`

## Como executar

1. Instale o Visual Studio Code e a extensao PlatformIO IDE.
2. Clone ou abra este repositorio no Visual Studio Code.
3. Conecte o ESP32 ao computador por USB.
4. Confira as conexoes do VL53L5X, PCA9685 e servo.
5. Abra o terminal na pasta do projeto.
6. Compile o firmware:

   ```bash
   pio run
   ```

7. Grave o firmware e a interface web (`LittleFS` em `web/`) na placa:

   ```bash
   pio run --target upload
   pio run --target uploadfs
   ```

   Se houver mais de uma porta serial, informe a porta manualmente, por exemplo:

   ```bash
   pio run --target upload --upload-port COM3
   pio run --target uploadfs --upload-port COM3
   ```

   Após gravar, conecte-se ao Wi-Fi `FirmezaTotal-AP` e acesse `http://192.168.4.1` ou `http://firmeza.local` (ou utilize o modo **WebSerial** via cabo USB a `115200` baud). Configuracoes de Wi-Fi AP/STA, velocidade padrao e inversao/modo do servo podem ser ajustadas diretamente no modal **Configuracoes** da interface web e sao persistidas na NVS do ESP32.

8. Abra o monitor serial a 115200 baud:

   ```bash
   pio device monitor --baud 115200
   ```

Tambem e possivel executar a compilacao, o upload e o monitor pelos botoes da interface do PlatformIO no Visual Studio Code.

## Comportamento durante a inicializacao

Ao iniciar, o firmware cria os recursos de sincronizacao do FreeRTOS e inicia duas tarefas:

- `SensorTask`: inicializa o VL53L5X e publica novos angulos detectados.
- `ServoTask`: inicializa o PCA9685, centraliza o servo em 90 graus e aplica os angulos recebidos.

Se algum dispositivo nao for encontrado, a tarefa correspondente exibe uma mensagem de erro e tenta inicializar novamente a cada segundo.

Mensagens esperadas no monitor serial incluem:

```text
VL53L5X Initialized.
PCA9685 Initialized. Center position.
Target: 105.0 deg | Speed: 0.0 km/h | Lockout Delay: 500 ms
```

## Estrutura do projeto

```text
.
├── platformio.ini   # Placa, framework, LittleFS (web/) e dependencias
├── include/
│   ├── app_bridge.h # Ponte FreeRTOS Core 0 <-> Core 1 e persistencia NVS
│   └── web_server.h # Servidor HTTP REST, LittleFS e WebSocket (Core 0)
├── src/
│   ├── main.cpp     # Tasks de sensores, servo e motores (Core 1)
│   ├── app_bridge.cpp
│   └── web_server.cpp
├── web/             # Cockpit web offline-ready gravado em LittleFS
├── lib/             # Bibliotecas privadas do projeto
└── test/            # Espaco reservado para testes PlatformIO
```

## Ajustes e extensoes

Os principais parametros estao no inicio de `src/main.cpp`, incluindo:

- GPIOs I2C e frequencia do barramento.
- Frequencia do servo e limites de pulso.
- Canal do PCA9685.
- Resolucao e frequencia de medicao do VL53L5X.
- Distancia maxima de deteccao e angulos associados as colunas.

Para integrar a velocidade real do veiculo, atualize `currentVehicleSpeedKmH` a partir da tarefa ou driver de telemetria escolhido, garantindo que o acesso continue thread-safe.

## Solucao de problemas

- **`VL53L5X Init Failed. Retrying...`**: verifique alimentacao, GND, SDA, SCL e o endereco I2C do sensor.
- **`PCA9685 Init Failed. Retrying...`**: verifique alimentacao, conexao I2C e o endereco `0x40`.
- **Servos sem movimento**: verifique a fonte externa dos servos nos bornes `V+` do PCA9685, os canais 0 e 1 e se o GND e comum ao ESP32.
- **Falha no upload**: confirme a porta serial, mantenha o ESP32 em modo de gravacao quando necessario e instale o driver USB adequado.
- **Nenhuma deteccao**: aproxime um objeto a menos de 1 metro e confira se o sensor esta fornecendo leituras validas.
- **Biblioteca VL53L5X nao encontrada**: a dependencia declarada no `platformio.ini` pode nao estar disponivel no registro atual do PlatformIO; nesse caso, instale uma versao compatível da biblioteca SparkFun ou atualize a dependencia e o include conforme a API do sensor utilizada.

## Licenca

Nenhuma licenca foi definida para este projeto ate o momento.