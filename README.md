# FirmezaTotal

Firmware para ESP32 que acompanha objetos com um sensor de distancia ToF VL53L5X e aciona um servo por meio de um controlador PCA9685.

## Principais funcionalidades

- Leitura de distancia em uma matriz de 4x4 zonas do VL53L5X.
- Identificacao do objeto valido mais proximo, considerando os status de medicao 5 e 9.
- Ignora objetos a 1 metro ou mais.
- Conversao da coluna detectada em um angulo de servo:
  - coluna 0: 45 graus
  - coluna 1: 75 graus
  - coluna 2: 105 graus
  - coluna 3: 135 graus
- Controle de servo de 0 a 180 graus usando o PCA9685 no canal 0.
- Comunicacao I2C compartilhada com mutex do FreeRTOS.
- Tarefas independentes para leitura do sensor e acionamento do servo, fixadas no core 1 do ESP32.
- Delay de bloqueio ajustado pela velocidade do veiculo, de 500 ms parado a 20 ms em velocidades altas.
- Mensagens de inicializacao, deteccao e falha de hardware no monitor serial.

> **Estado atual da telemetria:** a variavel `currentVehicleSpeedKmH` existe para receber a velocidade do veiculo, mas ainda e inicializada e mantida em `0 km/h`. A integracao CAN ou outra fonte de telemetria precisa ser implementada separadamente.

## Hardware necessario

- Placa ESP32 compativel com o ambiente `esp32dev`.
- Sensor de distancia VL53L5X.
- Driver PWM PCA9685.
- Servo compativel com sinal de 50 Hz.
- Fonte de alimentacao adequada para o servo.
- Cabos para conexao I2C e, se necessario, GND comum entre os modulos.

### Conexoes I2C

| Sinal | ESP32 |
| --- | --- |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| GND | GND comum |

O firmware usa a frequencia I2C de 400 kHz. O PCA9685 deve estar no endereco `0x40`, que e o endereco padrao usado pelo codigo. O endereco do VL53L5X depende da placa/modulo utilizado e deve estar configurado para nao conflitar no barramento.

O servo deve ser conectado ao canal 0 do PCA9685. A alimentacao do servo deve ser fornecida pelo circuito apropriado do PCA9685, respeitando tensao, corrente e aterramento recomendados pelo fabricante.

## Requisitos de software

- Windows, Linux ou macOS.
- Visual Studio Code.
- Extensao PlatformIO IDE.
- Driver USB da placa ESP32, quando necessario.
- Cabo USB capaz de transmitir dados.

As bibliotecas abaixo sao instaladas automaticamente pelo PlatformIO:

- `SparkFun VL53L5X Arduino Library` `^1.0.3`
- `Adafruit PWM Servo Driver Library` `^3.0.1`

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

7. Grave o firmware na placa:

   ```bash
   pio run --target upload
   ```

   Se houver mais de uma porta serial, informe a porta manualmente, por exemplo:

   ```bash
   pio run --target upload --upload-port COM3
   ```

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
├── platformio.ini   # Placa, framework, velocidade serial e dependencias
├── src/
│   └── main.cpp     # Firmware principal
├── include/         # Headers do projeto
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
- **Servo sem movimento**: verifique a fonte externa do servo, o canal 0 e se o GND e comum ao ESP32.
- **Falha no upload**: confirme a porta serial, mantenha o ESP32 em modo de gravacao quando necessario e instale o driver USB adequado.
- **Nenhuma deteccao**: aproxime um objeto a menos de 1 metro e confira se o sensor esta fornecendo leituras validas.
- **Biblioteca VL53L5X nao encontrada**: a dependencia declarada no `platformio.ini` pode nao estar disponivel no registro atual do PlatformIO; nesse caso, instale uma versao compatível da biblioteca SparkFun ou atualize a dependencia e o include conforme a API do sensor utilizada.

## Licenca

Nenhuma licenca foi definida para este projeto ate o momento.