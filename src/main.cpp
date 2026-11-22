
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_PWMServoDriver.h>
#include <atomic>

// ------------------------------------------------------------------
// Configuração do sistema
// ------------------------------------------------------------------
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_CLOCK_SPEED 400000UL

#define PCA9685_ADDR  0x40
#define VL53L5CX_ADDR 0x29

// Recuperação do VL53L5CX
#define TOF_MAX_ERRORS 5     // leituras com erro consecutivas antes de reiniciar
#define TOF_STALE_MS   500   // sem nenhum frame válido por este tempo -> reiniciar
#define TOF_LPN_PIN    -1    // opcional: GPIO ligado ao LPn para reset por hardware (-1 = não usado)

// Servo
#define SERVO_FREQ 50
#define SERVO_MIN_US 1000   // Se o servo não percorrer os 180°, teste 500~2500
#define SERVO_MAX_US 2000
#define TARGET_SERVO_CHANNEL 0

// FreeRTOS
SemaphoreHandle_t i2cMutex;
QueueHandle_t angleQueue;

// ------------------------------------------------------------------
// Encoder / velocidade
// ------------------------------------------------------------------
// ATENÇÃO: GPIO34 é somente entrada e NÃO tem pull-up interno.
// Use pull-up externo (10k para 3V3) ou mude para um pino como o 27.
#define ENCODER_PIN 34
#define PULSES_PER_REV 20.0f
#define WHEEL_DIAMETER_M 0.065f

std::atomic<float> currentVehicleSpeedKmH(0.0f);

volatile uint32_t encoderPulseCount = 0;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR encoderISR() {
    portENTER_CRITICAL_ISR(&timerMux);
    encoderPulseCount++;
    portEXIT_CRITICAL_ISR(&timerMux);
}

void vSpeedCalculationTask(void *pvParameters) {
    const float wheelCircumference = PI * WHEEL_DIAMETER_M;
    const TickType_t samplingTicks = pdMS_TO_TICKS(250);

    TickType_t lastWake = xTaskGetTickCount();
    uint32_t lastMs = millis();

    for (;;) {
        vTaskDelayUntil(&lastWake, samplingTicks);

        uint32_t now = millis();
        float dt = (now - lastMs) / 1000.0f;
        lastMs = now;

        portENTER_CRITICAL(&timerMux);
        uint32_t pulses = encoderPulseCount;
        encoderPulseCount = 0;
        portEXIT_CRITICAL(&timerMux);

        if (dt <= 0.0f) continue;

        float revPerSec = (pulses / PULSES_PER_REV) / dt;
        float speedKmh = revPerSec * wheelCircumference * 3.6f;
        currentVehicleSpeedKmH.store(speedKmh);
    }
}

// ------------------------------------------------------------------
// Utilitários I2C
// ------------------------------------------------------------------
bool i2cPresent(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

void i2cScan() {
    Serial.println("Scan I2C:");
    for (uint8_t a = 1; a < 127; a++) {
        if (i2cPresent(a)) Serial.printf("  encontrado: 0x%02X\n", a);
    }
}

// Libera o barramento caso algum escravo esteja segurando o SDA em LOW
// (comum após mau contato no meio de uma transferência) e reinicia o Wire.
// Chamar com o i2cMutex em posse.
void i2cBusRecover() {
    Wire.end();
    pinMode(I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C_SCL_PIN, OUTPUT);
    digitalWrite(I2C_SCL_PIN, HIGH);
    for (int i = 0; i < 9 && digitalRead(I2C_SDA_PIN) == LOW; i++) {
        digitalWrite(I2C_SCL_PIN, LOW);
        delayMicroseconds(10);
        digitalWrite(I2C_SCL_PIN, HIGH);
        delayMicroseconds(10);
    }
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000UL);  // begin() do ToF sobe para 400 kHz
}

// ------------------------------------------------------------------
// PCA9685
// ------------------------------------------------------------------
class ServoController {
private:
    Adafruit_PWMServoDriver pwm;

    uint16_t usToTicks(uint16_t us) {
        return (uint16_t)((us * 4096UL) / (1000000UL / SERVO_FREQ));
    }

public:
    ServoController() : pwm(PCA9685_ADDR, Wire) {}

    // Chamar ANTES de criar as tasks (sem concorrência, não precisa de mutex)
    bool begin() {
        if (!i2cPresent(PCA9685_ADDR)) return false;

        pwm.begin();  // pode chamar Wire.begin() internamente e derrubar o clock
        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(SERVO_FREQ);
        delay(10);

        Wire.setClock(I2C_CLOCK_SPEED);
        return true;
    }

    // Chamar dentro das tasks (usa mutex)
    void setAngle(uint8_t channel, float angle) {
        if (angle < 0.0f) angle = 0.0f;
        if (angle > 180.0f) angle = 180.0f;

        uint16_t pulseUs = SERVO_MIN_US +
            (uint16_t)((angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
        uint16_t ticks = usToTicks(pulseUs);

        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100))) {
            pwm.setPWM(channel, 0, ticks);
            xSemaphoreGive(i2cMutex);
        }
    }
};

// ------------------------------------------------------------------
// VL53L5CX
// ------------------------------------------------------------------
class MatrixToFSensor {
private:
    SparkFun_VL53L5CX sensor;
    VL53L5CX_ResultsData measurementData;

    uint8_t  consecutiveErrors = 0;
    uint32_t lastFrameMs = 0;
    uint32_t recoveryCount = 0;

public:
    // Inicializa (ou reinicializa) o sensor. O upload de firmware leva ~1-3 s.
    // No setup() é chamado sem mutex; em recover() é chamado com o mutex em posse.
    bool begin() {
        if (TOF_LPN_PIN >= 0) {
            pinMode(TOF_LPN_PIN, OUTPUT);
            digitalWrite(TOF_LPN_PIN, HIGH);
            delay(10);
        }

        if (!i2cPresent(VL53L5CX_ADDR)) {
            Serial.println("ToF: sem ACK em 0x29");
            return false;
        }

        Serial.println("ToF: sensor.begin() (upload de firmware)...");
        if (!sensor.begin(VL53L5CX_ADDR, Wire)) {
            Serial.println("ToF: FALHOU em sensor.begin() -> I2C instavel ou alimentacao insuficiente");
            return false;
        }
        Serial.println("ToF: firmware carregado.");
        Wire.setClock(I2C_CLOCK_SPEED);

        if (!sensor.setResolution(VL53L5CX_RESOLUTION_4X4)) {
            Serial.println("ToF: FALHOU em setResolution()");
            return false;
        }
        if (!sensor.setRangingFrequency(15)) {
            Serial.println("ToF: FALHOU em setRangingFrequency()");
            return false;
        }
        if (!sensor.startRanging()) {
            Serial.println("ToF: FALHOU em startRanging()");
            return false;
        }

        consecutiveErrors = 0;
        lastFrameMs = millis();
        return true;
    }

    // true se houve erros demais ou o sensor parou de entregar frames
    bool needsRecovery() {
        return consecutiveErrors >= TOF_MAX_ERRORS ||
               (millis() - lastFrameMs) > TOF_STALE_MS;
    }

    // Reinicia o módulo: libera o barramento, (opcional) reset por LPn e recarrega o firmware.
    bool recover() {
        recoveryCount++;
        Serial.printf("ToF: erros consecutivos/sem dados -> reiniciando modulo (#%lu)...\n",
                      (unsigned long)recoveryCount);

        bool ok = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2000))) {
            i2cBusRecover();

            if (TOF_LPN_PIN >= 0) {
                digitalWrite(TOF_LPN_PIN, LOW);
                delay(20);
                digitalWrite(TOF_LPN_PIN, HIGH);
                delay(10);
            }

            ok = begin();
            xSemaphoreGive(i2cMutex);
        }

        consecutiveErrors = 0;
        lastFrameMs = millis();  // dá tempo ao sensor antes de reavaliar

        Serial.println(ok ? "ToF: reiniciado com sucesso." : "ToF: falha ao reiniciar, vai tentar de novo.");
        return ok;
    }

    bool readAndCalculateAngle(float &outAngle) {
        bool gotMutex = false;
        bool dataReady = false;
        bool readSuccess = false;

        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50))) {
            gotMutex = true;
            dataReady = sensor.isDataReady();
            if (dataReady) {
                readSuccess = sensor.getRangingData(&measurementData);
            }
            xSemaphoreGive(i2cMutex);
        }

        if (!gotMutex || !dataReady) return false;  // sem frame novo (normal a 15 Hz)

        if (!readSuccess) {
            consecutiveErrors++;  // frame pronto, mas a leitura I2C falhou
            return false;
        }

        consecutiveErrors = 0;
        lastFrameMs = millis();

        int minDistance = 9999;
        int closestColumn = -1;

        for (int x = 0; x < 4; x++) {
            for (int y = 0; y < 4; y++) {
                int index = y * 4 + x;
                uint8_t status = measurementData.target_status[index];
                int distance = measurementData.distance_mm[index];

                if ((status == 5 || status == 9) && distance > 0 && distance < minDistance) {
                    minDistance = distance;
                    closestColumn = x;
                }
            }
        }

        if (closestColumn != -1 && minDistance < 1000) {
            // Se o servo girar para o lado errado, use (3 - closestColumn)
            outAngle = 45.0f + (closestColumn * 30.0f);
            return true;
        }
        return false;
    }
};

// ------------------------------------------------------------------
// Tasks
// ------------------------------------------------------------------
ServoController servoCtrl;
MatrixToFSensor tofSensor;

void vSensorTask(void *pvParameters) {
    float targetAngle = 90.0f;

    for (;;) {
        if (tofSensor.needsRecovery()) {
            if (!tofSensor.recover()) {
                vTaskDelay(pdMS_TO_TICKS(1000));  // espera antes de nova tentativa
            }
            continue;
        }

        if (tofSensor.readAndCalculateAngle(targetAngle)) {
            xQueueOverwrite(angleQueue, &targetAngle);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void vServoTask(void *pvParameters) {
    servoCtrl.setAngle(TARGET_SERVO_CHANNEL, 90.0f);

    float receivedAngle;

    for (;;) {
        if (xQueueReceive(angleQueue, &receivedAngle, portMAX_DELAY)) {
            float speed = currentVehicleSpeedKmH.load();

            int delayMs = 500 - (int)(4.5f * speed);
            if (delayMs < 20) delayMs = 20;
            if (delayMs > 500) delayMs = 500;

            Serial.printf("Target: %.1f deg | Speed: %.1f km/h | Lockout: %d ms\n",
                          receivedAngle, speed, delayMs);

            servoCtrl.setAngle(TARGET_SERVO_CHANNEL, receivedAngle);
            vTaskDelay(pdMS_TO_TICKS(delayMs));

            xQueueReset(angleQueue);
        }
    }
}

// ------------------------------------------------------------------
// Setup
// ------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);

    // 100 kHz durante o upload de firmware do ToF; sobe para 400 kHz depois
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000UL);

    i2cMutex = xSemaphoreCreateMutex();
    angleQueue = xQueueCreate(1, sizeof(float));
    if (i2cMutex == NULL || angleQueue == NULL) {
        Serial.println("Erro na criacao dos primitivos FreeRTOS.");
        while (1) delay(1000);
    }

    i2cScan();  // deve listar 0x29 (ToF) e 0x40 (PCA9685)

    Serial.println("Inicializando VL53L5CX (carregando firmware, aguarde)...");
    if (!tofSensor.begin()) {
        Serial.println("VL53L5CX falhou (veja a mensagem acima).");
        while (1) delay(1000);
    }
    Serial.println("VL53L5CX OK.");

    if (!servoCtrl.begin()) {
        Serial.println("PCA9685 nao encontrado/inicializado. Verifique fiacao e alimentacao.");
        while (1) delay(1000);
    }
    Serial.println("PCA9685 OK.");

    pinMode(ENCODER_PIN, INPUT);  // pull-up externo no GPIO34
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING);

    xTaskCreatePinnedToCore(vServoTask,  "ServoTask",  4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(vSensorTask, "SensorTask", 8192, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(vSpeedCalculationTask, "SpeedTask", 2048, NULL, 1, NULL, 1);
}

void loop() {
    vTaskDelete(NULL);
}
