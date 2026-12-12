#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_PWMServoDriver.h>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "app_bridge.h"
#include "web_server.h"

// ------------------------------------------------------------------
// Configuração do sistema
// ------------------------------------------------------------------
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_CLOCK_SPEED 100000UL

#define PCA9685_ADDR  0x40
#define VL53L5CX_ADDR 0x29

// Recuperação e boot
#define TOF_MAX_ERRORS      5     // leituras com erro consecutivas antes de reiniciar
#define TOF_STALE_MS        1500  // sem nenhum frame válido por este tempo -> reiniciar
#define TOF_LPN_PIN         -1    // opcional: GPIO ligado ao LPn para reset por hardware (-1 = não usado)
#define BOOT_INIT_RETRIES   3     // tentativas iniciais no setup() antes de delegar às tasks
#define WDT_TIMEOUT_SECONDS 10    // timeout do Task Watchdog Timer (acima do upload de firmware do ToF)

// Flags de recursos / logs
#define ENABLE_SERVO             1   // 0 = desativa PCA9685/servos; 1 = ativa
#define ENABLE_MOTORS            1   // 0 = desativa Motor Shield (L293D); 1 = ativa
#define ENABLE_SPEED_CALC        0   // 1 = usa velocidade do encoder no lockout; 0 = ignora velocidade
#define ENABLE_RESULTS_PRINT     0   // 0 = desativa prints periódicos de resultados; 1 = ativa
#define SENSOR_PRINT_INTERVAL_MS 300 // intervalo entre prints da matriz ToF no Serial

// Motor Shield (ESP8266 L293D/L293DD via jumpers)
// Mapeamento validado na bancada (CA/CB cruzados em relação a PWMA/PWMB neste shield):
// Motor A (Tração traseira):   PWM = GPIO 27 (PWMB), DIR = GPIO 26 (CA: HIGH=frente, LOW=ré)
// Motor B (Direção dianteira): PWM = GPIO 25 (PWMA), DIR = GPIO 33 (CB: LOW=esquerda, HIGH=direita)
#define MOTOR_A_PWM_PIN        27    // D2 (PWMB) -> Tração traseira
#define MOTOR_A_DIR_PIN        26    // D3 (CA)   -> Sentido da tração
#define MOTOR_B_PWM_PIN        25    // D1 (PWMA) -> Direção dianteira
#define MOTOR_B_DIR_PIN        33    // D4 (CB)   -> Lado da direção

#define MOTOR_PWM_FREQ_HZ      400   // 400 Hz (melhor torque de partida em baixo PWM no L293D)
#define MOTOR_PWM_RES_BITS     8     // resolução 0..255
#define MOTOR_A_LEDC_CHANNEL   0
#define MOTOR_B_LEDC_CHANNEL   1

#define MOTOR_A_INVERT_DIR     0     // mude para 1 se Motor A girar invertido
#define MOTOR_B_INVERT_DIR     0     // mude para 1 se Motor B girar invertido
#define MOTOR_DEFAULT_SPEED    100   // velocidade padrão (0..255) para tração (w/s/t)
#define MOTOR_A_KICK_SPEED     180   // PWM breve de partida para vencer atrito estático no chão
#define MOTOR_A_KICK_MS        80    // duração (ms) do pulso de partida (0 = desativa)
#define MOTOR_STEERING_SPEED   255   // torque máximo no Canal B para vencer a mola da direção
#define MOTOR_STEER_MAX_HOLD_MS 3000 // desenergiza Motor B após 3 s contínuos em modo manual (0 = desativa)
#define MOTOR_TASK_STACK_BYTES 4096

// Servo
#define SERVO_FREQ 50
#define SERVO_MIN_US 600    // Faixa ampliada (600~2400 us) sem forçar batentes
#define SERVO_MAX_US 2400
#define SERVO_FIXED_DELAY_MS  20  // delay fixo (ms) quando ENABLE_SPEED_CALC == 0
#define TARGET_SERVO_CHANNEL    0
#define TARGET_SERVO_CHANNEL_2  1
#define SERVO_2_MIRROR_DEFAULT  true

static float computeServo2Angle(float angle1Deg, bool mirror) {
    if (angle1Deg < 0.0f) angle1Deg = 0.0f;
    if (angle1Deg > 180.0f) angle1Deg = 180.0f;
    return mirror ? (180.0f - angle1Deg) : angle1Deg;
}


// Mapeamento em tempo real: distância (mm) -> ângulo do servo (~8°/cm)
#define TOF_MIN_DIST_MM         0.0f   // <= 2 cm -> curso máximo (170° ou 10° se invertido)
#define TOF_MAX_DIST_MM         220.0f  // >= 22 cm (ou sem alvo) -> curso mínimo (faixa ativa de 20 cm)
#define TOF_MIN_ACTIVE_ZONES    2       // mínimo de zonas válidas para aceitar medição (ignora 1 pixel ruidoso)

#define SERVO_MIN_ANGLE_DEG     10.0f   // longe / sem obstáculo (160° úteis => 8°/cm)
#define SERVO_MAX_ANGLE_DEG     170.0f  // obstáculo muito próximo
#define SERVO_SMOOTH_ALPHA      0.85f   // resposta rápida em tempo real (1.0 = instantâneo sem filtro)
#define INVERT_SERVO_DIRECTION  1       // referência padrão: 0 = mais perto -> 170°; 1 = inverte sentido (controlado em runtime via bridgeIsServoInverted())

// Tasks
#define SPEED_TASK_STACK_BYTES 4096

// FreeRTOS
SemaphoreHandle_t i2cMutex = NULL;
SemaphoreHandle_t serialMutex = NULL;
QueueHandle_t angleQueue = NULL;
std::atomic<float> g_lastTofRawAngle{SERVO_MAX_ANGLE_DEG};

// ------------------------------------------------------------------
// Logs seriais thread-safe
// ------------------------------------------------------------------
void serialPrintRaw(const char *msg) {
    if (serialMutex != NULL) {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            Serial.print(msg);
            xSemaphoreGive(serialMutex);
        }
    } else {
        Serial.print(msg);
    }
}

void serialPrintln(const char *msg) {
    if (serialMutex != NULL) {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            Serial.println(msg);
            xSemaphoreGive(serialMutex);
        }
    } else {
        Serial.println(msg);
    }
}

void serialPrintf(const char *fmt, ...) {
    char buf[384];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    serialPrintRaw(buf);
}

// ------------------------------------------------------------------
// Encoder / velocidade
// ------------------------------------------------------------------
#if ENABLE_SPEED_CALC
// ATENÇÃO: GPIO34 é somente entrada e NÃO tem pull-up interno.
// Use pull-up externo (10k para 3V3) ou mude para um pino como o 27.
#define ENCODER_PIN 34
#define ENCODER_DEBOUNCE_US 200
#define PULSES_PER_REV 20.0f
#define WHEEL_DIAMETER_M 0.065f

std::atomic<float> currentVehicleSpeedKmH(0.0f);

volatile uint32_t encoderPulseCount = 0;
volatile int64_t lastEncoderPulseUs = 0;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR encoderISR() {
    int64_t nowUs = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&timerMux);
    if ((nowUs - lastEncoderPulseUs) >= ENCODER_DEBOUNCE_US) {
        encoderPulseCount++;
        lastEncoderPulseUs = nowUs;
    }
    portEXIT_CRITICAL_ISR(&timerMux);
}

void vSpeedCalculationTask(void *pvParameters) {
    esp_task_wdt_add(NULL);

    const float wheelCircumference = PI * WHEEL_DIAMETER_M;
    const TickType_t samplingTicks = pdMS_TO_TICKS(250);

    TickType_t lastWake = xTaskGetTickCount();
    uint32_t lastMs = millis();
    uint32_t totalPulses = 0;

    for (;;) {
        vTaskDelayUntil(&lastWake, samplingTicks);
        esp_task_wdt_reset();

        uint32_t now = millis();
        float dt = (now - lastMs) / 1000.0f;
        lastMs = now;

        portENTER_CRITICAL(&timerMux);
        uint32_t pulses = encoderPulseCount;
        encoderPulseCount = 0;
        portEXIT_CRITICAL(&timerMux);

        totalPulses += pulses;
        if (dt <= 0.0f) continue;

        float revPerSec = (pulses / PULSES_PER_REV) / dt;
        float speedKmh = revPerSec * wheelCircumference * 3.6f;
        currentVehicleSpeedKmH.store(speedKmh);
        bridgeUpdateVehicleTelemetry(true, speedKmh, totalPulses);
    }
}
#endif

// ------------------------------------------------------------------
// Utilitários I2C
// ------------------------------------------------------------------
bool i2cPresent(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

void i2cScan() {
    serialPrintln("Scan I2C:");
    for (uint8_t a = 1; a < 127; a++) {
        if (i2cPresent(a)) serialPrintf("  encontrado: 0x%02X\n", a);
    }
}

static void i2cLineLow(uint8_t pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
}

static void i2cLineRelease(uint8_t pin) {
    pinMode(pin, INPUT_PULLUP);
}

// Libera o barramento em open-drain seguro caso algum escravo esteja segurando
// o SDA em LOW, gera condição explícita de STOP e reinicia o Wire.
// Chamar com o i2cMutex em posse (ou no setup antes das tasks).
void i2cBusRecover(uint32_t clockHz = 100000UL) {
    Wire.end();
    i2cLineRelease(I2C_SDA_PIN);
    i2cLineRelease(I2C_SCL_PIN);
    delayMicroseconds(10);

    for (int i = 0; i < 9 && digitalRead(I2C_SDA_PIN) == LOW; i++) {
        i2cLineLow(I2C_SCL_PIN);
        delayMicroseconds(10);
        i2cLineRelease(I2C_SCL_PIN);
        delayMicroseconds(10);
    }

    // Condição explícita de STOP: SCL LOW -> SDA LOW -> SCL HIGH -> SDA HIGH
    i2cLineLow(I2C_SCL_PIN);
    delayMicroseconds(10);
    i2cLineLow(I2C_SDA_PIN);
    delayMicroseconds(10);
    i2cLineRelease(I2C_SCL_PIN);
    delayMicroseconds(10);
    i2cLineRelease(I2C_SDA_PIN);
    delayMicroseconds(10);

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, clockHz);
}

// ------------------------------------------------------------------
// PCA9685
// ------------------------------------------------------------------
class ServoController {
private:
    Adafruit_PWMServoDriver pwm;
    std::atomic<bool> initialized{false};
    uint32_t lastInitAttemptMs = 0;
    uint8_t expectedPrescale = 0;

    uint16_t usToTicks(uint16_t us) const {
        return usToTicksPublic(us);
    }

    uint16_t angleToTicks(float angle) const {
        return usToTicksPublic(angleToPulseUsPublic(angle));
    }

    // Deve ser chamado com i2cMutex em posse ou antes de criar as tasks
    bool initLocked() {
        if (!i2cPresent(PCA9685_ADDR)) {
            initialized.store(false);
            return false;
        }

        if (!pwm.begin()) {
            Wire.setClock(I2C_CLOCK_SPEED);
            initialized.store(false);
            return false;
        }

        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(SERVO_FREQ);
        delay(10);
        expectedPrescale = pwm.readPrescale();

        Wire.setClock(I2C_CLOCK_SPEED);
        initialized.store(true);
        return true;
    }

public:
    ServoController() : pwm(PCA9685_ADDR, Wire) {}

    uint16_t angleToPulseUsPublic(float angle) const {
        if (angle < 0.0f) angle = 0.0f;
        if (angle > 180.0f) angle = 180.0f;
        return (uint16_t)(SERVO_MIN_US +
            (uint16_t)((angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US)));
    }

    uint16_t usToTicksPublic(uint16_t us) const {
        return (uint16_t)((us * 4096UL) / (1000000UL / SERVO_FREQ));
    }

    // Chamar ANTES de criar as tasks (sem concorrência, não precisa de mutex)
    bool begin() {
        return initLocked();
    }

    bool isInitialized() const {
        return initialized.load();
    }

    bool tryReconnect() {
        uint32_t nowMs = millis();
        if ((nowMs - lastInitAttemptMs) < 1000) {
            return false;
        }
        lastInitAttemptMs = nowMs;

        bool ok = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            ok = initLocked();
            xSemaphoreGive(i2cMutex);
        }
        if (ok) {
            serialPrintln("PCA9685 reconectado.");
            bridgeEmitEvent("info", "servo", "PCA9685 reconectado.");
        }
        return ok;
    }

    // Deve ser chamado com i2cMutex em posse
    bool prepareWriteLocked(bool &outPrescaleReset, bool &outResetReinitFailed) {
        outPrescaleReset = false;
        outResetReinitFailed = false;

        if (!initialized.load()) {
            uint32_t nowMs = millis();
            if ((nowMs - lastInitAttemptMs) >= 1000) {
                lastInitAttemptMs = nowMs;
                initLocked();
            }
            if (!initialized.load()) {
                return false;
            }
        }

        uint8_t currentPrescale = pwm.readPrescale();
        if (expectedPrescale != 0 && currentPrescale != expectedPrescale) {
            outPrescaleReset = true;
            serialPrintln("PCA9685 reset detectado (queda de tensao); reinicializando.");
            if (!initLocked()) {
                outResetReinitFailed = true;
                return false;
            }
        }
        return true;
    }

    // Chamar dentro das tasks (usa mutex). Retorna true apenas se o comando I2C foi enviado.
    bool setAngle(uint8_t channel, float angle, bool &outMutexTimeout) {
        uint16_t ticks = angleToTicks(angle);

        outMutexTimeout = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(250)) != pdTRUE) {
            outMutexTimeout = true;
            return false;
        }

        bool prescaleReset = false;
        bool resetReinitFailed = false;
        if (!prepareWriteLocked(prescaleReset, resetReinitFailed)) {
            xSemaphoreGive(i2cMutex);
            if (resetReinitFailed) {
                bridgeEmitEvent("warn", "servo", "PCA9685 reset detectado (queda de tensao); reinicializando.");
            }
            return false;
        }

        uint8_t err = pwm.setPWM(channel, 0, ticks);
        xSemaphoreGive(i2cMutex);

        if (prescaleReset) {
            bridgeEmitEvent("warn", "servo", "PCA9685 reset detectado (queda de tensao); reinicializando.");
        }

        if (err != 0) {
            initialized.store(false);
            return false;
        }
        return true;
    }

    // Atualiza dois canais atomicamente sob um único lock do barramento I2C.
    bool setAngles(uint8_t ch1, float angle1, uint8_t ch2, float angle2, bool &outMutexTimeout) {
        uint16_t ticks1 = angleToTicks(angle1);
        uint16_t ticks2 = angleToTicks(angle2);

        outMutexTimeout = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(250)) != pdTRUE) {
            outMutexTimeout = true;
            return false;
        }

        bool prescaleReset = false;
        bool resetReinitFailed = false;
        if (!prepareWriteLocked(prescaleReset, resetReinitFailed)) {
            xSemaphoreGive(i2cMutex);
            if (resetReinitFailed) {
                bridgeEmitEvent("warn", "servo", "PCA9685 reset detectado (queda de tensao); reinicializando.");
            }
            return false;
        }

        uint8_t err1 = pwm.setPWM(ch1, 0, ticks1);
        uint8_t err2 = (err1 == 0) ? pwm.setPWM(ch2, 0, ticks2) : err1;
        xSemaphoreGive(i2cMutex);

        if (prescaleReset) {
            bridgeEmitEvent("warn", "servo", "PCA9685 reset detectado (queda de tensao); reinicializando.");
        }

        if (err1 != 0 || err2 != 0) {
            initialized.store(false);
            return false;
        }
        return true;
    }
};

// ------------------------------------------------------------------
// VL53L5CX
// ------------------------------------------------------------------
class MatrixToFSensor {
private:
    SparkFun_VL53L5CX sensor;
    VL53L5CX_ResultsData measurementData;

    bool     initialized = false;
    uint8_t  consecutiveErrors = 0;
    uint32_t lastFrameMs = 0;
    uint32_t recoveryCount = 0;

    float    filteredAngle = SERVO_MIN_ANGLE_DEG;
    float    lastRawAngle = SERVO_MIN_ANGLE_DEG;
    bool     hasFirstReading = false;

    static bool isValidToFStatus(uint8_t status) {
        return status == 5 || status == 6 || status == 9 || status == 10;
    }

    static float robustMinDistance(float *vals, int count) {
        if (count < TOF_MIN_ACTIVE_ZONES) return TOF_MAX_DIST_MM;

        for (int i = 1; i < count; i++) {
            float key = vals[i];
            int j = i - 1;
            while (j >= 0 && vals[j] > key) {
                vals[j + 1] = vals[j];
                j--;
            }
            vals[j + 1] = key;
        }

        if (count == 1) return vals[0];

        int end = (count < 4) ? count : 4;
        float sum = 0.0f;
        for (int i = 1; i < end; i++) {
            sum += vals[i];
        }
        return sum / (float)(end - 1);
    }

#if ENABLE_RESULTS_PRINT
    uint32_t lastPrintMs = 0;

    static void appendFmt(char *buf, size_t bufSize, size_t &pos, const char *fmt, ...) {
        if (pos >= bufSize) return;
        va_list args;
        va_start(args, fmt);
        int n = vsnprintf(buf + pos, bufSize - pos, fmt, args);
        va_end(args);
        if (n > 0) {
            size_t avail = bufSize - pos - 1;
            pos += ((size_t)n < avail) ? (size_t)n : avail;
        }
    }

    void printMatrixDebug(float measuredDistMm, int validZones, float angle) {
        char buf[512];
        size_t pos = 0;

        appendFmt(buf, sizeof(buf), pos, "--- VL53L5CX 4x4 (mm) [C0    C1    C2    C3] ---\n");
        for (int y = 0; y < 4; y++) {
            appendFmt(buf, sizeof(buf), pos, "L%d:", y);
            for (int x = 0; x < 4; x++) {
                int index = y * 4 + x;
                uint8_t status = measurementData.target_status[index];
                int distance = measurementData.distance_mm[index];
                if (isValidToFStatus(status) && measurementData.nb_target_detected[index] > 0) {
                    int displayDist = (distance < 0) ? 0 : distance;
                    appendFmt(buf, sizeof(buf), pos, " %5d", displayDist);
                } else {
                    appendFmt(buf, sizeof(buf), pos, "   ---");
                }
            }
            appendFmt(buf, sizeof(buf), pos, "\n");
        }

        char speedStr[24];
#if ENABLE_SPEED_CALC
        snprintf(speedStr, sizeof(speedStr), "%.1f km/h", currentVehicleSpeedKmH.load());
#else
        snprintf(speedStr, sizeof(speedStr), "OFF");
#endif

        appendFmt(buf, sizeof(buf), pos,
                  "Dist: %.0f mm (zonas: %d/16) | Angulo: %.1f deg%s | Vel: %s\n\n",
                  measuredDistMm, validZones, angle,
                  ENABLE_SERVO ? "" : " [SERVO OFF]", speedStr);

        serialPrintRaw(buf);
    }
#endif

public:
    // Inicializa (ou reinicializa) o sensor. O upload de firmware leva ~1-3 s.
    // No setup() é chamado sem mutex; em recover() é chamado com o mutex em posse.
    bool begin() {
        initialized = false;

        if (TOF_LPN_PIN >= 0) {
            pinMode(TOF_LPN_PIN, OUTPUT);
            digitalWrite(TOF_LPN_PIN, HIGH);
            delay(10);
        }

        if (!i2cPresent(VL53L5CX_ADDR)) {
            serialPrintln("ToF: sem ACK em 0x29");
            return false;
        }

        serialPrintln("ToF: sensor.begin() (upload de firmware)...");
        if (!sensor.begin(VL53L5CX_ADDR, Wire)) {
            serialPrintln("ToF: FALHOU em sensor.begin() -> I2C instavel ou alimentacao insuficiente");
            return false;
        }
        serialPrintln("ToF: firmware carregado.");
        Wire.setClock(I2C_CLOCK_SPEED);

        if (!sensor.setResolution(VL53L5CX_RESOLUTION_4X4)) {
            serialPrintln("ToF: FALHOU em setResolution()");
            return false;
        }
        if (!sensor.setRangingFrequency(15)) {
            serialPrintln("ToF: FALHOU em setRangingFrequency()");
            return false;
        }
        if (!sensor.startRanging()) {
            serialPrintln("ToF: FALHOU em startRanging()");
            return false;
        }

        initialized = true;
        consecutiveErrors = 0;
        lastFrameMs = millis();
        return true;
    }

    // true se nunca inicializou, houve erros demais ou o sensor parou de entregar frames
    bool needsRecovery() {
        return !initialized ||
               consecutiveErrors >= TOF_MAX_ERRORS ||
               (millis() - lastFrameMs) > TOF_STALE_MS;
    }

    float getLastRawAngle() const { return lastRawAngle; }
    float getFilteredAngle() const { return filteredAngle; }

    void reportOfflineTelemetry() const {
        int16_t emptyZones[16];
        uint8_t emptyStatus[16];
        for (int i = 0; i < 16; i++) {
            emptyZones[i] = -1;
            emptyStatus[i] = 255;
        }
        bridgeUpdateTofTelemetry(false, emptyZones, emptyStatus, 0,
                                 TOF_MAX_DIST_MM, consecutiveErrors, recoveryCount, lastFrameMs);
    }

    // Reinicia o módulo: libera o barramento, (opcional) reset por LPn e recarrega o firmware.
    bool recover() {
        recoveryCount++;
        uint32_t staleMs = millis() - lastFrameMs;
        const char *reason = !initialized ? "nao inicializado"
            : (consecutiveErrors >= TOF_MAX_ERRORS ? "erros consecutivos I2C"
                                                   : "sem novos frames (stale)");

        bridgeEmitEvent("warn", "tof", "ToF: recuperando modulo (#%lu) | motivo: %s",
                        (unsigned long)recoveryCount, reason);

        bool ok = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
            bool ackBefore = i2cPresent(VL53L5CX_ADDR);
            serialPrintf("ToF: recuperando modulo (#%lu) | motivo: %s (erros=%u, stale=%lu ms, ACK 0x29=%s)\n",
                         (unsigned long)recoveryCount, reason, consecutiveErrors,
                         (unsigned long)staleMs, ackBefore ? "OK" : "FALHOU");

            i2cBusRecover(100000UL);

            if (TOF_LPN_PIN >= 0) {
                digitalWrite(TOF_LPN_PIN, LOW);
                delay(20);
                digitalWrite(TOF_LPN_PIN, HIGH);
                delay(10);
            }

            ok = begin();
            if (!ok) {
                Wire.setClock(I2C_CLOCK_SPEED);
            }
            xSemaphoreGive(i2cMutex);
        } else {
            serialPrintf("ToF: recuperando modulo (#%lu) | motivo: %s (erros=%u, stale=%lu ms) - timeout i2cMutex\n",
                         (unsigned long)recoveryCount, reason, consecutiveErrors,
                         (unsigned long)staleMs);
        }

        consecutiveErrors = 0;
        lastFrameMs = millis();  // dá tempo ao sensor antes de reavaliar

        serialPrintln(ok ? "ToF: reiniciado com sucesso." : "ToF: falha ao reiniciar, vai tentar de novo.");
        bridgeEmitEvent(ok ? "info" : "error", "tof",
                        ok ? "ToF: reiniciado com sucesso." : "ToF: falha ao reiniciar, vai tentar de novo.");
        if (!ok) {
            reportOfflineTelemetry();
        }
        return ok;
    }

    bool readAndCalculateAngle(float &outFilteredAngle, float &outRawAngle) {
        bool gotMutex = false;
        bool dataReady = false;
        bool readSuccess = false;

        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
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

        int16_t zonesMm[16];
        uint8_t zonesStatus[16];
        float validDists[16];
        int validCount = 0;

        for (int i = 0; i < 16; i++) {
            uint8_t status = measurementData.target_status[i];
            int distance = measurementData.distance_mm[i];
            zonesStatus[i] = status;

            if (!isValidToFStatus(status) || measurementData.nb_target_detected[i] == 0) {
                zonesMm[i] = -1;
                continue;
            }

            zonesMm[i] = (distance < 0) ? 0 : (int16_t)distance;

            float d = (float)distance;
            if (d < TOF_MIN_DIST_MM) d = TOF_MIN_DIST_MM;
            if (d > TOF_MAX_DIST_MM) d = TOF_MAX_DIST_MM;
            validDists[validCount++] = d;
        }

        float measuredDistMm = robustMinDistance(validDists, validCount);
        float t = (TOF_MAX_DIST_MM - measuredDistMm) / (TOF_MAX_DIST_MM - TOF_MIN_DIST_MM);
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        if (bridgeIsServoInverted()) {
            t = 1.0f - t;
        }
        float rawAngle = SERVO_MIN_ANGLE_DEG + t * (SERVO_MAX_ANGLE_DEG - SERVO_MIN_ANGLE_DEG);

        if (!hasFirstReading) {
            filteredAngle = rawAngle;
            hasFirstReading = true;
        } else {
            filteredAngle = (SERVO_SMOOTH_ALPHA * rawAngle) + ((1.0f - SERVO_SMOOTH_ALPHA) * filteredAngle);
        }

        lastRawAngle = rawAngle;
        outRawAngle = rawAngle;
        outFilteredAngle = filteredAngle;

        bridgeUpdateTofTelemetry(true, zonesMm, zonesStatus, (uint8_t)validCount,
                                 measuredDistMm, consecutiveErrors, recoveryCount, lastFrameMs);

#if ENABLE_RESULTS_PRINT
        uint32_t nowMs = millis();
        if (nowMs - lastPrintMs >= SENSOR_PRINT_INTERVAL_MS) {
            lastPrintMs = nowMs;
            printMatrixDebug(measuredDistMm, validCount, filteredAngle);
        }
#endif

        return true;
    }
};

// ------------------------------------------------------------------
// Motor Shield (ESP8266 L293D/L293DD via jumpers)
// ------------------------------------------------------------------
#if ENABLE_MOTORS
RoutineName g_activeRoutine = RoutineName::NONE;

class MotorController {
private:
    int currentSpeedA = 0;
    int currentSpeedB = 0;
    int defaultSpeed = MOTOR_DEFAULT_SPEED;
    uint32_t steerActiveSinceMs = 0;
    bool kickActive = false;
    bool steerCutoff = false;
    int lastCutoffSign = 0;

    static int clampSpeed(int v, int minV, int maxV) {
        if (v < minV) return minV;
        if (v > maxV) return maxV;
        return v;
    }

    static void applyChannel(uint8_t dirPin, uint8_t ledcCh, bool invertDir, int speed, int &outStored) {
        int clamped = clampSpeed(speed, -255, 255);
        bool forward = (clamped >= 0);
        if (invertDir) forward = !forward;

        uint32_t absSpd = (uint32_t)(clamped >= 0 ? clamped : -clamped);
        uint32_t duty = (absSpd >= 255U) ? 256U : absSpd;  // 256 = 100% HIGH contínuo em LEDC 8 bits

        digitalWrite(dirPin, forward ? HIGH : LOW);
        ledcWrite(ledcCh, duty);
        outStored = clamped;
    }

public:
    void begin() {
        pinMode(MOTOR_A_DIR_PIN, OUTPUT);
        pinMode(MOTOR_B_DIR_PIN, OUTPUT);
        digitalWrite(MOTOR_A_DIR_PIN, LOW);
        digitalWrite(MOTOR_B_DIR_PIN, LOW);

        ledcSetup(MOTOR_A_LEDC_CHANNEL, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
        ledcAttachPin(MOTOR_A_PWM_PIN, MOTOR_A_LEDC_CHANNEL);
        ledcSetup(MOTOR_B_LEDC_CHANNEL, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
        ledcAttachPin(MOTOR_B_PWM_PIN, MOTOR_B_LEDC_CHANNEL);

        stop();
    }

    void setMotorA(int speed) {
        int clamped = clampSpeed(speed, -255, 255);
        int absSpd = (clamped >= 0) ? clamped : -clamped;
        if (MOTOR_A_KICK_MS > 0 && currentSpeedA == 0 && absSpd > 0 && absSpd < MOTOR_A_KICK_SPEED) {
            int kick = (clamped > 0) ? MOTOR_A_KICK_SPEED : -MOTOR_A_KICK_SPEED;
            kickActive = true;
            applyChannel(MOTOR_A_DIR_PIN, MOTOR_A_LEDC_CHANNEL, (MOTOR_A_INVERT_DIR != 0), kick, currentSpeedA);
            bridgeUpdateMotorTelemetry(true, currentSpeedA, currentSpeedB, defaultSpeed,
                                       kickActive, getSteerHoldMs(), MOTOR_STEER_MAX_HOLD_MS,
                                       steerCutoff, g_activeRoutine);

            uint32_t kickRemaining = MOTOR_A_KICK_MS;
            while (kickRemaining > 0) {
                esp_task_wdt_reset();
                if (g_estopRequested.load()) {
                    applyChannel(MOTOR_A_DIR_PIN, MOTOR_A_LEDC_CHANNEL, (MOTOR_A_INVERT_DIR != 0), 0, currentSpeedA);
                    kickActive = false;
                    return;
                }
                uint32_t chunk = (kickRemaining < 20U) ? kickRemaining : 20U;
                vTaskDelay(pdMS_TO_TICKS(chunk));
                kickRemaining -= chunk;
            }
            esp_task_wdt_reset();
            if (g_estopRequested.load()) {
                applyChannel(MOTOR_A_DIR_PIN, MOTOR_A_LEDC_CHANNEL, (MOTOR_A_INVERT_DIR != 0), 0, currentSpeedA);
                kickActive = false;
                return;
            }
            kickActive = false;
        }
        applyChannel(MOTOR_A_DIR_PIN, MOTOR_A_LEDC_CHANNEL, (MOTOR_A_INVERT_DIR != 0), clamped, currentSpeedA);
    }

    void setMotorB(int speed) {
        int clamped = clampSpeed(speed, -255, 255);
        if (clamped == 0) {
            steerCutoff = false;
            lastCutoffSign = 0;
            applyChannel(MOTOR_B_DIR_PIN, MOTOR_B_LEDC_CHANNEL, (MOTOR_B_INVERT_DIR != 0), 0, currentSpeedB);
            steerActiveSinceMs = 0;
            return;
        }

        if (steerCutoff) {
            int newSign = (clamped > 0) ? 1 : -1;
            if (newSign == lastCutoffSign) {
                // Exige zerar (ou inverter sentido) antes de reenergizar após corte térmico
                return;
            }
            steerCutoff = false;
            lastCutoffSign = 0;
        }

        applyChannel(MOTOR_B_DIR_PIN, MOTOR_B_LEDC_CHANNEL, (MOTOR_B_INVERT_DIR != 0), clamped, currentSpeedB);
        steerActiveSinceMs = (currentSpeedB != 0) ? millis() : 0;
    }

    bool checkSteeringTimeout() {
        if (MOTOR_STEER_MAX_HOLD_MS > 0 && currentSpeedB != 0 &&
            (millis() - steerActiveSinceMs) >= MOTOR_STEER_MAX_HOLD_MS) {
            int cutoffDir = (currentSpeedB > 0) ? 1 : -1;
            centerSteering();
            steerCutoff = true;
            lastCutoffSign = cutoffDir;
            serialPrintf("[Motor] Direcao desenergizada por protecao (timeout %lu ms).\n",
                         (unsigned long)MOTOR_STEER_MAX_HOLD_MS);
            bridgeEmitEvent("warn", "motors",
                            "Direcao desenergizada por protecao termica (%lu ms).",
                            (unsigned long)MOTOR_STEER_MAX_HOLD_MS);
            return true;
        }
        return false;
    }

    void setMotors(int speedA, int speedB) {
        setMotorA(speedA);
        setMotorB(speedB);
    }

    void stop() {
        setMotors(0, 0);
    }

    // Canal A = Tração (frente/ré); Canal B = Direção dianteira
    void forward(int spd) {
        setMotorA(clampSpeed(spd, 0, 255));
        setMotorB(0);
    }

    void backward(int spd) {
        setMotorA(-clampSpeed(spd, 0, 255));
        setMotorB(0);
    }

    void turnLeft(int spd) {
        setMotorB(-clampSpeed(spd, 0, 255));
    }

    void turnRight(int spd) {
        setMotorB(clampSpeed(spd, 0, 255));
    }

    void centerSteering() {
        setMotorB(0);
    }

    void setDefaultSpeed(int spd) {
        defaultSpeed = clampSpeed(spd, 0, 255);
    }

    int getSpeedA() const { return currentSpeedA; }
    int getSpeedB() const { return currentSpeedB; }
    int getDefaultSpeed() const { return defaultSpeed; }
    uint32_t getSteerHoldMs() const {
        return (currentSpeedB != 0) ? (millis() - steerActiveSinceMs) : 0;
    }
    bool isKickActive() const { return kickActive; }
    bool isSteerCutoff() const { return steerCutoff; }
};
#endif

// ------------------------------------------------------------------
// Tasks
// ------------------------------------------------------------------
#if ENABLE_SERVO
ServoController servoCtrl;
#endif
#if ENABLE_MOTORS
MotorController motorCtrl;
#endif
MatrixToFSensor tofSensor;

void vSensorTask(void *pvParameters) {
    esp_task_wdt_add(NULL);
    float targetAngle = SERVO_MIN_ANGLE_DEG;
    float rawAngle = SERVO_MIN_ANGLE_DEG;

    for (;;) {
        esp_task_wdt_reset();

        if (tofSensor.needsRecovery()) {
            tofSensor.reportOfflineTelemetry();
            esp_task_wdt_reset();
            bool ok = tofSensor.recover();
            esp_task_wdt_reset();
            if (!ok) {
                vTaskDelay(pdMS_TO_TICKS(1000));  // espera antes de nova tentativa
            }
            continue;
        }

        if (tofSensor.readAndCalculateAngle(targetAngle, rawAngle)) {
            g_lastTofRawAngle.store(rawAngle);
#if ENABLE_SERVO
            if (!bridgeIsServoManual()) {
                xQueueOverwrite(angleQueue, &targetAngle);
            }
#endif
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

#if ENABLE_SERVO
void vServoTask(void *pvParameters) {
    esp_task_wdt_add(NULL);

#if ENABLE_RESULTS_PRINT
    float lastLoggedAngle = -999.0f;
#endif
    float receivedAngle;
    float lastAppliedAngle = 90.0f;
    float lastRawTarget = 90.0f;
    bool lastAppliedMirror = bridgeIsServoMirror();
    bool hasApplied = false;
    bool prevInitialized = servoCtrl.isInitialized();

    auto publishDualServo = [](bool manualMode, bool mirror, float rawTarget, float deg1, uint16_t lockoutMs) {
        if (deg1 < 0.0f) deg1 = 0.0f;
        if (deg1 > 180.0f) deg1 = 180.0f;
        float deg2 = computeServo2Angle(deg1, mirror);
        uint16_t pulseUs1 = servoCtrl.angleToPulseUsPublic(deg1);
        uint16_t ticks1   = servoCtrl.usToTicksPublic(pulseUs1);
        uint16_t pulseUs2 = servoCtrl.angleToPulseUsPublic(deg2);
        uint16_t ticks2   = servoCtrl.usToTicksPublic(pulseUs2);
        bridgeUpdateServoTelemetry(true, servoCtrl.isInitialized(), manualMode, mirror,
                                   rawTarget, deg1, pulseUs1, ticks1,
                                   deg2, pulseUs2, ticks2, lockoutMs);
    };

    for (;;) {
        esp_task_wdt_reset();

        if (!servoCtrl.isInitialized()) {
            servoCtrl.tryReconnect();
        }
        bool nowInitialized = servoCtrl.isInitialized();
        bool reconnected = (!prevInitialized && nowInitialized);
        bool mirror = bridgeIsServoMirror();

        if (bridgeIsServoManual()) {
            float manualDeg = bridgeGetServoManualAngle();
            if (manualDeg < 0.0f) manualDeg = 0.0f;
            if (manualDeg > 180.0f) manualDeg = 180.0f;

            if (!hasApplied || reconnected || fabsf(manualDeg - lastAppliedAngle) >= 0.2f ||
                mirror != lastAppliedMirror) {
                bool mutexTimeout = false;
                float angle2 = computeServo2Angle(manualDeg, mirror);
                if (servoCtrl.setAngles(TARGET_SERVO_CHANNEL, manualDeg,
                                        TARGET_SERVO_CHANNEL_2, angle2, mutexTimeout)) {
                    lastAppliedAngle = manualDeg;
                    lastAppliedMirror = mirror;
                    hasApplied = true;
                }
            }

            lastRawTarget = manualDeg;
            publishDualServo(true, mirror, manualDeg, manualDeg, SERVO_FIXED_DELAY_MS);
            prevInitialized = servoCtrl.isInitialized();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (xQueueReceive(angleQueue, &receivedAngle, pdMS_TO_TICKS(100)) == pdTRUE) {
            bool mutexTimeout = false;
            float angle2 = computeServo2Angle(receivedAngle, mirror);
            bool ok = servoCtrl.setAngles(TARGET_SERVO_CHANNEL, receivedAngle,
                                          TARGET_SERVO_CHANNEL_2, angle2, mutexTimeout);

            if (ok) {
                lastAppliedAngle = receivedAngle;
                lastAppliedMirror = mirror;
                hasApplied = true;
                lastRawTarget = g_lastTofRawAngle.load();

#if ENABLE_SPEED_CALC
                float speed = currentVehicleSpeedKmH.load();
                int delayMs = 500 - (int)(4.5f * speed);
                if (delayMs < 20) delayMs = 20;
                if (delayMs > 500) delayMs = 500;

#if ENABLE_RESULTS_PRINT
                if (fabsf(receivedAngle - lastLoggedAngle) >= 1.0f) {
                    lastLoggedAngle = receivedAngle;
                    serialPrintf("Target: %.1f deg | S2: %.1f deg | Speed: %.1f km/h | Lockout: %d ms\n",
                                 receivedAngle, angle2, speed, delayMs);
                }
#endif
#else
                int delayMs = SERVO_FIXED_DELAY_MS;
#if ENABLE_RESULTS_PRINT
                if (fabsf(receivedAngle - lastLoggedAngle) >= 1.0f) {
                    lastLoggedAngle = receivedAngle;
                    serialPrintf("Target: %.1f deg | S2: %.1f deg | Speed: OFF | Delay: %d ms\n",
                                 receivedAngle, angle2, delayMs);
                }
#endif
#endif

                publishDualServo(false, mirror, lastRawTarget, receivedAngle, (uint16_t)delayMs);
                prevInitialized = servoCtrl.isInitialized();
                vTaskDelay(pdMS_TO_TICKS(delayMs));
            } else if (mutexTimeout) {
                // Reenfileira apenas se a fila ainda estiver vazia (não sobrescreve ângulo mais novo)
                xQueueSend(angleQueue, &receivedAngle, 0);
                serialPrintln("ServoTask: barramento I2C ocupado, adiando comando.");
                prevInitialized = servoCtrl.isInitialized();
                vTaskDelay(pdMS_TO_TICKS(50));
            } else {
                lastRawTarget = g_lastTofRawAngle.load();
                publishDualServo(false, lastAppliedMirror, lastRawTarget, lastAppliedAngle, SERVO_FIXED_DELAY_MS);
                prevInitialized = servoCtrl.isInitialized();
            }
        } else {
            if (hasApplied && (reconnected || mirror != lastAppliedMirror)) {
                bool mutexTimeout = false;
                float angle2 = computeServo2Angle(lastAppliedAngle, mirror);
                if (servoCtrl.setAngles(TARGET_SERVO_CHANNEL, lastAppliedAngle,
                                        TARGET_SERVO_CHANNEL_2, angle2, mutexTimeout)) {
                    lastAppliedMirror = mirror;
                }
            }
            publishDualServo(false, mirror, lastRawTarget, lastAppliedAngle, SERVO_FIXED_DELAY_MS);
            prevInitialized = servoCtrl.isInitialized();
        }
    }
}
#endif

#if ENABLE_MOTORS
static MotorCmdSource g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;

static void publishMotorTelemetry() {
    bridgeUpdateMotorTelemetry(
        true,
        motorCtrl.getSpeedA(),
        motorCtrl.getSpeedB(),
        motorCtrl.getDefaultSpeed(),
        motorCtrl.isKickActive(),
        motorCtrl.getSteerHoldMs(),
        MOTOR_STEER_MAX_HOLD_MS,
        motorCtrl.isSteerCutoff(),
        g_activeRoutine
    );
}

void printMotorHelp() {
    serialPrintRaw(
        "\n--- Controle Motor Shield via Serial (pressione Enter) ---\n"
        "  Motor A = Tracao (padrao 100/255) | Motor B = Direcao (padrao 255/255)\n"
        "  w [0-255]      -> Frente (Motor A, centraliza B=0)\n"
        "  s [0-255]      -> Re (Motor A, centraliza B=0)\n"
        "  a [0-255]      -> Esterçar esquerda (Motor B, padrao 255)\n"
        "  d [0-255]      -> Esterçar direita (Motor B, padrao 255)\n"
        "  c              -> Centralizar rodas dianteiras (Motor B=0)\n"
        "  x | 0 | stop   -> Parar ambos os motores (A=0, B=0)\n"
        "  v <0-255>      -> Definir velocidade padrao da tracao (Motor A)\n"
        "  ma <-255..255> -> Controlar apenas Motor A (tracao)\n"
        "  mb <-255..255> -> Controlar apenas Motor B (direcao)\n"
        "  m <A> <B>      -> Controlar Motor A e B (-255..255)\n"
        "  t | test [spd] -> Rotina completa (tracao spd=100, direcao 255)\n"
        "  tr | rodas [spd]-> Teste apenas das rodas dianteiras (Motor B, padrao 255)\n"
        "  p              -> Status atual dos motores\n"
        "  h | ?          -> Mostrar esta ajuda\n"
        "----------------------------------------------------------\n"
    );
}

static bool checkMotorAbortSerial() {
    while (Serial.available() > 0) {
        int ch = Serial.read();
        if (ch == 'x' || ch == 'X' || ch == '0' || ch == ' ') {
            motorCtrl.stop();
            while (Serial.available() > 0) Serial.read();
            bridgeTriggerEstop(MotorCmdSource::SERIAL_SRC);
            g_estopRequested.store(false);
            bridgeClearMotorCmdQueue();
            g_activeRoutine = RoutineName::NONE;
            g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
            publishMotorTelemetry();
            serialPrintln("[Motor TEST] Abortado pelo usuario! Motores parados (A=0, B=0).");
            bridgeEmitEvent("warn", "motors", "Rotina abortada via Serial (A=0, B=0).");
            return true;
        }
    }
    return false;
}

static bool checkMotorAbortAll() {
    if (checkMotorAbortSerial()) {
        return true;
    }
    if (g_estopRequested.exchange(false)) {
        motorCtrl.stop();
        bridgeClearMotorCmdQueue();
        g_activeRoutine = RoutineName::NONE;
        publishMotorTelemetry();
        serialPrintln("[Motor TEST] Abortado por E-STOP! Motores parados (A=0, B=0).");
        bridgeEmitEvent("warn", "motors", "Parada de emergencia executada durante rotina (A=0, B=0).");
        return true;
    }
    MotorCmd cmd;
    while (bridgeReceiveMotorCmd(cmd, 0)) {
        if (cmd.type == MotorCmdType::CMD_ESTOP ||
            (cmd.type == MotorCmdType::CMD_ROUTINE && cmd.routine == RoutineName::ABORT)) {
            motorCtrl.stop();
            g_estopRequested.store(false);
            bridgeClearMotorCmdQueue();
            g_activeRoutine = RoutineName::NONE;
            publishMotorTelemetry();
            serialPrintln("[Motor TEST] Rotina abortada via Web! Motores parados (A=0, B=0).");
            bridgeEmitEvent("warn", "motors", "Rotina abortada via Web (A=0, B=0).");
            return true;
        }
        if (cmd.type == MotorCmdType::CMD_SET_DEFAULT_SPEED) {
            motorCtrl.setDefaultSpeed(cmd.speed);
        }
    }
    return false;
}

static bool motorTestDelayMs(uint32_t durationMs) {
    const uint32_t stepMs = 50;
    uint32_t elapsed = 0;
    publishMotorTelemetry();
    if (checkMotorAbortAll()) return false;
    while (elapsed < durationMs) {
        esp_task_wdt_reset();
        uint32_t chunk = ((durationMs - elapsed) < stepMs) ? (durationMs - elapsed) : stepMs;
        vTaskDelay(pdMS_TO_TICKS(chunk));
        elapsed += chunk;
        publishMotorTelemetry();
        if (checkMotorAbortAll()) return false;
    }
    esp_task_wdt_reset();
    return true;
}

void runMotorTestRoutine(int targetSpeed) {
    if (targetSpeed < 0) targetSpeed = -targetSpeed;
    if (targetSpeed > 255) targetSpeed = 255;

    g_activeRoutine = RoutineName::TEST;
    publishMotorTelemetry();
    serialPrintf("[Motor TEST] Iniciando rotina (tracao=%d, direcao=%d) | Envie 'x', '0' ou Espaco para abortar.\n",
                 targetSpeed, MOTOR_STEERING_SPEED);
    bridgeEmitEvent("info", "motors", "Rotina TEST iniciada (tracao=%d).", targetSpeed);

    // 1. Tracao para frente por 3 segundos (direcao centralizada)
    serialPrintf("[Motor TEST] 1/5 Frente (A=+%d, B=0) por 3 s...\n", targetSpeed);
    motorCtrl.forward(targetSpeed);
    if (!motorTestDelayMs(3000)) return;

    // 2. Tracao para re por 3 segundos
    serialPrintf("[Motor TEST] 2/5 Re (A=-%d, B=0) por 3 s...\n", targetSpeed);
    motorCtrl.backward(targetSpeed);
    if (!motorTestDelayMs(3000)) return;

    // 3. Para
    serialPrintln("[Motor TEST] 3/5 Parando (A=0, B=0)...");
    motorCtrl.stop();
    if (!motorTestDelayMs(500)) return;

    // 4. Esterça para a direita (Motor B) e centraliza
    serialPrintf("[Motor TEST] 4/5 Direita (A=0, B=+%d) por 1.0 s...\n", MOTOR_STEERING_SPEED);
    motorCtrl.turnRight(MOTOR_STEERING_SPEED);
    if (!motorTestDelayMs(1000)) return;
    motorCtrl.centerSteering();
    if (!motorTestDelayMs(500)) return;

    // 5. Esterça para a esquerda (Motor B)
    serialPrintf("[Motor TEST] 5/5 Esquerda (A=0, B=-%d) por 1.0 s...\n", MOTOR_STEERING_SPEED);
    motorCtrl.turnLeft(MOTOR_STEERING_SPEED);
    if (!motorTestDelayMs(1000)) return;

    // Encerra com motores parados
    motorCtrl.stop();
    g_activeRoutine = RoutineName::NONE;
    publishMotorTelemetry();
    serialPrintln("[Motor TEST] Rotina encerrada. Motores parados (A=0, B=0).");
    bridgeEmitEvent("info", "motors", "Rotina TEST concluida (A=0, B=0).");
}

void runSteeringTestRoutine(int targetSpeed) {
    if (targetSpeed < 0) targetSpeed = -targetSpeed;
    if (targetSpeed > 255) targetSpeed = 255;

    uint32_t duty = (targetSpeed >= 255) ? 256U : (uint32_t)targetSpeed;
    const char *posLevel = (MOTOR_B_INVERT_DIR != 0) ? "LOW" : "HIGH";
    const char *negLevel = (MOTOR_B_INVERT_DIR != 0) ? "HIGH" : "LOW";

    g_activeRoutine = RoutineName::RODAS;
    motorCtrl.setMotorA(0);
    publishMotorTelemetry();
    serialPrintf("[Rodas TEST] Iniciando teste de direcao no Motor B (PWM=%d) | Envie 'x', '0' ou Espaco para abortar.\n",
                 targetSpeed);
    bridgeEmitEvent("info", "motors", "Rotina RODAS iniciada (pwm=%d).", targetSpeed);

    // 1. Pulso positivo para identificar o primeiro lado
    serialPrintf("[Rodas TEST] 1/4 Motor B POSITIVO (+%d) por 0.8 s (PWM=GPIO%d duty=%lu, DIR=GPIO%d=%s) -> observe o lado!\n",
                 targetSpeed, MOTOR_B_PWM_PIN, (unsigned long)duty, MOTOR_B_DIR_PIN, posLevel);
    motorCtrl.setMotorB(targetSpeed);
    if (!motorTestDelayMs(800)) return;

    // 2. Desliga para verificar se ha mola de retorno ao centro
    serialPrintln("[Rodas TEST] 2/4 Motor B DESLIGADO (0) por 1.5 s -> voltou ao centro?");
    motorCtrl.setMotorB(0);
    if (!motorTestDelayMs(1500)) return;

    // 3. Pulso negativo para identificar o lado oposto
    serialPrintf("[Rodas TEST] 3/4 Motor B NEGATIVO (-%d) por 0.8 s (PWM=GPIO%d duty=%lu, DIR=GPIO%d=%s) -> observe o lado oposto!\n",
                 targetSpeed, MOTOR_B_PWM_PIN, (unsigned long)duty, MOTOR_B_DIR_PIN, negLevel);
    motorCtrl.setMotorB(-targetSpeed);
    if (!motorTestDelayMs(800)) return;

    // 4. Desliga novamente para confirmar retorno ao centro
    serialPrintln("[Rodas TEST] 4/4 Motor B DESLIGADO (0) por 1.5 s -> voltou ao centro?");
    motorCtrl.setMotorB(0);
    if (!motorTestDelayMs(1500)) return;

    motorCtrl.stop();
    g_activeRoutine = RoutineName::NONE;
    publishMotorTelemetry();
    serialPrintln("[Rodas TEST] Teste das rodas encerrado (A=0, B=0).");
    bridgeEmitEvent("info", "motors", "Rotina RODAS concluida (A=0, B=0).");
}

void handleMotorCommand(const char *line) {
    char cmd[16] = {0};
    int arg1 = 0;
    int arg2 = 0;
    int n = sscanf(line, " %15s %d %d", cmd, &arg1, &arg2);
    if (n < 1) return;

    for (size_t i = 0; cmd[i] != '\0'; i++) {
        cmd[i] = (char)tolower((unsigned char)cmd[i]);
    }

    if (strcmp(cmd, "w") == 0) {
        int spd = (n >= 2) ? arg1 : motorCtrl.getDefaultSpeed();
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        motorCtrl.forward(spd);
        serialPrintf("[Motor] FRENTE | A=%+d, B=%+d\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
    } else if (strcmp(cmd, "s") == 0) {
        int spd = (n >= 2) ? arg1 : motorCtrl.getDefaultSpeed();
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        motorCtrl.backward(spd);
        serialPrintf("[Motor] RE | A=%+d, B=%+d\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
    } else if (strcmp(cmd, "a") == 0) {
        int spd = (n >= 2) ? arg1 : MOTOR_STEERING_SPEED;
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        motorCtrl.turnLeft(spd);
        serialPrintf("[Motor] ESQUERDA | A=%+d, B=%+d\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
    } else if (strcmp(cmd, "d") == 0) {
        int spd = (n >= 2) ? arg1 : MOTOR_STEERING_SPEED;
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        motorCtrl.turnRight(spd);
        serialPrintf("[Motor] DIREITA | A=%+d, B=%+d\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
    } else if (strcmp(cmd, "c") == 0) {
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        motorCtrl.centerSteering();
        serialPrintf("[Motor] DIRECAO CENTRALIZADA | A=%+d, B=0\n", motorCtrl.getSpeedA());
    } else if (strcmp(cmd, "x") == 0 || strcmp(cmd, "0") == 0 || strcmp(cmd, "stop") == 0) {
        motorCtrl.stop();
        bridgeTriggerEstop(MotorCmdSource::SERIAL_SRC);
        g_estopRequested.store(false);
        bridgeClearMotorCmdQueue();
        g_activeRoutine = RoutineName::NONE;
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        serialPrintln("[Motor] PARADO | A=0, B=0");
        publishMotorTelemetry();
    } else if (strcmp(cmd, "v") == 0) {
        if (n >= 2) {
            motorCtrl.setDefaultSpeed(arg1);
            serialPrintf("[Motor] Velocidade padrao: %d\n", motorCtrl.getDefaultSpeed());
        } else {
            serialPrintln("[Motor] Uso: v <0-255>");
        }
    } else if (strcmp(cmd, "ma") == 0) {
        if (n >= 2) {
            g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
            motorCtrl.setMotorA(arg1);
            serialPrintf("[Motor] Motor A=%+d (B=%+d)\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
        } else {
            serialPrintln("[Motor] Uso: ma <-255..255>");
        }
    } else if (strcmp(cmd, "mb") == 0) {
        if (n >= 2) {
            g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
            motorCtrl.setMotorB(arg1);
            serialPrintf("[Motor] Motor B=%+d (A=%+d)\n", motorCtrl.getSpeedB(), motorCtrl.getSpeedA());
        } else {
            serialPrintln("[Motor] Uso: mb <-255..255>");
        }
    } else if (strcmp(cmd, "m") == 0) {
        if (n >= 3) {
            g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
            motorCtrl.setMotors(arg1, arg2);
            serialPrintf("[Motor] MANUAL | A=%+d, B=%+d\n", motorCtrl.getSpeedA(), motorCtrl.getSpeedB());
        } else {
            serialPrintln("[Motor] Uso: m <A -255..255> <B -255..255>");
        }
    } else if (strcmp(cmd, "t") == 0 || strcmp(cmd, "test") == 0) {
        int spd = (n >= 2) ? arg1 : motorCtrl.getDefaultSpeed();
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        runMotorTestRoutine(spd);
    } else if (strcmp(cmd, "tr") == 0 || strcmp(cmd, "rodas") == 0) {
        int spd = (n >= 2) ? arg1 : MOTOR_STEERING_SPEED;
        g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
        runSteeringTestRoutine(spd);
    } else if (strcmp(cmd, "p") == 0) {
        serialPrintf("[Motor] Status: A=%+d, B=%+d | Vel padrao=%d\n",
                     motorCtrl.getSpeedA(), motorCtrl.getSpeedB(), motorCtrl.getDefaultSpeed());
    } else if (strcmp(cmd, "h") == 0 || strcmp(cmd, "?") == 0) {
        printMotorHelp();
    } else {
        serialPrintf("[Motor] Comando invalido: '%s'. Digite 'h' para ajuda.\n", line);
    }
}

static void handleBridgeMotorCmd(const MotorCmd &cmd) {
    switch (cmd.type) {
        case MotorCmdType::CMD_ESTOP:
            motorCtrl.stop();
            g_estopRequested.store(false);
            bridgeClearMotorCmdQueue();
            g_activeRoutine = RoutineName::NONE;
            g_lastActiveDriveSource = cmd.source;
            serialPrintln("[Motor] E-STOP via bridge (A=0, B=0).");
            bridgeEmitEvent("warn", "motors", "Parada de emergencia executada (A=0, B=0).");
            break;

        case MotorCmdType::CMD_DRIVE:
            g_lastActiveDriveSource = cmd.source;
            motorCtrl.setMotors(cmd.motor_a, cmd.motor_b);
            break;

        case MotorCmdType::CMD_SET_DEFAULT_SPEED:
            motorCtrl.setDefaultSpeed(cmd.speed);
            break;

        case MotorCmdType::CMD_CENTER:
            g_lastActiveDriveSource = cmd.source;
            motorCtrl.centerSteering();
            break;

        case MotorCmdType::CMD_ROUTINE:
            if (cmd.routine == RoutineName::TEST) {
                int spd = (cmd.speed > 0) ? cmd.speed : motorCtrl.getDefaultSpeed();
                g_lastActiveDriveSource = cmd.source;
                runMotorTestRoutine(spd);
            } else if (cmd.routine == RoutineName::RODAS) {
                int spd = (cmd.speed > 0) ? cmd.speed : MOTOR_STEERING_SPEED;
                g_lastActiveDriveSource = cmd.source;
                runSteeringTestRoutine(spd);
            } else if (cmd.routine == RoutineName::ABORT) {
                motorCtrl.stop();
                g_activeRoutine = RoutineName::NONE;
            }
            break;
    }
}

void vMotorControlTask(void *pvParameters) {
    esp_task_wdt_add(NULL);
    printMotorHelp();

    char lineBuf[64];
    size_t lineLen = 0;

    for (;;) {
        esp_task_wdt_reset();

        // Prioridade máxima: E-Stop atômico
        if (g_estopRequested.exchange(false)) {
            motorCtrl.stop();
            bridgeClearMotorCmdQueue();
            g_activeRoutine = RoutineName::NONE;
            serialPrintln("[Motor] E-STOP executado (A=0, B=0).");
            bridgeEmitEvent("warn", "motors", "Parada de emergencia executada (A=0, B=0).");
            publishMotorTelemetry();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        motorCtrl.checkSteeringTimeout();

        while (Serial.available() > 0) {
            int ch = Serial.read();
            if (ch < 0) break;

            if (ch == '\r' || ch == '\n') {
                if (lineLen > 0) {
                    lineBuf[lineLen] = '\0';
                    handleMotorCommand(lineBuf);
                    lineLen = 0;
                }
            } else if (ch == '\b' || ch == 127) {
                if (lineLen > 0) lineLen--;
            } else if (lineLen < sizeof(lineBuf) - 1) {
                lineBuf[lineLen++] = (char)ch;
            }
        }

        MotorCmd cmd;
        while (!g_estopRequested.load() && bridgeReceiveMotorCmd(cmd, 0)) {
            handleBridgeMotorCmd(cmd);
            if (cmd.type == MotorCmdType::CMD_ESTOP) {
                break;
            }
        }

        if (g_estopRequested.exchange(false)) {
            motorCtrl.stop();
            bridgeClearMotorCmdQueue();
            g_activeRoutine = RoutineName::NONE;
            serialPrintln("[Motor] E-STOP executado (A=0, B=0).");
            bridgeEmitEvent("warn", "motors", "Parada de emergencia executada (A=0, B=0).");
        }

        // Dead-Man Switch (500 ms) para condução ativa via WebSocket
        if ((motorCtrl.getSpeedA() != 0 || motorCtrl.getSpeedB() != 0) &&
            g_lastActiveDriveSource == MotorCmdSource::WS_SRC) {
            if (bridgeGetWsClientCount() == 0 ||
                (millis() - bridgeGetLastWsHeartbeatMs()) > 500) {
                motorCtrl.stop();
                g_lastActiveDriveSource = MotorCmdSource::SERIAL_SRC;
                serialPrintln("[Motor] Dead-Man Switch: motores parados por perda de sinal WebSocket (>500 ms).");
                bridgeEmitEvent("warn", "motors",
                                "Dead-Man Switch: motores parados por perda de sinal WebSocket (>500 ms).");
            }
        }

        publishMotorTelemetry();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
#endif

// ------------------------------------------------------------------
// Setup
// ------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);

    esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_BROWNOUT) {
        Serial.println("AVISO: ESP32 reiniciou por BROWNOUT (queda de tensao). Verifique a fonte externa 5V do servo!");
    } else if (reason == ESP_RST_TASK_WDT) {
        Serial.println("AVISO: ESP32 reiniciou por Watchdog (TWDT).");
    }

    // Barramento I2C em 100 kHz (maior imunidade a ruido na protoboard)
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000UL);

    i2cMutex = xSemaphoreCreateMutex();
    serialMutex = xSemaphoreCreateMutex();
    angleQueue = xQueueCreate(1, sizeof(float));
    if (i2cMutex == NULL || serialMutex == NULL || angleQueue == NULL) {
        Serial.println("Erro na criacao dos primitivos FreeRTOS. Reiniciando...");
        delay(2000);
        ESP.restart();
    }

    bridgeInit();
    SystemConfig cfg = bridgeGetConfig();

    i2cScan();  // deve listar 0x29 (ToF) e 0x40 (PCA9685)

    serialPrintln("Inicializando VL53L5CX (carregando firmware, aguarde)...");
    bool tofOk = false;
    for (int attempt = 1; attempt <= BOOT_INIT_RETRIES; attempt++) {
        if (tofSensor.begin()) {
            tofOk = true;
            break;
        }
        serialPrintf("VL53L5CX tentativa %d/%d falhou.\n", attempt, BOOT_INIT_RETRIES);
        if (attempt < BOOT_INIT_RETRIES) {
            i2cBusRecover(100000UL);
            delay(500);
        }
    }
    if (tofOk) {
        serialPrintln("VL53L5CX OK.");
    } else {
        Wire.setClock(I2C_CLOCK_SPEED);
        tofSensor.reportOfflineTelemetry();
        serialPrintln("Aviso: VL53L5CX nao respondeu no boot; SensorTask continuara tentando.");
    }

#if ENABLE_SERVO
    bool servoOk = false;
    for (int attempt = 1; attempt <= BOOT_INIT_RETRIES; attempt++) {
        if (servoCtrl.begin()) {
            servoOk = true;
            break;
        }
        serialPrintf("PCA9685 tentativa %d/%d falhou.\n", attempt, BOOT_INIT_RETRIES);
        if (attempt < BOOT_INIT_RETRIES) {
            delay(300);
        }
    }
    if (servoOk) {
        serialPrintln("PCA9685 OK (Servo 1: CH0, Servo 2: CH1).");
    } else {
        serialPrintln("Aviso: PCA9685 nao respondeu no boot; ServoTask continuara tentando.");
    }
    {
        float initAngle1 = cfg.servo_manual_mode ? cfg.servo_manual_angle_deg : SERVO_MIN_ANGLE_DEG;
        if (initAngle1 < 0.0f) initAngle1 = 0.0f;
        if (initAngle1 > 180.0f) initAngle1 = 180.0f;
        float initAngle2 = computeServo2Angle(initAngle1, cfg.servo_mirror);
        uint16_t initUs1 = servoCtrl.angleToPulseUsPublic(initAngle1);
        uint16_t initTicks1 = servoCtrl.usToTicksPublic(initUs1);
        uint16_t initUs2 = servoCtrl.angleToPulseUsPublic(initAngle2);
        uint16_t initTicks2 = servoCtrl.usToTicksPublic(initUs2);
        bridgeUpdateServoTelemetry(true, servoOk, cfg.servo_manual_mode, cfg.servo_mirror,
                                   initAngle1, initAngle1, initUs1, initTicks1,
                                   initAngle2, initUs2, initTicks2,
                                   SERVO_FIXED_DELAY_MS);
    }
#else
    serialPrintln("Controle do servo DESATIVADO temporariamente (ENABLE_SERVO=0).");
    bridgeUpdateServoTelemetry(false, false, false, cfg.servo_mirror,
                               90.0f, 90.0f, 1500, 307,
                               90.0f, 1500, 307, SERVO_FIXED_DELAY_MS);
#endif

#if !ENABLE_RESULTS_PRINT
    serialPrintln("Prints de resultados DESATIVADOS (ENABLE_RESULTS_PRINT=0).");
#endif

#if ENABLE_MOTORS
    motorCtrl.begin();
    motorCtrl.setDefaultSpeed(cfg.motor_default_speed);
    publishMotorTelemetry();
    serialPrintln("Motor Shield OK (Tracao A: PWM=27, DIR=26 | Direcao B: PWM=25, DIR=33).");
#else
    serialPrintln("Controle de motores DESATIVADO (ENABLE_MOTORS=0).");
    bridgeUpdateMotorTelemetry(false, 0, 0, 100, false, 0, MOTOR_STEER_MAX_HOLD_MS, false, RoutineName::NONE);
#endif

#if ENABLE_SPEED_CALC
    pinMode(ENCODER_PIN, INPUT);  // pull-up externo no GPIO34
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING);
    bridgeUpdateVehicleTelemetry(true, 0.0f, 0);
#else
    serialPrintln("Calculo de velocidade DESATIVADO (ENABLE_SPEED_CALC=0).");
    bridgeUpdateVehicleTelemetry(false, 0.0f, 0);
#endif

    esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);

#if ENABLE_SERVO
    xTaskCreatePinnedToCore(vServoTask, "ServoTask", 4096, NULL, 2, NULL, 1);
#endif
#if ENABLE_MOTORS
    xTaskCreatePinnedToCore(vMotorControlTask, "MotorControlTask", MOTOR_TASK_STACK_BYTES, NULL, 1, NULL, 1);
#endif
    xTaskCreatePinnedToCore(vSensorTask, "SensorTask", 8192, NULL, 1, NULL, 1);
#if ENABLE_SPEED_CALC
    xTaskCreatePinnedToCore(vSpeedCalculationTask, "SpeedTask", SPEED_TASK_STACK_BYTES, NULL, 1, NULL, 1);
#endif

    webServerInit();
}

void loop() {
    vTaskDelete(NULL);
}
