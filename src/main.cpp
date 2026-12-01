#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_PWMServoDriver.h>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <esp_timer.h>
#include <esp_task_wdt.h>

// ------------------------------------------------------------------
// Configuração do sistema
// ------------------------------------------------------------------
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_CLOCK_SPEED 400000UL

#define PCA9685_ADDR  0x40
#define VL53L5CX_ADDR 0x29

// Recuperação e boot
#define TOF_MAX_ERRORS      5     // leituras com erro consecutivas antes de reiniciar
#define TOF_STALE_MS        500   // sem nenhum frame válido por este tempo -> reiniciar
#define TOF_LPN_PIN         -1    // opcional: GPIO ligado ao LPn para reset por hardware (-1 = não usado)
#define BOOT_INIT_RETRIES   3     // tentativas iniciais no setup() antes de delegar às tasks
#define WDT_TIMEOUT_SECONDS 10    // timeout do Task Watchdog Timer (acima do upload de firmware do ToF)

// Flags de recursos / logs
#define ENABLE_SERVO             1   // 0 = desativa PCA9685/servo; 1 = ativa
#define ENABLE_SPEED_CALC        0   // 1 = usa velocidade do encoder no lockout; 0 = ignora velocidade
#define ENABLE_RESULTS_PRINT     1   // 0 = desativa prints periódicos de resultados; 1 = ativa
#define SENSOR_PRINT_INTERVAL_MS 300 // intervalo entre prints da matriz ToF no Serial

// Servo
#define SERVO_FREQ 50
#define SERVO_MIN_US 1000   // Se o servo não percorrer os 180°, teste 500~2500
#define SERVO_MAX_US 2000
#define SERVO_FIXED_DELAY_MS 20 // delay fixo (ms) quando ENABLE_SPEED_CALC == 0
#define TARGET_SERVO_CHANNEL 0

// Suspensão inteligente / Mapeamento do solo (4x4 ToF)
#define TOF_MIN_VALID_MM        50      // ignora reflexos < 5 cm (película/chassi)
#define TOF_MAX_VALID_MM        1000    // alcance útil máximo: 100 cm
#define TOF_DEFAULT_BASELINE_MM 500.0f  // referência (50 cm) para zonas sem solo no boot (ex.: apontado p/ cima)
#define TOF_CALIBRATION_FRAMES  12      // ~0.8 s a 15 Hz para calibrar o piso plano ao ligar
#define TOF_MIN_ACTIVE_ZONES    2       // mínimo de zonas válidas para acionar (ignora ruído de 1 pixel)
#define TOF_DEADZONE_MM         15.0f   // zona morta (±1.5 cm) ao redor do plano para manter 90° firme
#define TOF_FULL_SCALE_DELTA_MM 200.0f  // desvio (±20 cm) que leva ao curso total (45° ou 135°)
#define NO_TARGET_CENTER_MS     500     // tempo sem alvo válido antes de retornar ao centro (90°)

#define SERVO_CENTER_DEG        90.0f
#define SERVO_MIN_ANGLE_DEG     45.0f
#define SERVO_MAX_ANGLE_DEG     135.0f
#define SERVO_ANGLE_ALPHA       0.35f   // filtro exponencial (EMA): menor = mais suave, maior = mais rápido
#define SERVO_MIN_DELTA_DEG     2.0f    // histerese mínima (°) para enviar novo comando ao servo
#define INVERT_SERVO_DIRECTION  0       // 0 = obstáculo/elevação -> 135° e buraco -> 45°; 1 = inverte sentido

// Tasks
#define SPEED_TASK_STACK_BYTES 4096

// FreeRTOS
SemaphoreHandle_t i2cMutex = NULL;
SemaphoreHandle_t serialMutex = NULL;
QueueHandle_t angleQueue = NULL;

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

        if (dt <= 0.0f) continue;

        float revPerSec = (pulses / PULSES_PER_REV) / dt;
        float speedKmh = revPerSec * wheelCircumference * 3.6f;
        currentVehicleSpeedKmH.store(speedKmh);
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

    uint16_t usToTicks(uint16_t us) {
        return (uint16_t)((us * 4096UL) / (1000000UL / SERVO_FREQ));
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

        Wire.setClock(I2C_CLOCK_SPEED);
        initialized.store(true);
        return true;
    }

public:
    ServoController() : pwm(PCA9685_ADDR, Wire) {}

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
        }
        return ok;
    }

    // Chamar dentro das tasks (usa mutex). Retorna true apenas se o comando I2C foi enviado.
    bool setAngle(uint8_t channel, float angle, bool &outMutexTimeout) {
        if (angle < 0.0f) angle = 0.0f;
        if (angle > 180.0f) angle = 180.0f;

        uint16_t pulseUs = SERVO_MIN_US +
            (uint16_t)((angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
        uint16_t ticks = usToTicks(pulseUs);

        outMutexTimeout = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(250)) != pdTRUE) {
            outMutexTimeout = true;
            return false;
        }

        if (!initialized.load()) {
            uint32_t nowMs = millis();
            if ((nowMs - lastInitAttemptMs) >= 1000) {
                lastInitAttemptMs = nowMs;
                initLocked();
            }
            if (!initialized.load()) {
                xSemaphoreGive(i2cMutex);
                return false;
            }
        }

        uint8_t err = pwm.setPWM(channel, 0, ticks);
        xSemaphoreGive(i2cMutex);

        if (err != 0) {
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

    bool     baselineCalibrated = false;
    uint8_t  calibFramesDone = 0;
    float    calibSumMm[16] = {0};
    uint8_t  calibCount[16] = {0};
    float    baselineMm[16] = {0};
    bool     hasZoneBaseline[16] = {false};

    float    filteredAngle = SERVO_CENTER_DEG;
    float    lastSentAngle = SERVO_CENTER_DEG;
    uint32_t lastValidTargetMs = 0;

    static float robustPeak(float *vals, int count) {
        if (count < 2) return 0.0f;

        for (int i = 1; i < count; i++) {
            float key = vals[i];
            int j = i - 1;
            while (j >= 0 && vals[j] < key) {
                vals[j + 1] = vals[j];
                j--;
            }
            vals[j + 1] = key;
        }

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

    void printMatrixDebug(bool calibrating, float rawDeltaMm, int activeZones, float desiredAngle, float servoAngle) {
        char buf[512];
        size_t pos = 0;

        appendFmt(buf, sizeof(buf), pos, "--- VL53L5CX 4x4 (mm) [C0    C1    C2    C3] ---\n");
        for (int y = 0; y < 4; y++) {
            appendFmt(buf, sizeof(buf), pos, "L%d:", y);
            for (int x = 0; x < 4; x++) {
                int index = y * 4 + x;
                uint8_t status = measurementData.target_status[index];
                int distance = measurementData.distance_mm[index];
                if ((status == 5 || status == 9) && distance > 0) {
                    appendFmt(buf, sizeof(buf), pos, " %5d", distance);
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

        if (calibrating) {
            appendFmt(buf, sizeof(buf), pos,
                      "Calibrando solo (%d/%d)... | Vel: %s\n\n",
                      calibFramesDone, TOF_CALIBRATION_FRAMES, speedStr);
        } else {
            appendFmt(buf, sizeof(buf), pos,
                      "Delta: %+.0f mm (zonas: %d/16) | Alvo: %.1f deg | Servo: %.1f deg%s | Vel: %s\n\n",
                      rawDeltaMm, activeZones, desiredAngle, servoAngle,
                      ENABLE_SERVO ? "" : " [SERVO OFF]", speedStr);
        }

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

    // Reinicia o módulo: libera o barramento, (opcional) reset por LPn e recarrega o firmware.
    bool recover() {
        recoveryCount++;
        serialPrintf("ToF: recuperando modulo (#%lu)...\n", (unsigned long)recoveryCount);

        bool ok = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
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
        }

        consecutiveErrors = 0;
        lastFrameMs = millis();  // dá tempo ao sensor antes de reavaliar

        serialPrintln(ok ? "ToF: reiniciado com sucesso." : "ToF: falha ao reiniciar, vai tentar de novo.");
        return ok;
    }

    bool readAndCalculateAngle(float &outAngle) {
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

        if (!baselineCalibrated) {
            for (int i = 0; i < 16; i++) {
                uint8_t status = measurementData.target_status[i];
                int distance = measurementData.distance_mm[i];
                if ((status == 5 || status == 9) &&
                    distance >= TOF_MIN_VALID_MM && distance <= TOF_MAX_VALID_MM) {
                    calibSumMm[i] += (float)distance;
                    calibCount[i]++;
                }
            }

            calibFramesDone++;
            if (calibFramesDone >= TOF_CALIBRATION_FRAMES) {
                int calibratedZones = 0;
                for (int i = 0; i < 16; i++) {
                    if (calibCount[i] > 0) {
                        baselineMm[i] = calibSumMm[i] / (float)calibCount[i];
                        hasZoneBaseline[i] = true;
                        calibratedZones++;
                    } else {
                        baselineMm[i] = TOF_DEFAULT_BASELINE_MM;
                        hasZoneBaseline[i] = false;
                    }
                }
                baselineCalibrated = true;
                lastValidTargetMs = millis();
                serialPrintf("ToF: solo calibrado (%d/16 zonas medidas; padrao=%.0f mm).\n",
                             calibratedZones, TOF_DEFAULT_BASELINE_MM);
            }

#if ENABLE_RESULTS_PRINT
            uint32_t nowMs = millis();
            if (nowMs - lastPrintMs >= SENSOR_PRINT_INTERVAL_MS) {
                lastPrintMs = nowMs;
                printMatrixDebug(true, 0.0f, 0, SERVO_CENTER_DEG, filteredAngle);
            }
#endif
            return false;
        }

        float posDeltas[16];
        float negDeltas[16];
        int posCount = 0;
        int negCount = 0;
        int activeZones = 0;

        for (int i = 0; i < 16; i++) {
            uint8_t status = measurementData.target_status[i];
            int distance = measurementData.distance_mm[i];

            if ((status != 5 && status != 9) || distance < TOF_MIN_VALID_MM) {
                continue;
            }

            float delta = 0.0f;
            if (distance <= TOF_MAX_VALID_MM) {
                activeZones++;
                delta = baselineMm[i] - (float)distance;
            } else if (hasZoneBaseline[i]) {
                activeZones++;
                delta = baselineMm[i] - (float)TOF_MAX_VALID_MM;
            } else {
                continue;
            }

            if (delta > 0.0f) {
                posDeltas[posCount++] = delta;
            } else if (delta < 0.0f) {
                negDeltas[negCount++] = -delta;
            }
        }

        float rawDeltaMm = 0.0f;
        float desiredAngle = filteredAngle;
        uint32_t nowMs = millis();

        if (activeZones >= TOF_MIN_ACTIVE_ZONES) {
            lastValidTargetMs = nowMs;
            float posPeak = robustPeak(posDeltas, posCount);
            float negPeak = robustPeak(negDeltas, negCount);
            rawDeltaMm = (posPeak >= negPeak) ? posPeak : -negPeak;

            float effectiveDeltaMm = 0.0f;
            if (fabsf(rawDeltaMm) > TOF_DEADZONE_MM) {
                effectiveDeltaMm = (rawDeltaMm > 0.0f)
                    ? (rawDeltaMm - TOF_DEADZONE_MM)
                    : (rawDeltaMm + TOF_DEADZONE_MM);
            }

            float norm = effectiveDeltaMm / TOF_FULL_SCALE_DELTA_MM;
            if (norm > 1.0f) norm = 1.0f;
            if (norm < -1.0f) norm = -1.0f;
#if INVERT_SERVO_DIRECTION
            norm = -norm;
#endif
            desiredAngle = SERVO_CENTER_DEG + norm * ((SERVO_MAX_ANGLE_DEG - SERVO_MIN_ANGLE_DEG) * 0.5f);
        } else if ((nowMs - lastValidTargetMs) >= NO_TARGET_CENTER_MS) {
            desiredAngle = SERVO_CENTER_DEG;
        }

        filteredAngle = (SERVO_ANGLE_ALPHA * desiredAngle) + ((1.0f - SERVO_ANGLE_ALPHA) * filteredAngle);
        if (desiredAngle == SERVO_CENTER_DEG && fabsf(filteredAngle - SERVO_CENTER_DEG) < 1.0f) {
            filteredAngle = SERVO_CENTER_DEG;
        }

        bool shouldSend = (fabsf(filteredAngle - lastSentAngle) >= SERVO_MIN_DELTA_DEG) ||
                          (filteredAngle == SERVO_CENTER_DEG && lastSentAngle != SERVO_CENTER_DEG);
        if (shouldSend) {
            lastSentAngle = filteredAngle;
            outAngle = filteredAngle;
        }

#if ENABLE_RESULTS_PRINT
        if (nowMs - lastPrintMs >= SENSOR_PRINT_INTERVAL_MS) {
            lastPrintMs = nowMs;
            printMatrixDebug(false, rawDeltaMm, activeZones, desiredAngle, filteredAngle);
        }
#endif

        return shouldSend;
    }
};

// ------------------------------------------------------------------
// Tasks
// ------------------------------------------------------------------
#if ENABLE_SERVO
ServoController servoCtrl;
#endif
MatrixToFSensor tofSensor;

void vSensorTask(void *pvParameters) {
    esp_task_wdt_add(NULL);
    float targetAngle = 90.0f;

    for (;;) {
        esp_task_wdt_reset();

        if (tofSensor.needsRecovery()) {
            esp_task_wdt_reset();
            bool ok = tofSensor.recover();
            esp_task_wdt_reset();
            if (!ok) {
                vTaskDelay(pdMS_TO_TICKS(1000));  // espera antes de nova tentativa
            }
            continue;
        }

        if (tofSensor.readAndCalculateAngle(targetAngle)) {
#if ENABLE_SERVO
            xQueueOverwrite(angleQueue, &targetAngle);
#endif
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

#if ENABLE_SERVO
void vServoTask(void *pvParameters) {
    esp_task_wdt_add(NULL);

    if (servoCtrl.isInitialized()) {
        bool unusedTimeout = false;
        servoCtrl.setAngle(TARGET_SERVO_CHANNEL, 90.0f, unusedTimeout);
    }

    float receivedAngle;

    for (;;) {
        esp_task_wdt_reset();

        if (!servoCtrl.isInitialized() && servoCtrl.tryReconnect()) {
            bool unusedTimeout = false;
            servoCtrl.setAngle(TARGET_SERVO_CHANNEL, 90.0f, unusedTimeout);
        }

        if (xQueueReceive(angleQueue, &receivedAngle, pdMS_TO_TICKS(250)) == pdTRUE) {
            bool mutexTimeout = false;
            bool ok = servoCtrl.setAngle(TARGET_SERVO_CHANNEL, receivedAngle, mutexTimeout);

            if (ok) {
#if ENABLE_SPEED_CALC
                float speed = currentVehicleSpeedKmH.load();
                int delayMs = 500 - (int)(4.5f * speed);
                if (delayMs < 20) delayMs = 20;
                if (delayMs > 500) delayMs = 500;

#if ENABLE_RESULTS_PRINT
                serialPrintf("Target: %.1f deg | Speed: %.1f km/h | Lockout: %d ms\n",
                             receivedAngle, speed, delayMs);
#endif
#else
                int delayMs = SERVO_FIXED_DELAY_MS;
#if ENABLE_RESULTS_PRINT
                serialPrintf("Target: %.1f deg | Speed: OFF | Delay: %d ms\n",
                             receivedAngle, delayMs);
#endif
#endif

                vTaskDelay(pdMS_TO_TICKS(delayMs));
            } else if (mutexTimeout) {
                // Reenfileira apenas se a fila ainda estiver vazia (não sobrescreve ângulo mais novo)
                xQueueSend(angleQueue, &receivedAngle, 0);
                serialPrintln("ServoTask: barramento I2C ocupado, adiando comando.");
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
    }
}
#endif

// ------------------------------------------------------------------
// Setup
// ------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);

    // 100 kHz durante o upload de firmware do ToF; sobe para 400 kHz depois
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000UL);

    i2cMutex = xSemaphoreCreateMutex();
    serialMutex = xSemaphoreCreateMutex();
    angleQueue = xQueueCreate(1, sizeof(float));
    if (i2cMutex == NULL || serialMutex == NULL || angleQueue == NULL) {
        Serial.println("Erro na criacao dos primitivos FreeRTOS. Reiniciando...");
        delay(2000);
        ESP.restart();
    }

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
        serialPrintln("PCA9685 OK.");
    } else {
        serialPrintln("Aviso: PCA9685 nao respondeu no boot; ServoTask continuara tentando.");
    }
#else
    serialPrintln("Controle do servo DESATIVADO temporariamente (ENABLE_SERVO=0).");
#endif

#if !ENABLE_RESULTS_PRINT
    serialPrintln("Prints de resultados DESATIVADOS (ENABLE_RESULTS_PRINT=0).");
#endif

#if ENABLE_SPEED_CALC
    pinMode(ENCODER_PIN, INPUT);  // pull-up externo no GPIO34
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING);
#else
    serialPrintln("Calculo de velocidade DESATIVADO (ENABLE_SPEED_CALC=0).");
#endif

    esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);

#if ENABLE_SERVO
    xTaskCreatePinnedToCore(vServoTask, "ServoTask", 4096, NULL, 2, NULL, 1);
#endif
    xTaskCreatePinnedToCore(vSensorTask, "SensorTask", 8192, NULL, 1, NULL, 1);
#if ENABLE_SPEED_CALC
    xTaskCreatePinnedToCore(vSpeedCalculationTask, "SpeedTask", SPEED_TASK_STACK_BYTES, NULL, 1, NULL, 1);
#endif
}

void loop() {
    vTaskDelete(NULL);
}
