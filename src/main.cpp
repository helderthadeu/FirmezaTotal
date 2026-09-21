#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5X_Arduino_Library.h>
#include <Adafruit_PWMServoDriver.h>
#include <atomic>

// ------------------------------------------------------------------
// System Configuration
// ------------------------------------------------------------------
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_CLOCK_SPEED 400000 // Fast mode 400kHz

// Servo Configuration
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates
#define SERVO_MIN_US 1000 // Min pulse width in microseconds (0 deg)
#define SERVO_MAX_US 2000 // Max pulse width in microseconds (180 deg)
#define TARGET_SERVO_CHANNEL 0

// FreeRTOS Globals
SemaphoreHandle_t i2cMutex;
QueueHandle_t angleQueue;

// ------------------------------------------------------------------
// Hardware & Physical Constants
// ------------------------------------------------------------------
#define ENCODER_PIN 34           // Input pin for the encoder pulse (supports interrupts)
#define PULSES_PER_REV 20.0f     // Number of slots/magnets per wheel revolution
#define WHEEL_DIAMETER_M 0.065f  // 65mm wheel diameter

// Thread-safe atomic variable shared with vServoTask
extern std::atomic<float> currentVehicleSpeedKmH; 

// Volatile counter and hardware spinlock for dual-core safe ISR
volatile unsigned long encoderPulseCount = 0;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

// ------------------------------------------------------------------
// Hardware Interrupt Service Routine (ISR)
// ------------------------------------------------------------------
// IRAM_ATTR forces the ISR into internal RAM for fastest possible execution
void IRAM_ATTR encoderISR() {
    portENTER_CRITICAL_ISR(&timerMux);
    encoderPulseCount++;
    portEXIT_CRITICAL_ISR(&timerMux);
}
// ------------------------------------------------------------------
// FreeRTOS Speed Calculation Task
// ------------------------------------------------------------------
void vSpeedCalculationTask(void *pvParameters) {
    pinMode(ENCODER_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING);

    const float wheelCircumference = PI * WHEEL_DIAMETER_M;
    const TickType_t samplingPeriodMs = 250; // Calculate speed every 250ms
    
    unsigned long localPulseCount = 0;

    for (;;) {
        // 1. Safely read and reset the pulse counter
        portENTER_CRITICAL(&timerMux);
        localPulseCount = encoderPulseCount;
        encoderPulseCount = 0;
        portEXIT_CRITICAL(&timerMux);

        // 2. Calculate Revolutions Per Second (RPS)
        // (Pulses / PulsesPerRev) gives revolutions in the 250ms window.
        // Multiply by (1000 / samplingPeriod) to scale to 1 full second.
        float revolutionsPerSecond = (localPulseCount / PULSES_PER_REV) * (1000.0f / samplingPeriodMs);

        // 3. Calculate Speed (m/s) = RPS * Circumference
        float speedMetersPerSecond = revolutionsPerSecond * wheelCircumference;

        // 4. Convert to km/h and store in the atomic variable
        float speedKmh = speedMetersPerSecond * 3.6f;
        
        currentVehicleSpeedKmH.store(speedKmh);

        // 5. Block task until the next sampling window
        vTaskDelay(pdMS_TO_TICKS(samplingPeriodMs));
    }
}


// ------------------------------------------------------------------
// PCA9685 Servo Controller Wrapper
// ------------------------------------------------------------------
class ServoController {
private:
    Adafruit_PWMServoDriver pwm;

    // Convert microseconds to 12-bit PCA9685 ticks (0-4095)
    uint16_t usToTicks(uint16_t us) {
        // 1 sec = 1,000,000 us. Period = 1,000,000 / 50Hz = 20,000 us.
        // 20,000 us / 4096 ticks = 4.8828 us per tick
        return (uint16_t)((us * 4096UL) / (1000000UL / SERVO_FREQ));
    }

public:
    ServoController() : pwm(0x40) {} // Default I2C address

    bool begin() {
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            pwm.begin();
            pwm.setOscillatorFrequency(27000000);
            pwm.setPWMFreq(SERVO_FREQ);
            xSemaphoreGive(i2cMutex);
            return true;
        }
        return false;
    }

    void setAngle(uint8_t channel, float angle) {
        // Constrain angle and map to pulse width
        if (angle < 0.0) angle = 0.0;
        if (angle > 180.0) angle = 180.0;
        
        uint16_t pulseUs = SERVO_MIN_US + (uint16_t)((angle / 180.0) * (SERVO_MAX_US - SERVO_MIN_US));
        uint16_t ticks = usToTicks(pulseUs);

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            pwm.setPWM(channel, 0, ticks);
            xSemaphoreGive(i2cMutex);
        }
    }
};

// ------------------------------------------------------------------
// VL53L5X Sensor Wrapper & Processing
// ------------------------------------------------------------------
class MatrixToFSensor {
private:
    SparkFun_VL53L5X sensor;
    VL53L5X_ResultsData measurementData;

public:
    bool begin() {
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            bool success = sensor.begin();
            if (success) {
                sensor.setResolution(VL53L5X_RESOLUTION_4X4); // 16 zones
                sensor.setRangingFrequency(15);               // 15 Hz
                sensor.startRanging();
            }
            xSemaphoreGive(i2cMutex);
            return success;
        }
        return false;
    }

    bool readAndCalculateAngle(float &outAngle) {
        bool dataReady = false;
        
        // Safely check if sensor has new matrix data
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            dataReady = sensor.isDataReady();
            if (dataReady) {
                sensor.getRangingData(&measurementData);
            }
            xSemaphoreGive(i2cMutex);
        }

        if (!dataReady) return false;

        // Angle Calculation Logic: Object Tracking
        // We evaluate 4 columns (X = 0,1,2,3). We find the column with the 
        // closest valid object. If an object is detected, we point the servo at it.
        
        int minDistance = 9999;
        int closestColumn = -1;

        for (int x = 0; x < 4; x++) {
            for (int y = 0; y < 4; y++) {
                int index = y * 4 + x;
                uint8_t status = measurementData.target_status[index];
                int distance = measurementData.distance_mm[index];

                // Status 5 and 9 are strong, valid measurements
                if ((status == 5 || status == 9) && distance > 0) {
                    if (distance < minDistance) {
                        minDistance = distance;
                        closestColumn = x;
                    }
                }
            }
        }

        // If an object is closer than 1000mm, map its column to an angle
        if (closestColumn != -1 && minDistance < 1000) {
            // Map columns 0, 1, 2, 3 to angles 45, 75, 105, 135
            outAngle = 45.0 + (closestColumn * 30.0);
            return true;
        }

        return false; // No valid object in range
    }
};

// ------------------------------------------------------------------
// FreeRTOS Task Definitions
// ------------------------------------------------------------------
ServoController servoCtrl;
MatrixToFSensor tofSensor;

void vSensorTask(void *pvParameters) {
    // Wait for sensor initialization
    while (!tofSensor.begin()) {
        Serial.println("VL53L5X Init Failed. Retrying...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    Serial.println("VL53L5X Initialized.");

    float targetAngle = 90.0;

    for (;;) {
        if (tofSensor.readAndCalculateAngle(targetAngle)) {
            // Send new angle to the servo task queue without blocking indefinitely
            xQueueSend(angleQueue, &targetAngle, pdMS_TO_TICKS(10));
        }
        // Yield to prevent watchdog triggers
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Thread-safe global variable updated by your vehicle telemetry/CAN task
std::atomic<float> currentVehicleSpeedKmH(0.0f);

void vServoTask(void *pvParameters) {
    // Wait for PCA9685 initialization
    while (!servoCtrl.begin()) {
        Serial.println("PCA9685 Init Failed. Retrying...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    Serial.println("PCA9685 Initialized. Center position.");
    servoCtrl.setAngle(TARGET_SERVO_CHANNEL, 90.0); 

    float receivedAngle;

    for (;;) {
        // Block until a new target angle is received from the sensor task
        if (xQueueReceive(angleQueue, &receivedAngle, portMAX_DELAY)) {
            
            // 1. Fetch the thread-safe vehicle speed
            float speed = currentVehicleSpeedKmH.load();
            
            // 2. Map the speed to a delay (e.g., 500ms at 0 km/h -> 50ms at 100+ km/h)
            // Linear equation: delay = -4.5 * speed + 500
            int delayMs = 500 - (int)(4.5f * speed);
            
            // 3. Clamp the delay to safe operational boundaries
            // Minimum 20ms prevents overwhelming the 50Hz servo PWM period
            if (delayMs < 20) delayMs = 20; 
            if (delayMs > 500) delayMs = 500;
            
            Serial.print("Target: ");
            Serial.print(receivedAngle);
            Serial.printf(" deg | Speed: %.1f km/h | Lockout Delay: %d ms\n", speed, delayMs);
            
            // 4. Block the task for the calculated duration
            // This acts as a lockout, ignoring new queue items until the delay expires
            vTaskDelay(pdMS_TO_TICKS(delayMs));
            
            // Optional: Clear the queue of any stale angles that piled up during the delay
            // so the servo doesn't "catch up" on old data.
            servoCtrl.setAngle(TARGET_SERVO_CHANNEL, receivedAngle);
            
            
            xQueueReset(angleQueue);
        }
    }
}

// ------------------------------------------------------------------
// Main Setup and Loop
// ------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_SPEED);

    // Initialize IPC and Synchronization primitives
    i2cMutex = xSemaphoreCreateMutex();
    angleQueue = xQueueCreate(10, sizeof(float));

    if (i2cMutex == NULL || angleQueue == NULL) {
        Serial.println("Failed to create FreeRTOS primitives. Halting.");
        while (1);
    }

    // Pin both tasks to Core 1 (App Core) to avoid conflicts with 
    // internal ESP32 WiFi/Bluetooth stacks on Core 0
    xTaskCreatePinnedToCore(
        vServoTask,       // Task function
        "ServoTask",      // Task name
        4096,             // Stack size
        NULL,             // Parameters
        2,                // Priority (higher priority for immediate actuation)
        NULL,             // Task handle
        1                 // Core assignment
    );

    xTaskCreatePinnedToCore(
        vSensorTask,      
        "SensorTask",     
        8192,             // Larger stack needed for VL53L5X matrix processing
        NULL,             
        1,                // Priority (slightly lower than actuator)
        NULL,             
        1                 
    );
    xTaskCreatePinnedToCore(
        vSpeedCalculationTask, 
        "SpeedTask", 
        2048, 
        NULL, 
        1, // Lower priority than servo/sensor tasks is fine here
        NULL, 
        1
    );
}

void loop() {
    // Execution is handled by FreeRTOS tasks. 
    // Loop is cleanly deleted to free up the task scheduler.
    vTaskDelete(NULL);
}