#include "NRL.h"
#include <cmath>
#include <cstring>

// ============================================================
//  TeleOpAll — Manual control with full servo configuration
// ============================================================
//  Hardware: 4 servos + drive + IMU + I2C slave (0x42 on D1/D3)
// ============================================================

// ------------------------------------------------------------
//  Hardware Declaration
// ------------------------------------------------------------
static HexaDCMotor leftMotor  {{.dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM, .flipped = true}};
static HexaDCMotor rightMotor {{.dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM, .flipped = false}};

static HexaServo servo1 {{.signalPin = SERVO_1, .startAngle = 0.0f}};
static HexaServo servo2 {{.signalPin = SERVO_2, .startAngle = 140.0f}};
static HexaServo servo3 {{.signalPin = SERVO_3, .startAngle = 160.0f}};
static HexaServo servo4 {{.signalPin = SERVO_4, .startAngle = 170.0f}};

static HexaIMU imu { hexaImuConfig() };
static TankDrive drive{leftMotor, rightMotor};

// ------------------------------------------------------------
//  Servo Configuration Constants
// ------------------------------------------------------------
// Servo 1 (SERVO_1, pin 39)
static constexpr float SERVO1_MIN     = 0.0f;
static constexpr float SERVO1_MAX     = 180.0f;
static constexpr float SERVO1_START   = 0.0f;

// Servo 2 (SERVO_2, pin 40)
static constexpr float SERVO2_MIN     = 70.0f;
static constexpr float SERVO2_MAX     = 140.0f;
static constexpr float SERVO2_START   = 140.0f;

// Servo 3 (SERVO_3, pin 41)
static constexpr float SERVO3_MIN     = 130.0f;
static constexpr float SERVO3_MAX     = 160.0f;
static constexpr float SERVO3_START   = 160.0f;

// Servo 4 (SERVO_4, pin 42)
static constexpr float SERVO4_MIN     = 70.0f;
static constexpr float SERVO4_MAX     = 170.0f;
static constexpr float SERVO4_START   = 170.0f;

// All servos: ramp rate (degrees per second)
static constexpr float SERVO_RAMP_RATE = 60.0f;

// ------------------------------------------------------------
//  Drive Configuration
// ------------------------------------------------------------
static constexpr float DRIVE_SCALE_FULL      = 1.0f;
static constexpr float DRIVE_SCALE_PRECISION = 0.3f;
static constexpr float DRIVE_RAMP            = 0.15f;
static constexpr float DRIVE_DEADBAND        = 0.06f;

// ------------------------------------------------------------
//  Servo Key Positions
// ------------------------------------------------------------
// Servo 1: 0° ↔ 180°
static constexpr float S1_POS_0    = 0.0f;
static constexpr float S1_POS_180  = 180.0f;

// Servo 2: 70° ↔ 140°
static constexpr float S2_POS_70   = 70.0f;
static constexpr float S2_POS_140  = 140.0f;

// Servo 3: 130° ↔ 160° (toggle)
static constexpr float S3_POS_130  = 130.0f;
static constexpr float S3_POS_160  = 160.0f;
static constexpr float S3_THRESHOLD = 145.0f;

// Servo 4: 70° ↔ 170°
static constexpr float S4_POS_70   = 70.0f;
static constexpr float S4_POS_170  = 170.0f;

// Sequence timing
static constexpr uint32_t SEQ_STEP_DELAY_MS = 1500;

// ------------------------------------------------------------
//  I2C Slave Configuration
// ------------------------------------------------------------
static constexpr uint8_t I2C_SLAVE_ADDR = 0x42;
static constexpr uint32_t I2C_FREQ = 100000;

// ------------------------------------------------------------
//  Runtime State Variables
// ------------------------------------------------------------
// Servo current angles
static float servo1Angle = SERVO1_START;
static float servo2Angle = SERVO2_START;
static float servo3Angle = SERVO3_START;
static float servo4Angle = SERVO4_START;

// 3-servo sequence state machine (LB toggle)
enum SeqState : uint8_t { SEQ_IDLE = 0, SEQ_S4 = 1, SEQ_S1 = 2, SEQ_S2 = 3 };
static uint8_t armSeqState = 0;          // 0 = state 0 (s4=170/s1=0/s2=140), 1 = state 1 (s4=70/s1=180/s2=70)
static SeqState armSeqStep = SEQ_IDLE;
static uint32_t armSeqStepTime = 0;

// Servo 3 toggle (RT)
static uint32_t s3LastPress = 0;
static constexpr uint32_t S3_DEBOUNCE_MS = 300;

// Drive mode
static bool precisionMode = false;
static constexpr float PRECISION_SCALE = 0.3f;

// I2C receive buffer
static portMUX_TYPE i2cMux = portMUX_INITIALIZER_UNLOCKED;
static volatile char     i2cMsg[32] = {};
static volatile uint32_t i2cCount = 0;
static uint32_t lastI2cCount = 0;
static char lastMsg[17] = {0};

// Buzzer
static bool _buzzerOn = false;
static bool _buzzerState = false;
static uint32_t _buzzerLastToggle = 0;
static constexpr uint32_t BUZZER_PERIOD_US = 500;

// ------------------------------------------------------------
//  Helpers
// ------------------------------------------------------------
static float applyDeadband(float v) {
    return fabsf(v) < DRIVE_DEADBAND ? 0.0f : v;
}

static void clampServoAngles() {
    servo1Angle = constrain(servo1Angle, SERVO1_MIN, SERVO1_MAX);
    servo2Angle = constrain(servo2Angle, SERVO2_MIN, SERVO2_MAX);
    servo3Angle = constrain(servo3Angle, SERVO3_MIN, SERVO3_MAX);
    servo4Angle = constrain(servo4Angle, SERVO4_MIN, SERVO4_MAX);
}

// I2C receive callback
static void onI2CReceive(int count) {
    char buf[32];
    uint8_t n = 0;
    while (Wire.available() && n < sizeof(buf) - 1) {
        buf[n++] = (char)Wire.read();
    }
    buf[n] = '\0';

    portENTER_CRITICAL(&i2cMux);
    memcpy((void*)i2cMsg, buf, n + 1);
    i2cCount++;
    portEXIT_CRITICAL(&i2cMux);

    Serial.printf("[I2C RX] %u byte(s): %s\n", n, buf);
}

// ------------------------------------------------------------
//  OpMode
// ------------------------------------------------------------
class TeleOpAll : public NRLOpMode {
public:
    void init() override {
        leftMotor.begin();
        rightMotor.begin();

        // Servo begin() drives to startAngle — INIT must be motionless
        servo1.begin();
        servo2.begin();
        servo3.begin();
        servo4.begin();

        // Set ramp rates
        servo1.setRampRate(SERVO_RAMP_RATE);
        servo2.setRampRate(SERVO_RAMP_RATE);
        servo3.setRampRate(SERVO_RAMP_RATE);
        servo4.setRampRate(SERVO_RAMP_RATE);

        // Initialize servo positions
        servo1Angle = SERVO1_START;
        servo2Angle = SERVO2_START;
        servo3Angle = SERVO3_START;
        servo4Angle = SERVO4_START;

        servo1.setPosition(servo1Angle);
        servo2.setPosition(servo2Angle);
        servo3.setPosition(servo3Angle);
        servo4.setPosition(servo4Angle);

        // Drive config
        drive.setScale(DRIVE_SCALE_FULL);
        drive.setRampRate(DRIVE_RAMP);
        drive.stop();

        // I2C Slave on D1/D3 (replaces IMU bus)
        Wire.end();
        Wire.begin(I2C_SLAVE_ADDR, DIGITAL_D1, DIGITAL_D3, I2C_FREQ);
        Wire.onReceive(onI2CReceive);
        esp_log_level_set("Wire", ESP_LOG_NONE);

        // Buzzer
        pinMode(BUZZER_PIN, OUTPUT);
        digitalWrite(BUZZER_PIN, LOW);

        // IMU
        imu.begin();
        imu.zeroHeading();

        // Reset sequence states
        armSeqState = 0;
        armSeqStep = SEQ_IDLE;
        armSeqStepTime = 0;
        s3LastPress = 0;
        precisionMode = false;
        lastI2cCount = 0;
    }

    void start() override {
        // Servos already begun in init() for this OpMode
        // (init() runs once per power cycle, start() per match)
    }

    void loop() override {
        const uint32_t now = millis();

        imu.tick(now);
        imu.read();

        // =====================================================
        //  DRIVE CONTROLS
        // =====================================================
        // Left stick Y = forward/back, Right stick X = turn
        float fwd = applyDeadband(-gamepad1.leftY());
        float turn = applyDeadband(-gamepad1.rightX());
        drive.drive(fwd, turn);

        // =====================================================
        //  PRECISION MODE TOGGLE — DPAD_LEFT
        // =====================================================
        if (gamepad1.justPressed(BTN_DPAD_LEFT)) {
            precisionMode = !precisionMode;
            drive.setScale(precisionMode ? PRECISION_SCALE : DRIVE_SCALE_FULL);
            Serial.printf("[PRECISION] %s (scale=%.1f)\n", precisionMode ? "ON" : "OFF", precisionMode ? PRECISION_SCALE : DRIVE_SCALE_FULL);
        }

        // =====================================================
        //  ARM 3-SERVO SEQUENCE — LB (Left Shoulder)
        // =====================================================
        // Toggles between two states with 1.5s delays between servos
        // State 0: S4=170, S1=0,   S2=140
        // State 1: S4=70,   S1=180, S2=70
        if (gamepad1.justPressed(BTN_LB)) {
            if (armSeqStep == SEQ_IDLE) {
                armSeqState ^= 1;            // toggle target state
                armSeqStep = SEQ_S4;         // start sequence with S4
                armSeqStepTime = now;        // init timer
                Serial.printf("[ARM SEQ] Starting → State %d\n", armSeqState);
            }
        }

        // Execute 3-servo sequence step by step
        if (armSeqStep != SEQ_IDLE) {
            uint32_t elapsed = now - armSeqStepTime;
            if (elapsed >= SEQ_STEP_DELAY_MS) {
                if (armSeqState == 1) {
                    // Going to state 1: S4→70, S1→180, S2→70
                    switch (armSeqStep) {
                        case SEQ_S4: {
                            servo4.setPosition(S4_POS_70);
                            servo4Angle = S4_POS_70;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S1;
                            Serial.println("[S4] → 70 deg");
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(S1_POS_180);
                            servo1Angle = S1_POS_180;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo2.setPosition(S2_POS_70);
                            servo2Angle = S2_POS_70;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_IDLE;
                            break;
                        }
                    }
                } else {
                    // Going to state 0: S2→140, S1→0, S4→170
                    switch (armSeqStep) {
                        case SEQ_S4: {
                            servo2.setPosition(S2_POS_140);
                            servo2Angle = S2_POS_140;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S1;
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(S1_POS_0);
                            servo1Angle = S1_POS_0;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo4.setPosition(S4_POS_170);
                            servo4Angle = S4_POS_170;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_IDLE;
                            Serial.println("[S4] → 170 deg");
                            break;
                        }
                    }
                }
            }
        }

        // =====================================================
        //  SERVO 3 TOGGLE — RB (Right Shoulder)
        // =====================================================
        // Toggles between 160° and 130°
        if (gamepad1.justPressed(BTN_RB) && (now - s3LastPress >= S3_DEBOUNCE_MS)) {
            float s3To = (servo3Angle <= S3_THRESHOLD) ? S3_POS_160 : S3_POS_130;
            servo3Angle = s3To;
            servo3.setPosition(servo3Angle);
            s3LastPress = now;
            Serial.printf("[S3] Toggle → %.0f deg\n", servo3Angle);
        }

        // =====================================================
        //  BUZZER TOGGLE — DPAD_UP
        // =====================================================
        if (gamepad1.justPressed(BTN_DPAD_UP)) {
            _buzzerOn = !_buzzerOn;
            Serial.printf("[BUZZER] %s\n", _buzzerOn ? "ON" : "OFF");
        }

        // =====================================================
        //  Execute sequence state machines
        // =====================================================

        // --- 3-Servo Arm Sequence (LB toggle) ---
        if (armSeqStep != SEQ_IDLE) {
            uint32_t elapsed = now - armSeqStepTime;
            if (elapsed >= SEQ_STEP_DELAY_MS) {
                if (armSeqState == 1) {
                    // Going to state 1: S4→70, S1→180, S2→70
                    switch (armSeqStep) {
                        case SEQ_S4: {
                            servo4.setPosition(S4_POS_70);
                            servo4Angle = S4_POS_70;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S1;
                            Serial.println("[S4] → 70 deg");
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(S1_POS_180);
                            servo1Angle = S1_POS_180;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo2.setPosition(S2_POS_70);
                            servo2Angle = S2_POS_70;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_IDLE;
                            break;
                        }
                    }
                } else {
                    // Going to state 0: S2→140, S1→0, S4→170
                    switch (armSeqStep) {
                        case SEQ_S4: {
                            servo2.setPosition(S2_POS_140);
                            servo2Angle = S2_POS_140;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S1;
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(S1_POS_0);
                            servo1Angle = S1_POS_0;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo4.setPosition(S4_POS_170);
                            servo4Angle = S4_POS_170;
                            armSeqStepTime = now;
                            armSeqStep = SEQ_IDLE;
                            Serial.println("[S4] → 170 deg");
                            break;
                        }
                    }
                }
            }
        }

        // =====================================================
        //  BUZZER TOGGLE
        // =====================================================
        if (_buzzerOn) {
            uint32_t nowUs = micros();
            if (nowUs - _buzzerLastToggle >= BUZZER_PERIOD_US) {
                _buzzerState = !_buzzerState;
                digitalWrite(BUZZER_PIN, _buzzerState);
                _buzzerLastToggle = nowUs;
            }
        } else {
            digitalWrite(BUZZER_PIN, LOW);
        }

        // =====================================================
        //  Write all servo positions
        // =====================================================
        servo1.setPosition(servo1Angle);
        servo2.setPosition(servo2Angle);
        servo3.setPosition(servo3Angle);
        servo4.setPosition(servo4Angle);

        // =====================================================
        //  I2C message handling
        // =====================================================
        char msg[17];
        uint32_t count;
        portENTER_CRITICAL(&i2cMux);
        strncpy(msg, (const char*)i2cMsg, sizeof(msg) - 1);
        msg[sizeof(msg) - 1] = '\0';
        count = i2cCount;
        portEXIT_CRITICAL(&i2cMux);

        if (count != lastI2cCount) {
            lastI2cCount = count;
            Serial.print("[I2C] ");
            Serial.println(msg);
        }

        // ── Telemetry ──────────────────────────────────────────
        telemetry.addData("s1", servo1Angle);
        telemetry.addData("s2", servo2Angle);
        telemetry.addData("s3", servo3Angle);
        telemetry.addData("s4", servo4Angle);
        telemetry.addData("i2c", msg);
        telemetry.addData("i2cN", (float)count);
        telemetry.addData("batt", power.getBatteryVoltage());
        telemetry.addData("imu_hdg", imu.getHeading());
        telemetry.addData("imu_rdy", imu.isHeadingReady() ? 1.0f : 0.0f);
        telemetry.addData("precision", precisionMode ? 1.0f : 0.0f);
        telemetry.addData("drive_scale", drive.getScale());
    }

    void stop() override {
        drive.stop();
        leftMotor.stop();
        rightMotor.stop();
    }
};

REGISTER_OPMODE(TeleOpAll, "TeleOpAll", TELEOP);