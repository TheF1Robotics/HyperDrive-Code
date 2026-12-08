#include "NRL.h"
#include <Wire.h>
#include <esp_log.h>
#include <cstring>

// ── External I2C slave ──────────────────────────────────────────────────────
// External ESP32-S3 master: SDA -> GPIO21, SCL -> GPIO47
// Hexa D1 = GPIO35 (SDA), Hexa D3 = GPIO37 (SCL), slave address 0x42.
// NOTE: this reuses the IMU's Wire controller, so the on-board IMU is not
// available while this opmode runs. OLED stays on Wire1 and is unaffected.
static constexpr uint8_t I2C_SLAVE_ADDR = 0x42;
static portMUX_TYPE i2cMux = portMUX_INITIALIZER_UNLOCKED;
static volatile char     i2cMsg[32] = {};
static volatile uint32_t i2cCount = 0;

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

    // Print straight from the receive callback so the message can never be
    // hidden by the loop's change-detection logic.
    Serial.printf("[I2C RX] %u byte(s): %s\n", n, buf);
}

// Hardware declared at file scope (above the class).
static HexaDCMotor leftMotor  {{ .dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM }};
static HexaDCMotor rightMotor {{ .dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM, .flipped = true }};
static TankDrive    drive(leftMotor, rightMotor);
HexaServo    servo1    {{ .signalPin = SERVO_1, .startAngle = 0.0f }};
HexaServo    servo2    {{ .signalPin = SERVO_2, .startAngle = 140.0f }};
HexaServo    servo3    {{ .signalPin = SERVO_3, .startAngle = 160.0f }};
HexaServo    servo4    {{ .signalPin = SERVO_4, .startAngle = 170.0f }};

class RobotController : public NRLOpMode {
public:
    void init() override {
        leftMotor.begin();
        rightMotor.begin();
        servo1.begin();
        servo2.begin();
        servo3.begin();
        servo4.begin();
        servo1.setRampRate(60.0f);
        servo2.setRampRate(60.0f);
        servo3.setRampRate(60.0f);
        servo4.setRampRate(60.0f);
        servo1.setPosition(0.0f);
        servo2.setPosition(140.0f);
        servo3.setPosition(160.0f);
        servo4.setPosition(170.0f);
        servo1Angle = 0.0f;
        servo2Angle = 140.0f;
        servo3Angle = 160.0f;
        servo4Angle = 170.0f;
        drive.setScale(1.0f);
        drive.setRampRate(0.15f);
        precisionMode = false;

        // External I2C slave on D1/D3 (replaces the IMU bus for this run).
        Wire.end();
        Wire.begin(I2C_SLAVE_ADDR, DIGITAL_D1, DIGITAL_D3, 100000);
        Wire.onReceive(onI2CReceive);

        // The NRL engine keeps polling the IMU on Wire at 100 Hz, which logs
        // "Bus is in Slave Mode" every tick. Silence just that tag so received
        // messages stay visible on the serial monitor.
        esp_log_level_set("Wire", ESP_LOG_NONE);
        Serial.println("[I2C] slave ready at 0x42 on D1(SDA=35) / D3(SCL=37)");

        userLed.setSolid(0, 255, 0);
    }

    void loop() override {
        // Two-joystick drive: left stick Y = forward/back (reversed), right stick X = left/right turn.
        drive.drive(-gamepad1.leftY(), -gamepad1.rightX());

        // Servo 4/1/2 sequence on D-pad DOWN (collision-safe, one at a time)
        // Time-based: fixed 1 second delay between servo moves.
        // State 0: s4=170, s1=0,   s2=140  (initial/boot)
        // State 1: s4=70,   s1=180, s2=70   (first press)
        // State 2: s4=170, s1=0,   s2=140  (second press = back to state 0)
        enum SeqState : uint8_t { SEQ_IDLE = 0, SEQ_S4 = 1, SEQ_S1 = 2, SEQ_S2 = 3 };
        static uint8_t dpadDownState = 0;      // 0 = state 0 (s4=170/s1=0/s2=140), 1 = state 1 (s4=70/s1=180/s2=70)
        static SeqState seqStep = SEQ_IDLE;
        static uint32_t seqStepTime = 0;
        const uint32_t DOWN_STEP_DELAY_MS = 1500;   // fixed delay between servo moves

        if (gamepad1.justPressed(BTN_DPAD_DOWN)) {
            if (seqStep == SEQ_IDLE) {
                dpadDownState ^= 1;            // toggle target state
                seqStep = SEQ_S4;              // start sequence
                seqStepTime = millis();        // init timer
            }
        }

        // Execute sequence step by step — fixed time delay between servos
        if (seqStep != SEQ_IDLE) {
            uint32_t elapsed = millis() - seqStepTime;
            if (elapsed >= DOWN_STEP_DELAY_MS) {
                if (dpadDownState == 1) {
                    // Going to state 1: s4→70, s1→180, s2→70
                    switch (seqStep) {
                        case SEQ_S4: {
                            servo4.setPosition(70.0f);
                            servo4Angle = 70.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_S1;
                            Serial.println("[S4] D-pad DOWN -> 70 deg");
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(180.0f);
                            servo1Angle = 180.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo2.setPosition(70.0f);
                            servo2Angle = 70.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_IDLE;
                            break;
                        }
                    }
                } else {
                    // Going to state 0: s2→140, s1→0, s4→170
                    switch (seqStep) {
                        case SEQ_S4: {
                            servo2.setPosition(140.0f);
                            servo2Angle = 140.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_S1;
                            break;
                        }
                        case SEQ_S1: {
                            servo1.setPosition(0.0f);
                            servo1Angle = 0.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_S2;
                            break;
                        }
                        case SEQ_S2: {
                            servo4.setPosition(170.0f);
                            servo4Angle = 170.0f;
                            seqStepTime = millis();
                            seqStep = SEQ_IDLE;
                            Serial.println("[S4] D-pad DOWN -> 170 deg");
                            break;
                        }
                    }
                }
            }
        }

        // Servo 3 (S3) toggle on D-pad LEFT: 160 <-> 130 deg (starts at 160)
        // 300ms debounce between presses
        static uint32_t s3LastPress = 0;
        if (gamepad1.justPressed(BTN_DPAD_LEFT) && millis() - s3LastPress >= 300) {
            float s3To = (servo3Angle <= 145.0f) ? 160.0f : 130.0f;
            servo3Angle = s3To;
            servo3.setPosition(servo3Angle);
            s3LastPress = millis();
        }

        // Servo 4 (S4) toggle on D-pad UP: 170 <-> 70 deg (starts at 170)
        // Block S4 completely when S1 is at 180 (D-pad RIGHT State 1 active)
        // S4 can only move when S1 is at 0 (boot position)
        if (gamepad1.justPressed(BTN_DPAD_UP)) {
            if (servo1Angle == 180.0f) {
                Serial.println("[S4] BLOCKED: S1 at 180, S4 locked");
            } else if (servo4Angle <= 120.0f) {
                servo4.setPosition(170.0f);
                servo4Angle = 170.0f;
                Serial.println("[S4] D-pad UP -> 170 deg");
            } else {
                servo4.setPosition(70.0f);
                servo4Angle = 70.0f;
                Serial.println("[S4] D-pad UP -> 70 deg");
            }
        }

        // Servo 1/2 sequence on D-pad RIGHT (only if s4 != 170)
        // Time-based: fixed 1.5s delay between servo moves.
        // State 0: s1=0,   s2=140  (boot)
        // State 1: s1=180, s2=70   (pressed)
        enum SeqStateR : uint8_t { SEQ_R_IDLE = 0, SEQ_R_S1 = 1, SEQ_R_S2 = 2 };
        static uint8_t dpadRightState = 0;      // 0 = state 0 (s1=0/s2=140), 1 = state 1 (s1=180/s2=70)
        static SeqStateR seqStepR = SEQ_R_IDLE;
        static uint32_t seqStepTimeR = 0;
        const uint32_t RIGHT_STEP_DELAY_MS = 1500;   // fixed delay between servo moves

        if (gamepad1.justPressed(BTN_DPAD_RIGHT) && servo4Angle != 170.0f) {
            if (seqStepR == SEQ_R_IDLE) {
                dpadRightState ^= 1;            // toggle target state
                seqStepR = SEQ_R_S1;            // start sequence with S1
                seqStepTimeR = millis();        // init timer
            }
        }

        // Execute sequence step by step — fixed time delay between servos
        if (seqStepR != SEQ_R_IDLE) {
            uint32_t elapsedR = millis() - seqStepTimeR;
            if (elapsedR >= RIGHT_STEP_DELAY_MS) {
                if (dpadRightState == 0) {
                    // Going to state 1: s1→180, s2→70
                    switch (seqStepR) {
                        case SEQ_R_S1: {
                            servo1.setPosition(180.0f);
                            servo1Angle = 180.0f;
                            seqStepTimeR = millis();
                            seqStepR = SEQ_R_S2;
                            break;
                        }
                        case SEQ_R_S2: {
                            servo2.setPosition(70.0f);
                            servo2Angle = 70.0f;
                            seqStepTimeR = millis();
                            seqStepR = SEQ_R_IDLE;
                            break;
                        }
                    }
                } else {
                    // Going to state 0: s2→140, s1→0
                    switch (seqStepR) {
                        case SEQ_R_S1: {
                            servo2.setPosition(140.0f);
                            servo2Angle = 140.0f;
                            seqStepTimeR = millis();
                            seqStepR = SEQ_R_S2;
                            break;
                        }
                        case SEQ_R_S2: {
                            servo1.setPosition(0.0f);
                            servo1Angle = 0.0f;
                            seqStepTimeR = millis();
                            seqStepR = SEQ_R_IDLE;
                            break;
                        }
                    }
                }
            }
        }

        // Precision mode toggle on BTN_RT (30% power)
        if (gamepad1.justPressed(BTN_RT)) {
            precisionMode = !precisionMode;
            drive.setScale(precisionMode ? 0.3f : 1.0f);
            Serial.printf("[PRECISION] %s (scale=%.1f)\n", precisionMode ? "ON" : "OFF", precisionMode ? 0.3f : 1.0f);
            userLed.setSolid(precisionMode ? 255 : 0, precisionMode ? 165 : 255, 0);
        }

        telemetry.addData("fwd", -gamepad1.leftY());
        telemetry.addData("turn", -gamepad1.rightX());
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

        telemetry.addData("s1", servo1Angle);
        telemetry.addData("s2", servo2Angle);
        telemetry.addData("s3", servo3Angle);
        telemetry.addData("s4", servo4Angle);
        telemetry.addData("i2c", msg);
        telemetry.addData("i2cN", (float)count);
        telemetry.addData("batt", power.getBatteryVoltage());
    }

    void stop() override {
        drive.stop();
        leftMotor.stop();
        rightMotor.stop();
        userLed.setOff();
    }

private:
    float servo1Angle = 90.0f;
    float servo2Angle = 140.0f;
    float servo3Angle = 180.0f;
    float servo4Angle = 0.0f;
    uint32_t lastI2cCount = 0;
    bool precisionMode = false;
};

REGISTER_OPMODE(RobotController, "Robot Controller", TELEOP);