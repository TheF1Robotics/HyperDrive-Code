#include "NRL.h"
#include <cmath>

// ============================================================
//  AutoLineFollow — autonomous ARC8 line follower (UART)
// ============================================================
//
//  ARC8 has inbuilt mux controller. Communicates via UART1:
//    - 4-pin JST → UART port: RX1, TX1, 3.3V, GND
//    - 2-pin JST → D4, D5 digital port (power/control)
//
//  Starts line following immediately at START.
//  No driver controls required.
// ============================================================

// UART1 pins (from BoardPins.h: UART1_TX = 17, UART1_RX = 18)
static constexpr uint32_t ARC8_BAUD = 9600;

// ------------------------------------------------------------
//  Hardware
// ------------------------------------------------------------
static HexaDCMotor leftMotor  {{.dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM, .flipped = true}};
static HexaDCMotor rightMotor {{.dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM, .flipped = false}};

static HexaServo arm        {{.signalPin = SERVO_4, .startAngle = 60.0f}};
static HexaServo gripper    {{.signalPin = SERVO_3, .startAngle = 60.0f}};

static HexaIMU imu { hexaImuConfig() };

static TankDrive drive{leftMotor, rightMotor};

// Servo positions
static constexpr float ARM_UP       = 60.0f;
static constexpr float ARM_DOWN     = 5.0f;
static constexpr float GRIP_OPEN    = 67.0f;
static constexpr float GRIP_CLOSED  = 0.0f;

// ------------------------------------------------------------
//  ARC8 line sensor (UART)
// ------------------------------------------------------------
static constexpr int LINE_CENTRE   = 3500;   // centre position
static constexpr int LINE_CHANNELS = 8;

// Line-follow tuning
static constexpr float LINE_BASE_SPEED   = 0.17f;
static constexpr float LINE_MIN_SPEED    = 0.05f;
static constexpr float LINE_KP            = 0.38f;
static constexpr float LINE_KD            = 0.20f;
static constexpr float LINE_TURN_MAX     = 0.35f;
static constexpr float LINE_SHARP_E      = 0.55f;
static constexpr float LINE_PIVOT_TURN   = 0.20f;
static constexpr float LINE_ERROR_FILTER = 0.40f;

static constexpr uint32_t LINE_LOST_STOP_MS = 900;
static constexpr uint32_t LINE_LOST_CREEP_MS = 200;

// ------------------------------------------------------------
//  Line sensor state
// ------------------------------------------------------------
static int      s_position = -1;
static bool     s_onLine = false;
static int      s_lastSeenSide = 0;
static bool     s_sensorBlocked = false;   // set if no UART data

// ------------------------------------------------------------
//  Line-follow control state
// ------------------------------------------------------------
static bool     s_lineActive = false;
static bool     s_lost = false;
static uint32_t s_lostSinceMs = 0;
static bool     s_wasOnLine = false;
static float    s_errFiltered = 0.0f;
static float    s_prevErr = 0.0f;

// ------------------------------------------------------------
//  Servo state
// ------------------------------------------------------------
static bool  s_armUp = true;
static bool  s_gripperOpen = true;

// ============================================================
//  Helpers
// ============================================================

// Read ARC8 position from UART1 serial.
// Tries to parse an integer (0..7000) from incoming bytes.
// Returns true if a valid position was read.
static bool arc8ReadPosition(int& posOut) {
    while (Serial1.available() > 0) {
        char c = (char)Serial1.read();

        // Parse ASCII integer: digits, optional newline terminator
        static int  acc = 0;
        static bool accActive = false;

        if (c >= '0' && c <= '9') {
            acc = acc * 10 + (c - '0');
            accActive = true;
        } else if (c == '\n' || c == '\r' || c == ',' || c == ' ') {
            if (accActive) {
                posOut = acc;
                acc = 0;
                accActive = false;
                if (posOut >= 0 && posOut <= 7000) {
                    return true;   // valid position
                }
            }
        } else {
            // Non-numeric: reset accumulator
            acc = 0;
            accActive = false;
        }
    }
    return false;   // no new valid position this tick
}

// ============================================================
//  Line-follow control
// ============================================================

static void lineResetControl() {
    s_lost = false;
    s_lostSinceMs = 0;
    s_wasOnLine = false;
    s_errFiltered = 0.0f;
    s_prevErr = 0.0f;
    s_lastSeenSide = 0;
}

static void lineControl(uint32_t now) {
    if (!s_onLine) {
        s_wasOnLine = false;

        if (!s_lost) {
            s_lost = true;
            s_lostSinceMs = now;
        }

        const uint32_t lostMs = now - s_lostSinceMs;
        if (lostMs >= LINE_LOST_STOP_MS) {
            drive.stop();
            s_lineActive = false;
            s_lost = false;
            return;
        }

        if (s_lastSeenSide != 0) {
            drive.drive(0.0f, (float)s_lastSeenSide * LINE_PIVOT_TURN);
        } else if (lostMs < LINE_LOST_CREEP_MS) {
            drive.drive(0.06f, 0.0f);
        } else {
            drive.drive(0.0f, 0.0f);
        }
        return;
    }

    const bool reacquired = s_lost;
    s_lost = false;

    const float e = (float)(s_position - LINE_CENTRE) / (float)LINE_CENTRE;

    if (reacquired || !s_wasOnLine) {
        s_errFiltered = e;
        s_prevErr = e;
    } else {
        s_errFiltered += (e - s_errFiltered) * LINE_ERROR_FILTER;
    }
    s_wasOnLine = true;

    const float d = s_errFiltered - s_prevErr;
    s_prevErr = s_errFiltered;

    const float absE = fabsf(s_errFiltered);
    float forward;
    float turn;

    if (absE > LINE_SHARP_E) {
        forward = 0.0f;
        turn = (s_errFiltered > 0.0f) ? LINE_PIVOT_TURN : -LINE_PIVOT_TURN;
    } else {
        forward = LINE_BASE_SPEED -
                  (LINE_BASE_SPEED - LINE_MIN_SPEED) * (absE / LINE_SHARP_E);
        turn = LINE_KP * s_errFiltered + LINE_KD * d;
    }

    turn = constrain(turn, -LINE_TURN_MAX, LINE_TURN_MAX);
    drive.drive(forward, turn);
}

// ============================================================
//  OpMode
// ============================================================
class AutoLineFollow : public NRLOpMode {
public:
    void init() override {
        leftMotor.begin();
        rightMotor.begin();

        imu.begin();

        drive.stop();
        drive.setScale(1.0f);
        drive.setRampRate(0.15f);

        s_lineActive = false;

        // UART1 for ARC8 (RX=GPIO18, TX=GPIO17 per BoardPins.h)
        Serial1.begin(ARC8_BAUD, SERIAL_8N1, UART1_RX, UART1_TX);
    }

    void start() override {
        arm.begin();
        gripper.begin();

        arm.setPosition(ARM_UP);
        gripper.setPosition(GRIP_OPEN);

        lineResetControl();
        s_lineActive = !s_sensorBlocked;
    }

    void loop() override {
        const uint32_t now = millis();

        imu.tick(now);
        imu.read();

        // Read ARC8 position from UART1
        int newPos = -1;
        if (arc8ReadPosition(newPos)) {
            s_position = newPos;
            s_onLine = true;
            s_sensorBlocked = false;

            const int off = s_position - LINE_CENTRE;
            s_lastSeenSide = (off > 350) ? +1 : ((off < -350) ? -1 : 0);
        } else {
            // No serial data this tick
            s_onLine = false;
        }

        // Servos hold safe positions
        arm.setPosition(ARM_UP);
        gripper.setPosition(GRIP_OPEN);

        // Line following
        if (s_lineActive) {
            lineControl(now);
        } else {
            drive.stop();
        }

        // ── Telemetry ───────────────────────────────────────────
        telemetry.addData("imu_hdg", imu.getHeading());
        telemetry.addData("imu_rdy", imu.isHeadingReady() ? 1.0f : 0.0f);
        telemetry.addData("gyro_z", imu.getGyroZ());

        telemetry.addData("line_mode", s_lineActive ? 1.0f : 0.0f);
        telemetry.addData("line_on", s_onLine ? 1.0f : 0.0f);
        telemetry.addData("line_pos", (float)s_position);
        telemetry.addData("line_warn",
                          s_sensorBlocked ? "check ARC8 UART" : "ok");
    }

    void stop() override {
        drive.stop();
    }
};

REGISTER_OPMODE(AutoLineFollow, "AutoLineFollow", AUTO);
