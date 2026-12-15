/**
 * @file chillmotion_prober.ino
 * @brief Arduino-ready entry point for the ChillMotion Prober 5-bar linkage.
 *
 * Target hardware:
 *   - Arduino Uno / Nano / Mega / ESP32 / STM32 with CNC Shield v3 pinout
 *   - 2x NEMA 17 17HS15-1504S steppers driven by A4988 at 1/16 microstepping + 6:1 gear reduction
 *   - 2x Xurui XV-156 homing microswitches (active-LOW, INPUT_PULLUP)
 *
 * Non-blocking design:
 *   `loop()` never calls `delay()`. All stepping, settling, probing dwell
 *   (30,000 ms official / 2,000 ms DEMO_MODE), and post-dwell coil hold
 *   (500 ms) run through `MotionController::update()`.
 *
 * Serial Commands (115200 baud, newline-terminated):
 *   M <x_mm> <y_mm>   Move probe to (x, y) mm and run settle -> dwell -> post-hold
 *   H                 Run non-blocking homing to Xurui XV-156 switches
 *   D <0|1>           Set dwell mode: 0 = Official (30 s), 1 = Demo (2 s)
 *   S                 Print current state, pose, angles, and holding torque status
 *   E                 Emergency stop (holds coils energized)
 *   C                 Clear fault state
 */

#include <Arduino.h>
#include <cstdlib>

#include "config.h"
#include "kinematics.h"
#include "motion_controller.h"

namespace {

class ArduinoHardware final : public chillmotion::HardwareInterface {
public:
    void init_pins() override {
        pinMode(chillmotion::config::PIN_STEP_L, OUTPUT);
        pinMode(chillmotion::config::PIN_DIR_L, OUTPUT);
        pinMode(chillmotion::config::PIN_STEP_R, OUTPUT);
        pinMode(chillmotion::config::PIN_DIR_R, OUTPUT);
        pinMode(chillmotion::config::PIN_ENABLE, OUTPUT);

        digitalWrite(chillmotion::config::PIN_STEP_L, LOW);
        digitalWrite(chillmotion::config::PIN_STEP_R, LOW);
        set_motors_enabled(false);

        pinMode(chillmotion::config::PIN_LIMIT_L, INPUT_PULLUP);
        pinMode(chillmotion::config::PIN_LIMIT_R, INPUT_PULLUP);
    }

    void set_motors_enabled(bool enabled) override {
        const uint8_t level = chillmotion::config::STEPPER_ENABLE_ACTIVE_LOW
                                  ? (enabled ? LOW : HIGH)
                                  : (enabled ? HIGH : LOW);
        digitalWrite(chillmotion::config::PIN_ENABLE, level);
    }

    void set_dir_left(bool positive) override {
        const bool level = chillmotion::config::INVERT_DIR_L ? !positive : positive;
        digitalWrite(chillmotion::config::PIN_DIR_L, level ? HIGH : LOW);
        delayMicroseconds(chillmotion::config::DIR_SETUP_US);
    }

    void set_dir_right(bool positive) override {
        const bool level = chillmotion::config::INVERT_DIR_R ? !positive : positive;
        digitalWrite(chillmotion::config::PIN_DIR_R, level ? HIGH : LOW);
        delayMicroseconds(chillmotion::config::DIR_SETUP_US);
    }

    void pulse_step_left() override {
        digitalWrite(chillmotion::config::PIN_STEP_L, HIGH);
        delayMicroseconds(chillmotion::config::STEP_PULSE_US);
        digitalWrite(chillmotion::config::PIN_STEP_L, LOW);
    }

    void pulse_step_right() override {
        digitalWrite(chillmotion::config::PIN_STEP_R, HIGH);
        delayMicroseconds(chillmotion::config::STEP_PULSE_US);
        digitalWrite(chillmotion::config::PIN_STEP_R, LOW);
    }

    bool read_limit_left() const override {
        return digitalRead(chillmotion::config::PIN_LIMIT_L) == LOW;
    }

    bool read_limit_right() const override {
        return digitalRead(chillmotion::config::PIN_LIMIT_R) == LOW;
    }

    std::uint32_t micros() const override { return static_cast<std::uint32_t>(::micros()); }
    std::uint32_t millis() const override { return static_cast<std::uint32_t>(::millis()); }
};

ArduinoHardware g_hw;
chillmotion::MotionController g_controller(g_hw);

char g_rx_buf[64];
std::uint8_t g_rx_len = 0U;
bool g_rx_overflow = false;

void print_status() {
    const auto fk = g_controller.current_pose();
    Serial.print(F("STATE="));
    Serial.print(static_cast<int>(g_controller.state()));
    Serial.print(F(" HOLD="));
    Serial.print(g_controller.is_holding_torque_active() ? 1 : 0);
    Serial.print(F(" DEMO="));
    Serial.print(g_controller.is_demo_mode() ? 1 : 0);
    Serial.print(F(" DWELL_MS="));
    Serial.print(g_controller.active_dwell_ms());
    Serial.print(F(" XY=("));
    Serial.print(fk.probe_tip.x, 3);
    Serial.print(F(","));
    Serial.print(fk.probe_tip.y, 3);
    Serial.print(F(") TH=("));
    Serial.print(g_controller.current_angle_l_deg(), 3);
    Serial.print(F(","));
    Serial.print(g_controller.current_angle_r_deg(), 3);
    Serial.println(F(")"));
}

void handle_line(const char* line) {
    if (line[0] == '\0') {
        return;
    }
    switch (line[0]) {
        case 'M':
        case 'm': {
            char* end1 = nullptr;
            char* end2 = nullptr;
            const double x = std::strtod(line + 1, &end1);
            const double y = (end1 != line + 1) ? std::strtod(end1, &end2) : 0.0;
            if (end1 != line + 1 && end2 != end1) {
                const auto res = g_controller.move_to(x, y);
                if (!res.ok()) {
                    if (res.error == chillmotion::KinematicsError::ControllerFault) {
                        Serial.println(F("ERR FAULT"));
                    } else if (res.error == chillmotion::KinematicsError::ControllerBusy) {
                        Serial.println(F("ERR BUSY"));
                    } else {
                        Serial.print(F("ERR IK="));
                        Serial.println(static_cast<int>(res.error));
                    }
                } else {
                    if (res.near_singularity_warning) {
                        Serial.print(F("WARN GAMMA="));
                        Serial.println(res.transmission_deg, 1);
                    }
                    Serial.println(F("OK MOVE"));
                }
            } else {
                Serial.println(F("ERR SYNTAX: M <x> <y>"));
            }
            break;
        }
        case 'H':
        case 'h':
            g_controller.start_homing();
            Serial.println(F("OK HOMING"));
            break;
        case 'D':
        case 'd': {
            char* endp = nullptr;
            const long flag = std::strtol(line + 1, &endp, 10);
            if (endp != line + 1) {
                g_controller.set_demo_mode(flag != 0L);
                Serial.print(F("OK DWELL_MS="));
                Serial.println(g_controller.active_dwell_ms());
            }
            break;
        }
        case 'S':
        case 's':
            print_status();
            break;
        case 'E':
        case 'e':
            g_controller.emergency_stop(false);
            Serial.println(F("OK ESTOP (COILS LOCKED)"));
            break;
        case 'C':
        case 'c':
            g_controller.clear_fault();
            Serial.println(F("OK CLEAR"));
            break;
        default:
            Serial.println(F("ERR UNKNOWN CMD"));
            break;
    }
}

void poll_serial() {
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (g_rx_overflow) {
                Serial.println(F("ERR LINE TOO LONG"));
            } else {
                g_rx_buf[g_rx_len] = '\0';
                handle_line(g_rx_buf);
            }
            g_rx_len = 0U;
            g_rx_overflow = false;
        } else if (g_rx_len < sizeof(g_rx_buf) - 1U) {
            g_rx_buf[g_rx_len++] = ch;
        } else {
            g_rx_overflow = true;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    g_controller.begin();
    Serial.println(F("ChillMotion Prober Firmware Ready"));
    print_status();
}

void loop() {
    // Non-blocking motion, settle, dwell, and post-dwell hold state machine
    g_controller.update();
    poll_serial();
}
