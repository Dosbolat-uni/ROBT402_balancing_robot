// robot_hw.h - wiring and geometry of our robot (course PDF pin table, measured wheel)
#pragma once
#include <cmath>

namespace hw {
constexpr int M1_PWM = 0, M1_IN1 = 23, M1_IN2 = 24;     // motor 1 = LEFT  (pwm0 = GPIO12)
constexpr int M2_PWM = 1, M2_IN1 = 5, M2_IN2 = 6;       // motor 2 = RIGHT (pwm1 = GPIO13)
constexpr int ENC_L_A = 17, ENC_L_B = 27;               // through level shifter ch 1-2
constexpr int ENC_R_A = 22, ENC_R_B = 25;               // through level shifter ch 3-4
constexpr double CPR = 48.0 * (22.0 * 22 * 22 * 23) / (12.0 * 10 * 10 * 10);  // 979.62 counts per wheel turn
constexpr double WHEEL_R = 0.06930 / 2;                 // m (measured 69.3 mm)
constexpr double M_PER_COUNT = 2.0 * M_PI * WHEEL_R / CPR;
}  // namespace hw

constexpr double IMU_HZ = 400.0, CTRL_HZ = 200.0;
constexpr double TO_DEG = 180.0 / M_PI, TO_RAD = M_PI / 180.0;
