// motor_driver.h - Pololu Dual MC33926 driven from the Pi 5:
//   speed  = kernel hardware PWM (sysfs) on M1D2 / M2D2  (GPIO12 = pwm0, GPIO13 = pwm1)
//   direction = lgpio outputs on M1IN1/M1IN2 (GPIO23/24) and M2IN1/M2IN2 (GPIO5/6)
// Needs in /boot/firmware/config.txt:  dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
#pragma once

class Mc33926 {
public:
    struct Channel { int pwmIndex, in1, in2, sign; };  // sign: +1/-1 so that "+" rolls the wheel forward

    bool begin(int chipHandle, int pwmChip, int pwmHz, const Channel& left, const Channel& right);
    void set(double leftPercent, double rightPercent);  // -100 .. +100 % duty
    void stop();
    void end();

private:
    bool setupPwm(int i);
    void writeDuty(int i, long dutyNs);

    int h_ = -1, chip_ = 0;
    long periodNs_ = 1000000;
    Channel ch_[2]{};
    int dutyFd_[2] = {-1, -1};
    int lastDir_[2] = {2, 2};       // 2 = unknown -> first set() always writes the pins
    long lastDuty_[2] = {-1, -1};
    bool pinsClaimed_ = false;
};
