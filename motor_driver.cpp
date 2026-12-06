// motor_driver.cpp - MC33926 dual driver: sysfs hardware PWM for speed, lgpio pins for direction.
#include "motor_driver.h"
#include <lgpio.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

namespace {
// write one value to a sysfs file
bool writeFile(const std::string& path, const std::string& value) {
    std::ofstream f(path);
    if (!f) return false;
    f << value;
    f.flush();
    return f.good();
}
bool exists(const std::string& path) { return access(path.c_str(), F_OK) == 0; }

// GPIO number of RP1 PWM0 channel n with the pwm-2chan overlay: channel 0 -> GPIO12, channel 1 -> GPIO13
int pwmGpio(int channel) { return 12 + channel; }

// pinctrl (Raspberry Pi OS) writes the pin mux directly; the setting stays after this program exits.
bool pinctrl(const std::string& args) {
    const std::string cmd = "pinctrl set " + args + " >/dev/null 2>&1";
    int rc = std::system(cmd.c_str());
    if (rc != 0) std::cerr << "[warn] '" << "pinctrl set " << args << "' failed (rc " << rc << ")\n";
    return rc == 0;
}
}

// Claim direction pins, give GPIO12/13 to the PWM block, set up both PWM channels at duty 0.
bool Mc33926::begin(int chipHandle, int pwmChip, int pwmHz, const Channel& left, const Channel& right) {
    h_ = chipHandle;
    chip_ = pwmChip;
    periodNs_ = std::lround(1e9 / std::max(100, pwmHz));
    ch_[0] = left;
    ch_[1] = right;
    for (auto& c : ch_) {
        if (lgGpioClaimOutput(h_, 0, c.in1, 0) < 0 || lgGpioClaimOutput(h_, 0, c.in2, 0) < 0) {
            std::cerr << "Cannot claim motor direction GPIO " << c.in1 << "/" << c.in2 << "\n";
            return false;
        }
    }
    pinsClaimed_ = true;
    // A previous run (or a manual 'pinctrl set 12,13 op dl') leaves GPIO12/13 as plain outputs held low.
    // Give them back to the PWM block (alt function a0 = PWM0_CHAN0/1 on the Pi 5).
    for (auto& c : ch_) pinctrl(std::to_string(pwmGpio(c.pwmIndex)) + " a0");
    {   // which hardware is behind pwmchipN? GPIO12/13 need the RP1 PWM0 block (device name ends in 98000.pwm)
        char target[512] = {0};
        const std::string link = "/sys/class/pwm/pwmchip" + std::to_string(chip_) + "/device";
        ssize_t n = readlink(link.c_str(), target, sizeof target - 1);
        const std::string dev = n > 0 ? std::string(target, n) : std::string("?");
        std::cout << "PWM: pwmchip" << chip_ << " -> " << dev << ", " << pwmHz << " Hz\n";
        if (dev.find("98000.pwm") == std::string::npos)
            std::cout << "  [warn] this does not look like RP1 PWM0 (GPIO12/13). Check 'ls -l /sys/class/pwm' and use "
                         "--pwmchip N for the chip whose device ends in 1f00098000.pwm\n";
    }
    for (int i = 0; i < 2; ++i)
        if (!setupPwm(i)) return false;
    stop();
    return true;
}

// Export one sysfs PWM channel, set period, enable it, keep duty_cycle open for fast writes.
bool Mc33926::setupPwm(int i) {
    const std::string base = "/sys/class/pwm/pwmchip" + std::to_string(chip_);
    const std::string dir = base + "/pwm" + std::to_string(ch_[i].pwmIndex) + "/";
    if (!exists(dir)) {
        if (!writeFile(base + "/export", std::to_string(ch_[i].pwmIndex))) {
            std::cerr << "Cannot export " << dir << " - is dtoverlay=pwm-2chan enabled? Try --pwmchip N "
                         "(ls /sys/class/pwm).\n";
            return false;
        }
    }
    // udev needs a moment to create the files / set permissions after export
    for (int k = 0; k < 50 && !writeFile(dir + "duty_cycle", "0"); ++k)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!writeFile(dir + "period", std::to_string(periodNs_)) || !writeFile(dir + "duty_cycle", "0") ||
        !writeFile(dir + "enable", "1")) {
        std::cerr << "Cannot configure " << dir << " (run with sudo)\n";
        return false;
    }
    dutyFd_[i] = open((dir + "duty_cycle").c_str(), O_WRONLY);   // kept open: fast writes in the loop
    if (dutyFd_[i] < 0) {
        std::cerr << "Cannot open " << dir << "duty_cycle\n";
        return false;
    }
    return true;
}

// Write duty in ns (skipped if unchanged, saves system calls).
void Mc33926::writeDuty(int i, long dutyNs) {
    if (dutyFd_[i] < 0 || dutyNs == lastDuty_[i]) return;
    const std::string s = std::to_string(dutyNs);
    if (pwrite(dutyFd_[i], s.c_str(), s.size(), 0) == (ssize_t)s.size()) lastDuty_[i] = dutyNs;
}

// Signed duty per motor: sign -> IN1/IN2 direction pins, magnitude -> PWM duty.
void Mc33926::set(double leftPercent, double rightPercent) {
    const double u[2] = {leftPercent, rightPercent};
    for (int i = 0; i < 2; ++i) {
        const double v = std::clamp(ch_[i].sign * u[i], -100.0, 100.0);
        const int dir = v > 0 ? 1 : (v < 0 ? -1 : 0);
        if (dir != lastDir_[i] && pinsClaimed_) {
            writeDuty(i, 0);                                // never apply the old duty in the new direction
            lgGpioWrite(h_, ch_[i].in1, dir > 0 ? 1 : 0);   // 1/0 forward, 0/1 reverse, 0/0 brake
            lgGpioWrite(h_, ch_[i].in2, dir < 0 ? 1 : 0);
            lastDir_[i] = dir;
        }
        writeDuty(i, std::lround(std::fabs(v) / 100.0 * periodNs_));
    }
}

void Mc33926::stop() { set(0.0, 0.0); }

// Leave the driver SAFE after the program ends: on the Pi 5 a disabled PWM channel / released GPIO line does not
// reliably stay low, and a high or floating M1D2/M2D2 means "100 % on" for the MC33926. So the PWM pins are turned
// into plain GPIO outputs driven LOW (outputs disabled), and the direction pins are held low as well.
void Mc33926::end() {
    stop();                                                    // duty 0 first, while the PWM block still owns the pins
    if (pinsClaimed_) {
        for (auto& c : ch_) pinctrl(std::to_string(pwmGpio(c.pwmIndex)) + " op dl");
    }
    for (int i = 0; i < 2; ++i) {
        if (dutyFd_[i] >= 0) {
            close(dutyFd_[i]);
            dutyFd_[i] = -1;
        }
    }
    if (pinsClaimed_) {
        for (auto& c : ch_) {
            lgGpioWrite(h_, c.in1, 0);
            lgGpioWrite(h_, c.in2, 0);
            lgGpioFree(h_, c.in1);
            lgGpioFree(h_, c.in2);
            pinctrl(std::to_string(c.in1) + "," + std::to_string(c.in2) + " op dl");   // keep them low after exit
        }
        pinsClaimed_ = false;
    }
}
