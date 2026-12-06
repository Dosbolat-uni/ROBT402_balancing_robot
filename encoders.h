// encoders.h - two quadrature encoders read with lgpio edge alerts (x4 decoding)
#pragma once
#include <lgpio.h>
#include <atomic>
#include <cstdint>

class QuadEncoders {
public:
    struct Config { int pinA, pinB, sign; };    // sign: +1 / -1 so that "wheel rolls forward" counts up

    bool begin(int chipHandle, int chipNum, const Config& left, const Config& right);
    void end();
    // signed counts since begin(); i = 0 left, 1 right
    std::int64_t count(int i) const { return ch_[i].sign * ch_[i].count.load(std::memory_order_relaxed); }

private:
    struct Channel {
        int a = -1, b = -1, sign = 1;
        std::atomic<std::int64_t> count{0};
        int state = 0;
    };
    static void onAlerts(int n, lgGpioAlert_p alerts, void* user);

    Channel ch_[2];
    int h_ = -1, chipNum_ = -1;
    int claimed_[4] = {-1, -1, -1, -1};
};
