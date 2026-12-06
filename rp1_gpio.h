// rp1_gpio.h - open the Raspberry Pi 5 RP1 GPIO chip with lgpio (number varies with OS/kernel)
#pragma once
#include <lgpio.h>
#include <cstring>

// Returns an lgpio handle (>= 0) and the chip number, or -1.
inline int openRp1Chip(int& chipNum) {
    for (int c = 0; c < 32; ++c) {
        int h = lgGpiochipOpen(c);
        if (h < 0) continue;
        lgChipInfo_t info{};
        if (lgGpioGetChipInfo(h, &info) >= 0 && std::strstr(info.label, "rp1")) {
            chipNum = c;
            return h;
        }
        lgGpiochipClose(h);
    }
    return -1;
}
