// lsm6ds33.cpp - IMU driver: check chip ID, configure rates/ranges, read gyro + accel.
#include "lsm6ds33.h"
#include <cmath>
#include <iostream>
#include <unistd.h>

namespace {
// LSM6DS33 registers
constexpr unsigned char WHO_AM_I = 0x0F, WHO_AM_I_VALUE = 0x69;
constexpr unsigned char CTRL1_XL = 0x10, CTRL2_G = 0x11, CTRL3_C = 0x12;
constexpr unsigned char OUTX_L_G = 0x22;            // gyro X,Y,Z then accel X,Y,Z (12 bytes)
// datasheet sensitivities
constexpr float GYRO_SCALE  = 0.0175f * (float)M_PI / 180.0f;   // 17.5 mdps/LSB at +-500 dps -> rad/s
constexpr float ACCEL_SCALE = 0.000061f;                        // 0.061 mg/LSB at +-2 g -> g
}

Lsm6ds33::Lsm6ds33(unsigned int bus, unsigned int address) : I2CDevice(bus, address) {}

// Verify WHO_AM_I and configure 416 Hz, +-2 g, +-500 dps.
bool Lsm6ds33::init() {
    unsigned char who = readRegister(WHO_AM_I);
    if (who != WHO_AM_I_VALUE) {
        std::cerr << "LSM6DS33 not found (WHO_AM_I = 0x" << std::hex << (int)who << std::dec
                  << ", expected 0x69). Check wiring / i2cdetect -y 1.\n";
        return false;
    }
    if (writeRegister(CTRL3_C, 0x44) != 0) return false;   // BDU = 1, IF_INC = 1 (auto-increment)
    if (writeRegister(CTRL1_XL, 0x60) != 0) return false;  // accel 416 Hz, +-2 g
    if (writeRegister(CTRL2_G, 0x64) != 0) return false;   // gyro  416 Hz, +-500 dps
    usleep(50000);                                          // let the outputs settle
    return true;
}

// Read 12 bytes, convert raw 16-bit values to rad/s and g.
bool Lsm6ds33::read(ImuSample& s) {
    unsigned char d[12];
    if (!readBlock(OUTX_L_G, d, sizeof d)) return false;   // one combined I2C transfer, no allocation
    s.gx = s16(d[0], d[1]) * GYRO_SCALE;
    s.gy = s16(d[2], d[3]) * GYRO_SCALE;
    s.gz = s16(d[4], d[5]) * GYRO_SCALE;
    s.ax = s16(d[6], d[7]) * ACCEL_SCALE;
    s.ay = s16(d[8], d[9]) * ACCEL_SCALE;
    s.az = s16(d[10], d[11]) * ACCEL_SCALE;
    return true;
}
