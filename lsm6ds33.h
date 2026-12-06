// lsm6ds33.h - LSM6DS33 accelerometer + gyro of the Pololu MinIMU-9 v5 (I2C address 0x6B)
// Configured for the balance loop: 416 Hz output rate, +-2 g, +-500 dps, block data update.
#pragma once
#include "I2CDevice.h"

struct ImuSample {
    float ax, ay, az;   // g   (sensor axes)
    float gx, gy, gz;   // rad/s (sensor axes, bias NOT removed)
};

class Lsm6ds33 : protected exploringRPi::I2CDevice {
public:
    explicit Lsm6ds33(unsigned int bus = 1, unsigned int address = 0x6B);
    bool init();                    // false if the chip does not answer / wrong WHO_AM_I
    bool read(ImuSample& s);        // one 12-byte burst read (gyro + accel)
private:
    static short s16(unsigned char lo, unsigned char hi) { return (short)((hi << 8) | lo); }
};
