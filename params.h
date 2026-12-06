// params.h - ONE table of every setting.
// Each setting can be given in robot.conf ("name value"), on the command line (--name value) and,
// if it is marked live, changed while running (type "name value"). "save" writes them all back.
#pragma once
#include <atomic>
#include <string>

enum class P : int {
    // balance controller
    KP, KD, KV, KX, KI, KIT, THETA0, UMAX, RATE_LPF, POS_MAX,
    // heading hold
    KH, KHD, KHI, HOLD_MAX,
    // joystick
    VMAX, AMAX, KTURN,
    // motor compensation
    GAIN_L, GAIN_R, DZ_L, DZ_R, DZ_BAND, DZ_RUN, DZ_VBLEND, HYST,
    // estimation and safety
    TAU, MADGWICK, FALL_DEG, ARM_DEG, STALL_TRIP_S,
    // hardware - start-up only
    PWM_HZ, PWM_CHIP, UDP_PORT, IMU_SIGN, MOT_SIGN_L, MOT_SIGN_R, ENC_SIGN_L, ENC_SIGN_R, TEST_DUTY,
    COUNT
};

struct ParamDef {
    const char* name;
    double def, min, max;
    bool live;             // may be changed while running
    const char* unit;      // "sign" = forced to -1 / +1
    const char* help;
};

class Params {
public:
    Params();
    double operator[](P p) const { return v_[(int)p].load(std::memory_order_relaxed); }
    void set(P p, double value);                          // clamps to the allowed range
    int find(const std::string& name) const;              // '-' or '_', a few short aliases; -1 if unknown
    // "" on success, otherwise a message for the user
    std::string setByName(const std::string& name, double value, bool liveOnly);
    bool loadFile(const std::string& path, std::string& messages);
    bool saveFile(const std::string& path) const;
    void print() const;                                   // compact "name=value" overview
    std::string liveList() const;                         // "kp 22 kd 0.7 ..." (live settings, for the phone)
    void printHelp() const;                               // every setting with range and meaning
    static const ParamDef& def(int i);
    static constexpr int count() { return (int)P::COUNT; }

private:
    std::atomic<double> v_[(int)P::COUNT];
};
