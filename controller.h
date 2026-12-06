// controller.h - the balancing control law, nothing else (no threads, no I/O except stall warnings).
//
//   tilt  = theta - theta0                                         [deg]  (> 0 = leaning forward)
//   vRef  = vmax * joystick_y, rate-limited by amax; xRef moves with vRef     (speed control)
//   uBal  = kp*tilt + kd*rate_filtered + kv*(v - vRef) + clamp(kx*(x - xRef) + ki*int, +-pos_max)
//           + kit*leaky_int(tilt)                                  [% duty], clamped to +-umax
//   turn  = joystick turn + heading hold (keeps the left-right wheel distance difference constant;
//           kh/khd proportional part limited to hold_max, plus khi integral that learns a left/right imbalance)
//   left  = motor(uBal + turn), right = motor(uBal - turn)
//   motor(u): direction hysteresis -> per-motor gain -> breakaway offset that fades in over |u| < dz_band
//             and fades down to dz_run once the wheel already turns that way.
#pragma once
#include "params.h"

struct CtrlIn {
    double t;              // s
    double theta, rate;    // absolute pitch [deg] and pitch rate [deg/s] from the IMU
    double vL, vR;         // wheel speeds relative to the body [m/s]
    double xL, xR;         // wheel distances relative to the body [m]
    double joyX, joyY;     // joystick -1..1 (already 0 when stale or e-stopped)
};

struct CtrlOut {
    double tilt = 0;                 // theta - theta0 [deg]
    double v = 0, x = 0;             // ground speed [m/s], distance from the hold point [m]
    double vRef = 0;                 // speed reference from the joystick [m/s]
    double uBal = 0, turn = 0;       // balance and turn command [%]
    double uL = 0, uR = 0;           // final motor duty [%]
    int stallTrip = -1;              // wheel (0 L, 1 R) driven >= 95% without turning for stall_trip_s, else -1
    int holdLag = -1;                // 0 L / 1 R: this wheel lags and the heading hold is at its limit (warning)
};

class BalanceController {
public:
    void reset(const CtrlIn& in, const Params& p);              // call when arming
    CtrlOut step(const CtrlIn& in, const Params& p, bool armed); // call every 5 ms

private:
    double motorCommand(int k, double u, double vWheel, const Params& p);
    int checkStall(double t, const double u[2], const double v[2], double tripS);

    double rateF_ = 0, vRef_ = 0, turn_ = 0;
    double xRef_ = 0, xInt_ = 0, thInt_ = 0, diffRef_ = 0;
    int lastDir_[2] = {0, 0};
    double stallSince_[2] = {-1, -1}, stallWarned_[2] = {-1e9, -1e9}, fullSince_[2] = {-1, -1};
    double holdSatSince_ = -1, holdWarned_ = -1e9;
    double holdI_ = 0;               // heading-hold integral [m*s] (left/right wheel imbalance)
};
