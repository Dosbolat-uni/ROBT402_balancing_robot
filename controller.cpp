// controller.cpp - balance law, joystick references, heading hold, motor friction compensation, stall check.
#include "controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "robot_hw.h"

namespace {
constexpr double DT = 1.0 / CTRL_HZ;
constexpr double TURN_RATE = 100.0;     // joystick turn rate limit [%/s]
constexpr double XREF_LAG_MAX = 0.15;   // the moving hold point never runs further ahead/behind than this [m]
constexpr double KI_MAX = 20.0;         // position-integral output limit [%]
constexpr double KIT_TAU = 1.0;         // leaky tilt integral: forgetting time constant [s]
constexpr double KIT_MAX = 20.0;        // leaky tilt integral output limit [%]
constexpr double HOLD_ERR_MAX = 0.10;   // heading hold never "owes" more than this [m] (anti wind-up)
constexpr double HOLD_WARN_S = 1.0;     // gap stuck at HOLD_ERR_MAX this long -> "wheel lags" warning
constexpr double HOLD_I_MAX = 30.0;     // heading-hold integral output limit [%]

// move cur toward target by at most maxStep per call (ramp)
double rateLimit(double cur, double target, double maxStep) {
    return cur + std::clamp(target - cur, -maxStep, maxStep);
}
double groundX(const CtrlIn& in) {      // wheel distance relative to the body + body rotation
    return 0.5 * (in.xL + in.xR) + hw::WHEEL_R * in.theta * TO_RAD;
}
}  // namespace

// Called on ARM: clear all filters/integrals and hold the current position and heading.
void BalanceController::reset(const CtrlIn& in, const Params& p) {
    (void)p;
    rateF_ = in.rate;
    vRef_ = 0;
    turn_ = 0;
    xRef_ = groundX(in);
    xInt_ = 0;
    thInt_ = 0;
    diffRef_ = in.xL - in.xR;
    lastDir_[0] = lastDir_[1] = 0;
    stallSince_[0] = stallSince_[1] = -1;
    fullSince_[0] = fullSince_[1] = -1;
    holdSatSince_ = -1;
    holdI_ = 0;
}

// One 5 ms control step: sensors in, motor duties out (all zero when not armed).
CtrlOut BalanceController::step(const CtrlIn& in, const Params& p, bool armed) {
    CtrlOut o;
    o.tilt = in.theta - p[P::THETA0];                        // tilt from the measured balance point

    // ---- low-pass the gyro rate for the kd term (removes motor vibration noise)
    const double fc = p[P::RATE_LPF];
    const double a = fc > 0 ? std::exp(-2.0 * M_PI * fc * DT) : 0.0;
    rateF_ = a * rateF_ + (1.0 - a) * in.rate;

    // ---- ground speed/position: encoders measure the wheel relative to the body, so add the body rotation
    o.v = 0.5 * (in.vL + in.vR) + hw::WHEEL_R * in.rate * TO_RAD;
    const double x = groundX(in);

    // joystick -> speed reference (limited to vmax, ramped with amax) and turn
    vRef_ = rateLimit(vRef_, p[P::VMAX] * in.joyY, p[P::AMAX] * DT);
    turn_ = rateLimit(turn_, p[P::KTURN] * in.joyX, TURN_RATE * DT);
    o.vRef = vRef_;

    if (!armed) {
        o.x = x - xRef_;
        return o;                                            // all motor outputs stay 0
    }

    // ---- position hold: the hold point moves at vRef, so the robot tracks the speed (and stops where it
    //      was told to stop). It never runs more than XREF_LAG_MAX away, so a blocked robot does not wind up.
    xRef_ += vRef_ * DT;
    xRef_ = std::clamp(xRef_, x - XREF_LAG_MAX, x + XREF_LAG_MAX);
    const double ki = p[P::KI];
    // Integrate only while standing and while the hold point is not being dragged along (robot > 15 cm away):
    // otherwise the integral winds up to its limit and becomes a constant push -> slow growing swings.
    const bool dragged = std::fabs(x - xRef_) > XREF_LAG_MAX - 1e-6;
    if (ki <= 0) xInt_ = 0;
    else if (dragged) xInt_ *= 1.0 - DT / 1.0;                // forget it within ~1 s
    else if (std::fabs(vRef_) < 0.01)
        xInt_ = std::clamp(xInt_ + (x - xRef_) * DT, -KI_MAX / ki, KI_MAX / ki);
    const double posMax = p[P::POS_MAX];
    const double pos = std::clamp(p[P::KX] * (x - xRef_) + ki * xInt_, -posMax, posMax);

    // ---- leaky tilt integral: grows while a lean persists, forgets within ~KIT_TAU ----
    const double kit = p[P::KIT];
    if (kit > 0) thInt_ = std::clamp(thInt_ + (o.tilt - thInt_ / KIT_TAU) * DT, -KIT_MAX / kit, KIT_MAX / kit);
    else thInt_ = 0;

    // ---- main balance law (PD on tilt + speed damping + position hold), saturated to +-umax
    const double umax = p[P::UMAX];
    o.uBal = std::clamp(p[P::KP] * o.tilt + p[P::KD] * rateF_ + p[P::KV] * (o.v - vRef_) + pos + kit * thInt_,
                        -umax, umax);

    // ---- heading hold: keep the left-right distance difference while not steering ----
    const double diff = in.xL - in.xR, dDiff = in.vL - in.vR;   // > 0 = robot turned right
    if (std::fabs(in.joyX) > 0.05 || std::fabs(turn_) > 0.5) diffRef_ = diff;
    diffRef_ = std::clamp(diffRef_, diff - HOLD_ERR_MAX, diff + HOLD_ERR_MAX);
    const double holdMax = p[P::HOLD_MAX];
    const double room = std::max(0.0, umax - std::fabs(o.uBal));   // balancing has priority over turning
    const double hErr = diff - diffRef_;
    // Integral part: learns a constant left/right imbalance (logs 23-26: at the same duty the right wheel turns
    // 30-40 % slower on the floor, more than the +-hold_max proportional part can correct). It keeps its value
    // while steering (it describes the wheels, not the heading) and only integrates while balancing leaves room.
    const double khi = p[P::KHI];
    if (khi <= 0) holdI_ = 0;
    else if (room > holdMax) holdI_ = std::clamp(holdI_ - hErr * DT, -HOLD_I_MAX / khi, HOLD_I_MAX / khi);
    const double hold = std::clamp(-(p[P::KH] * hErr + p[P::KHD] * dDiff), -holdMax, holdMax) + khi * holdI_;
    // Warning: the gap stuck at its HOLD_ERR_MAX limit means the hold cannot keep up. The wheel it pushes forward
    // is the one that lags: weaker drive on the floor (rubbing, tight motor clamp, motor/driver channel) or a
    // dead/reversed encoder. Warn only - switching the hold off would spin the robot even faster.
    if (std::fabs(hErr) > HOLD_ERR_MAX - 1e-6) {
        if (holdSatSince_ < 0) holdSatSince_ = in.t;
        else if (in.t - holdSatSince_ > HOLD_WARN_S && in.t - holdWarned_ > 5.0) {
            o.holdLag = hold > 0 ? 0 : 1;
            holdWarned_ = in.t;
        }
    } else holdSatSince_ = -1;
    o.turn = std::clamp(turn_ + hold, -room, room);

    // ---- mix: left = u + turn, right = u - turn, then per-motor compensation
    o.uL = motorCommand(0, o.uBal + o.turn, in.vL, p);
    o.uR = motorCommand(1, o.uBal - o.turn, in.vR, p);
    o.x = x - xRef_;

    // ---- protect motors/driver from a jammed wheel
    const double u[2] = {o.uL, o.uR}, v[2] = {in.vL, in.vR};
    o.stallTrip = checkStall(in.t, u, v, p[P::STALL_TRIP_S]);
    return o;
}

// One motor: hysteresis -> gain -> breakaway offset (fades in with |u|, fades down while turning).
double BalanceController::motorCommand(int k, double u, double vWheel, const Params& p) {
    // a small command against the current direction lets the motor coast instead of reversing it
    if (lastDir_[k] != 0 && u * lastDir_[k] < 0 && std::fabs(u) < p[P::HYST]) u = 0;

    // per-motor gain equalises a weaker motor
    const double a = (k == 0 ? p[P::GAIN_L] : p[P::GAIN_R]) * std::fabs(u);
    if (a < 0.05) return 0.0;

    // breakaway offset (dead-zone compensation): smaller once the wheel already turns

    double dz = k == 0 ? p[P::DZ_L] : p[P::DZ_R];
    if (vWheel * u > 0) {                                    // already turning the commanded way
        const double blend = std::min(1.0, std::fabs(vWheel) / p[P::DZ_VBLEND]);
        dz *= 1.0 - (1.0 - p[P::DZ_RUN]) * blend;
    }
    // map 0..100 % command onto dz..100 % duty (offset fades in over dz_band to avoid chatter around 0)
    const double mag = dz * std::min(1.0, a / p[P::DZ_BAND]) + (100.0 - dz) * a / 100.0;
    const double out = std::copysign(std::min(100.0, mag), u);
    lastDir_[k] = out > 0 ? 1 : -1;
    return out;
}

// A wheel driven above 60 % for 1 s whose encoder shows no motion: blocked, unplugged or driver overheating
// -> warning. Driven at >= 95 % for tripS without motion -> returns that wheel so the caller switches the motors
// off (at 95 % a free wheel always turns, so this only happens when it is jammed or the encoder is unplugged;
// it protects the motors and the MC33926 from sitting at stall current).
int BalanceController::checkStall(double t, const double u[2], const double v[2], double tripS) {
    int trip = -1;
    for (int k = 0; k < 2; ++k) {
        if (std::fabs(u[k]) >= 95.0 && std::fabs(v[k]) < 0.02) {
            if (fullSince_[k] < 0) fullSince_[k] = t;
            else if (tripS > 0 && t - fullSince_[k] > tripS) trip = k;
        } else fullSince_[k] = -1;
        if (std::fabs(u[k]) > 60.0 && std::fabs(v[k]) < 0.02) {
            if (stallSince_[k] < 0) stallSince_[k] = t;
            else if (t - stallSince_[k] > 1.0 && t - stallWarned_[k] > 5.0) {
                std::fprintf(stderr, "[warn] %s wheel driven at %+.0f%% for %.1f s but its encoder shows no motion: "
                                     "wheel blocked, encoder unplugged, or motor current limited\n",
                             k == 0 ? "LEFT" : "RIGHT", u[k], t - stallSince_[k]);
                stallWarned_[k] = t;
            }
        } else stallSince_[k] = -1;
    }
    return trip;
}
