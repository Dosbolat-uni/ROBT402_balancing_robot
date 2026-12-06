// The main program
//   sudo ./balance_robot                 settings from robot.conf (if present), then command-line overrides
//   sudo ./balance_robot --kp 20         any setting: --name value     (see --help)
//   sudo ./balance_robot --test-ramp     bring-up tests: --test-imu / --test-encoders / --test-motors / --test-ramp
//
// Threads (as required by the assignment):
//   imu      400 Hz  read the LSM6DS33, estimate pitch (complementary filter or Madgwick)
//   encoder  200 Hz  wheel speeds and distances (the counting itself runs in lgpio's thread)
//   control  200 Hz  safety state machine + BalanceController (controller.cpp), fixed period
//   motor    event   applies each command to the MC33926; stops the motors if the controller goes silent
//   stdin / udp      keyboard and phone commands
//   logger   20 Hz   writes every control step to balance_log.csv
// Sign convention: tilt > 0 = leaning FORWARD, v > 0 = rolling FORWARD, u > 0 = drive FORWARD.
#include <lgpio.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "controller.h"
#include "encoders.h"
#include "lsm6ds33.h"
#include "motor_driver.h"
#include "params.h"
#include "robot_hw.h"
#include "rp1_gpio.h"
extern "C" {
#include "MadgwickAHRS.h"
}

// ===================================================================== shared ==
std::atomic<bool> g_quit{false};                  // set by Ctrl+C / 'quit': every thread exits
void onSignal(int) { g_quit = true; }

enum State : int { DISARMED = 0, ARMED = 1, FALLEN = 2, FAULT = 3 };
const char* stateName(int s) {
    static const char* n[] = {"DISARMED", "ARMED", "FALLEN", "FAULT"};
    return (s >= 0 && s <= 3) ? n[s] : "?";
}
std::atomic<int> g_state{DISARMED};
// requests from the command threads, consumed by the control thread
std::atomic<bool> g_reqArm{false}, g_reqOff{false}, g_reqZero{false}, g_estop{false};
std::atomic<long> g_imuErrors{0};
std::string g_configFile = "robot.conf";          // where 'save' writes

template <class T>
class Shared {                                    // tiny mutex-protected mailbox between threads
    mutable std::mutex m_;
    T v_{};
public:
    void set(const T& v) { std::lock_guard<std::mutex> l(m_); v_ = v; }
    T get() const { std::lock_guard<std::mutex> l(m_); return v_; }
};

struct ImuState   { double theta = 0, rate = 0, t = -1; std::uint64_t n = 0; };       // deg, deg/s, s
struct WheelState { double vL = 0, vR = 0, xL = 0, xR = 0, t = -1; };                // relative to the body
struct JoyState   { double x = 0, y = 0, t = -1e9; };
struct MotorCmd   { double left = 0, right = 0, t = 0; std::uint64_t seq = 0; };
struct LoopStats  { double hz = 0, pMinMs = 0, pMaxMs = 0; long overruns = 0; };
struct Status     { int state = 0; double tilt = 0, rate = 0, v = 0, uL = 0, uR = 0; };

struct Notice     { std::string text; std::uint64_t n = 0; };
Shared<Notice> g_notice;                          // last important message, also shown on the phone

// Print an important message to the terminal and pass it to the phone ("M <text>").
void notify(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void notify(const char* fmt, ...) {
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    std::fprintf(stderr, "%s\n", buf);
    static std::mutex mx;                         // two threads notifying at once must not lose a message
    std::lock_guard<std::mutex> l(mx);
    g_notice.set({buf, g_notice.get().n + 1});
}

// latest values passed between threads
Shared<ImuState> g_imu;
Shared<WheelState> g_wheel;
Shared<JoyState> g_joy;
Shared<LoopStats> g_loop;
Shared<Status> g_status;

// control -> motor thread hand-off (condition variable wakes the motor thread at once)
std::mutex g_motMx;
std::condition_variable g_motCv;
MotorCmd g_motCmd;                                // guarded by g_motMx

struct LogRow {                                   // one CSV line per control step
    double t; int state;
    float theta, rate, vRef, v, x, uBal, turn, uL, uR, periodMs, imuAgeMs, vL, vR;
};
template <size_t N>
class Ring {                                      // single-producer / single-consumer, lock-free
    std::array<LogRow, N> buf_{};
    std::atomic<size_t> head_{0}, tail_{0};
public:
    bool push(const LogRow& r) {
        size_t h = head_.load(std::memory_order_relaxed), n = (h + 1) % N;
        if (n == tail_.load(std::memory_order_acquire)) return false;   // full: drop, never block the loop
        buf_[h] = r;
        head_.store(n, std::memory_order_release);
        return true;
    }
    bool pop(LogRow& r) {
        size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) return false;
        r = buf_[t];
        tail_.store((t + 1) % N, std::memory_order_release);
        return true;
    }
};
Ring<4096> g_log;

// ==================================================================== helpers ==
double nowS() {                                   // monotonic time [s]
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

class Periodic {                                  // fixed-rate loop timing with absolute deadlines
    timespec next_{};
    long ns_;
public:
    explicit Periodic(double hz) : ns_(std::lround(1e9 / hz)) { clock_gettime(CLOCK_MONOTONIC, &next_); }
    void wait() {
        next_.tv_nsec += ns_;
        while (next_.tv_nsec >= 1000000000L) { next_.tv_nsec -= 1000000000L; ++next_.tv_sec; }
        timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        const double late = (now.tv_sec - next_.tv_sec) + (now.tv_nsec - next_.tv_nsec) * 1e-9;
        if (late > ns_ * 1e-9) { next_ = now; return; }      // more than a period late: resync, no burst
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_, nullptr);
    }
};

// Name the thread and give it SCHED_FIFO real-time priority (needs sudo).
void makeRealtime(const char* name, int prio, bool enable) {
    pthread_setname_np(pthread_self(), name);
    if (!enable) return;
    sched_param sp{};
    sp.sched_priority = prio;
    const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) std::fprintf(stderr, "[warn] %s thread: no real-time priority (%s) - run with sudo\n", name, std::strerror(rc));
}

void sleepS(double s) {
    const double end = nowS() + s;
    while (!g_quit && nowS() < end) std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

// ============================================================ IMU calibration ==
// Sensor axes -> robot axes (x forward, y left, z up), always a proper rotation (sx*sy*sz = +1).
// "Upside down" (Z down) is detected from gravity; imu_sign = -1 flips X and Y (IMU arrow pointing backward).
struct ImuAxes { int sx = 1, sy = 1, sz = 1; };

// 2 s of still samples -> gyro bias, mounting orientation and the starting pitch.
bool calibrateImu(Lsm6ds33& imu, int imuSign, std::array<double, 3>& bias, double& thetaRad, ImuAxes& ax) {
    std::cout << "Calibrating IMU - keep the robot STILL for 2 s...\n";
    const int N = 800;
    double g[3] = {0, 0, 0}, a[3] = {0, 0, 0}, gy2 = 0;
    int ok = 0;
    Periodic per(IMU_HZ);
    for (int i = 0; i < N && !g_quit; ++i) {
        per.wait();
        ImuSample s;
        if (!imu.read(s)) continue;
        g[0] += s.gx; g[1] += s.gy; g[2] += s.gz;
        a[0] += s.ax; a[1] += s.ay; a[2] += s.az;
        gy2 += (double)s.gy * s.gy;
        ++ok;
    }
    if (ok < N / 2) { std::cerr << "IMU calibration failed (" << ok << " good samples)\n"; return false; }
    for (int k = 0; k < 3; ++k) { bias[k] = g[k] / ok; a[k] /= ok; }
    const double sd = std::sqrt(std::max(0.0, gy2 / ok - bias[1] * bias[1])) * TO_DEG;
    const bool upsideDown = a[2] < -0.5;
    ax.sx = imuSign;
    ax.sy = upsideDown ? -imuSign : imuSign;
    ax.sz = upsideDown ? -1 : 1;
    thetaRad = std::atan2(-ax.sx * a[0], ax.sz * a[2]);
    std::printf("  IMU %s (accel z %+.2f g), gyro bias (%.2f, %.2f, %.2f) deg/s, noise %.2f deg/s, pitch %.1f deg\n",
                upsideDown ? "upside down - axes remapped" : "upright", a[2], bias[0] * TO_DEG, bias[1] * TO_DEG,
                bias[2] * TO_DEG, sd, thetaRad * TO_DEG);
    if (std::fabs(a[2]) < 0.5) std::cout << "  [warn] IMU Z axis is not vertical - the board must lie flat\n";
    if (sd > 1.0) std::cout << "  [warn] the robot seemed to move during calibration - restart if balancing drifts\n";
    return true;
}

// ===================================================================== threads ==
// IMU thread (400 Hz): read sensor -> remove bias -> pitch estimate -> g_imu.
void imuThread(Lsm6ds33& imu, const Params& prm, bool rt, std::array<double, 3> bias, double theta, ImuAxes axes) {
    makeRealtime("imu", 80, rt);
    const bool madgwick = prm[P::MADGWICK] > 0.5;
    if (madgwick) {                                          // start the filter at the measured pitch
        q0 = (float)std::cos(0.5 * theta); q1 = 0; q2 = (float)std::sin(0.5 * theta); q3 = 0;
        beta = 0.05f;
    }
    ImuState st;
    double tPrev = nowS();
    Periodic per(IMU_HZ);
    while (!g_quit) {
        per.wait();
        ImuSample s;
        if (!imu.read(s)) { ++g_imuErrors; continue; }       // stale timestamp -> controller faults
        const double t = nowS(), dt = std::clamp(t - tPrev, 0.0005, 0.02);
        tPrev = t;
        // bias-corrected, rotated into robot axes
        const double gx = axes.sx * (s.gx - bias[0]), gy = axes.sy * (s.gy - bias[1]), gz = axes.sz * (s.gz - bias[2]);
        const double ax = axes.sx * s.ax, ay = axes.sy * s.ay, az = axes.sz * s.az;
        if (madgwick) {
            madgwickSampleFreq = (float)(1.0 / dt);
            MadgwickAHRSupdateIMU((float)gx, (float)gy, (float)gz, (float)ax, (float)ay, (float)az);
            theta = std::asin(std::clamp(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0));   // course formula
        } else {
            const double k = prm[P::TAU] / (prm[P::TAU] + dt);
            theta = k * (theta + gy * dt) + (1.0 - k) * std::atan2(-ax, az);       // complementary filter
        }
        st.theta = theta * TO_DEG;
        st.rate = gy * TO_DEG;
        st.t = t;
        ++st.n;
        g_imu.set(st);
    }
}

// Encoder thread (200 Hz): counts -> filtered wheel speeds and distances -> g_wheel.
void encoderThread(QuadEncoders& enc, bool rt) {
    makeRealtime("encoder", 75, rt);
    constexpr double VEL_TAU = 0.03;                         // wheel-speed low-pass [s]
    std::int64_t pL = enc.count(0), pR = enc.count(1);
    double tPrev = nowS();
    WheelState w;
    Periodic per(CTRL_HZ);
    while (!g_quit) {
        per.wait();
        const double t = nowS(), dt = std::max(1e-4, t - tPrev);
        tPrev = t;
        const std::int64_t cL = enc.count(0), cR = enc.count(1);
        const double a = std::exp(-dt / VEL_TAU);
        w.vL = a * w.vL + (1 - a) * (cL - pL) * hw::M_PER_COUNT / dt;
        w.vR = a * w.vR + (1 - a) * (cR - pR) * hw::M_PER_COUNT / dt;
        pL = cL; pR = cR;
        w.xL = cL * hw::M_PER_COUNT;
        w.xR = cR * hw::M_PER_COUNT;
        w.t = t;
        g_wheel.set(w);
    }
}

// Motor thread: waits for each new command and writes it to the driver; watchdog stops motors.
void motorThread(Mc33926& drv, bool rt) {
    makeRealtime("motor", 85, rt);
    std::uint64_t seen = 0;
    std::unique_lock<std::mutex> lk(g_motMx);
    while (!g_quit) {
        g_motCv.wait_for(lk, std::chrono::milliseconds(20), [&] { return g_motCmd.seq != seen || g_quit.load(); });
        const MotorCmd c = g_motCmd;
        lk.unlock();
        if (c.seq != seen) { seen = c.seq; drv.set(c.left, c.right); }
        else if (nowS() - c.t > 0.05) drv.set(0, 0);          // controller silent for 50 ms -> stop
        lk.lock();
    }
    lk.unlock();
    drv.stop();
}

// Safety state machine + controller, every 5 ms.
void controlThread(Params& prm, bool rt) {
    makeRealtime("control", 90, rt);
    BalanceController ctl;
    const double dt = 1.0 / CTRL_HZ;
    double zeroSum = 0;
    int zeroN = -1;                                          // -1 = not zeroing
    double tLast = nowS(), pMin = 1e9, pMax = 0, statT0 = tLast;
    long nLoops = 0, overruns = 0;
    std::uint64_t seq = 0;
    Periodic per(CTRL_HZ);

    while (!g_quit) {
        per.wait();
        // ---- loop timing statistics (shown by 'status' and on the phone)
        const double t = nowS(), period = t - tLast;
        tLast = t;
        pMin = std::min(pMin, period); pMax = std::max(pMax, period);
        if (period > 1.5 * dt) ++overruns;
        ++nLoops;
        if (t - statT0 >= 1.0) {
            g_loop.set({nLoops / (t - statT0), pMin * 1e3, pMax * 1e3, overruns});
            nLoops = 0; overruns = 0; pMin = 1e9; pMax = 0; statT0 = t;
        }

        // ---- collect the latest sensor and joystick data, check they are fresh
        const ImuState im = g_imu.get();
        const WheelState w = g_wheel.get();
        const JoyState j = g_joy.get();
        const double imuAge = t - im.t, wheelAge = t - w.t;
        const bool imuOk = im.t > 0 && imuAge < 0.05;
        const bool wheelOk = w.t > 0 && wheelAge < 0.05;
        const bool joyFresh = (t - j.t) < 0.5 && !g_estop;     // phone watchdog 0.5 s, e-stop latch
        const CtrlIn in{t, im.theta, im.rate, w.vL, w.vR, w.xL, w.xR,
                        joyFresh ? std::clamp(j.x, -1.0, 1.0) : 0.0, joyFresh ? std::clamp(j.y, -1.0, 1.0) : 0.0};
        const double tilt = im.theta - prm[P::THETA0];

        // ---- safety state machine ----
        int s = g_state.load();
        const int s0 = s;
        if (g_reqOff.exchange(false)) s = DISARMED;
        if (g_reqZero.exchange(false)) {
            if (s == ARMED) notify("[zero] disarm first (MOTORS OFF) and hold the robot at its balance point");
            else { zeroSum = 0; zeroN = 0; }
        }
        if (zeroN >= 0 && imuOk) {                           // average 0.5 s of pitch -> theta0
            zeroSum += im.theta;
            if (++zeroN == 100) {
                prm.set(P::THETA0, zeroSum / zeroN);
                notify("[zero] theta0 = %.2f deg ('save' keeps it)", prm[P::THETA0]);
                zeroN = -1;
            }
        }
        if (g_reqArm.exchange(false) && s != ARMED) {
            if (!imuOk) notify("[arm] refused: IMU not running");
            else if (!wheelOk) notify("[arm] refused: encoder data not running");
            else if (zeroN >= 0) notify("[arm] refused: ZERO is still measuring (0.5 s)");
            else if (std::fabs(tilt) > prm[P::ARM_DEG])
                notify("[arm] refused: hold the robot upright first (tilt %.1f deg, limit %.1f)", tilt, prm[P::ARM_DEG]);
            else { ctl.reset(in, prm); s = ARMED; }
        }
        char faultWhy[96] = "";
        if (s == ARMED && !imuOk) { s = FAULT; std::snprintf(faultWhy, sizeof faultWhy, "IMU stopped (%.0f ms old)", imuAge * 1e3); }
        if (s == ARMED && !wheelOk) { s = FAULT; std::snprintf(faultWhy, sizeof faultWhy, "encoder data stopped (%.0f ms old)", wheelAge * 1e3); }
        if (s == ARMED && std::fabs(tilt) > prm[P::FALL_DEG]) s = FALLEN;

        // ---- control ----
        CtrlOut o = ctl.step(in, prm, s == ARMED);
        if (o.holdLag >= 0)
            notify("[warn] the %s wheel lags: heading hold at its limit and the robot still turns. Check that wheel "
                   "(rubbing, motor clamp too tight, connector) or raise gain_%c / khi",
                   o.holdLag == 0 ? "LEFT" : "RIGHT", o.holdLag == 0 ? 'l' : 'r');
        if (s == ARMED && o.stallTrip >= 0) {                // jammed wheel / unplugged encoder at full duty
            s = FAULT;
            std::snprintf(faultWhy, sizeof faultWhy, "%s wheel at %.0f%% but not turning for %.1f s",
                          o.stallTrip == 0 ? "LEFT" : "RIGHT", o.stallTrip == 0 ? o.uL : o.uR, prm[P::STALL_TRIP_S]);
            o = ctl.step(in, prm, false);                    // motors off in this same step
        }
        if (s != s0) {                                       // report state changes
            g_state = s;
            if (s == ARMED) notify("[state] ARMED - balancing");
            else if (s == FALLEN) notify("[state] FALLEN (tilt %.0f deg) - motors off. Stand it up and arm again", tilt);
            else if (s == FAULT) notify("[state] FAULT - %s - motors off", faultWhy);
            else notify("[state] DISARMED - motors off");
        }
        {                                                    // hand the command to the motor thread
            std::lock_guard<std::mutex> lk(g_motMx);
            g_motCmd = {o.uL, o.uR, t, ++seq};
        }
        g_motCv.notify_one();

        // ---- log and status (never blocks)
        g_log.push({t, s, (float)im.theta, (float)im.rate, (float)o.vRef, (float)o.v, (float)o.x, (float)o.uBal,
                    (float)o.turn, (float)o.uL, (float)o.uR, (float)(period * 1e3), (float)(imuAge * 1e3),
                    (float)w.vL, (float)w.vR});
        g_status.set({s, o.tilt, im.rate, o.v, o.uL, o.uR});
    }
}

// Logger thread: empties the ring buffer into balance_log.csv every 50 ms.
void loggerThread(const std::string& file) {
    pthread_setname_np(pthread_self(), "logger");
    std::ofstream f(file);
    if (!f) { std::cerr << "[warn] cannot write log " << file << "\n"; return; }
    f << "time_s,state,theta_deg,theta_dot_dps,v_ref_mps,v_mps,x_m,u_bal,turn,u_left,u_right,period_ms,"
         "imu_age_ms,v_left,v_right\n";
    const double t0 = nowS();
    LogRow r;
    char line[300];
    while (true) {
        bool any = false;
        while (g_log.pop(r)) {
            any = true;
            std::snprintf(line, sizeof line,
                          "%.4f,%s,%.3f,%.2f,%.3f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.4f,%.4f\n", r.t - t0,
                          stateName(r.state), r.theta, r.rate, r.vRef, r.v, r.x, r.uBal, r.turn, r.uL, r.uR,
                          r.periodMs, r.imuAgeMs, r.vL, r.vR);
            f << line;
        }
        if (g_quit && !any) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::cout << "Log saved to " << file << "\n";
}

// =================================================================== commands ==
void printCommands() {
    std::cout << "Commands: arm | off | estop | resume | zero | trim <+-deg> | status | params | save [file] | help | quit\n"
                 "          <setting> <value>   e.g. 'kp 20', 'kd 0.6', 'hyst 6'   ('help' lists all settings)\n";
}

void printStatus() {
    const Status s = g_status.get();
    const LoopStats ls = g_loop.get();
    std::printf("[%s] tilt %+.2f deg  rate %+.1f deg/s  v %+.3f m/s  uL %+.1f  uR %+.1f | loop %.1f Hz "
                "(%.2f-%.2f ms, %ld overruns) imuErr %ld\n",
                stateName(s.state), s.tilt, s.rate, s.v, s.uL, s.uR, ls.hz, ls.pMinMs, ls.pMaxMs, ls.overruns,
                g_imuErrors.load());
}

// Same parser for keyboard and UDP. UDP stays silent on errors and joystick packets.
void handleCommand(const std::string& lineIn, Params& prm, bool fromUdp) {
    std::string line = lineIn;
    for (auto& c : line) c = (char)std::tolower((unsigned char)c);
    std::istringstream ss(line);
    std::string cmd;
    if (!(ss >> cmd)) return;
    double a = 0, b = 0;
    if (cmd == "j" || cmd == "joy") { if (ss >> a >> b) g_joy.set({a, b, nowS()}); return; }
    if (cmd == "ping" || cmd == "getparams") return;        // answered by the udp thread
    if (cmd == "arm") g_reqArm = true;
    else if (cmd == "off" || cmd == "disarm" || cmd == "stop") g_reqOff = true;
    else if (cmd == "estop") { g_estop = true; std::cout << "E-STOP: references zeroed, still balancing ('resume' to drive)\n"; }
    else if (cmd == "resume") { g_estop = false; std::cout << "joystick enabled\n"; }
    else if (cmd == "zero") g_reqZero = true;
    else if (cmd == "quit" || cmd == "exit") g_quit = true;
    else if (cmd == "status") printStatus();
    else if (cmd == "params" || cmd == "gains") prm.print();
    else if (cmd == "help") { printCommands(); prm.printHelp(); }
    else if (cmd == "save") {
        std::string file = g_configFile;
        if (!fromUdp) ss >> file;                           // the network may only write robot.conf (we run as root)
        if (prm.saveFile(file)) notify("settings saved to %s", file.c_str());
        else notify("cannot write %s", file.c_str());
    } else if (cmd == "trim" && (ss >> a)) {
        prm.set(P::THETA0, prm[P::THETA0] + a);
        std::printf("theta0 = %g\n", prm[P::THETA0]);
    } else if (cmd == "dz" && (ss >> a)) {                  // both motors at once
        prm.set(P::DZ_L, a); prm.set(P::DZ_R, a);
        std::printf("dz_l = %g  dz_r = %g\n", prm[P::DZ_L], prm[P::DZ_R]);
    } else if (ss >> a) {
        const std::string err = prm.setByName(cmd, a, true);
        if (err.empty()) {
            const int i = prm.find(cmd);
            std::printf("%s = %g\n", Params::def(i).name, prm[(P)i]);
        } else if (fromUdp) notify("%s", err.c_str());
        else std::cout << err << "\n";
    } else if (fromUdp) notify("unknown command '%s'", cmd.c_str());
    else std::cout << "unknown command '" << cmd << "' (help)\n";
}

// Keyboard thread: one command per line.
void stdinThread(Params& prm) {
    pthread_setname_np(pthread_self(), "stdin");
    std::string line;
    while (!g_quit) {
        pollfd pfd{STDIN_FILENO, POLLIN, 0};
        if (poll(&pfd, 1, 200) <= 0) continue;
        if (!std::getline(std::cin, line)) { std::this_thread::sleep_for(std::chrono::milliseconds(200)); continue; }
        handleCommand(line, prm, false);
    }
}

// Commands from the phone bridge. Replies to whoever talks to us:
//   S <state> <tilt> <rate> <v> <uL> <uR> <loopHz> <estop>   5 times per second
//   P <name> <value> <name> <value> ...                       live settings, after GETPARAMS or any change
//   M <text>                                                  important messages (arm refused, zero result, ...)
// By default only programs on the Pi itself (the joystick bridge) can reach it: anyone else on the Wi-Fi
// could otherwise arm the robot or change its settings. --udp-any opens it to the network.
void udpThread(Params& prm, int port, bool anyHost) {
    pthread_setname_np(pthread_self(), "udp");
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { std::perror("udp socket"); return; }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(anyHost ? INADDR_ANY : INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)port);
    if (bind(fd, (sockaddr*)&addr, sizeof addr) < 0) { std::perror("udp bind"); close(fd); return; }
    timeval tv{0, 100000};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    std::cout << "Listening for joystick/commands on UDP port " << port
              << (anyHost ? " (all network interfaces)" : " (this Pi only; --udp-any for the network)") << "\n";
    char buf[256];
    sockaddr_in peer{};
    bool havePeer = false;
    double lastHeard = -1e9, nextStatus = 0;
    std::uint64_t noticeSeen = g_notice.get().n;
    auto reply = [&](const std::string& s) { sendto(fd, s.c_str(), s.size(), 0, (sockaddr*)&peer, sizeof peer); };
    while (!g_quit) {
        sockaddr_in from{};
        socklen_t flen = sizeof from;
        const ssize_t n = recvfrom(fd, buf, sizeof buf - 1, 0, (sockaddr*)&from, &flen);
        bool sendParams = false;
        if (n > 0) {
            buf[n] = 0;
            peer = from;
            havePeer = true;
            lastHeard = nowS();
            std::istringstream lines(buf);
            std::string line;
            while (std::getline(lines, line)) {
                handleCommand(line, prm, true);
                std::string w;
                std::istringstream(line) >> w;
                for (auto& c : w) c = (char)std::tolower((unsigned char)c);
                if (!w.empty() && w != "j" && w != "joy" && w != "ping") sendParams = true;   // settings may have changed
            }
        }
        if (havePeer && sendParams) reply("P " + prm.liveList() + "\n");
        const Notice nt = g_notice.get();
        if (nt.n != noticeSeen) {
            noticeSeen = nt.n;
            if (havePeer && nowS() - lastHeard < 5.0) reply("M " + nt.text + "\nP " + prm.liveList() + "\n");
        }
        const double t = nowS();
        if (havePeer && t - lastHeard < 5.0 && t >= nextStatus) {
            nextStatus = t + 0.2;
            const Status s = g_status.get();
            const LoopStats ls = g_loop.get();
            char msg[160];
            // S <state> <tilt deg> <rate deg/s> <v m/s> <uL %> <uR %> <loop Hz> <estop 0/1>
            const int len = std::snprintf(msg, sizeof msg, "S %s %.2f %.1f %.3f %.1f %.1f %.1f %d\n", stateName(s.state),
                                          s.tilt, s.rate, s.v, s.uL, s.uR, ls.hz, g_estop.load() ? 1 : 0);
            if (len > 0) sendto(fd, msg, (size_t)len, 0, (sockaddr*)&peer, sizeof peer);
        }
    }
    close(fd);
}

// ================================================================= test modes ==
// Spins each motor both ways (gains applied) and suggests gains that equalise the speeds.
int testMotors(Mc33926& drv, QuadEncoders& enc, const Params& prm) {
    const double duty = prm[P::TEST_DUTY], gL = prm[P::GAIN_L], gR = prm[P::GAIN_R];
    std::printf("\nMOTOR TEST at %.0f%% duty (gains L %.3f, R %.3f) - LIFT THE ROBOT. Starting in 3 s...\n", duty, gL, gR);
    sleepS(3);
    const double dl = std::min(100.0, duty * gL), dr = std::min(100.0, duty * gR);
    struct Step { const char* what; double l, r; };
    const Step steps[] = {{"LEFT  +", dl, 0}, {"LEFT  -", -dl, 0}, {"RIGHT +", 0, dr}, {"RIGHT -", 0, -dr}, {"BOTH  +", dl, dr}};
    long long cnt[5][2] = {};
    int k = 0;
    for (const auto& st : steps) {
        if (g_quit) break;
        std::printf("  %s ... ", st.what);
        std::fflush(stdout);
        const std::int64_t l0 = enc.count(0), r0 = enc.count(1);
        drv.set(st.l, st.r);
        sleepS(1.5);
        drv.set(0, 0);
        sleepS(0.7);
        cnt[k][0] = (long long)(enc.count(0) - l0);
        cnt[k][1] = (long long)(enc.count(1) - r0);
        std::printf("left counts %+6lld   right counts %+6lld\n", cnt[k][0], cnt[k][1]);
        ++k;
    }
    drv.stop();
    if (k == 5) {
        const double mL = 0.5 * (std::llabs(cnt[0][0]) + std::llabs(cnt[1][0]));
        const double mR = 0.5 * (std::llabs(cnt[2][1]) + std::llabs(cnt[3][1]));
        if (mL > 100 && mR > 100) {
            const double mx = std::max(mL, mR);
            std::printf("\nSpeed: left %.0f, right %.0f counts -> %s motor %.1f%% weaker.  Suggested: gain_l %.3f  gain_r %.3f\n",
                        mL, mR, mL < mR ? "LEFT" : "RIGHT", 100.0 * (1.0 - std::min(mL, mR) / mx),
                        std::clamp(gL * mx / mL, 0.5, 2.0), std::clamp(gR * mx / mR, 0.5, 2.0));
        }
    }
    std::cout << "\nExpected: on '+' steps the wheel rolls FORWARD with POSITIVE counts; on '-' steps the reverse.\n"
                 "Wrong direction -> mot_sign_l / mot_sign_r.  Right direction, wrong count sign -> enc_sign_l / enc_sign_r.\n";
    return 0;
}

// Ramp each motor up until it turns (breakaway), then down until it stops (running friction).
int testRamp(Mc33926& drv, QuadEncoders& enc) {
    std::cout << "\nRAMP TEST - LIFT THE ROBOT. 5% steps, 0.6 s each. Starting in 3 s (Ctrl+C aborts)...\n";
    sleepS(3);
    const char* names[2] = {"LEFT", "RIGHT"};
    double start[2] = {-1, -1}, stopAt[2] = {-1, -1};
    auto stepCounts = [&](int m, int d) {
        const std::int64_t c0 = enc.count(m);
        drv.set(m == 0 ? d : 0, m == 1 ? d : 0);
        sleepS(0.6);
        return (long long)(enc.count(m) - c0);
    };
    for (int m = 0; m < 2 && !g_quit; ++m) {
        std::printf("\n  %s motor   duty  counts/0.6s\n", names[m]);
        int d = 5;
        for (; d <= 100 && !g_quit; d += 5) {
            const long long dc = stepCounts(m, d);
            const bool starts = start[m] < 0 && std::llabs(dc) > 20;
            std::printf("     up    %3d%%   %+6lld%s\n", d, dc, starts ? "   <- starts" : "");
            if (starts) start[m] = d;
            if (start[m] > 0 && d >= start[m] + 15) break;
        }
        for (int dd = std::min(d, 100) - 5; start[m] > 0 && dd >= 0 && !g_quit; dd -= 5) {
            const long long dc = stepCounts(m, dd);
            const bool stopped = std::llabs(dc) <= 20;
            std::printf("     down  %3d%%   %+6lld%s\n", dd, dc, stopped ? "   <- stops" : "");
            if (stopped) { stopAt[m] = dd + 5; break; }
        }
        drv.set(0, 0);
        sleepS(0.8);
    }
    drv.stop();
    std::cout << "\nResult (wheels in the air - on the floor both values are higher):\n";
    for (int m = 0; m < 2; ++m) {
        if (start[m] > 0) std::printf("  %-5s starts at %.0f%%, keeps turning down to %.0f%%\n", names[m], start[m], stopAt[m]);
        else std::printf("  %-5s no counts up to 100%% (wheel turned? yes -> encoder wiring, no -> power/PWM)\n", names[m]);
    }
    if (start[0] > 0 && start[1] > 0)
        std::printf("Suggested start values: dz_l %.0f  dz_r %.0f\n", 0.9 * start[0], 0.9 * start[1]);
    return 0;
}

// Shows live counts while the wheels are turned by hand.
int testEncoders(QuadEncoders& enc) {
    std::cout << "ENCODER TEST - turn the wheels by hand (Ctrl+C to stop). One wheel turn = 980 counts.\n";
    while (!g_quit) {
        std::printf("\r  left %+8lld (%+8.1f mm)   right %+8lld (%+8.1f mm)   ", (long long)enc.count(0),
                    enc.count(0) * hw::M_PER_COUNT * 1000, (long long)enc.count(1), enc.count(1) * hw::M_PER_COUNT * 1000);
        std::fflush(stdout);
        sleepS(0.1);
    }
    std::cout << "\n";
    return 0;
}

// Shows live pitch so the sign and theta0 can be checked.
int testImu() {
    std::cout << "IMU TEST - tilt the robot FORWARD: pitch must go UP (else set imu_sign -1). Ctrl+C stops.\n";
    while (!g_quit) {
        const ImuState s = g_imu.get();
        std::printf("\r  pitch %+7.2f deg   rate %+8.2f deg/s   samples %8llu  errors %ld   ", s.theta, s.rate,
                    (unsigned long long)s.n, g_imuErrors.load());
        std::fflush(stdout);
        sleepS(0.1);
    }
    std::cout << "\n";
    return 0;
}

// ================================================================== arguments ==
struct RunOpts {
    enum Mode { RUN, TEST_IMU, TEST_ENC, TEST_MOT, TEST_RAMP } mode = RUN;
    std::string log = "balance_log.csv";
    bool realtime = true, quiet = false, udpAny = false;
};

void usage(const Params& prm) {
    std::cout << "sudo ./balance_robot [--config FILE] [--name value ...] [--log FILE] [--no-rt] [--quiet] [--udp-any]\n"
                 "                     [--test-imu | --test-encoders | --test-motors | --test-ramp]\n"
                 "Settings are read from robot.conf (if present), then the command line overrides them.\n\n";
    prm.printHelp();
}

// robot.conf first, then command-line options override it.
bool parseArgs(int argc, char** argv, RunOpts& ro, Params& prm) {
    bool explicitConfig = false;
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--config") { g_configFile = argv[i + 1]; explicitConfig = true; }
    std::ifstream probe(g_configFile);
    if (probe.good()) {
        probe.close();
        std::string msg;
        prm.loadFile(g_configFile, msg);
        std::cout << "Settings from " << g_configFile << "\n";
        if (!msg.empty()) std::cerr << msg;
    } else if (explicitConfig) {
        std::cerr << "cannot open " << g_configFile << "\n";
        return false;
    }

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto value = [&](double& v) { if (i + 1 >= argc) return false; v = std::atof(argv[++i]); return true; };
        double v1 = 0, v2 = 0;
        if (a == "--config") ++i;
        else if (a == "--log" && i + 1 < argc) ro.log = argv[++i];
        else if (a == "--no-rt") ro.realtime = false;
        else if (a == "--quiet") ro.quiet = true;
        else if (a == "--udp-any") ro.udpAny = true;
        else if (a == "--madgwick") prm.set(P::MADGWICK, 1);
        else if (a == "--test-imu") ro.mode = RunOpts::TEST_IMU;
        else if (a == "--test-encoders") ro.mode = RunOpts::TEST_ENC;
        else if (a == "--test-motors") ro.mode = RunOpts::TEST_MOT;
        else if (a == "--test-ramp") ro.mode = RunOpts::TEST_RAMP;
        else if (a == "-h" || a == "--help") { usage(prm); return false; }
        // two-value shortcuts kept from earlier versions
        else if (a == "--dz-lr" && value(v1) && value(v2)) { prm.set(P::DZ_L, v1); prm.set(P::DZ_R, v2); }
        else if (a == "--mot-gain" && value(v1) && value(v2)) { prm.set(P::GAIN_L, v1); prm.set(P::GAIN_R, v2); }
        else if (a == "--mot-sign" && value(v1) && value(v2)) { prm.set(P::MOT_SIGN_L, v1); prm.set(P::MOT_SIGN_R, v2); }
        else if (a == "--enc-sign" && value(v1) && value(v2)) { prm.set(P::ENC_SIGN_L, v1); prm.set(P::ENC_SIGN_R, v2); }
        else if (a == "--dz" && value(v1)) { prm.set(P::DZ_L, v1); prm.set(P::DZ_R, v1); }
        else if (a.rfind("--", 0) == 0 && prm.find(a) >= 0 && value(v1)) prm.setByName(a, v1, false);
        else { std::cerr << "unknown or incomplete option '" << a << "' (--help lists everything)\n"; return false; }
    }
    return true;
}

// ======================================================================= main ==
int main(int argc, char** argv) {
    Params prm;
    RunOpts ro;
    if (!parseArgs(argc, argv, ro, prm)) return 1;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    if (ro.realtime && mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
        std::cerr << "[warn] mlockall failed (run with sudo) - occasional page faults may add jitter\n";

    // ---- open hardware: GPIO chip, motor driver, encoders, IMU (+ calibration)
    int chipNum = -1;
    const int h = openRp1Chip(chipNum);
    if (h < 0) { std::cerr << "RP1 gpiochip not found (run with sudo)\n"; return 1; }

    const bool needMotors = ro.mode == RunOpts::RUN || ro.mode == RunOpts::TEST_MOT || ro.mode == RunOpts::TEST_RAMP;
    const bool needEnc = ro.mode != RunOpts::TEST_IMU;
    const bool needImu = ro.mode == RunOpts::RUN || ro.mode == RunOpts::TEST_IMU;

    Mc33926 drv;
    QuadEncoders enc;
    int rc = 0;
    if (needMotors && !drv.begin(h, (int)prm[P::PWM_CHIP], (int)prm[P::PWM_HZ],
                                 {hw::M1_PWM, hw::M1_IN1, hw::M1_IN2, (int)prm[P::MOT_SIGN_L]},
                                 {hw::M2_PWM, hw::M2_IN1, hw::M2_IN2, (int)prm[P::MOT_SIGN_R]})) rc = 1;
    if (!rc && needEnc && !enc.begin(h, chipNum, {hw::ENC_L_A, hw::ENC_L_B, (int)prm[P::ENC_SIGN_L]},
                                     {hw::ENC_R_A, hw::ENC_R_B, (int)prm[P::ENC_SIGN_R]})) rc = 1;

    Lsm6ds33 imu(1, 0x6B);
    std::array<double, 3> bias{0, 0, 0};
    double theta = 0;
    ImuAxes axes;
    if (!rc && needImu && (!imu.init() || !calibrateImu(imu, (int)prm[P::IMU_SIGN], bias, theta, axes))) rc = 1;

    // ---- run a test mode, or start all threads for normal balancing
    if (!rc) {
        if (ro.mode == RunOpts::TEST_MOT) rc = testMotors(drv, enc, prm);
        else if (ro.mode == RunOpts::TEST_RAMP) rc = testRamp(drv, enc);
        else if (ro.mode == RunOpts::TEST_ENC) rc = testEncoders(enc);
        else if (ro.mode == RunOpts::TEST_IMU) {
            std::thread ti(imuThread, std::ref(imu), std::cref(prm), ro.realtime, bias, theta, axes);
            rc = testImu();
            g_quit = true;
            ti.join();
        } else {
            std::vector<std::thread> th;
            th.emplace_back(imuThread, std::ref(imu), std::cref(prm), ro.realtime, bias, theta, axes);
            th.emplace_back(encoderThread, std::ref(enc), ro.realtime);
            th.emplace_back(motorThread, std::ref(drv), ro.realtime);
            th.emplace_back(controlThread, std::ref(prm), ro.realtime);
            th.emplace_back(loggerThread, ro.log);
            th.emplace_back(stdinThread, std::ref(prm));
            th.emplace_back(udpThread, std::ref(prm), (int)prm[P::UDP_PORT], ro.udpAny);

            std::cout << "\nReady - DISARMED (motors off). Hold the robot upright and type 'arm'.\n";
            prm.print();
            printCommands();
            double nextPrint = nowS() + 1.0;
            while (!g_quit) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if (!ro.quiet && nowS() >= nextPrint) { nextPrint += 1.0; printStatus(); }
            }
            for (auto& t : th) t.join();
        }
    }

    if (needMotors) drv.end();                               // motors off first (pins held low)
    enc.end();
    lgGpiochipClose(h);
    std::cout << "Motors off. Bye.\n";
    return rc;
}
