// params.cpp - settings table (defaults, ranges, help) and load/save/print/lookup functions.
#include "params.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {

struct Entry { P id; ParamDef d; };

// Defaults are the values tuned on our robot (Nov 2026). robot.conf / the command line override them.
//                    name         default   min     max    live   unit        help
const Entry TABLE[] = {
    {P::KP,         {"kp",          22.0,    0,     100,   true,  "%/deg",    "tilt gain"}},
    {P::KD,         {"kd",           0.7,    0,     5,     true,  "%/(deg/s)", "tilt-rate gain (damping)"}},
    {P::KV,         {"kv",          18.0,    0,     100,   true,  "%/(m/s)",  "speed gain (brakes drift), same sign as kp"}},
    {P::KX,         {"kx",           5.0,    0,     100,   true,  "%/m",      "position-hold gain"}},
    {P::KI,         {"ki",           0.0,    0,     50,    true,  "%/(m*s)",  "position integral (removes standing offset)"}},
    {P::KIT,        {"kit",          0.0,    0,     100,   true,  "%/(deg*s)", "leaky tilt integral (pushes through a lean held by friction)"}},
    {P::THETA0,     {"theta0",       3.1,  -20,     20,    true,  "deg",      "balance-point pitch (measure with 'zero')"}},
    {P::UMAX,       {"umax",       100.0,    0,     100,   true,  "%",        "motor command limit"}},
    {P::RATE_LPF,   {"rate_lpf",    10.0,    0,     100,   true,  "Hz",       "low-pass on the tilt rate used by kd (0 = off)"}},
    {P::POS_MAX,    {"pos_max",      8.0,    0,     50,    true,  "%",        "limit of the whole position-hold push (kx + ki)"}},
    {P::KH,         {"kh",         150.0,    0,     1000,  true,  "%/m",      "heading hold on the left-right wheel distance (0 = off)"}},
    {P::KHD,        {"khd",         10.0,    0,     100,   true,  "%/(m/s)",  "heading-hold damping"}},
    {P::KHI,        {"khi",         60.0,    0,     500,   true,  "%/(m*s)",  "heading-hold integral: learns a left/right wheel imbalance (0 = off)"}},
    {P::HOLD_MAX,   {"hold_max",    15.0,    0,     50,    true,  "%",        "heading-hold proportional output limit (the khi part adds up to 30 %)"}},
    {P::VMAX,       {"vmax",         0.25,   0,     1.5,   true,  "m/s",      "speed at full joystick = driving speed limit"}},
    {P::AMAX,       {"amax",         0.5,    0.05,  3,     true,  "m/s^2",    "joystick acceleration / braking limit"}},
    {P::KTURN,      {"kturn",       20.0,    0,     60,    true,  "%",        "turn command at full joystick"}},
    {P::GAIN_L,     {"gain_l",       1.0,    0.5,   2,     true,  "x",        "left motor gain (weaker motor > 1, see --test-motors)"}},
    {P::GAIN_R,     {"gain_r",       1.106,  0.5,   2,     true,  "x",        "right motor gain"}},
    {P::DZ_L,       {"dz_l",        38.0,    0,     60,    true,  "%",        "left breakaway (static friction) offset, see --test-ramp"}},
    {P::DZ_R,       {"dz_r",        46.0,    0,     60,    true,  "%",        "right breakaway offset"}},
    {P::DZ_BAND,    {"dz_band",      4.0,    0.1,   30,    true,  "%",        "offset fades in over |u| < dz_band (no +-offset chatter)"}},
    {P::DZ_RUN,     {"dz_run",       0.40,   0,     1,     true,  "x",        "fraction of the offset kept while the wheel turns"}},
    {P::DZ_VBLEND,  {"dz_vblend",    0.20,   0.01,  2,     true,  "m/s",      "wheel speed at which the offset has faded to dz_run"}},
    {P::HYST,       {"hyst",         6.0,    0,     30,    true,  "%",        "direction hysteresis: smaller reversals coast instead"}},
    {P::TAU,        {"tau",          0.5,    0.05,  5,     true,  "s",        "complementary-filter time constant"}},
    {P::MADGWICK,   {"madgwick",     0,      0,     1,     false, "0/1",      "1 = Madgwick quaternion pitch instead of complementary"}},
    {P::FALL_DEG,   {"fall_deg",    60.0,   10,     80,    true,  "deg",      "motors off beyond this tilt (re-arm needed)"}},
    {P::ARM_DEG,    {"arm_deg",      5.0,    1,     20,    true,  "deg",      "arming allowed only within this tilt"}},
    {P::STALL_TRIP_S, {"stall_trip_s", 1.5,  0,     10,    true,  "s",        "motors off if a wheel gets >= 95% but does not turn this long (0 = off)"}},
    {P::PWM_HZ,     {"pwm_hz",     150,    100,   20000,  false, "Hz",       "PWM frequency"}},
    {P::PWM_CHIP,   {"pwm_chip",     0,      0,     9,     false, "",         "sysfs pwmchip number"}},
    {P::UDP_PORT,   {"udp_port",  5005,   1024,  65535,   false, "",         "command / joystick port"}},
    {P::IMU_SIGN,   {"imu_sign",     1,     -1,     1,     false, "sign",     "-1 if tilting forward reads negative"}},
    {P::MOT_SIGN_L, {"mot_sign_l",   1,     -1,     1,     false, "sign",     "left motor direction"}},
    {P::MOT_SIGN_R, {"mot_sign_r",  -1,     -1,     1,     false, "sign",     "right motor direction"}},
    {P::ENC_SIGN_L, {"enc_sign_l",  -1,     -1,     1,     false, "sign",     "left encoder direction"}},
    {P::ENC_SIGN_R, {"enc_sign_r",   1,     -1,     1,     false, "sign",     "right encoder direction"}},
    {P::TEST_DUTY,  {"test_duty",   60,      5,     100,   false, "%",        "duty used by --test-motors"}},
};

// short names kept from earlier versions of this program (and the phone page)
const std::pair<const char*, const char*> ALIASES[] = {
    {"dzl", "dz_l"}, {"dzr", "dz_r"}, {"gl", "gain_l"}, {"gr", "gain_r"}, {"dzband", "dz_band"},
    {"dzrun", "dz_run"}, {"posmax", "pos_max"}, {"fall", "fall_deg"}, {"udp", "udp_port"},
    {"pwmchip", "pwm_chip"}, {"holdmax", "hold_max"}, {"speed", "vmax"}, {"accel", "amax"},
    {"stall", "stall_trip_s"},
};

ParamDef g_defs[(int)P::COUNT];

// Copy TABLE into an array indexed by P; abort if a setting was forgotten.
void buildTable() {
    static bool built = false;
    if (built) return;
    bool seen[(int)P::COUNT] = {};
    for (const auto& e : TABLE) {
        g_defs[(int)e.id] = e.d;
        seen[(int)e.id] = true;
    }
    for (int i = 0; i < (int)P::COUNT; ++i)
        if (!seen[i]) { std::fprintf(stderr, "internal error: setting #%d missing in params.cpp\n", i); std::abort(); }
    built = true;
}

// "--Dz-L" -> "dz_l"
std::string normalise(std::string s) {
    while (!s.empty() && s[0] == '-') s.erase(0, 1);      // "--kp" -> "kp"
    for (auto& c : s) c = c == '-' ? '_' : (char)std::tolower((unsigned char)c);
    return s;
}

// number -> short text ("%g")
std::string fmt(double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%g", v);
    return b;
}

}  // namespace

const ParamDef& Params::def(int i) {
    buildTable();
    return g_defs[i];
}

Params::Params() {
    buildTable();
    for (int i = 0; i < count(); ++i) v_[i].store(g_defs[i].def);
}

// Store a value, clamped to its range (signs forced to +-1).
void Params::set(P p, double value) {
    const ParamDef& d = def((int)p);
    if (!std::isfinite(value)) return;
    if (std::string(d.unit) == "sign") value = value < 0 ? -1.0 : 1.0;
    else value = std::clamp(value, d.min, d.max);
    v_[(int)p].store(value);
}

int Params::find(const std::string& nameIn) const {
    std::string n = normalise(nameIn);
    for (const auto& a : ALIASES)
        if (n == a.first) { n = a.second; break; }
    for (int i = 0; i < count(); ++i)
        if (n == g_defs[i].name) return i;
    return -1;
}

// Set by text name; start-up-only settings are refused while running.
std::string Params::setByName(const std::string& name, double value, bool liveOnly) {
    const int i = find(name);
    if (i < 0) return "unknown setting '" + name + "' (type 'help')";
    if (liveOnly && !g_defs[i].live)
        return std::string(g_defs[i].name) + " can only be set at start-up (robot.conf or --" + g_defs[i].name + ")";
    set((P)i, value);
    return "";
}

// Read "name value" lines from robot.conf; bad lines are reported, not fatal.
bool Params::loadFile(const std::string& path, std::string& messages) {
    std::ifstream f(path);
    if (!f) { messages = "cannot open " + path; return false; }
    std::string line;
    int lineNo = 0;
    bool ok = true;
    while (std::getline(f, line)) {
        ++lineNo;
        const auto hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        std::replace(line.begin(), line.end(), '=', ' ');
        std::istringstream ss(line);
        std::string name;
        double value;
        if (!(ss >> name)) continue;                         // empty / comment line
        if (!(ss >> value)) {
            messages += path + ":" + std::to_string(lineNo) + ": no number after '" + name + "'\n";
            ok = false;
            continue;
        }
        const std::string err = setByName(name, value, false);
        if (!err.empty()) { messages += path + ":" + std::to_string(lineNo) + ": " + err + "\n"; ok = false; }
    }
    return ok;
}

// Write every setting with its help text (used by the 'save' command).
bool Params::saveFile(const std::string& path) const {
    std::ofstream f(path);
    if (!f) return false;
    f << "# balance_robot settings - written by 'save'. Format: name value   (# starts a comment)\n";
    for (int i = 0; i < count(); ++i) {
        const ParamDef& d = g_defs[i];
        const std::string unit = d.unit[0] ? std::string(" [") + d.unit + "]" : std::string();
        char line[220];
        std::snprintf(line, sizeof line, "%-12s %-8s # %s%s\n", d.name, fmt((*this)[(P)i]).c_str(), d.help, unit.c_str());
        f << line;
    }
    return f.good();
}

void Params::print() const {
    std::string line;
    for (int i = 0; i < count(); ++i) {
        if (!g_defs[i].live) continue;                       // start-up settings: see 'help' / robot.conf
        const std::string item = std::string(g_defs[i].name) + "=" + fmt((*this)[(P)i]);
        if (line.size() + item.size() + 1 > 100) { std::cout << line << "\n"; line.clear(); }
        line += (line.empty() ? "" : " ") + item;
    }
    if (!line.empty()) std::cout << line << "\n";
}

std::string Params::liveList() const {
    std::string s;
    for (int i = 0; i < count(); ++i) {
        if (!g_defs[i].live) continue;
        if (!s.empty()) s += ' ';
        s += std::string(g_defs[i].name) + " " + fmt((*this)[(P)i]);
    }
    return s;
}

void Params::printHelp() const {
    std::cout << "Settings (robot.conf: 'name value', command line: --name value, live: 'name value'):\n";
    for (int i = 0; i < count(); ++i) {
        const ParamDef& d = g_defs[i];
        std::printf("  %-12s %-8s %-11s %s%s\n", d.name, fmt((*this)[(P)i]).c_str(), d.unit, d.help,
                    d.live ? "" : "  (start-up only)");
    }
}
