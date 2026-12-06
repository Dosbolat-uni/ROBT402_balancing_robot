// encoders.cpp - x4 quadrature decoding of both wheel encoders from lgpio edge alerts.
#include "encoders.h"
#include <initializer_list>
#include <iostream>

namespace {
// transition table indexed by (oldAB << 2) | newAB : +1 / -1 per valid edge, 0 for none / invalid
constexpr int DELTA[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};
}

// Claim the 4 encoder pins for both-edge alerts, read the start state, register the callback.
bool QuadEncoders::begin(int chipHandle, int chipNum, const Config& left, const Config& right) {
    h_ = chipHandle;
    chipNum_ = chipNum;
    const Config* cfg[2] = {&left, &right};
    int k = 0;
    for (int i = 0; i < 2; ++i) {
        ch_[i].a = cfg[i]->pinA;
        ch_[i].b = cfg[i]->pinB;
        ch_[i].sign = cfg[i]->sign;
        ch_[i].count = 0;
        for (int pin : {ch_[i].a, ch_[i].b}) {
            if (lgGpioClaimAlert(h_, 0, LG_BOTH_EDGES, pin, -1) < 0) {
                std::cerr << "Cannot claim encoder GPIO " << pin << " (in use by another program?)\n";
                end();
                return false;
            }
            claimed_[k++] = pin;
        }
    }
    for (auto& c : ch_) c.state = (lgGpioRead(h_, c.a) << 1) | lgGpioRead(h_, c.b);
    lgGpioSetSamplesFunc(&QuadEncoders::onAlerts, this);
    return true;
}

// Stop the callback and release the pins.
void QuadEncoders::end() {
    if (h_ < 0) return;
    lgGpioSetSamplesFunc(nullptr, nullptr);
    for (int& p : claimed_) {
        if (p >= 0) lgGpioFree(h_, p);
        p = -1;
    }
}

// Runs in lgpio's own thread: edge reports arrive in timestamp order, in batches.
void QuadEncoders::onAlerts(int n, lgGpioAlert_p alerts, void* user) {
    auto* self = static_cast<QuadEncoders*>(user);
    for (int i = 0; i < n; ++i) {
        const auto& r = alerts[i].report;
        if (r.chip != self->chipNum_ || r.flags || r.level > 1) continue;
        for (auto& c : self->ch_) {                          // find the encoder this pin belongs to
            int next;                                        // new AB state after this edge
            if (r.gpio == c.a)      next = (c.state & 1) | (r.level << 1);
            else if (r.gpio == c.b) next = (c.state & 2) | r.level;
            else continue;
            c.count.fetch_add(DELTA[(c.state << 2) | next], std::memory_order_relaxed);
            c.state = next;
            break;
        }
    }
}
