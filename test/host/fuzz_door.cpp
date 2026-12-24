// Random door commands against a model of the drive; checks where the door ends up.
// Run it after changing the assumptions about the drive in hoermann.cpp.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

#include "core/hoermann.h"

// The model's own assumptions - keep them in line with what was measured.
// SupraMatic 4: stands 0.3 s after a stop, starts 0.6 s after the command, 13 s up, 22 s down.
constexpr int kRuns = 15000;  // per cell
constexpr int kMaxRunDownMs = 500, kMaxStartDelayMs = 1000;
constexpr int kFastestTravelMs = 10000, kSlowestTravelMs = 25000;
constexpr int kMaxLossPercent = 20;  // of the frames, in two of three runs
constexpr int kStepMs = 10;

enum Kind { kNormal, kDirectReversal, kInstant };  // direct: no standing in between; instant: no delays
constexpr const char* kKindNames[] = {"normal", "direct reversal", "instant"};

struct Drive {
    double pos = 0, speed = 0;  // percent open, percent per ms
    int runDownMs = 0, startDelayMs = 0;
    bool direct = false;

    int dir = 0, lastDir = 1;  // 1 = opening, -1 = closing
    int next = 0;              // direction to start in
    bool stopping = false, byImpulse = false;
    int stopIn = 0, startIn = 0;
    int badImpulses = 0;  // to a standing or stopping door, which starts it

    bool atEnd(int d) const { return d > 0 ? pos >= 100 : pos <= 0; }

    void brake(bool impulse) {
        if (!stopping) stopIn = runDownMs;
        stopping = true;
        byImpulse = impulse;
    }
    void go(int d) {
        if (dir == d && !stopping) return;
        if (!dir && atEnd(d)) {
            next = 0;
            return;
        }
        if (!dir && !next) startIn = startDelayMs;
        next = d;
        if (dir) brake(false);
        settle();
    }
    void impulse() {
        if (dir && !(stopping && byImpulse)) {
            next = 0;
            brake(true);
        } else if (!dir && next) {
            next = 0;
        } else {
            ++badImpulses;
            go(atEnd(-1) ? 1 : atEnd(1) ? -1 : -lastDir);
        }
        settle();
    }
    void settle() {
        if (dir && stopping && stopIn <= 0) {
            stopping = false;
            dir = 0;
            startIn = direct ? 0 : startDelayMs;
        }
        if (!dir && next && startIn <= 0) {
            if (!atEnd(next)) dir = lastDir = next;
            next = 0;
        }
    }
    void step() {
        if (dir) {
            pos = std::clamp(pos + dir * speed * kStepMs * (stopping ? 0.5 : 1), 0.0, 100.0);
            stopIn -= kStepMs;
            if (atEnd(dir)) {
                stopping = false;
                dir = 0;
                startIn = startDelayMs;
            }
        } else {
            startIn -= kStepMs;
        }
        settle();
    }
    uint8_t state() const { return dir > 0 ? 0x01 : dir < 0 ? 0x02 : atEnd(1) ? 0x20 : atEnd(-1) ? 0x40 : 0x00; }
};

static std::vector<uint8_t> send(hcp::Engine& e, std::vector<uint8_t> frame, uint32_t now) {
    const uint16_t crc = hcp::crc16(frame.data(), frame.size());
    frame.push_back(crc & 0xFF);
    frame.push_back(crc >> 8);
    return e.handleFrame(frame.data(), frame.size(), now);
}

struct Result {
    bool wrongEnd, badImpulse;
};

static Result run(Kind kind, int minReportMs, int maxReportMs, uint32_t seed) {
    std::mt19937 rng(seed);
    const auto rnd = [&](int from, int to) { return from + static_cast<int>(rng() % (to - from + 1)); };

    Drive d;
    d.direct = kind == kDirectReversal;
    if (kind != kInstant) {
        d.runDownMs = rnd(0, kMaxRunDownMs);
        d.startDelayMs = rnd(0, kMaxStartDelayMs);
    }
    d.speed = 100.0 / rnd(kFastestTravelMs, kSlowestTravelMs);
    const int start = rnd(0, 3);
    d.pos = start == 0 ? 0 : start == 1 ? 100 : rnd(1, 99);
    d.lastDir = rnd(0, 1) ? 1 : -1;
    const int reportMs = rnd(minReportMs, maxReportMs);
    const int pollMs = rnd(50, std::max(50, reportMs));
    const int loss = rnd(0, 2) ? rnd(1, kMaxLossPercent) : 0;
    const uint32_t t0 = rnd(0, 1) ? 0u - rnd(0, 30000) : rnd(0, 100000);  // half of them wrap the clock

    constexpr int kStop = -1;
    struct Command {
        int atMs, target;
    };
    std::vector<Command> commands;
    for (int n = rnd(1, 6), t = 1500; n > 0; --n) {
        const int what = rnd(0, 9);
        commands.push_back({t, what < 3 ? kStop : what < 5 ? 100 * rnd(0, 1) : rnd(8, 92)});
        t += rnd(0, 2) ? rnd(20, 2500) : rnd(20, 12000);
    }

    hcp::Engine e;
    double posAtCommand = 0;
    size_t sent = 0;
    int nextReport = 0, nextPoll = pollMs / 2;
    const int endMs = commands.back().atMs + kSlowestTravelMs + 20000;
    for (int ms = 0; ms < endMs; ms += kStepMs) {
        const uint32_t now = t0 + ms;
        if (ms) d.step();
        if (sent < commands.size() && ms >= commands[sent].atMs) {
            posAtCommand = d.pos;
            const int target = commands[sent++].target;
            target == kStop ? e.stop(now) : e.setPosition(target, now);
        }
        if (ms >= nextReport) {
            nextReport += reportMs;
            if (rnd(1, 100) <= loss) continue;
            const uint8_t pos = std::lround(d.pos * 2), target = d.dir > 0 ? 200 : d.dir < 0 ? 0 : pos;
            std::vector<uint8_t> frame{0, 0x10, 0x9D, 0x31, 0, 9, 18, 0, 0, target, pos, d.state()};
            frame.resize(7 + 18);
            send(e, frame, now);
        } else if (ms >= nextPoll) {
            nextPoll += pollMs;
            if (rnd(1, 100) <= loss) continue;
            const auto reply = send(e, {2, 0x17, 0x9C, 0xB9, 0, 8, 0x9C, 0x41, 0, 2, 4, 0, 0, 0, 0}, now);
            switch (reply[7] << 8 | reply[8]) {
                case 0x0210: d.go(1); break;
                case 0x0220: d.go(-1); break;
                case 0x0240: d.impulse(); break;
            }
        }
    }

    // Allowed: travel until the engine can react, and stops left out close to an end stop.
    const int want = commands.back().target;
    const double reactionMs = (loss ? 4 : 1.2) * reportMs + 3 * pollMs + 300;
    double tolerance = 2 + d.speed * (reactionMs + d.runDownMs + (want == kStop ? d.startDelayMs : 0));
    if (want == kStop || want < 15 || want > 85) tolerance += 2 + reactionMs / 100;
    if (want == 0 || want == 100) tolerance = 0;
    const double off = std::fabs(d.pos - (want == kStop ? posAtCommand : want));
    return {d.dir || d.next || off > tolerance, d.badImpulses > 0};
}

int main() {
    bool ok = true;
    std::printf("%d runs per line                wrong end   impulse at a standing door\n", kRuns);
    for (Kind kind : {kNormal, kDirectReversal, kInstant}) {
        for (int minReportMs : {100, 500}) {
            const int maxReportMs = minReportMs == 100 ? 500 : 900;
            int wrongEnds = 0, badImpulses = 0;
            for (int seed = 0; seed < kRuns; ++seed) {
                const Result r = run(kind, minReportMs, maxReportMs, seed);
                wrongEnds += r.wrongEnd;
                badImpulses += r.badImpulse;
            }
            std::printf("%-15s  report %d-%d ms %9d   %9d\n", kKindNames[kind], minReportMs, maxReportMs, wrongEnds,
                        badImpulses);
            ok = ok && badImpulses == 0;
        }
    }
    return ok ? 0 : 1;
}
