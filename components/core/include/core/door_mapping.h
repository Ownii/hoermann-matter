// Hörmann <-> Matter Window Covering mapping.
// Matter lift percent100ths: 0 = fully open, 10000 = fully closed.
#pragma once

#include <cstdint>
#include <optional>

#include "core/hoermann.h"

namespace door {

uint16_t toMatter100ths(float hoermannPos);  // 0 = closed, 1 = open

enum class Action { None, Open, Close, Stop, GoTo };

struct Decision {
    Action action;
    int percentOpen;  // only for GoTo
};

Decision onTargetChanged(uint16_t target100ths);

uint8_t operationalStatus(const hcp::Status& s);

// Last known Matter attribute values; -1 = never.
struct Reported {
    int32_t current100ths = -1;
    int32_t target100ths = -1;
    int16_t opStatus = -1;
    int8_t light = -1;
    uint32_t holdTargetUntilMs = 0;
};

struct Updates {
    std::optional<uint16_t> current, target;
    std::optional<uint8_t> opStatus;
    std::optional<bool> light;
    bool any() const { return current || target || opStatus || light; }
};

// Returns only the values that differ from `last` and records them there.
// Nothing while !s.valid. The target is the engine's target while the door moves,
// else the current position, and is held back after noteControllerTarget().
Updates diff(const hcp::Status& s, Reported& last, uint32_t nowMs);

// A controller wrote TargetPosition. Holds target updates for 3 s (longer than the
// engine's 2 s command TTL), so an ignored command gets corrected afterwards.
void noteControllerTarget(Reported& last, uint16_t target100ths, uint32_t nowMs);

}  // namespace door
