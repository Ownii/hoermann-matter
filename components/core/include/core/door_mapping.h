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

// Values last written to the Matter attributes; -1 = never.
struct Reported {
    int32_t current100ths = -1;
    int32_t target100ths = -1;
    int16_t opStatus = -1;
    int8_t light = -1;
};

struct Updates {
    std::optional<uint16_t> current, target;
    std::optional<uint8_t> opStatus;
    std::optional<bool> light;
    bool any() const { return current || target || opStatus || light; }
};

// Returns only the values that differ from `last` and records them there.
Updates diff(const hcp::Status& s, Reported& last);

}  // namespace door
