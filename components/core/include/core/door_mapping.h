// Hörmann <-> Matter Window Covering mapping.
// Matter lift percent100ths: 0 = fully open, 10000 = fully closed.
#pragma once

#include <cstdint>
#include <optional>

#include "core/hoermann.h"

namespace door {

uint16_t toMatter100ths(float hoermannPos);  // 0 = closed, 1 = open

// TargetPosition -> argument for Engine::setPosition (which maps the ends to close/open).
int percentOpen(uint16_t target100ths);

uint8_t operationalStatus(const hcp::Status& s);

// Last known Matter attribute values; empty = never.
struct Reported {
    std::optional<uint16_t> current, target;
    std::optional<uint8_t> opStatus;
    std::optional<bool> light;
    uint32_t holdTargetUntilMs = 0, holdLightUntilMs = 0;
};

struct Updates {
    std::optional<uint16_t> current, target;
    std::optional<uint8_t> opStatus;
    std::optional<bool> light;
    bool any() const { return current || target || opStatus || light; }
};

// Returns only the values that differ from `last` and records them there.
// Nothing while !s.valid. The target is the engine's target while the door moves,
// else the current position. Target and light are held back after noteController...().
Updates diff(const hcp::Status& s, Reported& last, uint32_t nowMs);

// A controller command changed TargetPosition or OnOff. Holds updates of that attribute for 3 s.
// That hides the old target until the drive reports the new movement, and during the run-down after
// a stop. It is longer than hcp::kCommandTtlMs, so an ignored command gets corrected afterwards.
// The light hold ends as soon as the drive reports the wanted value.
void noteControllerTarget(Reported& last, std::optional<uint16_t> target100ths, uint32_t nowMs);
void noteControllerLight(Reported& last, bool on, uint32_t nowMs);

}  // namespace door
