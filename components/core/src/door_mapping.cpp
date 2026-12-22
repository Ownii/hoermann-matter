#include "core/door_mapping.h"

#include <algorithm>
#include <cmath>

namespace door {

static constexpr uint32_t targetHoldMs = 3000;

uint16_t toMatter100ths(float hoermannPos) {
    return std::clamp(std::lround((1.0f - hoermannPos) * 10000.0f), 0L, 10000L);
}

int percentOpen(uint16_t target100ths) {
    return std::clamp(100 - (target100ths + 50) / 100, 0, 100);
}

uint8_t operationalStatus(const hcp::Status& s) {
    constexpr uint8_t opening = 0x05, closing = 0x0A;  // global + lift fields
    if (!hcp::isMoving(s.state)) return 0;
    if (s.state == hcp::DoorState::Opening) return opening;
    if (s.state == hcp::DoorState::Closing) return closing;
    return s.targetPosition > s.currentPosition ? opening : closing;  // vent / half
}

template <typename T>
static void emitIfChanged(std::optional<T>& out, std::optional<T>& last, T value) {
    if (last != value) out = last = value;
}

Updates diff(const hcp::Status& s, Reported& last, uint32_t nowMs) {
    if (!s.valid) return {};
    // wrap-safe: true only while 0 < until - now <= targetHoldMs
    bool held = last.holdTargetUntilMs - nowMs - 1 < targetHoldMs;
    Updates u;
    emitIfChanged(u.current, last.current, toMatter100ths(s.currentPosition));
    if (!held)
        emitIfChanged(u.target, last.target,
                      toMatter100ths(hcp::isMoving(s.state) ? s.targetPosition : s.currentPosition));
    emitIfChanged(u.opStatus, last.opStatus, operationalStatus(s));
    emitIfChanged(u.light, last.light, s.lightOn);
    return u;
}

void noteControllerTarget(Reported& last, uint16_t target100ths, uint32_t nowMs) {
    last.target = target100ths;
    last.holdTargetUntilMs = nowMs + targetHoldMs;
}

}  // namespace door
