#include "core/door_mapping.h"

#include <algorithm>
#include <cmath>

namespace door {

uint16_t toMatter100ths(float hoermannPos) {
    return std::clamp(std::lround((1.0f - hoermannPos) * 10000.0f), 0L, 10000L);
}

Decision onTargetChanged(uint16_t target100ths) {
    if (target100ths == 0) return {Action::Open, 100};
    if (target100ths >= 10000) return {Action::Close, 0};
    return {Action::GoTo, 100 - (target100ths + 50) / 100};
}

uint8_t operationalStatus(const hcp::Status& s) {
    constexpr uint8_t opening = 0x05, closing = 0x0A;  // global + lift fields
    switch (s.state) {
        case hcp::DoorState::Opening: return opening;
        case hcp::DoorState::Closing: return closing;
        case hcp::DoorState::MoveVenting:
        case hcp::DoorState::MoveHalf:
            return s.targetPosition > s.currentPosition ? opening : closing;
        default: return 0;
    }
}

template <typename T, typename L>
static void emitIfChanged(std::optional<T>& out, L& last, T value) {
    if (last == static_cast<L>(value)) return;
    last = value;
    out = value;
}

Updates diff(const hcp::Status& s, Reported& last) {
    Updates u;
    emitIfChanged(u.current, last.current100ths, toMatter100ths(s.currentPosition));
    emitIfChanged(u.target, last.target100ths, toMatter100ths(s.targetPosition));
    emitIfChanged(u.opStatus, last.opStatus, operationalStatus(s));
    emitIfChanged(u.light, last.light, s.lightOn);
    return u;
}

}  // namespace door
