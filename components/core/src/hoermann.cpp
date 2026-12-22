// Ported from hoermann.cpp of esphome-hcpbridge (MIT). See ../NOTICE.
#include "core/hoermann.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iterator>

namespace hcp {

// Register 2 at start / end of the press, register 3 for both.
struct Command {
    uint16_t start;
    uint16_t end;
    uint16_t reg3;
};

namespace {
constexpr uint8_t kSlaveId = 2;
constexpr uint8_t kBroadcast = 0;
constexpr uint16_t kCommandAddr = 0x9C41;
constexpr uint16_t kStatusAddr = 0x9D31;
constexpr uint16_t kReadAddr = 0x9CB9;
constexpr uint16_t kCommandRegCount = 3;
constexpr uint16_t kStatusRegCount = 9;
constexpr uint16_t kReadRegCount = 8;
constexpr uint16_t kBusScan[] = {0x0000, 0x0005, 0x0430, 0x10FF, 0xA845};
constexpr uint32_t kKeyPressMs = 100;
constexpr uint32_t kCommandTtlMs = 2000;
constexpr uint32_t kDoorStartMs = 30000;  // generous: a drive may warn before it moves

constexpr Command kOpenKey{0x0210, 0x0110, 0x0000};
constexpr Command kCloseKey{0x0220, 0x0120, 0x0000};
constexpr Command kImpulseKey{0x0240, 0x0140, 0x0000};
constexpr Command kLampKey{0x0100, 0x0800, 0x0200};

uint16_t word(const uint8_t* p) { return p[0] << 8 | p[1]; }

bool inBlock(uint16_t start, uint16_t qty, uint16_t base, uint16_t size) {
    return qty > 0 && start >= base && start + qty <= base + size;
}

void appendCrc(std::vector<uint8_t>& out) {
    uint16_t crc = crc16(out.data(), out.size());
    out.push_back(crc & 0xFF);
    out.push_back(crc >> 8);
}
}  // namespace

uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = crc & 1 ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

std::vector<uint8_t> Engine::handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs) {
    if (len < 4) return {};
    const uint8_t address = frame[0];
    const uint8_t function = frame[1];
    if (address != kSlaveId && address != kBroadcast) return {};
    if (crc16(frame, len - 2) != (frame[len - 2] | frame[len - 1] << 8)) return {};

    if (function == 0x10) {  // write multiple registers
        if (len < 9) return {};
        const uint16_t start = word(frame + 2);
        const uint16_t qty = word(frame + 4);
        const bool isStatus = inBlock(start, qty, kStatusAddr, kStatusRegCount);
        if (!isStatus && !inBlock(start, qty, kCommandAddr, kCommandRegCount)) return {};
        if (frame[6] != 2 * qty || len != 9u + 2 * qty) return {};
        if (isStatus) {
            const DoorState before = status_.state;
            for (uint16_t i = 0; i < qty; ++i) {
                applyStatusRegister(start - kStatusAddr + i, word(frame + 7 + 2 * i));
            }
            if (!isMoving(status_.state)) stoppedAtMs_.reset();
            followTarget(before, nowMs);
        }
        status_.lastFrameMs = nowMs;
        if (address == kBroadcast) return {};

        std::vector<uint8_t> reply;
        reply.reserve(8);
        reply.assign(frame, frame + 6);
        appendCrc(reply);
        return reply;
    }

    if (function == 0x17) {  // read/write multiple registers
        if (len < 13) return {};
        const uint16_t readStart = word(frame + 2);
        const uint16_t readQty = word(frame + 4);
        const uint16_t writeStart = word(frame + 6);
        const uint16_t writeQty = word(frame + 8);
        if (!inBlock(readStart, readQty, kReadAddr, kReadRegCount) ||
            !inBlock(writeStart, writeQty, kCommandAddr, kCommandRegCount)) {
            return {};
        }
        if (frame[10] != 2 * writeQty || len != 13u + 2 * writeQty) return {};

        // The read block is prepared first, then the write ORs counter and command into it.
        uint16_t readRegs[kReadRegCount] = {};
        if (readStart == kReadAddr && writeStart == kCommandAddr) {
            if (writeQty == 2 && readQty == kReadRegCount) {  // command poll
                readRegs[1] = 0x0001;
                fillCommandRegs(readRegs, nowMs);
            } else if (writeQty == 2 && readQty == 2) {  // empty poll
                readRegs[0] = 0x0004;
            } else if (writeQty == kCommandRegCount && readQty == std::size(kBusScan)) {
                std::copy(std::begin(kBusScan), std::end(kBusScan), readRegs);
            }
        }
        if (writeStart == kCommandAddr) {  // high byte: counter, low byte: command
            const uint16_t value = word(frame + 11);
            readRegs[0] |= value & 0xFF00;
            readRegs[1] |= (value & 0x00FF) << 8;
        }
        status_.lastFrameMs = nowMs;
        if (address == kBroadcast) return {};

        std::vector<uint8_t> reply;
        reply.reserve(5 + 2 * readQty);
        reply = {address, function, static_cast<uint8_t>(2 * readQty)};
        for (uint16_t i = 0; i < readQty; ++i) {
            const uint16_t value = readRegs[readStart - kReadAddr + i];
            reply.push_back(value >> 8);
            reply.push_back(value & 0xFF);
        }
        appendCrc(reply);
        return reply;
    }

    return {};
}

void Engine::applyStatusRegister(int index, uint16_t value) {
    const uint8_t high = value >> 8;
    const uint8_t low = value & 0xFF;

    if (index == 1) {  // position: low byte current, high byte target
        status_.targetPosition = high / 200.0f;
        status_.currentPosition = low / 200.0f;
    } else if (index == 2) {  // door state
        switch (high) {
            case 0x01: status_.state = DoorState::Opening; break;
            case 0x02: status_.state = DoorState::Closing; break;
            case 0x20: status_.state = DoorState::Open; break;
            case 0x40: status_.state = DoorState::Closed; break;
            case 0x80: status_.state = DoorState::HalfOpen; break;
            case 0x09: status_.state = DoorState::MoveVenting; break;
            case 0x05: status_.state = DoorState::MoveHalf; break;
            case 0x0A: status_.state = DoorState::Vent; break;
            case 0x00: status_.state = low == 0x61 ? DoorState::Vent : DoorState::Stopped; break;
            default: break;  // unknown state: keep the last one
        }
        status_.valid = true;
    } else if (index == 6) {  // light
        const bool on = low == 0x14 || low == 0x10;
        if (on != status_.lightOn && on == lightAfterToggle_) lightAfterToggle_.reset();
        status_.lightOn = on;
    }
}

// Stops at the intermediate target, or drops it when it no longer applies.
void Engine::followTarget(DoorState before, uint32_t nowMs) {
    if (gotoPosition_ == 0) return;
    const DoorState towards = gotoUp_ ? DoorState::Opening : DoorState::Closing;
    if (!isMoving(status_.state)) {
        const bool stoppedByOthers = before == towards;
        if (stoppedByOthers || nowMs - door_.sinceMs > kDoorStartMs) return setDoor(nullptr, nowMs);
    }
    status_.targetPosition = gotoPosition_;
    const bool reached = gotoUp_ ? status_.currentPosition >= gotoPosition_ : status_.currentPosition <= gotoPosition_;
    if (status_.state == towards && reached) stop(nowMs);
}

void Engine::fillCommandRegs(uint16_t* readRegs, uint32_t nowMs) {
    if (running_) {
        if (nowMs - pressedAtMs_ > kKeyPressMs) {
            readRegs[2] = running_->end;
            readRegs[3] = running_->reg3;
            running_ = nullptr;
        }
        return;
    }
    const auto expired = [nowMs](const Slot& slot) { return slot.cmd && nowMs - slot.sinceMs > kCommandTtlMs; };
    if (expired(door_)) setDoor(nullptr, nowMs);
    if (expired(light_) || lightWanted_ == expectedLight(nowMs)) light_.cmd = nullptr;

    // The impulse key would start a standing door, so a stop waits for a movement and for the
    // effect of the previous stop.
    const bool stopping = stoppedAtMs_ && nowMs - *stoppedAtMs_ <= kCommandTtlMs;
    const bool canStop = isMoving(status_.state) && !stopping;
    const bool doorReady = door_.cmd && (door_.cmd != &kImpulseKey || canStop);  // door first
    Slot& next = doorReady ? door_ : light_;
    if (!next.cmd) return;
    if (&next == &light_) {
        lightAfterToggle_ = lightWanted_;
        toggledAtMs_ = nowMs;
    } else {
        stoppedAtMs_.reset();
        if (next.cmd == &kImpulseKey) stoppedAtMs_ = nowMs;
    }
    readRegs[2] = next.cmd->start;
    readRegs[3] = next.cmd->reg3;
    running_ = next.cmd;
    pressedAtMs_ = nowMs;
    next.cmd = nullptr;
}

// Every change of the door slot drops the position target.
void Engine::setDoor(const Command* command, uint32_t nowMs) {
    door_ = {command, nowMs};
    gotoPosition_ = 0;
}

void Engine::open(uint32_t nowMs) { setDoor(&kOpenKey, nowMs); }

void Engine::close(uint32_t nowMs) { setDoor(&kCloseKey, nowMs); }

// Queued even if the door stands: an open/close just sent may not have moved it yet.
void Engine::stop(uint32_t nowMs) { setDoor(&kImpulseKey, nowMs); }

void Engine::setPosition(int percentOpen, uint32_t nowMs) {
    // The first and last segments are inconsistent on Promatic4, so drive to the end stop there.
    if (percentOpen <= 5) return close(nowMs);
    if (percentOpen >= 95) return open(nowMs);

    if (!status_.valid) return setDoor(nullptr, nowMs);  // direction unknown
    const int current = static_cast<int>(std::lround(status_.currentPosition * 100));
    if (percentOpen == current) return stop(nowMs);
    gotoUp_ = percentOpen > current;
    setDoor(gotoUp_ ? &kOpenKey : &kCloseKey, nowMs);
    status_.targetPosition = gotoPosition_ = percentOpen / 100.0f;
}

void Engine::setLight(bool on, uint32_t nowMs) {
    if (!status_.valid) return;
    light_ = {&kLampKey, nowMs};  // dropped before sending if the lamp is already as wanted
    lightWanted_ = on;
}

// The lamp key only toggles, so toggles under way count.
bool Engine::expectedLight(uint32_t nowMs) const {
    const bool underWay = lightAfterToggle_ && nowMs - toggledAtMs_ <= kCommandTtlMs;
    return underWay ? *lightAfterToggle_ : status_.lightOn;
}

std::string handleHexFrame(Engine& engine, std::string_view hex, uint32_t nowMs) {
    bool ok = !hex.empty() && hex.size() % 2 == 0;
    std::vector<uint8_t> frame(hex.size() / 2);
    for (size_t i = 0; ok && i < frame.size(); ++i) {
        const char* digits = hex.data() + 2 * i;
        ok = std::from_chars(digits, digits + 2, frame[i], 16).ptr == digits + 2;
    }
    if (!ok) return "ERR usage: hcp <hex>";

    const std::vector<uint8_t> reply = engine.handleFrame(frame.data(), frame.size(), nowMs);
    if (reply.empty()) return "HCP> -";
    std::string line = "HCP> ";
    for (uint8_t byte : reply) {
        line += "0123456789abcdef"[byte >> 4];
        line += "0123456789abcdef"[byte & 0x0F];
    }
    return line;
}

}  // namespace hcp
