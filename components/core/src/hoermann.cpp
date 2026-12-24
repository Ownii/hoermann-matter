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
constexpr uint16_t kCommandRegCount = 16;  // 3 are known to be used
constexpr uint16_t kStatusRegCount = 9;
constexpr uint16_t kReadRegCount = 8;
// Low byte of the first command register, what the drive wants
constexpr uint8_t kConnect = 0x02;
constexpr uint8_t kTransfer = 0x04;
constexpr uint8_t kPauseConfirmed = 0x19;  // high byte of the second register of a transfer
// Low byte of the second read register, the kind of answer
constexpr uint16_t kStatusAnswer = 0x0001;
constexpr uint16_t kPauseAnswer = 0x0029;
constexpr uint16_t kAckAnswer = 0x00FD;
constexpr uint16_t kNakAnswer = 0x00FE;
constexpr uint16_t kBusScan[] = {0x0000, 0x0005, 0x0430, 0x10FF, 0xA845};
constexpr uint32_t kKeyPressMs = 100;

// Assumptions about the drive - measure and adjust, then run `make fuzz`.
// One more is kFrameGapSymbols in main/hcp_transport.cpp.
constexpr uint32_t kDoorStartMs = 30000;  // key to reported movement; generous, a drive may warn first
constexpr uint32_t kTravelMs = 60000;     // without reports for that long, a moving door is at its end
constexpr uint32_t kBusSilenceMs = 30000;  // longest silence in standby. A longer one interrupts the
                                           // trial of new firmware and can roll back a good image.
constexpr uint32_t kRecentMs = 1000;      // the drive reports every few 100 ms
constexpr float kEndZone = 0.02f;         // no stop this close to an end stop ...
constexpr float kFastestDoorPerMs = 0.1f / 1000;  // ... plus what this door travels since the report
constexpr uint32_t kRunDownMs = 800;      // still moving after that: the impulse had no effect.
                                          // Set it just above the measured run-down.
constexpr uint32_t kLampReportMs = 2000;  // lamp key to reported light

constexpr Command kOpenKey{0x0210, 0x0110, 0x0000};
constexpr Command kCloseKey{0x0220, 0x0120, 0x0000};
constexpr Command kImpulseKey{0x0240, 0x0140, 0x0000};
constexpr Command kLampKey{0x0100, 0x0800, 0x0200};

DoorState movement(const Command* key) { return key == &kOpenKey ? DoorState::Opening : DoorState::Closing; }
DoorState endStop(const Command* key) { return key == &kOpenKey ? DoorState::Open : DoorState::Closed; }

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
    ++status_.frames;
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
            expireDoor(nowMs);
            // In this order: onDoorState needs the position (register 1) before the state (register 2).
            for (uint16_t i = 0; i < qty; ++i) {
                applyStatusRegister(start - kStatusAddr + i, word(frame + 7 + 2 * i), nowMs);
            }
        }
        noteGoodFrame(nowMs);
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
        const uint8_t order = frame[12];
        const bool transfer = writeStart == kCommandAddr && writeQty >= 2 && order == kTransfer;
        if (readStart == kReadAddr && writeStart == kCommandAddr) {
            readRegs[1] = kStatusAnswer;  // also for shapes unknown here: 0 is no defined answer
            if (transfer) {
                const bool confirmed = frame[13] == kPauseConfirmed;
                readRegs[1] = confirmed ? kAckAnswer : kNakAnswer;
                if (confirmed && pausing_ && writeQty >= 3 && word(frame + 14) == kSlaveId) pauseConfirmed_ = true;
            } else if (writeQty == 2 && readQty == kReadRegCount && order != kConnect) {  // command poll
                if (pausing_ && !running_) {
                    readRegs[1] = kPauseAnswer;
                    readRegs[2] = kSlaveId;
                    pauseConfirmed_ = false;  // it asks again, so it has to agree again
                } else {
                    fillCommandRegs(readRegs, nowMs);
                }
            } else if (writeQty == 2 && readQty == 2) {  // empty poll
                readRegs[0] = 0x0004;
                readRegs[1] = 0;
            } else if (writeQty == 3 && readQty == std::size(kBusScan)) {
                std::copy(std::begin(kBusScan), std::end(kBusScan), readRegs);
            }
        }
        if (writeStart == kCommandAddr) {  // high byte: counter, low byte: command
            const uint16_t value = word(frame + 11);
            readRegs[0] |= value & (transfer ? 0x7F00 : 0xFF00);  // top bit: part of a longer transfer
            readRegs[1] |= (value & 0x00FF) << 8;
        }
        noteGoodFrame(nowMs);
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

void Engine::applyStatusRegister(int index, uint16_t value, uint32_t nowMs) {
    const uint8_t high = value >> 8;
    const uint8_t low = value & 0xFF;

    if (index == 1) {  // position: low byte current, high byte target
        status_.targetPosition = door_.target > 0 ? door_.target : high / 200.0f;
        status_.currentPosition = low / 200.0f;
    } else if (index == 2) {  // door state
        switch (high) {
            case 0x01: return onDoorState(DoorState::Opening, nowMs);
            case 0x02: return onDoorState(DoorState::Closing, nowMs);
            case 0x20: return onDoorState(DoorState::Open, nowMs);
            case 0x40: return onDoorState(DoorState::Closed, nowMs);
            case 0x80: return onDoorState(DoorState::HalfOpen, nowMs);
            case 0x09: return onDoorState(DoorState::MoveVenting, nowMs);
            case 0x05: return onDoorState(DoorState::MoveHalf, nowMs);
            case 0x0A: return onDoorState(DoorState::Vent, nowMs);
            case 0x00: return onDoorState(low == 0x61 ? DoorState::Vent : DoorState::Stopped, nowMs);
            default: movingMs_.reset();  // unknown: keep the last state, but it is no longer current
        }
    } else if (index == 6) {  // light
        const bool on = low == 0x14 || low == 0x10;
        if (on != status_.lightOn && toggled_ && on == toggled_->on) toggled_.reset();
        status_.lightOn = on;
    }
}

void Engine::noteGoodFrame(uint32_t nowMs) {
    if (status_.goodFrames++ && !pausing_ && !afterPause_) {
        status_.longestSilenceMs = std::max(status_.longestSilenceMs, nowMs - status_.lastFrameMs);
    }
    status_.lastFrameMs = nowMs;
    afterPause_ = false;
}

// Matches a reported state with what was sent, then with the intent. An intent whose key is not
// sent yet, or whose start is still to come, survives a standing door.
void Engine::onDoorState(DoorState state, uint32_t nowMs) {
    if (movingMs_) {
        status_.reportGapMs = std::max(status_.reportGapMs, nowMs - *movingMs_);
    } else if (isMoving(state)) {
        status_.reportGapMs = 0;
    }
    if (status_.valid && isMoving(status_.state) && state == DoorState::Stopped && !halt_ && !start_) {
        ++status_.foreignStops;
    }
    status_.state = state;
    status_.valid = true;
    const bool halting = halt_ && state == halt_->movement;  // may still be the movement before the key
    if (halt_ && !halting) {
        // If the door reversed before the impulse took effect, the impulse ends the new movement.
        if (halt_->reversalUnderWay && isMoving(state) && nowMs - halt_->atMs <= kRunDownMs) {
            halt_->movement = state;
            halt_->reversalUnderWay = false;
        } else {
            halt_.reset();
        }
    }

    if (!isMoving(state)) {
        movingMs_.reset();
        if (start_ && state == endStop(start_->key)) start_.reset();  // cannot start any more
        if (!start_ && (door_.sent || door_.key == &kImpulseKey)) door_ = {};
        return;
    }

    movingMs_ = nowMs;
    if (door_.key == &kImpulseKey) door_.sinceMs = nowMs;  // still needed
    if (start_ && !halting && state == movement(start_->key)) {
        start_.reset();
        door_.sinceMs = nowMs;
    }
    if (door_.target == 0) return;
    if (state == movement(door_.key)) {
        const bool reached = state == DoorState::Opening ? status_.currentPosition >= door_.target
                                                         : status_.currentPosition <= door_.target;
        if (reached) return stop(nowMs);
        door_.sinceMs = nowMs;
    } else if (door_.sent && !start_ && (state == DoorState::Opening || state == DoorState::Closing)) {
        door_ = {};  // reversed by somebody else
    }
}

void Engine::expireDoor(uint32_t nowMs) {
    if (start_ && nowMs - start_->atMs > kDoorStartMs) start_.reset();
    if (halt_ && nowMs - halt_->atMs > kDoorStartMs) halt_.reset();
    if (door_.key == &kImpulseKey && start_) return;  // waits for the start
    if (door_.key && nowMs - door_.sinceMs > (door_.sent ? kDoorStartMs : kCommandTtlMs)) door_ = {};
}

bool Engine::doorBusy(uint32_t nowMs) {
    expireDoor(nowMs);
    return door_.key || start_ || (movingMs_ && nowMs - *movingMs_ <= kTravelMs);
}

bool Engine::busAlive(uint32_t nowMs) const {
    return status_.valid && nowMs - status_.lastFrameMs < kBusSilenceMs;
}

// The impulse key starts a standing door. So the last report must be a recent movement, and not the
// run-down after the previous impulse.
bool Engine::mayStop(uint32_t nowMs) const {
    if (!movingMs_ || nowMs - *movingMs_ > kRecentMs) return false;
    // Close to an end stop it may stand there by now. That includes the end a sent open/close leads to.
    const float endZone = kEndZone + kFastestDoorPerMs * (nowMs - *movingMs_);
    const auto towards = [&](DoorState m) { return status_.state == m || (start_ && movement(start_->key) == m); };
    if (towards(DoorState::Opening) && status_.currentPosition > 1 - endZone) return false;
    if (towards(DoorState::Closing) && status_.currentPosition < endZone) return false;
    if (!halt_ || !halt_->byImpulse) return true;
    return static_cast<int32_t>(*movingMs_ - halt_->atMs) > static_cast<int32_t>(kRunDownMs);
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
    expireDoor(nowMs);
    if (light_ && (nowMs - light_->atMs > kCommandTtlMs || light_->on == expectedLight(nowMs))) light_.reset();

    if (door_.key == &kImpulseKey ? mayStop(nowMs) : door_.key && !door_.sent) {  // door first
        running_ = door_.key;
        doorKeySent(nowMs);
    } else if (light_) {
        running_ = &kLampKey;
        toggled_ = {light_->on, nowMs};
        light_.reset();
    } else {
        return;
    }
    readRegs[2] = running_->start;
    readRegs[3] = running_->reg3;
    pressedAtMs_ = nowMs;
}

void Engine::doorKeySent(uint32_t nowMs) {
    if (door_.key == &kImpulseKey) {
        halt_ = {status_.state, nowMs, true, start_.has_value()};
        // An open/close sent just before may still win over the impulse: stay ready for one more.
        if (start_ && !door_.sent) {
            door_.sent = true;
        } else {
            start_.reset();
            door_ = {};
        }
        return;
    }
    if (!halt_) {
        if (movingMs_ && status_.state != movement(door_.key)) {
            halt_ = {status_.state, nowMs, false, false};
        } else if (start_ && start_->key != door_.key) {  // may have started without a report
            halt_ = {movement(start_->key), nowMs, false, false};
        }
    }
    start_ = {door_.key, nowMs};
    if (door_.target == 0) {  // the drive stops at the end by itself
        door_ = {};
    } else {
        door_.sent = true;
        door_.sinceMs = nowMs;
    }
}

void Engine::pause() {
    door_ = {};
    light_.reset();
    pausing_ = true;
    pauseConfirmed_ = false;
}

void Engine::resume() {
    pausing_ = pauseConfirmed_ = false;
    status_.valid = false;  // what was reported before may be outdated
    afterPause_ = true;
}

void Engine::open(uint32_t nowMs) {
    if (!pausing_) door_ = {&kOpenKey, nowMs};
}

void Engine::close(uint32_t nowMs) {
    if (!pausing_) door_ = {&kCloseKey, nowMs};
}

void Engine::stop(uint32_t nowMs) {
    if (pausing_) return;
    door_ = {};
    if (start_ || isMoving(status_.state) || !status_.valid) door_ = {&kImpulseKey, nowMs};
}

void Engine::setPosition(int percentOpen, uint32_t nowMs) {
    // The first and last segments are inconsistent on Promatic4, so drive to the end stop there.
    if (percentOpen <= 5) return close(nowMs);
    if (percentOpen >= 95) return open(nowMs);
    if (pausing_) return;

    door_ = {};
    if (!status_.valid) return;  // direction unknown
    const int current = static_cast<int>(std::lround(status_.currentPosition * 100));
    if (percentOpen == current) return stop(nowMs);
    door_ = {percentOpen > current ? &kOpenKey : &kCloseKey, nowMs};
    status_.targetPosition = door_.target = percentOpen / 100.0f;
}

void Engine::setLight(bool on, uint32_t nowMs) {
    if (!status_.valid || pausing_) return;
    light_ = {on, nowMs};  // dropped before sending if the lamp is already as wanted
}

// The lamp key only toggles, so toggles under way count.
bool Engine::expectedLight(uint32_t nowMs) const {
    return toggled_ && nowMs - toggled_->atMs <= kLampReportMs ? toggled_->on : status_.lightOn;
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
