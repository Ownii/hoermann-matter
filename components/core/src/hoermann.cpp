// Ported from hoermann.cpp of esphome-hcpbridge (MIT). See ../NOTICE.
#include "core/hoermann.h"

#include <cmath>

namespace hcp {

namespace {
constexpr uint8_t kSlaveId = 2;
constexpr uint8_t kBroadcast = 0;
constexpr uint16_t kCommandAddr = 0x9C41;
constexpr uint16_t kStatusAddr = 0x9D31;
constexpr uint16_t kReadAddr = 0x9CB9;
constexpr uint32_t kKeyPressMs = 100;
constexpr uint32_t kCommandTtlMs = 2000;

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

// Register values of a simulated key press: register 2 at start / end, register 3 for both.
struct Engine::Command {
    uint16_t start;
    uint16_t end;
    uint16_t reg3;

    static const Command open, close, impulse, lamp;
};

const Engine::Command Engine::Command::open{0x0210, 0x0110, 0x0000};
const Engine::Command Engine::Command::close{0x0220, 0x0120, 0x0000};
const Engine::Command Engine::Command::impulse{0x0240, 0x0140, 0x0000};
const Engine::Command Engine::Command::lamp{0x0100, 0x0800, 0x0200};

std::vector<uint8_t> Engine::handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs) {
    if (len < 4) return {};
    if (crc16(frame, len - 2) != (frame[len - 2] | frame[len - 1] << 8)) return {};
    const uint8_t address = frame[0];
    const uint8_t function = frame[1];
    if (address != kSlaveId && address != kBroadcast) return {};

    std::vector<uint8_t> reply;
    if (function == 0x10) {  // write multiple registers
        if (len < 9) return {};
        const uint16_t start = word(frame + 2);
        const uint16_t qty = word(frame + 4);
        if (!inBlock(start, qty, kStatusAddr, 9) && !inBlock(start, qty, kCommandAddr, 3)) return {};
        if (frame[6] != 2 * qty || len != 9u + 2 * qty) return {};
        for (uint16_t i = 0; i < qty; ++i) writeRegister(start + i, word(frame + 7 + 2 * i), nowMs);
        reply.assign(frame, frame + 6);
    } else if (function == 0x17) {  // read/write multiple registers
        if (len < 13) return {};
        const uint16_t readStart = word(frame + 2);
        const uint16_t readQty = word(frame + 4);
        const uint16_t writeStart = word(frame + 6);
        const uint16_t writeQty = word(frame + 8);
        if (!inBlock(readStart, readQty, kReadAddr, 8) || !inBlock(writeStart, writeQty, kCommandAddr, 3)) return {};
        if (frame[10] != 2 * writeQty || len != 13u + 2 * writeQty) return {};

        // The read block is prepared first, then the write ORs counter and command into it.
        if (readStart == kReadAddr && writeStart == kCommandAddr) {
            if (writeQty == 2 && readQty == 8) {  // command poll
                for (uint16_t& r : readRegs_) r = 0;
                readRegs_[1] = 0x0001;
                fillCommandRegs(nowMs);
            } else if (writeQty == 2 && readQty == 2) {  // empty poll
                readRegs_[0] = 0x0004;
                readRegs_[1] = 0x0000;
            } else if (writeQty == 3 && readQty == 5) {  // bus scan
                const uint16_t scan[] = {0x0000, 0x0005, 0x0430, 0x10FF, 0xA845};
                for (int i = 0; i < 5; ++i) readRegs_[i] = scan[i];
            }
        }
        for (uint16_t i = 0; i < writeQty; ++i) writeRegister(writeStart + i, word(frame + 11 + 2 * i), nowMs);

        reply = {address, function, static_cast<uint8_t>(2 * readQty)};
        for (uint16_t i = 0; i < readQty; ++i) {
            const uint16_t value = readRegs_[readStart - kReadAddr + i];
            reply.push_back(value >> 8);
            reply.push_back(value & 0xFF);
        }
    } else {
        return {};
    }

    status_.lastFrameMs = nowMs;
    if (address == kBroadcast) return {};
    appendCrc(reply);
    return reply;
}

void Engine::writeRegister(uint16_t address, uint16_t value, uint32_t nowMs) {
    if (address == kCommandAddr) {  // high byte: counter, low byte: command
        readRegs_[0] |= value & 0xFF00;
        readRegs_[1] |= (value & 0x00FF) << 8;
        return;
    }
    if (address < kStatusAddr || address >= kStatusAddr + 9) return;

    const int index = address - kStatusAddr;
    const uint16_t previous = statusRegs_[index];
    statusRegs_[index] = value;
    const bool highChanged = (previous & 0xFF00) != (value & 0xFF00);
    const bool lowChanged = (previous & 0x00FF) != (value & 0x00FF);

    if (index == 1) {  // position: low byte current, high byte target
        if (highChanged) status_.targetPosition = (value >> 8) / 200.0f;
        if (!lowChanged) return;
        status_.currentPosition = (value & 0xFF) / 200.0f;
        const bool reached =
            gotoUp_ ? status_.state == DoorState::Opening && status_.currentPosition >= gotoPosition_
                    : status_.state == DoorState::Closing && status_.currentPosition <= gotoPosition_;
        if (gotoPosition_ > 0 && reached) {
            pressStop(nowMs);
            gotoPosition_ = 0;
        }
    } else if (index == 2 && (!status_.valid || value != previous)) {  // door state
        switch (value >> 8) {
            case 0x01: status_.state = DoorState::Opening; break;
            case 0x02: status_.state = DoorState::Closing; break;
            case 0x20: status_.state = DoorState::Open; break;
            case 0x40: status_.state = DoorState::Closed; break;
            case 0x80: status_.state = DoorState::HalfOpen; break;
            case 0x09: status_.state = DoorState::MoveVenting; break;
            case 0x05: status_.state = DoorState::MoveHalf; break;
            case 0x0A: status_.state = DoorState::Vent; break;
            case 0x00: status_.state = (value & 0xFF) == 0x61 ? DoorState::Vent : DoorState::Stopped; break;
            default: break;  // unknown state: keep the last one
        }
        status_.valid = true;
    } else if (index == 6 && lowChanged) {  // light
        status_.lightOn = (value & 0xFF) == 0x14 || (value & 0xFF) == 0x10;
    }
}

void Engine::fillCommandRegs(uint32_t nowMs) {
    if (running_) {
        if (nowMs - pressedAtMs_ > kKeyPressMs) {
            readRegs_[2] = running_->end;
            readRegs_[3] = running_->reg3;
            running_ = nullptr;
        }
        return;
    }
    if (pending_ && nowMs - pendingSinceMs_ > kCommandTtlMs) {
        pending_ = nullptr;
        gotoPosition_ = 0;
    }
    if (pendingLight_ && nowMs - lightSinceMs_ > kCommandTtlMs) pendingLight_ = nullptr;

    const Command*& next = pending_ ? pending_ : pendingLight_;  // door first
    if (!next) return;
    readRegs_[2] = next->start;
    readRegs_[3] = next->reg3;
    running_ = next;
    pressedAtMs_ = nowMs;
    next = nullptr;
}

void Engine::press(const Command& command, uint32_t nowMs) {
    pending_ = &command;
    pendingSinceMs_ = nowMs;
}

void Engine::pressStop(uint32_t nowMs) {
    // The impulse key would start a standing door, so only send it while moving.
    const DoorState s = status_.state;
    if (s == DoorState::Opening || s == DoorState::Closing || s == DoorState::MoveHalf || s == DoorState::MoveVenting) {
        press(Command::impulse, nowMs);
    }
}

void Engine::open(uint32_t nowMs) {
    gotoPosition_ = 0;
    press(Command::open, nowMs);
}

void Engine::close(uint32_t nowMs) {
    gotoPosition_ = 0;
    press(Command::close, nowMs);
}

void Engine::stop(uint32_t nowMs) {
    gotoPosition_ = 0;
    pending_ = nullptr;  // an unsent open/close must not fire after stop
    pressStop(nowMs);
}

void Engine::setPosition(int percentOpen, uint32_t nowMs) {
    // The first and last segments are inconsistent on Promatic4, so drive to the end stop there.
    if (percentOpen <= 5) return close(nowMs);
    if (percentOpen >= 95) return open(nowMs);

    gotoPosition_ = 0;
    const int current = static_cast<int>(std::lround(status_.currentPosition * 100));
    if (percentOpen == current) return;
    gotoPosition_ = percentOpen / 100.0f;
    gotoUp_ = percentOpen > current;
    press(gotoUp_ ? Command::open : Command::close, nowMs);
}

void Engine::setLight(bool on, uint32_t nowMs) {
    if (on == status_.lightOn) return;
    pendingLight_ = &Command::lamp;
    lightSinceMs_ = nowMs;
}

}  // namespace hcp
