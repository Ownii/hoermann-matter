// HCP (Modbus RTU slave) engine for Hörmann series 4 drives. See ../../NOTICE.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace hcp {

uint16_t crc16(const uint8_t* data, size_t len);  // Modbus CRC, sent low byte first

enum class DoorState { Open, Opening, Closed, Closing, HalfOpen, MoveVenting, Vent, MoveHalf, Stopped };

struct Status {
    float currentPosition = 0;  // 0 = closed, 1 = open
    float targetPosition = 0;
    DoorState state = DoorState::Closed;
    bool lightOn = false;
    bool valid = false;  // door state received from a status broadcast
    uint32_t lastFrameMs = 0;
};

// Not thread-safe; callers lock.
class Engine {
public:
    // Returns the reply to send, empty if none.
    std::vector<uint8_t> handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs);

    void open(uint32_t nowMs);
    void close(uint32_t nowMs);
    void stop(uint32_t nowMs);
    void setPosition(int percentOpen, uint32_t nowMs);
    void setLight(bool on, uint32_t nowMs);
    const Status& status() const { return status_; }

private:
    struct Command;

    void press(const Command& command, uint32_t nowMs);
    void pressStop(uint32_t nowMs);
    void fillCommandRegs(uint32_t nowMs);
    void writeRegister(uint16_t address, uint16_t value, uint32_t nowMs);

    Status status_;
    uint16_t readRegs_[8] = {};    // 0x9CB9
    uint16_t statusRegs_[9] = {};  // 0x9D31

    const Command* pending_ = nullptr;  // door command, not yet sent
    const Command* pendingLight_ = nullptr;
    const Command* running_ = nullptr;  // start sent, end outstanding
    uint32_t pendingSinceMs_ = 0;
    uint32_t lightSinceMs_ = 0;
    uint32_t pressedAtMs_ = 0;

    float gotoPosition_ = 0;  // intermediate target, 0 = none
    bool gotoUp_ = false;
};

}  // namespace hcp
