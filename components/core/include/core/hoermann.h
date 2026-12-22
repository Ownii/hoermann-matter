// HCP (Modbus RTU slave) engine for Hörmann series 4 drives. See ../../NOTICE.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace hcp {

uint16_t crc16(const uint8_t* data, size_t len);  // Modbus CRC, sent low byte first

enum class DoorState { Open, Opening, Closed, Closing, HalfOpen, MoveVenting, Vent, MoveHalf, Stopped };

inline bool isMoving(DoorState s) {
    return s == DoorState::Opening || s == DoorState::Closing || s == DoorState::MoveVenting ||
           s == DoorState::MoveHalf;
}

struct Status {
    float currentPosition = 0;  // 0 = closed, 1 = open
    float targetPosition = 0;  // of the drive, or of setPosition while that is active
    DoorState state = DoorState::Closed;
    bool lightOn = false;
    bool valid = false;  // door state received from a status broadcast
    uint32_t lastFrameMs = 0;
};

struct Command;  // register values of a simulated key press

// Not thread-safe; callers lock.
class Engine {
public:
    // Returns the reply to send, empty if none.
    std::vector<uint8_t> handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs);

    // Commands expire after 2 s if the drive does not fetch them.
    void open(uint32_t nowMs);
    void close(uint32_t nowMs);
    void stop(uint32_t nowMs);
    // These two depend on the status. Until it is valid, setLight does nothing and setPosition only
    // accepts the end positions.
    void setPosition(int percentOpen, uint32_t nowMs);
    void setLight(bool on, uint32_t nowMs);
    const Status& status() const { return status_; }

private:
    struct Slot {  // a key press not yet sent
        const Command* cmd = nullptr;
        uint32_t sinceMs = 0;
    };

    void setDoor(const Command* command, uint32_t nowMs);
    void fillCommandRegs(uint16_t* readRegs, uint32_t nowMs);
    void applyStatusRegister(int index, uint16_t value);
    void followTarget(DoorState before, uint32_t nowMs);
    bool expectedLight(uint32_t nowMs) const;

    Status status_;
    Slot door_;
    Slot light_;
    const Command* running_ = nullptr;  // start sent, end outstanding
    uint32_t pressedAtMs_ = 0;

    float gotoPosition_ = 0;  // intermediate target, 0 = none
    bool gotoUp_ = false;

    std::optional<uint32_t> stoppedAtMs_;  // impulse sent, door not yet reported standing

    bool lightWanted_ = false;              // what the light slot is for
    std::optional<bool> lightAfterToggle_;  // toggle sent, not yet reported by the drive
    uint32_t toggledAtMs_ = 0;
};

// The line protocol of tools/hoermann_sim.py: takes a frame as hex, returns the answer line without
// line end: "HCP> <hex>", "HCP> -" for no reply or "ERR ..." if the input is not hex.
std::string handleHexFrame(Engine& engine, std::string_view hex, uint32_t nowMs);

}  // namespace hcp
