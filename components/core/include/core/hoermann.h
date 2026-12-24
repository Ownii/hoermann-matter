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
    uint32_t lastFrameMs = 0;  // last good frame
    uint32_t foreignStops = 0;  // how often the door stopped on its way without a key from here
    uint32_t longestSilenceMs = 0;  // between two good frames
    uint32_t reportGapMs = 0;  // longest time between two reports of the current or last movement
    uint32_t frames = 0;
    uint32_t goodFrames = 0;  // the others: CRC, address or content wrong, or our own echoed reply
};

inline constexpr uint32_t kCommandTtlMs = 2000;

struct Command;  // register values of a simulated key press

// Not thread-safe; callers lock.
class Engine {
public:
    // Returns the reply to send, empty if none.
    std::vector<uint8_t> handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs);

    // Commands expire after kCommandTtlMs if the drive does not fetch them. A stop is only sent to a
    // moving door; it waits for the start if an open/close was sent before.
    void open(uint32_t nowMs);
    void close(uint32_t nowMs);
    void stop(uint32_t nowMs);
    // These two depend on the status. Until it is valid, setLight does nothing and setPosition only
    // accepts the end positions.
    void setPosition(int percentOpen, uint32_t nowMs);
    void setLight(bool on, uint32_t nowMs);
    const Status& status() const { return status_; }
    // The door moves or is about to: a command waits, or its movement is not reported yet. A restart
    // would now lose a stop or a partial target.
    bool doorBusy(uint32_t nowMs);
    // Before the bus goes unanswered for a while (flash writes, restart). The drive counts missing
    // replies and drops the device until its next power cycle, unless it agreed to a pause. Drops
    // waiting commands and ignores new ones until resume().
    void pause();
    bool paused() const { return pauseConfirmed_; }  // the drive agreed, and did not ask again since
    void resume();
    // The door state is known and the drive still talks.
    bool busAlive(uint32_t nowMs) const;

private:
    struct Press {
        const Command* key;
        uint32_t atMs;
    };
    struct Halt {
        DoorState movement;
        uint32_t atMs;
        bool byImpulse;         // else by the key for the other direction
        bool reversalUnderWay;  // open/close was sent before the impulse, so another movement may
                                // follow; implies byImpulse
    };
    struct Intent {  // what the user wants from the door
        const Command* key = nullptr;  // open, close, impulse (stop) or none
        uint32_t sinceMs = 0;          // last sign of life, for the expiry
        bool sent = false;  // for a stop: the first impulse is sent, one more may follow
        float target = 0;  // intermediate position where open/close shall end, 0 = none
    };

    struct Lamp {
        bool on;
        uint32_t atMs;
    };

    void fillCommandRegs(uint16_t* readRegs, uint32_t nowMs);
    void applyStatusRegister(int index, uint16_t value, uint32_t nowMs);
    void noteGoodFrame(uint32_t nowMs);
    void onDoorState(DoorState state, uint32_t nowMs);
    void expireDoor(uint32_t nowMs);
    bool mayStop(uint32_t nowMs) const;
    void doorKeySent(uint32_t nowMs);
    bool expectedLight(uint32_t nowMs) const;

    Status status_;
    bool pausing_ = false;
    bool pauseConfirmed_ = false;
    bool afterPause_ = false;
    const Command* running_ = nullptr;  // start sent, end outstanding
    uint32_t pressedAtMs_ = 0;

    // The door: the intent, and what was sent but did not show in the reported state yet.
    Intent door_;
    std::optional<Press> start_;        // open/close sent, movement not yet reported
    std::optional<Halt> halt_;          // a sent key ends this movement, end not yet reported
    std::optional<uint32_t> movingMs_;  // time of the last door state, if that was a movement

    std::optional<Lamp> light_;    // wanted, toggle not yet sent
    std::optional<Lamp> toggled_;  // toggle sent, not yet reported by the drive
};

// The line protocol of tools/hoermann_sim.py: takes a frame as hex, returns the answer line without
// line end: "HCP> <hex>", "HCP> -" for no reply or "ERR ..." if the input is not hex.
std::string handleHexFrame(Engine& engine, std::string_view hex, uint32_t nowMs);

}  // namespace hcp
