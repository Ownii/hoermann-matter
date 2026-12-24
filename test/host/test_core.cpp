#include <cctype>
#include <cstdio>
#include <string>
#include <vector>

#include "core/door_mapping.h"
#include "core/busy_limit.h"
#include "core/health_gate.h"
#include "core/hoermann.h"
#include "core/hold_button.h"
#include "core/log_ring.h"

using hcp::DoorState;
using Bytes = std::vector<uint8_t>;
using Regs = std::vector<uint16_t>;

static int failures = 0;
#define CHECK(cond) \
    do { if (!(cond)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)

static Bytes frame(Bytes b) {
    uint16_t crc = hcp::crc16(b.data(), b.size());
    b.push_back(crc & 0xFF);
    b.push_back(crc >> 8);
    return b;
}

static void put(Bytes& b, uint16_t v) {
    b.push_back(v >> 8);
    b.push_back(v & 0xFF);
}

static Bytes send(hcp::Engine& e, const Bytes& f, uint32_t now = 0) {
    return e.handleFrame(f.data(), f.size(), now);
}

static Bytes readWrite(uint8_t addr, uint16_t readQty, const Regs& values) {
    Bytes b{addr, 0x17};
    put(b, 0x9CB9);
    put(b, readQty);
    put(b, 0x9C41);
    put(b, values.size());
    b.push_back(values.size() * 2);
    for (uint16_t v : values) put(b, v);
    return frame(b);
}

static Regs regs(const Bytes& r) {
    Regs out;
    if (r.size() < 5 || r != frame(Bytes(r.begin(), r.end() - 2))) return out;
    for (size_t i = 3; i + 1 < r.size() - 2; i += 2) out.push_back(r[i] << 8 | r[i + 1]);
    return out;
}

// command poll; returns reply registers 2 and 3
static Regs poll(hcp::Engine& e, uint32_t now) {
    Regs r = regs(send(e, readWrite(2, 8, {0x0000, 0x0000}), now));
    CHECK(r.size() == 8);
    r.resize(8);
    return {r[2], r[3]};
}

static Bytes statusFrame(uint8_t addr, uint16_t position, uint16_t state, uint16_t light = 0) {
    Bytes b{addr, 0x10};
    put(b, 0x9D31);
    put(b, 9);
    b.push_back(18);
    for (uint16_t v : Regs{0, position, state, 0, 0, 0, light, 0, 0}) put(b, v);
    return frame(b);
}

// position in half percent (register byte), state = high byte of register 2
static void broadcast(hcp::Engine& e, uint8_t position, uint8_t state, uint32_t now = 0) {
    send(e, statusFrame(0, position, state << 8), now);
}

// closed door
static void broadcastLight(hcp::Engine& e, bool on) {
    send(e, statusFrame(0, 0, 0x4000, on ? 0x0010 : 0));
}

static void crc_known_vector() {
    Bytes f = frame({0x01, 0x03, 0x00, 0x00, 0x00, 0x0A});
    CHECK(f[6] == 0xC5 && f[7] == 0xCD);
}

static void bad_crc_ignored() {
    hcp::Engine e;
    Bytes f = readWrite(2, 8, {0, 0});
    f.back() ^= 1;
    CHECK(send(e, f).empty());
    CHECK(!e.status().valid);
}

static void other_address_ignored() {
    hcp::Engine e;
    CHECK(send(e, readWrite(3, 8, {0, 0})).empty());
    CHECK(!e.status().valid);
}

static void malformed_ignored() {
    hcp::Engine e;
    CHECK(send(e, {}).empty());
    CHECK(send(e, frame({2, 0x17})).empty());
    CHECK(send(e, frame({2, 0x10, 0x9D, 0x31, 0x00, 0x09, 0x12})).empty());  // data missing
    CHECK(send(e, frame({2, 0x10, 0x9D, 0x39, 0x00, 0x02, 0x04, 0, 0, 0, 0})).empty());  // past block end
}

static void frames_counted() {
    hcp::Engine e;
    send(e, readWrite(2, 8, {0, 0}));
    send(e, statusFrame(0, 0, 0x4000));
    CHECK(e.status().frames == 2 && e.status().goodFrames == 2);
    Bytes damaged = readWrite(2, 8, {0, 0});
    damaged.back() ^= 1;
    send(e, damaged);
    send(e, readWrite(3, 8, {0, 0}));    // other address
    send(e, frame({2, 0x17}));           // too short
    send(e, {});
    CHECK(e.status().frames == 6 && e.status().goodFrames == 2);
}

static void bus_scan_reply() {
    hcp::Engine e;
    CHECK(regs(send(e, readWrite(2, 5, {0x1234, 0, 0}))) == (Regs{0x1200, 0x3405, 0x0430, 0x10FF, 0xA845}));
}

static void empty_poll_reply() {
    hcp::Engine e;
    CHECK(regs(send(e, readWrite(2, 2, {0x0500, 0x0000}))) == (Regs{0x0504, 0x0000}));
}

static void broadcast_updates_status_no_reply() {
    hcp::Engine e;
    CHECK(send(e, statusFrame(0, 0xC864, 0x0100, 0x0010), 42).empty());
    CHECK(e.status().currentPosition == 0.5f);
    CHECK(e.status().targetPosition == 1.0f);
    CHECK(e.status().state == DoorState::Opening);
    CHECK(e.status().lightOn);
    CHECK(e.status().valid);
    CHECK(e.status().lastFrameMs == 42);
}

static void addressed_fc10_echo() {
    hcp::Engine e;
    CHECK(send(e, statusFrame(2, 0, 0)) == frame({0x02, 0x10, 0x9D, 0x31, 0x00, 0x09}));
}

// The RS485 transceiver may echo our replies back.
static void echoed_reply_ignored() {
    hcp::Engine e;
    for (const Bytes& request : {readWrite(2, 5, {0, 0, 0}), readWrite(2, 8, {0x9C00, 0x009C}),
                                 readWrite(2, 2, {0, 0}), statusFrame(2, 0, 0)}) {
        const Bytes reply = send(e, request, 1);
        CHECK(!reply.empty());
        CHECK(send(e, reply, 2).empty());
        CHECK(e.status().lastFrameMs == 1);
    }
}

static std::string hex(const Bytes& bytes) {
    std::string out;
    for (uint8_t b : bytes) {
        char digits[3];
        std::snprintf(digits, sizeof digits, "%02x", b);
        out += digits;
    }
    return out;
}

static void hex_frame_answers() {
    hcp::Engine e;
    const std::string request = hex(readWrite(2, 2, {0x0500, 0x0000}));
    const std::string answer = "HCP> " + hex(frame({0x02, 0x17, 0x04, 0x05, 0x04, 0x00, 0x00}));
    CHECK(hcp::handleHexFrame(e, request, 7) == answer);
    CHECK(e.status().lastFrameMs == 7);

    std::string upper = request;
    for (char& c : upper) c = std::toupper(static_cast<unsigned char>(c));
    CHECK(upper != request);
    CHECK(hcp::handleHexFrame(e, upper, 8) == answer);

    CHECK(hcp::handleHexFrame(e, hex(statusFrame(0, 0xC864, 0x0100)), 9) == "HCP> -");
    CHECK(e.status().state == DoorState::Opening);
}

static void hex_frame_errors() {
    hcp::Engine e;
    const std::string valid = hex(readWrite(2, 2, {0, 0}));
    for (const std::string& input : {std::string(), valid.substr(1), std::string("zz"), std::string("0x"),
                                     std::string("+1"), valid + "0g", valid + " 0"}) {
        CHECK(hcp::handleHexFrame(e, input, 1) == "ERR usage: hcp <hex>");
    }
    CHECK(e.status().lastFrameMs == 0);
}

static void open_press_sequence() {
    hcp::Engine e;
    e.open(0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 50) == (Regs{0, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    CHECK(poll(e, 200) == (Regs{0, 0}));
}

static void light_toggle_values() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(false, 0);
    CHECK(poll(e, 0) == (Regs{0, 0}));
    e.setLight(true, 0);
    CHECK(poll(e, 0) == (Regs{0x0100, 0x0200}));
    CHECK(poll(e, 150) == (Regs{0x0800, 0x0200}));
}

static void light_no_double_toggle() {
    hcp::Engine twice;
    broadcastLight(twice, false);
    twice.setLight(true, 0);
    twice.setLight(true, 10);
    CHECK(poll(twice, 20) == (Regs{0x0100, 0x0200}));
    twice.setLight(true, 30);  // sent, but not reported yet
    CHECK(poll(twice, 150) == (Regs{0x0800, 0x0200}));
    CHECK(poll(twice, 200) == (Regs{0, 0}));

    hcp::Engine undone;
    broadcastLight(undone, false);
    undone.setLight(true, 0);
    undone.setLight(false, 10);
    CHECK(poll(undone, 20) == (Regs{0, 0}));
}

static void light_off_before_drive_reports_on() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    CHECK(poll(e, 0) == (Regs{0x0100, 0x0200}));
    e.setLight(false, 50);
    CHECK(poll(e, 150) == (Regs{0x0800, 0x0200}));
    CHECK(poll(e, 200) == (Regs{0x0100, 0x0200}));
    CHECK(poll(e, 350) == (Regs{0x0800, 0x0200}));
    broadcastLight(e, true);  // the first toggle arrives late, the second is still on its way
    e.setLight(false, 400);
    CHECK(poll(e, 400) == (Regs{0, 0}));
}

static void light_retry_after_unconfirmed_toggle() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    CHECK(poll(e, 0) == (Regs{0x0100, 0x0200}));
    CHECK(poll(e, 150) == (Regs{0x0800, 0x0200}));
    e.setLight(true, 2100);
    CHECK(poll(e, 2100) == (Regs{0x0100, 0x0200}));
}

// Once confirmed, the lamp may change by other means at any time.
static void light_command_right_after_confirmation() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    CHECK(poll(e, 0) == (Regs{0x0100, 0x0200}));
    CHECK(poll(e, 150) == (Regs{0x0800, 0x0200}));
    broadcastLight(e, true);
    broadcastLight(e, false);  // wall button
    e.setLight(true, 300);
    CHECK(poll(e, 300) == (Regs{0x0100, 0x0200}));
}

// The lamp only knows "toggle": somebody else was faster, so nothing is left to do.
static void light_pending_toggle_dropped_when_already_done() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    broadcastLight(e, true);
    CHECK(poll(e, 10) == (Regs{0, 0}));
}

// Nothing may be derived from the default status, e.g. when Matter restores its state at boot.
static void unknown_status_ignores_light_and_partial_position() {
    hcp::Engine e;
    e.setLight(true, 0);
    e.setPosition(50, 0);
    CHECK(poll(e, 10) == (Regs{0, 0}));
    CHECK(e.status().targetPosition == 0);
    broadcast(e, 60, 0x01);  // the door moves already
    broadcast(e, 120, 0x01);
    CHECK(poll(e, 20) == (Regs{0, 0}));

    hcp::Engine open, close;
    open.setPosition(100, 0);
    CHECK(poll(open, 10) == (Regs{0x0210, 0}));
    close.setPosition(0, 0);
    CHECK(poll(close, 10) == (Regs{0x0220, 0}));
}

static void command_expires_after_2s() {
    hcp::Engine e;
    e.open(0);
    CHECK(poll(e, 3000) == (Regs{0, 0}));
}

static void command_queued_behind_running_press() {
    hcp::Engine e;
    broadcast(e, 0, 0x01);
    e.open(0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    e.stop(20);
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    CHECK(poll(e, 160) == (Regs{0x0240, 0}));
}

static void latest_pending_wins() {
    hcp::Engine e;
    e.close(0);
    e.open(10);
    CHECK(poll(e, 20) == (Regs{0x0210, 0}));
}

static void stop_only_when_moving() {
    hcp::Engine e;
    e.stop(0);
    CHECK(poll(e, 0) == (Regs{0, 0}));
}

// "Stop" right after "open": the drive has not reported the movement yet.
static void stop_waits_for_reported_movement() {
    hcp::Engine e;
    broadcast(e, 0, 0x40);
    e.setLight(true, 0);
    e.open(0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    e.stop(200);
    CHECK(poll(e, 210) == (Regs{0x0100, 0x0200}));  // must not block the lamp
    CHECK(poll(e, 350) == (Regs{0x0800, 0x0200}));
    broadcast(e, 1, 0x01);
    CHECK(poll(e, 400) == (Regs{0x0240, 0}));
}

// The impulse key starts a standing door.
static void stop_not_sent_after_door_stopped_by_itself() {
    hcp::Engine e;
    broadcast(e, 60, 0x01);
    e.stop(0);
    broadcast(e, 60, 0x00);
    CHECK(poll(e, 10) == (Regs{0, 0}));
    broadcast(e, 60, 0x01);  // somebody else opens the door later
    CHECK(poll(e, 2100) == (Regs{0, 0}));
}

// A second impulse would start the door again.
static void stop_twice_sends_one_impulse() {
    hcp::Engine e;
    broadcast(e, 60, 0x01);
    e.stop(0);
    CHECK(poll(e, 0) == (Regs{0x0240, 0}));
    CHECK(poll(e, 150) == (Regs{0x0140, 0}));
    e.stop(200);
    broadcast(e, 62, 0x01);  // still running down
    CHECK(poll(e, 210) == (Regs{0, 0}));
    broadcast(e, 63, 0x00);
    CHECK(poll(e, 300) == (Regs{0, 0}));

    broadcast(e, 64, 0x01);  // a new movement can be stopped
    e.stop(400);
    CHECK(poll(e, 400) == (Regs{0x0240, 0}));
    CHECK(poll(e, 550) == (Regs{0x0140, 0}));
    broadcast(e, 70, 0x01, 2450);  // the drive ignored it
    e.stop(2500);
    CHECK(poll(e, 2500) == (Regs{0x0240, 0}));
}

static void position_stop_on_reach() {
    hcp::Engine e;
    broadcast(e, 60, 0x01);
    e.setPosition(50, 0);
    broadcast(e, 100, 0x01);
    CHECK(poll(e, 10) == (Regs{0x0240, 0}));
}

// Moving through the requested position: stay there.
static void position_equal_stops_moving_door() {
    hcp::Engine e;
    broadcast(e, 100, 0x01);
    e.setPosition(50, 0);
    CHECK(poll(e, 0) == (Regs{0x0240, 0}));
}

static void goto_target_reported() {
    hcp::Engine e;
    send(e, statusFrame(0, 0xC83C, 0x0100));
    CHECK(e.status().targetPosition == 1.0f);
    e.setPosition(50, 0);
    CHECK(e.status().targetPosition == 0.5f);
    send(e, statusFrame(0, 0xC83E, 0x0100));
    CHECK(e.status().targetPosition == 0.5f);
    e.open(10);
    send(e, statusFrame(0, 0xC840, 0x0100));
    CHECK(e.status().targetPosition == 1.0f);
}

static void goto_cleared_by_foreign_stop() {
    hcp::Engine e;
    broadcast(e, 60, 0x00);
    e.setPosition(50, 0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    broadcast(e, 60, 0x00);  // not started yet
    broadcast(e, 70, 0x01);
    CHECK(e.status().targetPosition == 0.5f);
    broadcast(e, 80, 0x00);  // wall button
    broadcast(e, 80, 0x01);
    CHECK(e.status().targetPosition == 0);
    broadcast(e, 120, 0x01);
    CHECK(poll(e, 300) == (Regs{0, 0}));
}

static void goto_kept_when_reversal_stops_first() {
    hcp::Engine e;
    broadcast(e, 60, 0x02);
    e.setPosition(50, 0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    broadcast(e, 58, 0x00);
    broadcast(e, 70, 0x01);
    broadcast(e, 100, 0x01);
    CHECK(poll(e, 300) == (Regs{0x0240, 0}));
}

// Stopped from outside in the very broadcast that reports the target as reached.
static void goto_reached_by_foreign_stop_sends_nothing() {
    hcp::Engine e;
    broadcast(e, 60, 0x01);
    e.setPosition(50, 0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    broadcast(e, 62, 0x01);
    broadcast(e, 100, 0x00);
    broadcast(e, 100, 0x01);
    CHECK(poll(e, 300) == (Regs{0, 0}));
}

// The drive ignored the key. The target must not stop somebody else's movement much later.
static void goto_dropped_when_door_never_starts() {
    hcp::Engine e;
    broadcast(e, 60, 0x00);
    e.setPosition(50, 0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    broadcast(e, 60, 0x00, 31000);
    broadcast(e, 70, 0x01, 32000);
    broadcast(e, 120, 0x01, 33000);
    CHECK(poll(e, 33000) == (Regs{0, 0}));
}

// A later open/close supersedes the intermediate target.
static void position_target_dropped_by_new_command() {
    hcp::Engine e;
    broadcast(e, 60, 0x01);
    e.setPosition(50, 0);
    e.open(10);
    broadcast(e, 120, 0x01, 15);
    CHECK(poll(e, 20) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    CHECK(poll(e, 160) == (Regs{0, 0}));
}

static void position_target_dropped_on_expiry() {
    hcp::Engine e;
    broadcast(e, 60, 0x00);
    e.setPosition(50, 0);
    CHECK(poll(e, 3000) == (Regs{0, 0}));
    broadcast(e, 60, 0x01);  // somebody else opens the door
    broadcast(e, 120, 0x01);
    CHECK(poll(e, 3010) == (Regs{0, 0}));
}

// Still closing when an upward target is set: must not turn into a stop.
static void position_reversal_not_stopped() {
    hcp::Engine e;
    broadcast(e, 100, 0x02);
    e.setPosition(80, 0);
    broadcast(e, 96, 0x02);
    CHECK(poll(e, 10) == (Regs{0x0210, 0}));
}

static void position_limits() {
    hcp::Engine a, b;
    a.setPosition(4, 0);
    CHECK(poll(a, 0) == (Regs{0x0220, 0}));
    b.setPosition(96, 0);
    CHECK(poll(b, 0) == (Regs{0x0210, 0}));
}

static void state_decode() {
    hcp::Engine e;
    broadcast(e, 0, 0x20);
    CHECK(e.status().state == DoorState::Open);
    broadcast(e, 0, 0x40);
    CHECK(e.status().state == DoorState::Closed);
    broadcast(e, 0, 0x02);
    CHECK(e.status().state == DoorState::Closing);
    broadcast(e, 0, 0x00);
    CHECK(e.status().state == DoorState::Stopped);
    broadcast(e, 0, 0x20);
    send(e, statusFrame(0, 0, 0x0061));
    CHECK(e.status().state == DoorState::Vent);
}

static void boot_state_decoded_from_first_broadcast() {
    hcp::Engine e;
    poll(e, 0);
    CHECK(!e.status().valid);
    broadcast(e, 100, 0x00);
    CHECK(e.status().valid);
    CHECK(e.status().state == DoorState::Stopped);
    send(e, statusFrame(0, 100, 0x0061));
    CHECK(e.status().state == DoorState::Vent);
    send(e, statusFrame(0, 100, 0x0000));
    CHECK(e.status().state == DoorState::Stopped);
}

static void light_does_not_drop_door_command() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.open(0);
    e.setLight(true, 0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
    CHECK(poll(e, 150) == (Regs{0x0110, 0}));
    CHECK(poll(e, 160) == (Regs{0x0100, 0x0200}));
    CHECK(poll(e, 300) == (Regs{0x0800, 0x0200}));
}

static void door_goes_before_light() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    e.open(0);
    CHECK(poll(e, 0) == (Regs{0x0210, 0}));
}

static void light_command_expires_after_2s() {
    hcp::Engine e;
    broadcastLight(e, false);
    e.setLight(true, 0);
    CHECK(poll(e, 3000) == (Regs{0, 0}));
}

static void stop_cancels_unsent_command() {
    hcp::Engine e;
    e.close(0);
    e.stop(10);
    CHECK(poll(e, 20) == (Regs{0, 0}));
}

// Timed sequences between user, engine and drive. Each runs at several clock offsets, so that the
// 32-bit clock wraps somewhere in the middle.
constexpr uint8_t kOpening = 0x01, kClosing = 0x02, kIsOpen = 0x20, kIsClosed = 0x40, kStopped = 0x00;
constexpr uint16_t kOpenKey = 0x0210, kCloseKey = 0x0220, kImpulse = 0x0240;

struct Rig {
    uint32_t t0;
    hcp::Engine e;

    void bc(float percent, uint8_t state, uint32_t ms) {
        broadcast(e, static_cast<uint8_t>(percent * 2), state, t0 + ms);
    }
    void open(uint32_t ms) { e.open(t0 + ms); }
    void close(uint32_t ms) { e.close(t0 + ms); }
    void stop(uint32_t ms) { e.stop(t0 + ms); }
    void go(int percent, uint32_t ms) { e.setPosition(percent, t0 + ms); }
    // Key fetched at ms, 0 = none. Its end is fetched 110 ms later.
    uint16_t key(uint32_t ms) {
        const uint16_t start = poll(e, t0 + ms)[0];
        if (start) CHECK(poll(e, t0 + ms + 110)[0] == (start & 0x00F0) + 0x0100);
        return start;
    }
};

template <class F>
static void timed(F scenario) {
    for (uint32_t t0 : {0u, 0u - 50, 0u - 150, 0u - 1000, 0u - 2050, 0u - 2300, 0u - 2700, 0u - 10010, 0u - 60050}) {
        Rig r{t0, {}};
        scenario(r);
    }
}

static void next_target_while_running_down() {
    timed([](Rig& r) {
        r.bc(100, kIsOpen, 0);
        r.go(50, 0);
        CHECK(r.key(10) == kCloseKey);
        r.bc(70, kClosing, 1000);
        r.bc(50, kClosing, 2000);
        CHECK(r.key(2010) == kImpulse);
        r.go(20, 2200);
        CHECK(r.key(2210) == kCloseKey);
        r.bc(49, kClosing, 2330);
        r.bc(48.5, kStopped, 2400);
        CHECK(r.key(2450) == 0);
        r.bc(45, kClosing, 2800);
        CHECK(r.key(2850) == 0);
        r.bc(20, kClosing, 4000);
        CHECK(r.key(4050) == kImpulse);
    });
}

static void target_right_after_stop() {
    for (bool stoppedBeforeFetch : {false, true}) {
        timed([=](Rig& r) {
            r.bc(30, kOpening, 0);
            r.stop(10);
            CHECK(r.key(20) == kImpulse);
            r.go(70, 200);
            if (stoppedBeforeFetch) r.bc(31, kStopped, 250);
            CHECK(r.key(300) == kOpenKey);
            if (!stoppedBeforeFetch) r.bc(31, kStopped, 450);
            r.bc(31, kStopped, 550);
            r.bc(32, kOpening, 900);
            CHECK(r.key(950) == 0);
            r.bc(70, kOpening, 3000);
            CHECK(r.key(3050) == kImpulse);
        });
    }
}

static void reversal_while_running_down() {
    timed([](Rig& r) {
        r.bc(60, kClosing, 0);
        r.stop(10);
        CHECK(r.key(20) == kImpulse);
        r.go(80, 200);
        CHECK(r.key(210) == kOpenKey);
        r.bc(58, kClosing, 330);
        r.bc(57, kStopped, 400);
        r.bc(57, kStopped, 500);
        r.bc(60, kOpening, 900);
        r.bc(80, kOpening, 2500);
        CHECK(r.key(2550) == kImpulse);
    });
}

// Not only an impulse ends a movement, a key for the other direction does as well.
static void changed_mind_twice_while_running_down() {
    timed([](Rig& r) {
        r.bc(13, kOpening, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.go(38, 200);
        CHECK(r.key(210) == kOpenKey);
        r.bc(14, kOpening, 330);  // still the first movement
        r.bc(15, kStopped, 500);
        r.bc(15, kStopped, 600);
        r.bc(16, kOpening, 900);
        r.bc(38, kOpening, 3000);
        CHECK(r.key(3050) == kImpulse);
    });
}

// The door already started for the first key when the second one was sent, but had not reported it.
static void changed_mind_twice_before_start_is_reported() {
    timed([](Rig& r) {
        r.bc(85, kStopped, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.open(200);
        CHECK(r.key(210) == kOpenKey);
        r.bc(84, kClosing, 330);
        r.go(28, 350);
        CHECK(r.key(360) == kCloseKey);
        r.bc(83.5, kClosing, 480);
        r.bc(83, kStopped, 700);
        r.bc(82, kClosing, 1200);
        r.bc(28, kClosing, 8000);
        CHECK(r.key(8050) == kImpulse);
    });
}

// The door passes the new target before it stands, but the key for it is already sent.
static void target_within_run_down() {
    timed([](Rig& r) {
        r.bc(30, kOpening, 0);
        r.stop(10);
        CHECK(r.key(20) == kImpulse);
        r.go(31, 200);
        CHECK(r.key(210) == kOpenKey);
        r.bc(31.5, kOpening, 330);
        CHECK(r.key(350) == 0);
        r.bc(32, kStopped, 450);
        CHECK(r.key(500) == 0);
        r.bc(32.5, kOpening, 900);
        CHECK(r.key(950) == kImpulse);
    });
}

static void stop_needs_recent_movement_report() {
    timed([](Rig& r) {
        r.bc(95, kOpening, 0);
        r.stop(60000);
        CHECK(r.key(60100) == 0);
        r.bc(96, kOpening, 60200);
        CHECK(r.key(60250) == kImpulse);
    });
    timed([](Rig& r) {
        r.bc(95, kOpening, 0);
        r.stop(60000);
        r.bc(100, kIsOpen, 60200);
        r.bc(99, kClosing, 60300);
        CHECK(r.key(60350) == 0);
    });
    timed([](Rig& r) {  // polls go on, only the status is missing
        r.bc(95, kOpening, 0);
        CHECK(r.key(2000) == 0);
        r.stop(2100);
        CHECK(r.key(2110) == 0);
    });
}

// The door may have arrived since the report, and the impulse would send it back.
static void no_stop_right_before_end_stop() {
    timed([](Rig& r) {
        r.bc(1.5, kClosing, 0);
        r.stop(10);
        CHECK(r.key(50) == 0);
        r.bc(0, kIsClosed, 100);
        CHECK(r.key(150) == 0);
        r.bc(1, kOpening, 1000);
        CHECK(r.key(1050) == 0);  // the stop is done
        r.stop(1060);
        CHECK(r.key(1100) == kImpulse);  // away from the end stop
    });
    timed([](Rig& r) {
        r.bc(98.5, kOpening, 0);
        r.stop(10);
        CHECK(r.key(50) == 0);
    });
}

// The older the report, the further the door may have come.
static void end_zone_grows_with_age_of_report() {
    timed([](Rig& r) {
        r.bc(3, kClosing, 0);
        r.stop(890);
        CHECK(r.key(900) == 0);
    });
    timed([](Rig& r) {
        r.bc(9, kClosing, 0);
        r.stop(890);
        CHECK(r.key(900) == 0);
        r.bc(6, kClosing, 1000);
        CHECK(r.key(1050) == kImpulse);  // a fresher report shows that there is room
    });
    timed([](Rig& r) {
        r.bc(91, kOpening, 0);
        r.stop(890);
        CHECK(r.key(900) == 0);
    });
}

// Polls missing: the stop must not expire while the door is known to move.
static void stop_stays_armed_while_door_moves() {
    timed([](Rig& r) {
        r.bc(30, kOpening, 0);
        r.stop(10);
        r.bc(35, kOpening, 900);
        r.bc(40, kOpening, 1800);
        r.bc(45, kOpening, 2700);
        CHECK(r.key(2750) == kImpulse);
    });
}

// After a reversal the door may stand at the other end stop, not the one it was reported to approach.
static void end_zone_covers_unreported_reversal() {
    timed([](Rig& r) {
        r.bc(99.5f, kClosing, 0);
        r.open(180);
        CHECK(r.key(210) == kOpenKey);
        r.stop(370);
        CHECK(r.key(430) == 0);  // may be open by now
        r.bc(100, kIsOpen, 490);
        CHECK(r.key(540) == 0);
    });
    timed([](Rig& r) {  // it did not reverse: stop as soon as that is clear
        r.bc(99.5f, kClosing, 0);
        r.open(180);
        CHECK(r.key(210) == kOpenKey);
        r.stop(370);
        r.bc(94, kClosing, 800);
        CHECK(r.key(850) == kImpulse);
    });
}

// A target is kept as well while the door moves towards it.
static void target_stays_while_door_moves_towards_it() {
    timed([](Rig& r) {
        r.bc(10, kOpening, 0);
        r.go(57, 10);
        r.bc(20, kOpening, 900);
        r.bc(30, kOpening, 1900);
        r.bc(45, kOpening, 2900);
        r.bc(57, kOpening, 3800);
        CHECK(r.key(3850) == kImpulse);
    });
}

static void second_stop_needs_newer_movement_report() {
    timed([](Rig& r) {
        r.bc(30, kOpening, 0);
        r.stop(10);
        CHECK(r.key(20) == kImpulse);
        r.stop(200);
        CHECK(r.key(2100) == 0);
        CHECK(r.key(2300) == 0);
    });
    timed([](Rig& r) {  // running down
        r.bc(30, kOpening, 0);
        r.stop(10);
        CHECK(r.key(20) == kImpulse);
        r.stop(200);
        r.bc(31, kOpening, 250);
        CHECK(r.key(300) == 0);
        r.bc(31, kStopped, 450);
        CHECK(r.key(500) == 0);
        r.bc(31, kClosing, 1000);  // wall button
        CHECK(r.key(1050) == 0);
    });
}

static void stop_waits_for_late_start() {
    timed([](Rig& r) {
        r.bc(0, kIsClosed, 0);
        r.open(0);
        CHECK(r.key(10) == kOpenKey);
        r.stop(200);
        r.bc(0, kIsClosed, 2000);
        CHECK(r.key(2050) == 0);
        r.bc(1, kOpening, 2500);
        CHECK(r.key(2550) == kImpulse);
        r.bc(1, kStopped, 2900);
        r.bc(2, kOpening, 5000);  // wall button
        CHECK(r.key(5050) == 0);
    });
    timed([](Rig& r) {  // ... but not forever
        r.bc(0, kIsClosed, 0);
        r.open(0);
        CHECK(r.key(10) == kOpenKey);
        r.stop(200);
        r.bc(1, kOpening, 31000);
        CHECK(r.key(31050) == 0);
    });
    timed([](Rig& r) {  // nothing to wait for: the door is already open
        r.bc(100, kIsOpen, 0);
        r.open(0);
        CHECK(r.key(10) == kOpenKey);
        r.bc(100, kIsOpen, 200);
        r.stop(300);
        r.bc(99, kClosing, 1000);
        CHECK(r.key(1050) == 0);
    });
}

static void stop_during_reversal() {
    timed([](Rig& r) {
        r.bc(60, kClosing, 0);
        r.open(10);
        CHECK(r.key(20) == kOpenKey);
        r.stop(200);
        CHECK(r.key(210) == kImpulse);
        r.bc(58, kClosing, 330);
        CHECK(r.key(350) == 0);
        r.bc(57, kStopped, 450);
        CHECK(r.key(500) == 0);
        r.bc(58, kOpening, 900);  // the open key wins after all
        CHECK(r.key(950) == kImpulse);
        r.bc(58, kStopped, 1300);
        r.bc(57, kClosing, 3000);  // wall button
        CHECK(r.key(3050) == 0);
    });
}

// The drive reverses without ever reporting "stopped".
static void one_impulse_when_reversal_is_reported_late() {
    timed([](Rig& r) {
        r.bc(40, kOpening, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.bc(42, kOpening, 200);
        r.stop(300);
        CHECK(r.key(310) == kImpulse);
        r.bc(41.5, kClosing, 440);
        CHECK(r.key(450) == 0);
        r.bc(41, kStopped, 700);
        r.bc(40, kClosing, 1500);  // wall button
        CHECK(r.key(1550) == 0);
    });
    timed([](Rig& r) {  // the impulse comes from a reached target
        r.bc(40, kOpening, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.go(45, 140);
        r.bc(45, kOpening, 200);
        CHECK(r.key(210) == kImpulse);
        r.bc(44.5, kClosing, 440);
        CHECK(r.key(450) == 0);
    });
    timed([](Rig& r) {  // the impulse had no effect
        r.bc(40, kOpening, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.stop(200);
        CHECK(r.key(210) == kImpulse);
        r.bc(38, kClosing, 440);
        CHECK(r.key(450) == 0);
        r.bc(20, kClosing, 2300);
        CHECK(r.key(2350) == kImpulse);
    });
    timed([](Rig& r) {  // next target during the run-down in the new direction
        r.bc(40, kOpening, 0);
        r.close(10);
        CHECK(r.key(20) == kCloseKey);
        r.stop(200);
        CHECK(r.key(210) == kImpulse);
        r.bc(39, kClosing, 440);
        r.go(20, 450);
        CHECK(r.key(460) == kCloseKey);
        r.bc(38.5, kClosing, 590);
        r.bc(38, kStopped, 700);
        r.bc(37, kClosing, 1000);
        r.bc(20, kClosing, 3000);
        CHECK(r.key(3050) == kImpulse);
    });
}

// A drive that stops and reverses between two reports: the new direction shows that the impulse is done.
static void target_soon_after_unreported_stop() {
    timed([](Rig& r) {
        r.bc(60, kClosing, 0);
        r.stop(10);
        CHECK(r.key(20) == kImpulse);
        r.go(65, 200);
        CHECK(r.key(210) == kOpenKey);
        r.bc(61, kOpening, 440);
        r.bc(65, kOpening, 900);
        CHECK(r.key(950) == kImpulse);
    });
}

static void open_during_closing() {
    timed([](Rig& r) {
        r.bc(60, kClosing, 0);
        r.go(30, 10);
        CHECK(r.key(20) == kCloseKey);
        r.bc(55, kClosing, 200);
        r.open(210);
        CHECK(r.key(220) == kOpenKey);
        r.bc(30, kClosing, 400);
        CHECK(r.key(450) == 0);
        r.bc(29, kStopped, 600);
        r.bc(30, kOpening, 1000);
        r.bc(60, kOpening, 2000);
        CHECK(r.key(2050) == 0);
    });
}

static void unfetched_target_expires_without_polls() {
    timed([](Rig& r) {
        r.bc(0, kIsClosed, 0);
        r.go(50, 0);
        r.bc(60, kOpening, 10000);  // somebody else
        CHECK(r.key(10050) == 0);
        CHECK(r.e.status().targetPosition == 0);
    });
}

static void target_given_up_when_door_is_reversed() {
    timed([](Rig& r) {
        r.bc(30, kStopped, 0);
        r.go(50, 0);
        CHECK(r.key(10) == kOpenKey);
        r.bc(40, kOpening, 1000);
        r.bc(39, kClosing, 1500);  // light barrier or wall button
        r.bc(50, kOpening, 5000);
        CHECK(r.key(5050) == 0);
    });
}

static void stop_on_standing_door_does_not_linger() {
    for (bool viaPosition : {false, true}) {
        timed([=](Rig& r) {
            r.bc(30, kStopped, 0);
            if (viaPosition) r.go(30, 0);
            else r.stop(0);
            r.bc(31, kOpening, 1000);  // wall button
            CHECK(r.key(1050) == 0);
        });
    }
}

static void unknown_state_is_no_movement_report() {
    timed([](Rig& r) {
        r.bc(30, kOpening, 0);
        r.bc(31, 0x10, 100);
        CHECK(r.e.status().state == DoorState::Opening);
        r.stop(150);
        CHECK(r.key(160) == 0);
        r.bc(32, kOpening, 300);
        CHECK(r.key(350) == kImpulse);
    });
    Rig r{0, {}};
    r.bc(31, 0x10, 0);
    CHECK(!r.e.status().valid);
}

static void door_busy_while_moving() {
    hcp::Engine e;
    CHECK(!e.doorBusy(0));  // nothing known
    broadcast(e, 0, 0x40, 0);
    CHECK(!e.doorBusy(100));
    broadcast(e, 20, 0x01, 200);
    CHECK(e.doorBusy(300));
    broadcast(e, 100, 0x00, 400);
    CHECK(!e.doorBusy(500));
}

static void door_busy_from_command_to_end_of_movement() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    e.setPosition(50, 0);
    CHECK(e.doorBusy(10));  // not fetched yet
    poll(e, 100);
    CHECK(e.doorBusy(5000));  // sent, a slow drive did not report the start yet
    broadcast(e, 20, 0x01, 6000);
    poll(e, 6100);
    broadcast(e, 100, 0x01, 7000);  // target reached
    CHECK(e.doorBusy(7010));
    poll(e, 7100);
    CHECK(e.doorBusy(7200));  // stop sent, runs down
    broadcast(e, 102, 0x00, 7300);
    CHECK(!e.doorBusy(7310));
}

static void door_busy_with_full_open_sent() {  // the engine keeps no target for this one
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    e.open(0);
    poll(e, 100);
    CHECK(e.doorBusy(5000));
}

// A dead bus must not block updates for good.
static void door_busy_ends_without_reports() {
    hcp::Engine unfetched;
    broadcast(unfetched, 0, 0x40, 0);
    unfetched.setPosition(50, 0);
    CHECK(!unfetched.doorBusy(3000));

    hcp::Engine moving;
    broadcast(moving, 20, 0x01, 0);
    CHECK(moving.doorBusy(30000));  // may still travel
    CHECK(!moving.doorBusy(61000));
}

static void bus_alive_until_30s_of_silence() {
    hcp::Engine e;
    CHECK(!e.busAlive(0));  // never heard
    poll(e, 1000);
    CHECK(!e.busAlive(1000));  // polls alone do not tell the door state
    broadcast(e, 0, 0x40, 2000);
    CHECK(e.busAlive(2000));
    CHECK(e.busAlive(31999));
    CHECK(!e.busAlive(32000));

    broadcast(e, 0, 0x40, 0u - 10000u);
    CHECK(e.busAlive(19999));  // the clock wrapped
    CHECK(!e.busAlive(20000));
}

static void hold_button_fires_once_after_10s() {
    HoldButton button;
    CHECK(!button.held(false, 1000));
    CHECK(!button.held(true, 1100));
    CHECK(!button.held(true, 10900));
    CHECK(button.held(true, 11000));
    CHECK(!button.held(true, 30000));  // still down
    CHECK(!button.held(false, 30100));
    CHECK(button.held(true, 40100));
}

static void hold_button_restarts_on_release() {
    HoldButton button;
    button.held(false, 0);
    CHECK(!button.held(true, 9000));
    CHECK(!button.held(false, 9100));
    CHECK(!button.held(true, 11000));
}

static void hold_button_ignores_line_stuck_since_boot() {
    HoldButton button;
    for (uint32_t t = 0; t < 60000; t += 100) CHECK(!button.held(true, t));
}

static void to_matter_100ths() {
    CHECK(door::toMatter100ths(1.0f) == 0);
    CHECK(door::toMatter100ths(0.0f) == 10000);
    CHECK(door::toMatter100ths(0.5f) == 5000);
    CHECK(door::toMatter100ths(1.2f) == 0);
    CHECK(door::toMatter100ths(-0.2f) == 10000);
}

static void target_to_percent() {
    CHECK(door::percentOpen(0) == 100);
    CHECK(door::percentOpen(10000) == 0);
    CHECK(door::percentOpen(2500) == 75);
    hcp::Engine a, b;
    a.setPosition(door::percentOpen(0), 0);
    CHECK(poll(a, 0) == (Regs{0x0210, 0}));
    b.setPosition(door::percentOpen(10000), 0);
    CHECK(poll(b, 0) == (Regs{0x0220, 0}));
}

static void op_status() {
    hcp::Status s;
    s.state = DoorState::Opening;
    CHECK(door::operationalStatus(s) == 0x05);
    s.state = DoorState::Closing;
    CHECK(door::operationalStatus(s) == 0x0A);
    s.state = DoorState::Open;
    CHECK(door::operationalStatus(s) == 0);
    s.state = DoorState::MoveHalf;
    s.currentPosition = 1.0f;
    s.targetPosition = 0.5f;
    CHECK(door::operationalStatus(s) == 0x0A);
    s.state = DoorState::MoveVenting;
    s.currentPosition = 0.0f;
    s.targetPosition = 0.1f;
    CHECK(door::operationalStatus(s) == 0x05);
}

static void reporter_emits_only_changes() {
    hcp::Status s;
    door::Reported last;
    CHECK(!door::diff(s, last, 0).any());  // state unknown
    s.valid = true;
    door::Updates u = door::diff(s, last, 0);
    CHECK(u.current == 10000 && u.target == 10000 && u.opStatus == 0 && u.light == false);
    CHECK(!door::diff(s, last, 0).any());
    s.lightOn = true;
    u = door::diff(s, last, 0);
    CHECK(u.light == true && !u.current && !u.target && !u.opStatus);
}

static void stale_controller_target_corrected_after_hold() {
    hcp::Status s;
    s.valid = true;
    s.state = DoorState::Stopped;
    s.currentPosition = 0.5f;
    door::Reported last;
    door::diff(s, last, 0);
    door::noteControllerTarget(last, 0, 0);
    CHECK(!door::diff(s, last, 1000).target);
    CHECK(door::diff(s, last, 3500).target == 5000);
}

static void stale_controller_light_corrected_after_hold() {
    hcp::Status s;
    s.valid = true;
    door::Reported last;
    door::diff(s, last, 0);
    door::noteControllerLight(last, true, 0);
    CHECK(!door::diff(s, last, 1000).any());
    CHECK(door::diff(s, last, 3500).light == false);
    CHECK(!door::diff(s, last, 3600).any());
}

static void light_hold_ends_with_confirmation() {
    hcp::Status s;
    s.valid = true;
    door::Reported last;
    door::diff(s, last, 0);
    door::noteControllerLight(last, true, 0);
    CHECK(!door::diff(s, last, 100).any());
    s.lightOn = true;
    CHECK(!door::diff(s, last, 200).any());
    s.lightOn = false;  // wall switch
    CHECK(door::diff(s, last, 300).light == false);
}

static void moving_door_reports_engine_target() {
    hcp::Status s;
    s.valid = true;
    s.state = DoorState::Opening;
    s.currentPosition = 0.5f;
    s.targetPosition = 1.0f;
    door::Reported last;
    CHECK(door::diff(s, last, 0).target == 0);
}

static void target_hold_survives_clock_wrap() {
    hcp::Status s;
    s.valid = true;
    door::Reported last;
    CHECK(door::diff(s, last, 0x90000000u).target == 10000);  // no hold set, late clock
    door::noteControllerTarget(last, 0, 0xFFFFFF00u);
    CHECK(!door::diff(s, last, 100).target);
    CHECK(door::diff(s, last, 3000).target == 10000);
}

static void busy_limit_ends_after_5_min_without_a_break() {
    BusyLimit limit;
    CHECK(!limit.blocks(false, 1000));
    CHECK(limit.blocks(true, 1100));
    CHECK(limit.blocks(true, 300900));
    CHECK(!limit.blocks(true, 301000));
    CHECK(!limit.blocks(true, 1000));  // stays so when the clock wraps
    CHECK(!limit.blocks(false, 1100));
    CHECK(limit.blocks(true, 1200));  // a break starts it again
}

static void busy_limit_restarts_with_each_break() {
    BusyLimit limit;
    limit.blocks(false, 0);
    CHECK(limit.blocks(true, 299000));
    CHECK(!limit.blocks(false, 299100));
    CHECK(limit.blocks(true, 598000));
}

// Asks healthy(t) every 100 ms. Returns the time of the verdict, 0 if none within 10 min.
template <class F>
static uint32_t runTrial(ota::Verdict expected, F healthy) {
    ota::Trial trial;
    for (uint32_t t = 100; t < 600000; t += 100) {
        const ota::Verdict verdict = trial.update(healthy(t), t);
        if (verdict == ota::Verdict::Wait) continue;
        CHECK(verdict == expected);
        return t;
    }
    return 0;
}

static void trial_verdicts() {
    using ota::Verdict;
    CHECK(runTrial(Verdict::MarkValid, [](uint32_t t) { return t >= 10000; }) == 70000);
    CHECK(runTrial(Verdict::Rollback, [](uint32_t) { return false; }) == 300000);
    // An interruption starts the 60 s again.
    CHECK(runTrial(Verdict::MarkValid, [](uint32_t t) { return t >= 10000 && t != 60000; }) == 120100);
    // Healthy at the limit: may finish, but not after another interruption.
    CHECK(runTrial(Verdict::MarkValid, [](uint32_t t) { return t >= 299900; }) == 359900);
    CHECK(runTrial(Verdict::Rollback, [](uint32_t t) { return t >= 299900 && t != 320000; }) == 320000);
    CHECK(runTrial(Verdict::Rollback, [](uint32_t t) { return t > 300000; }) == 300000);
}

// The rollback may have to wait for the door.
static void trial_rollback_is_final() {
    ota::Trial trial;
    CHECK(trial.update(false, 300000) == ota::Verdict::Rollback);
    CHECK(trial.update(true, 300100) == ota::Verdict::Rollback);
    CHECK(trial.update(true, 400000) == ota::Verdict::Rollback);
}

static std::string readAll(const LogRing& ring, size_t step) {
    std::string all;
    char part[64];
    uint32_t pos = 0;
    while (const size_t len = ring.read(pos, part, step)) all.append(part, len);
    return all;
}

static void log_ring_keeps_the_end() {
    static LogRing ring;  // zeroed, so no valid magic
    ring.written = 77;
    ring.begin();
    CHECK(readAll(ring, 64).empty());
    ring.append("first\n");
    ring.append("second\n");
    CHECK(readAll(ring, 5) == "first\nsecond\n");
    ring.begin();  // a restart
    CHECK(readAll(ring, 64) == "first\nsecond\n");

    std::string expected;
    for (int i = 0; i < 5000; ++i) {
        const std::string line = "line " + std::to_string(i) + "\n";
        ring.append(line);
        expected += line;
    }
    CHECK(readAll(ring, 64) == expected.substr(expected.size() - LogRing::kSize));
    ring.append(expected);  // longer than the ring
    CHECK(readAll(ring, 7) == expected.substr(expected.size() - LogRing::kSize));
}

static void log_ring_reader_overtaken() {
    static LogRing ring;
    ring.begin();
    ring.append("old");
    char part[64];
    uint32_t pos = 0;
    CHECK(ring.read(pos, part, 1) == 1);
    ring.append(std::string(LogRing::kSize, 'n'));  // overwrites what was not read yet
    CHECK(ring.read(pos, part, 2) == 2 && part[0] == 'n' && part[1] == 'n');
}

static void log_lines_in_parts() {
    static LogRing ring;
    ring.begin();
    LogLines lines;
    const int a = 0, b = 0;
    lines.add(ring, &a, "W (1) wifi:", false);
    lines.add(ring, &a, "no access point", false);
    lines.add(ring, &a, "\n", false);
    lines.add(ring, &a, "SetupQRCode: [SECRET]", false);
    CHECK(readAll(ring, 64) == "W (1) wifi:no access point\n");
    lines.add(ring, &a, "W (2) wifi:", false);
    lines.add(ring, &b, "SetupQRCode: [SECRET]", false);
    lines.add(ring, &b, "I (3) ota: on\n", false);  // in between
    lines.add(ring, &a, "SetupQRCode: [SECRET]", false);
    CHECK(readAll(ring, 64) == "W (1) wifi:no access point\nW (2) wifi:\nI (3) ota: on\n");
}

// A line cut off by the buffer has no line break. What follows must be checked again.
static void log_cut_line_opens_nothing() {
    static LogRing ring;
    ring.begin();
    LogLines lines;
    const int task = 0;
    lines.add(ring, &task, "E (1) x: long", true);
    lines.add(ring, &task, "SetupQRCode: [SECRET]", false);
    lines.add(ring, &task, "E (2) y: no break", false);
    lines.add(ring, &task, "SetupQRCode: [SECRET]", false);
    lines.add(ring, &task, "W (3) wifi:", false);
    lines.add(ring, &task, "I (4) chip[DL]: SSID: SECRET\n", false);
    CHECK(readAll(ring, 64).find("SECRET") == std::string::npos);
}

static Regs statusPoll(hcp::Engine& e, uint16_t counter, uint32_t now) {
    return regs(send(e, readWrite(2, 8, {static_cast<uint16_t>(counter << 8 | 0x03), 0}), now));
}

static void pause_handshake() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    CHECK(statusPoll(e, 1, 10) == (Regs{0x0100, 0x0301, 0, 0, 0, 0, 0, 0}));
    // Nobody asked for a pause: acknowledged, but no pause.
    CHECK(regs(send(e, readWrite(2, 2, {0x0204, 0x1900, 0x0200}), 20)) == (Regs{0x0200, 0x04FD}));
    CHECK(!e.paused());

    e.open(30);  // waiting, must not go out later
    e.pause();
    e.close(35);
    e.stop(35);
    e.setPosition(50, 35);
    e.setLight(true, 35);
    CHECK(statusPoll(e, 5, 40) == (Regs{0x0500, 0x0329, 0x0002, 0, 0, 0, 0, 0}));
    CHECK(!e.paused());
    send(e, readWrite(2, 2, {0x0604, 0x1900, 0x0300}), 50);  // for another device
    CHECK(!e.paused());
    CHECK(regs(send(e, readWrite(2, 2, {0x8704, 0x1900, 0x0200}), 60)) == (Regs{0x0700, 0x04FD}));
    CHECK(e.paused());
    CHECK(statusPoll(e, 8, 70)[1] == 0x0329);  // still, if it asks
    CHECK(!e.paused());                        // but then it has to agree again
    for (uint16_t readQty : {2, 3, 8}) {
        statusPoll(e, 9, 75);
        CHECK(regs(send(e, readWrite(2, readQty, {0x0904, 0x1900, 0x0200, 0, 0, 0, 0, 0, 0}), 76))[1] == 0x04FD);
        CHECK(e.paused());
    }

    e.resume();
    CHECK(!e.paused());
    CHECK(statusPoll(e, 9, 80) == (Regs{0x0900, 0x0301, 0, 0, 0, 0, 0, 0}));
    e.open(90);
    CHECK(statusPoll(e, 10, 100)[2] == 0x0210);
}

// What the drive may send while it takes a device back. 0 is no defined kind of answer.
static void unknown_shapes_get_a_defined_answer() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    e.open(0);
    CHECK(regs(send(e, readWrite(2, 8, {0x0103, 0, 0}), 10))[1] == 0x0301);
    CHECK(regs(send(e, readWrite(2, 5, {0x0103, 0}), 10))[1] == 0x0301);
    CHECK(regs(send(e, readWrite(2, 8, {0x0102, 0}), 10)) == (Regs{0x0100, 0x0201, 0, 0, 0, 0, 0, 0}));
    CHECK(regs(send(e, readWrite(2, 2, {0x0104, 0x0C00, 0}), 10)) == (Regs{0x0100, 0x04FE}));
    CHECK(regs(send(e, readWrite(2, 8, {0x0104, 0}), 10))[1] == 0x04FE);
    CHECK(statusPoll(e, 1, 20)[2] == 0x0210);  // none of them took the key
}

static void outdated_state_is_not_used_after_a_pause() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    e.pause();
    statusPoll(e, 1, 10);
    e.resume();
    CHECK(!e.status().valid);
    broadcast(e, 0, 0x40, 90000);
    CHECK(e.status().valid && e.status().longestSilenceMs < 100);
    broadcast(e, 0, 0x40, 90700);
    CHECK(e.status().longestSilenceMs == 700);
}

static void pause_lets_a_key_press_end() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 0);
    e.setLight(true, 0);
    CHECK(statusPoll(e, 1, 10)[2] == 0x0100);
    e.pause();
    CHECK(statusPoll(e, 2, 50)[1] == 0x0301);
    CHECK(statusPoll(e, 3, 150)[2] == 0x0800);
    CHECK(statusPoll(e, 4, 200)[1] == 0x0329);
}

static void gaps_measured() {
    hcp::Engine e;
    broadcast(e, 0, 0x40, 5000);
    CHECK(e.status().longestSilenceMs == 0);  // the first frame has none before it
    broadcast(e, 0, 0x40, 5300);
    broadcast(e, 0, 0x01, 9300);
    CHECK(e.status().longestSilenceMs == 4000);
    broadcast(e, 20, 0x01, 9500);
    broadcast(e, 60, 0x01, 9900);
    broadcast(e, 70, 0x00, 10000);
    CHECK(e.status().reportGapMs == 400);
    broadcast(e, 70, 0x00, 15000);  // standing does not count
    CHECK(e.status().reportGapMs == 400);
    broadcast(e, 70, 0x02, 15100);
    broadcast(e, 60, 0x02, 15200);
    CHECK(e.status().reportGapMs == 100);
}

static void foreign_stop_counted() {
    hcp::Engine e;
    broadcast(e, 60, 0x01, 0);    // opening, by somebody else
    broadcast(e, 80, 0x00, 200);  // and stopped again
    CHECK(e.status().foreignStops == 1);
    broadcast(e, 80, 0x00, 400);
    CHECK(e.status().foreignStops == 1);
    broadcast(e, 100, 0x01, 600);
    broadcast(e, 200, 0x20, 800);  // the end is no stop
    CHECK(e.status().foreignStops == 1);
    broadcast(e, 150, 0x02, 1000);
    e.stop(1010);
    CHECK(poll(e, 1020)[0] == 0x0240);
    broadcast(e, 140, 0x00, 1300);  // our own
    CHECK(e.status().foreignStops == 1);
}

static void log_worthy() {
    CHECK(isLogWorthy("W (12) wifi:something"));
    CHECK(isLogWorthy("\033[0;31mE (12) chip[DL]: failed"));
    CHECK(isLogWorthy("I (12) ota: upload, 5 bytes"));
    CHECK(isLogWorthy("I (12) esp_netif_handlers: sta ip: 1.2.3.4"));
    CHECK(!isLogWorthy("I (12) chip[SVR]: SetupQRCode: [MT:ABC]"));
    CHECK(!isLogWorthy("SetupQRCode: [MT:ABC]"));  // Matter logs the text on its own
    CHECK(!isLogWorthy("Error: something"));
    CHECK(!isLogWorthy("I (12) wifi:connected with home, ota: x"));
    CHECK(!isLogWorthy("I (12"));
    CHECK(!isLogWorthy("\033"));
    CHECK(!isLogWorthy(""));
}

int main() {
    log_ring_keeps_the_end();
    log_ring_reader_overtaken();
    log_worthy();
    log_lines_in_parts();
    log_cut_line_opens_nothing();
    foreign_stop_counted();
    gaps_measured();
    pause_handshake();
    pause_lets_a_key_press_end();
    unknown_shapes_get_a_defined_answer();
    outdated_state_is_not_used_after_a_pause();
    crc_known_vector();
    bad_crc_ignored();
    other_address_ignored();
    malformed_ignored();
    frames_counted();
    bus_scan_reply();
    empty_poll_reply();
    broadcast_updates_status_no_reply();
    addressed_fc10_echo();
    echoed_reply_ignored();
    hex_frame_answers();
    hex_frame_errors();
    open_press_sequence();
    light_toggle_values();
    light_no_double_toggle();
    light_off_before_drive_reports_on();
    light_retry_after_unconfirmed_toggle();
    light_command_right_after_confirmation();
    light_pending_toggle_dropped_when_already_done();
    unknown_status_ignores_light_and_partial_position();
    command_expires_after_2s();
    command_queued_behind_running_press();
    latest_pending_wins();
    stop_only_when_moving();
    stop_waits_for_reported_movement();
    stop_not_sent_after_door_stopped_by_itself();
    stop_twice_sends_one_impulse();
    position_stop_on_reach();
    position_equal_stops_moving_door();
    goto_target_reported();
    goto_cleared_by_foreign_stop();
    goto_kept_when_reversal_stops_first();
    goto_reached_by_foreign_stop_sends_nothing();
    goto_dropped_when_door_never_starts();
    position_target_dropped_by_new_command();
    position_target_dropped_on_expiry();
    position_reversal_not_stopped();
    position_limits();
    state_decode();
    boot_state_decoded_from_first_broadcast();
    light_does_not_drop_door_command();
    door_goes_before_light();
    light_command_expires_after_2s();
    stop_cancels_unsent_command();
    next_target_while_running_down();
    target_right_after_stop();
    reversal_while_running_down();
    changed_mind_twice_while_running_down();
    changed_mind_twice_before_start_is_reported();
    target_within_run_down();
    stop_needs_recent_movement_report();
    no_stop_right_before_end_stop();
    end_zone_grows_with_age_of_report();
    stop_stays_armed_while_door_moves();
    end_zone_covers_unreported_reversal();
    target_stays_while_door_moves_towards_it();
    second_stop_needs_newer_movement_report();
    stop_waits_for_late_start();
    stop_during_reversal();
    one_impulse_when_reversal_is_reported_late();
    target_soon_after_unreported_stop();
    open_during_closing();
    unfetched_target_expires_without_polls();
    target_given_up_when_door_is_reversed();
    stop_on_standing_door_does_not_linger();
    unknown_state_is_no_movement_report();
    door_busy_while_moving();
    door_busy_from_command_to_end_of_movement();
    door_busy_with_full_open_sent();
    door_busy_ends_without_reports();
    bus_alive_until_30s_of_silence();
    hold_button_fires_once_after_10s();
    hold_button_restarts_on_release();
    hold_button_ignores_line_stuck_since_boot();
    to_matter_100ths();
    target_to_percent();
    op_status();
    reporter_emits_only_changes();
    stale_controller_target_corrected_after_hold();
    stale_controller_light_corrected_after_hold();
    light_hold_ends_with_confirmation();
    moving_door_reports_engine_target();
    target_hold_survives_clock_wrap();
    busy_limit_ends_after_5_min_without_a_break();
    busy_limit_restarts_with_each_break();
    trial_verdicts();
    trial_rollback_is_final();
    if (failures) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("all tests passed\n");
    return 0;
}
