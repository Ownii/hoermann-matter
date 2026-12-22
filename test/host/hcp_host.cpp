// The HCP engine behind a line protocol on stdin/stdout, for tools/hoermann_sim.py.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "core/hoermann.h"

namespace {

uint32_t nowMs() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

std::vector<uint8_t> fromHex(const std::string& hex) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        out.push_back(std::strtoul(hex.substr(i, 2).c_str(), nullptr, 16));
    }
    return out;  // garbage fails the CRC check
}

const char* name(hcp::DoorState state) {  // order of hcp::DoorState
    static const char* const names[] = {"Open",        "Opening", "Closed",   "Closing", "HalfOpen",
                                        "MoveVenting", "Vent",    "MoveHalf", "Stopped"};
    return names[static_cast<int>(state)];
}

bool command(hcp::Engine& engine, const std::string& cmd) {
    if (cmd == "open") engine.open(nowMs());
    else if (cmd == "close") engine.close(nowMs());
    else if (cmd == "stop") engine.stop(nowMs());
    else if (cmd.rfind("pos ", 0) == 0) engine.setPosition(std::atoi(cmd.c_str() + 4), nowMs());
    else if (cmd == "light on") engine.setLight(true, nowMs());
    else if (cmd == "light off") engine.setLight(false, nowMs());
    else return false;
    return true;
}

}  // namespace

int main() {
    hcp::Engine engine;
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.rfind("hcp ", 0) == 0) {
            const std::vector<uint8_t> frame = fromHex(line.substr(4));
            const std::vector<uint8_t> reply = engine.handleFrame(frame.data(), frame.size(), nowMs());
            std::printf("HCP> ");
            for (uint8_t byte : reply) std::printf("%02x", byte);
            std::puts(reply.empty() ? "-" : "");
        } else if (line.rfind("cmd ", 0) == 0 && command(engine, line.substr(4))) {
            std::puts("OK");
        } else if (line == "state") {
            const hcp::Status& s = engine.status();
            std::printf("STATE pos=%ld target=%ld state=%s light=%d valid=%d\n",
                        std::lround(s.currentPosition * 100), std::lround(s.targetPosition * 100), name(s.state),
                        s.lightOn, s.valid);
        } else {
            std::printf("ERR %s\n", line.c_str());
        }
        std::fflush(stdout);
    }
}
