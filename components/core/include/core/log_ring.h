// The last log lines, kept in memory that survives a restart (but not a power cut).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

// No constructor: it would clear what survived.
struct LogRing {
    static constexpr size_t kSize = 16384;

    uint32_t magic;
    uint32_t written;  // in total since the last clear
    char data[kSize];

    void begin();  // clears it unless it holds a log already
    void append(std::string_view text);
    // Copies from `pos` (0: the oldest) and moves it on. 0 at the end.
    size_t read(uint32_t& pos, char* out, size_t max) const;
};

// Decides about a line as ESP_LOGx writes it: "W (1234) tag: text", maybe with a color in front.
// Everything unknown stays out: Matter logs the setup code at every start.
bool isLogWorthy(std::string_view line);
