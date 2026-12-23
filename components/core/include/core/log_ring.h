// The last log lines, kept in memory that survives a restart (but not a power cut).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

// No constructor: it would clear what survived.
struct LogRing {
    static constexpr size_t kSize = 6144;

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

// Sorts what the log function writes into the ring. Usually a whole line; only the Wi-Fi driver
// writes its lines in parts.
class LogLines {
public:
    // `task` tells the writers apart. `complete`: the text is a line, even without a line break.
    void add(LogRing& ring, const void* task, std::string_view text, bool complete);

private:
    const void* open_ = nullptr;  // the task whose Wi-Fi line goes on
};
