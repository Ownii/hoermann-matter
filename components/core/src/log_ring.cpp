#include "core/log_ring.h"

#include <algorithm>
#include <cstring>

static constexpr uint32_t kMagic = 0x4C4F4732;

void LogRing::begin() {
    if (magic == kMagic) return;
    magic = kMagic;
    written = 0;
}

void LogRing::append(std::string_view text) {
    if (text.size() > kSize) text.remove_prefix(text.size() - kSize);
    const size_t at = written % kSize;
    const size_t first = std::min(text.size(), kSize - at);
    memcpy(data + at, text.data(), first);
    memcpy(data, text.data() + first, text.size() - first);
    written += text.size();
}

size_t LogRing::read(uint32_t& pos, char* out, size_t max) const {
    pos = std::max(pos, written > kSize ? written - static_cast<uint32_t>(kSize) : 0);
    if (pos >= written) return 0;
    const size_t at = pos % kSize;
    const size_t len = std::min({max, static_cast<size_t>(written - pos), kSize - at});
    memcpy(out, data + at, len);
    pos += len;
    return len;
}

bool isLogWorthy(std::string_view line) {
    if (!line.empty() && line[0] == '\033') line.remove_prefix(std::min(line.find('m'), line.size() - 1) + 1);
    if (line.size() < 3 || line.substr(1, 2) != " (") return false;
    if (line[0] == 'E' || line[0] == 'W') return true;
    if (line[0] != 'I') return false;
    const size_t tag = line.find(") ");
    if (tag == line.npos) return false;
    line.remove_prefix(tag + 2);
    for (std::string_view ours : {"app: ", "door: ", "hcp: ", "ota: ", "log: ", "esp_netif_handlers: "}) {
        if (line.substr(0, ours.size()) == ours) return true;
    }
    return false;
}
