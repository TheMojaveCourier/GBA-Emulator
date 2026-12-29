#include "rewind.h"
#include <cstring>

namespace {

bool sameWord(const uint8_t* a, const uint8_t* b) { return std::memcmp(a, b, 8) == 0; }

void append(std::vector<uint8_t>& out, uint32_t value) {
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&value);
    out.insert(out.end(), bytes, bytes + sizeof(value));
}

// The XOR of two equally long states, as runs of
// [number of equal bytes][number of differing bytes][their XOR]
void difference(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, std::vector<uint8_t>& out) {
    out.clear();
    const size_t size = a.size();
    size_t i = 0;
    while (i < size) {
        const size_t equal = i;
        while (i + 8 <= size && sameWord(&a[i], &b[i])) i += 8;
        while (i < size && a[i] == b[i]) i++;
        if (i == size) break;
        const size_t first = i;
        while (i < size && !(i + 8 <= size && sameWord(&a[i], &b[i]))) i++;
        append(out, static_cast<uint32_t>(first - equal));
        append(out, static_cast<uint32_t>(i - first));
        for (size_t j = first; j < i; j++) out.push_back(a[j] ^ b[j]);
    }
}

void applyDifference(std::vector<uint8_t>& state, const std::vector<uint8_t>& changes) {
    size_t i = 0;
    for (size_t at = 0; at < changes.size();) {
        uint32_t equal = 0, count = 0;
        std::memcpy(&equal, &changes[at], sizeof(equal));
        std::memcpy(&count, &changes[at + 4], sizeof(count));
        at += 8;
        i += equal;
        while (count--) state[i++] ^= changes[at++];
    }
}

}  // namespace

void Rewind::push(std::vector<uint8_t>& state) {
    if (latest.size() == state.size()) {
        difference(state, latest, buffer);
        older.emplace_back(buffer.begin(), buffer.end());
        bytes += buffer.size();
    } else {
        clear();  // the first state, or the save chip grew (EEPROM)
    }
    latest.swap(state);
    while (older.size() > MAX_STATES || bytes > MAX_BYTES) {
        bytes -= older.front().size();
        older.pop_front();
    }
}

bool Rewind::stepBack() {
    if (older.empty()) return false;
    applyDifference(latest, older.back());
    bytes -= older.back().size();
    older.pop_back();
    return true;
}

void Rewind::clear() {
    latest.clear();
    older.clear();
    bytes = 0;
}
