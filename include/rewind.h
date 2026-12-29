// rewind.h
#ifndef REWIND_H
#define REWIND_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

// The states of the last 30 seconds: the newest in full, each older one as the
// bytes in which it differs from the next (mGBA does the same)
class Rewind {
public:
    // Adds a frame's state. `state` gets other contents, for reuse.
    void push(std::vector<uint8_t>& state);
    // Makes newest() the state before it; false at the oldest one
    bool stepBack();
    const std::vector<uint8_t>& newest() const { return latest; }
    void clear();

private:
    static constexpr size_t MAX_STATES = 1800;             // frames
    static constexpr size_t MAX_BYTES = 64 * 1024 * 1024;  // of differences

    std::vector<uint8_t> latest;
    std::deque<std::vector<uint8_t>> older;
    std::vector<uint8_t> buffer;  // for building a difference
    size_t bytes = 0;
};

#endif // REWIND_H
