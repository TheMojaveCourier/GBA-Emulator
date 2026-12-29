// state.h
#ifndef STATE_H
#define STATE_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

// Writes the emulator's state to bytes, or reads it back, with the same code
class StateStream {
public:
    explicit StateStream(std::vector<uint8_t>& out) : out(&out) { out.clear(); }
    StateStream(const uint8_t* data, size_t size) : in(data), left(size) {}

    bool reading() const { return !out; }
    // After reading: everything was read and nothing was missing
    bool complete() const { return !failed && left == 0; }

    void bytes(void* data, size_t size) {
        if (out) {
            const uint8_t* source = static_cast<const uint8_t*>(data);
            out->insert(out->end(), source, source + size);
        } else if (size <= left) {
            std::memcpy(data, in, size);
            in += size;
            left -= size;
        } else {
            failed = true;
        }
    }

    template <typename... T>
    void values(T&... value) {
        static_assert((std::is_trivially_copyable_v<T> && ...));
        (bytes(&value, sizeof(value)), ...);
    }

    // Bytes whose number can differ, stored with their length
    void sized(std::vector<uint8_t>& data) {
        uint32_t size = static_cast<uint32_t>(data.size());
        values(size);
        if (reading()) {
            if (size > left) {
                failed = true;
                return;
            }
            data.resize(size);
        }
        bytes(data.data(), data.size());
    }

private:
    std::vector<uint8_t>* out = nullptr;
    const uint8_t* in = nullptr;
    size_t left = 0;
    bool failed = false;
};

#endif // STATE_H
