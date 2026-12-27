#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace preview::wire {
inline void be(uint8_t *out, uint64_t value, size_t bytes)
{
    for (size_t i = 0; i < bytes; ++i) out[bytes - 1 - i] = value >> (i * 8);
}

inline std::array<uint8_t, 32> header(uint8_t kind, uint8_t flags, uint32_t seq,
                                    uint64_t timestamp, uint32_t offset,
                                    const uint8_t *data, size_t size)
{
    uint32_t hash = 0x811c9dc5;
    for (size_t i = 0; i < size; ++i) hash = (hash ^ data[i]) * 0x01000193u;
    std::array<uint8_t, 32> out{};
    std::memcpy(out.data(), "JVS1", 4);
    out[4] = kind;
    out[5] = flags;
    be(out.data() + 6, 32, 2);
    be(out.data() + 8, seq, 4);
    be(out.data() + 12, timestamp, 8);
    be(out.data() + 20, size, 4);
    be(out.data() + 24, hash, 4);
    be(out.data() + 28, offset, 4);
    return out;
}
}
