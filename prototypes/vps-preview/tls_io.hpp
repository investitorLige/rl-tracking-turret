#pragma once
#include <cstddef>
#include <cstdint>

namespace preview::io {
struct Result {
    bool complete;
    size_t transferred;
    int code;
    bool timed_out;
};

// Both SSL retry directions are legal for reads and writes (TLS post-handshake
// traffic can require the opposite direction). Keep one absolute deadline.
template <typename Operation, typename Clock, typename Wait>
Result transfer(uint8_t *data, size_t length, int64_t deadline, int want_read, int want_write,
                Operation operation, Clock clock, Wait wait)
{
    size_t done = 0;
    int last_retry = 0;
    while (done < length) {
        if (clock() >= deadline) return {false, done, last_retry, true};
        const int n = operation(data + done, length - done);
        if (n == want_read || n == want_write) {
            last_retry = n;
            wait();
            continue;
        }
        if (n <= 0 || static_cast<size_t>(n) > length - done) return {false, done, n, false};
        done += n;
    }
    return {true, done, 0, false};
}
}
