#pragma once
#include <array>
#include <atomic>
#include <cstdint>

namespace dsp {

// Lock-free, allocation-free triple buffer for fixed-size POD snapshots.
// Message thread (single producer) writes and calls publish().
// Audio thread (single consumer) calls acquire() to get the latest consistent snapshot.
template <typename T>
class TripleBuffer {
public:
    TripleBuffer() noexcept {
        buffers[0] = T{};
        buffers[1] = T{};
        buffers[2] = T{};
    }

    T& getWriteBuffer() noexcept {
        return buffers[writeIdx];
    }

    void publish() noexcept {
        // Swap writeIdx with middleIdx (setting dirty bit 0x80)
        const uint8_t prev = middlePacked.exchange(static_cast<uint8_t>(writeIdx | 0x80u),
                                                   std::memory_order_acq_rel);
        writeIdx = static_cast<int>(prev & 0x03u);
    }

    const T& acquire() noexcept {
        const uint8_t mid = middlePacked.load(std::memory_order_acquire);
        if ((mid & 0x80u) != 0) {
            const uint8_t prev = middlePacked.exchange(static_cast<uint8_t>(readIdx),
                                                       std::memory_order_acq_rel);
            readIdx = static_cast<int>(prev & 0x03u);
        }
        return buffers[readIdx];
    }

private:
    std::array<T, 3> buffers;
    int writeIdx = 0;
    int readIdx  = 1;
    std::atomic<uint8_t> middlePacked { 2 }; // bits 0..1 = index, bit 7 = dirty
};

} // namespace dsp
