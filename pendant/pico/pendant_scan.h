// Key debounce and dial decoding, kept free of Pico headers so it can be
// tested on a PC (see sim/test/pendant_test.cpp).
#pragma once

#include <stdint.h>

// Dial A/B decoder. Call often (10 kHz here). A change of both signals at once
// is impossible on a real dial, so it is ignored as noise.
class PendantDial {
public:
    void begin(bool a, bool b) { state_ = pack(a, b); }

    void sample(bool a, bool b) {
        static const int8_t kStep[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
        uint8_t next = pack(a, b);
        edges_ = (int16_t)(uint16_t)((uint16_t)edges_ + (uint16_t)(int16_t)kStep[(state_ << 2) | next]);
        state_ = next;
    }

    int16_t edges() const { return edges_; }

private:
    static uint8_t pack(bool a, bool b) { return (uint8_t)((a ? 2 : 0) | (b ? 1 : 0)); }
    uint8_t state_ = 0;
    volatile int16_t edges_ = 0;
};

// Call once per millisecond with the raw key mask. A press counts after 5 ms
// of steady contact. A release counts after 5 ms too, so a jog stops quickly.
template <int KEYS>
class PendantKeys {
public:
    void sample(uint16_t raw) {
        for (int i = 0; i < KEYS; i++) {
            bool down = raw & (1u << i);
            if (down == (bool)(stable_ & (1u << i))) {
                count_[i] = 0;
            } else if (++count_[i] >= 5) {
                stable_ = (uint16_t)(stable_ ^ (1u << i));
                count_[i] = 0;
            }
        }
    }

    uint16_t keys() const { return stable_; }

private:
    volatile uint16_t stable_ = 0;
    uint8_t count_[KEYS] = {};
};
