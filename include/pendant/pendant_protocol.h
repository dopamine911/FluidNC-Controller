// What the pendant's key and dial reader (a Raspberry Pi Pico, see pendant/pico)
// tells the display over I2C. Shared by both firmwares, so keep it plain C++
// with no Arduino or Pico headers.
//
// The display reads one report about 50 times a second. A report holds the
// current state, never events: a lost read costs nothing, the next one catches up.
#pragma once

#include <stddef.h>
#include <stdint.h>

// Free on the CrowPanel Advance bus, which already has 0x30 (backlight),
// 0x51 (clock) and 0x5D / 0x14 (touch)
#define PENDANT_I2C_ADDRESS 0x42

#define PENDANT_REPORT_MAGIC 0xF7
#define PENDANT_REPORT_SIZE  8
#define PENDANT_TICK_MS      10
#define PENDANT_KEY_COUNT    15

// Bit numbers in the key mask, left to right, top row first
enum PendantKey : uint8_t {
    PKEY_HOME = 0, PKEY_UP,   PKEY_AXIS,  PKEY_Z_UP,   PKEY_SPEED_UP,
    PKEY_LEFT,     PKEY_DOWN, PKEY_RIGHT, PKEY_Z_DOWN, PKEY_SPEED_DOWN,
    PKEY_M1,       PKEY_M2,   PKEY_M3,    PKEY_M4,     PKEY_M5,
};

struct PendantReport {
    uint16_t keys;   // bit set = key held, already debounced
    int16_t edges;   // dial position in quadrature edges (4 per click), wraps
    uint16_t ticks;  // Pico uptime in PENDANT_TICK_MS units, wraps
};

inline uint8_t pendantCrc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1);
    }
    return crc;
}

inline void pendantEncode(const PendantReport &r, uint8_t out[PENDANT_REPORT_SIZE]) {
    out[0] = PENDANT_REPORT_MAGIC;
    out[1] = (uint8_t)r.keys;
    out[2] = (uint8_t)(r.keys >> 8);
    out[3] = (uint8_t)(uint16_t)r.edges;
    out[4] = (uint8_t)((uint16_t)r.edges >> 8);
    out[5] = (uint8_t)r.ticks;
    out[6] = (uint8_t)(r.ticks >> 8);
    out[7] = pendantCrc8(out, 7);
}

inline bool pendantDecode(const uint8_t in[PENDANT_REPORT_SIZE], PendantReport &r) {
    if (in[0] != PENDANT_REPORT_MAGIC || in[7] != pendantCrc8(in, 7)) return false;
    r.keys = (uint16_t)(in[1] | (in[2] << 8));
    r.edges = (int16_t)(uint16_t)(in[3] | (in[4] << 8));
    r.ticks = (uint16_t)(in[5] | (in[6] << 8));
    return (r.keys >> PENDANT_KEY_COUNT) == 0;
}
