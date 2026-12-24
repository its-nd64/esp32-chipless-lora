#pragma once
constexpr uint32_t kAnaMaster = 0x3ff4e000u + 4u * kHost;
constexpr uint32_t kAnaBusy = 0x02000000u;
constexpr uint32_t kAnaWrite = 0x01000000u;

inline __attribute__((always_inline)) void anaWait() {
    volatile uint32_t* r = (volatile uint32_t*)kAnaMaster;
    while (*r & kAnaBusy) {
    }
}

inline __attribute__((always_inline)) void anaPut(uint32_t reg, uint32_t val) {
    volatile uint32_t* r = (volatile uint32_t*)kAnaMaster;
    while (*r & kAnaBusy) {
    }
    *r = kAnaWrite | (val << 16) | (reg << 8) | kBlock;
}

