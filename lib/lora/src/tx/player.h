#pragma once
uint32_t readWord() {
    anaWait();
    uint32_t a = rom_i2c_readReg(kBlock, kHost, 3) & 0xFF;
    uint32_t b = rom_i2c_readReg(kBlock, kHost, 4) & 0xFF;
    uint32_t c = rom_i2c_readReg(kBlock, kHost, 5) & 0xFF;
    phy_dis_hw_set_freq();
    return (a << 16) | (b << 8) | c;
}

inline __attribute__((always_inline)) void pllPut(uint32_t w) {
    uint32_t d = w ^ g_last;
    uint32_t k = 0;
    if (d & 0xFF0000u) {
        anaPut(3, (w >> 16) & 0xFF);
        if (g_stat) g_wr[0]++;
        k++;
    }
    if (d & 0x00FF00u) {
        anaPut(4, (w >> 8) & 0xFF);
        if (g_stat) g_wr[1]++;
        k++;
    }
    if (d & 0x0000FFu) {
        anaPut(5, w & 0xFF);
        if (g_stat) g_wr[2]++;
        k++;
    }
    if (g_stat && k > 1) g_wrMulti++;
    g_last = w;
}

inline __attribute__((always_inline)) uint32_t shiftOf(uint32_t s) {
    uint32_t v = s & (g_N - 1);
    uint32_t sh = (uint32_t)(((uint64_t)v * g_M + g_N / 2) / g_N);
    return sh >= g_M ? 0 : sh;
}

IRAM_ATTR void playSteps(uint32_t startIdx, uint32_t count, bool down) {
    uint32_t idx = startIdx;
    uint32_t next = g_next;
    uint32_t rem = g_rem;
    const uint32_t M = g_M;
    const uint32_t q = g_q;
    const uint32_t r = g_r;
    const uint32_t twoBase = g_twoBase;
    const uint32_t* tbl = g_tbl;
    const bool stat = g_stat;
    uint32_t mx = 0;
    for (uint32_t j = 0; j < count; j++) {
        uint32_t now;
        do {
            now = esp_cpu_get_cycle_count();
        } while ((int32_t)(now - next) < 0);
        if (stat) {
            uint32_t late = now - next;
            if (late > mx) mx = late;
            g_acc.steps++;
            g_acc.sum += late;
            g_acc.sumSq += (uint64_t)late * late;
            if (late > g_acc.maxLate) g_acc.maxLate = late;
            uint32_t b = 0;
            while (b < 7 && late >= g_acc.edge[b]) b++;
            g_acc.hist[b]++;
        }
        uint32_t w = tbl[idx];
        if (down) w = twoBase - w;
        pllPut(w);
        next += q;
        rem += r;
        if (rem >= M) {
            rem -= M;
            next++;
        }
        if (++idx == M) idx = 0;
    }
    g_next = next;
    g_rem = rem;
    if (stat && g_symIdx < 1024) g_symLate[g_symIdx++] = mx;
}

IRAM_ATTR void playFrame(const uint16_t* sym, size_t count) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_symIdx = 0;
    g_t0Cyc = esp_cpu_get_cycle_count();
    g_next = g_t0Cyc + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < g_cfg.preambleSyms; i++) playSteps(0, M, false);
    playSteps(shiftOf(g_cfg.sync0), M, false);
    playSteps(shiftOf(g_cfg.sync1), M, false);
    for (int i = 0; i < kSfdFull; i++) playSteps(0, M, true);
    playSteps(0, M / 4, true);
    for (size_t i = 0; i < count; i++) playSteps(shiftOf(sym[i]), M, false);
    pllPut(g_base);
    anaWait();
    g_t1Cyc = esp_cpu_get_cycle_count();
}

IRAM_ATTR void playRepeat(uint32_t symbols) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_next = esp_cpu_get_cycle_count() + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < symbols; i++) playSteps(0, M, false);
    pllPut(g_base);
    anaWait();
}

