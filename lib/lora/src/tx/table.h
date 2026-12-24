#pragma once
bool buildTable(uint32_t base) {
    g_tbl = (uint32_t*)heap_caps_malloc((size_t)g_M * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_tbl) return fail("table alloc failed");
    double halfLsb = (double)g_cfg.bwHz * 0.5 / kLsbHz;
    if ((double)base < halfLsb + 4.0 || (double)base + halfLsb + 4.0 > 16777215.0) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
        return fail("base word too close to register edge");
    }
    double qMax = 0;
    double qSq = 0;
    uint32_t tMin = 0xFFFFFFFFu;
    uint32_t tMax = 0;
    for (uint32_t j = 0; j < g_M; j++) {
        double u = ((double)j + 0.5) / (double)g_M;
        double f = (u - 0.5) * (double)g_cfg.bwHz;
        long off = lround(f / kLsbHz);
        if (g_cfg.invert) off = -off;
        g_tbl[j] = (uint32_t)((long)base + off);
        double actual = (double)(g_cfg.invert ? -off : off) * kLsbHz;
        double err = actual - f;
        if (fabs(err) > qMax) qMax = fabs(err);
        qSq += err * err;
        if (g_tbl[j] < tMin) tMin = g_tbl[j];
        if (g_tbl[j] > tMax) tMax = g_tbl[j];
    }
    g_qMaxHz = qMax;
    g_qRmsHz = sqrt(qSq / (double)g_M);
    g_tblMin = tMin;
    g_tblMax = tMax;
    return true;
}

bool setTiming() {
    g_N = 1u << g_cfg.sf;
    g_cpuMHz = getCpuFrequencyMhz();
    double symUs = (double)g_N * 1e6 / (double)g_cfg.bwHz;
    uint32_t M = (uint32_t)(symUs / (double)g_cfg.minStepUs);
    if (M < 8) return fail("too few steps per symbol");
    if (M > kMaxSteps) return fail("too many steps per symbol");
    if (M < g_N && !g_cfg.allowCoarse) return fail("steps per symbol below symbol alphabet");
    g_M = M;
    g_symUs = (float)symUs;
    g_stepUs = (float)(symUs / (double)M);
    g_symCyc = (uint32_t)((uint64_t)g_N * g_cpuMHz * 1000000ull / g_cfg.bwHz);
    g_q = g_symCyc / M;
    g_r = g_symCyc % M;
    return true;
}

bool applyTable() {
    uint32_t base = g_rawBase;
    g_alignShift = 0;
    if (g_cfg.alignCarry) {
        uint32_t half = (uint32_t)ceil((double)g_cfg.bwHz * 0.5 / kLsbHz) + 2;
        uint32_t span = 2 * half;
        if (span <= 252) {
            uint32_t lo = (base - half) & 0xFFu;
            if (lo + span > 255) {
                uint32_t down = lo - (255 - span);
                uint32_t up = 256 - lo;
                int32_t shift = (down <= up) ? -(int32_t)down : (int32_t)up;
                base = (uint32_t)((int64_t)base + shift);
                g_alignShift = shift;
            }
        }
    }
    if (g_tbl) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
    }
    if (!buildTable(base)) return false;
    g_base = base;
    g_twoBase = 2 * base;
    pllPut(g_base);
    anaWait();
    return true;
}

