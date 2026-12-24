#pragma once
#ifdef CONT_MODE
constexpr uint32_t kBankW = 8192;
constexpr uint32_t kBankMaskW = kBankW - 1;
constexpr uint32_t kZone = 64;
constexpr uint32_t kSession = kBankW - 2 * kZone;
constexpr uint32_t kMarkWord = 0xa5c33c5au;
constexpr uint32_t kBlkQ = 64;
constexpr uint32_t kHistMax = 96;

struct BlkRec {
    uint64_t idx;
    int16_t y[2 * kGroups];
};

struct HistRec {
    double t;
    float f;
    float p;
    IqRec q;
};

struct CapStat {
    uint32_t sessions;
    uint32_t bad;
    uint32_t lateMax;
    uint32_t workMax;
    uint32_t drops;
    uint32_t qMax;
    uint32_t blocks;
    uint64_t workSum;
};

struct CapRun {
    uint32_t sel[2];
    uint32_t owner;
    uint32_t cpp;
    uint32_t keep;
    uint32_t curBlk;
    uint32_t cnt;
    int16_t y[2 * kGroups];
    uint32_t tmp[16];
};

BlkRec* g_q = nullptr;
HistRec* g_hist_b = nullptr;
volatile uint32_t g_qHead = 0;
volatile uint32_t g_qTail = 0;
volatile CapStat g_cs = {};
DRAM_ATTR CapRun g_cr;
uint32_t g_hPos = 0;
uint32_t g_hFill = 0;
int g_parSaved = 1;

inline __attribute__((always_inline)) void capMemw() {
#ifdef __XTENSA__
    __asm__ __volatile__("memw" ::: "memory");
#endif
}

__attribute__((optimize("O3"))) static void IRAM_ATTR decGroup(const uint32_t* s, int16_t* yr, int16_t* yi) {
    int32_t xr[8];
    int32_t xi[8];
    for (uint32_t q = 0; q < 8; q++) {
        uint32_t w0 = s[q];
        uint32_t w1 = s[q + 8];
        xr[q] = ((int32_t)(w0 << 22) >> 22) + ((int32_t)(w1 << 22) >> 22);
        int32_t qq = ((int32_t)(w0 << 12) >> 22) + ((int32_t)(w1 << 12) >> 22);
        xi[q] = kNegQ ? -qq : qq;
    }
    int32_t a = xr[0] - xr[4] + xi[2] - xi[6];
    int32_t b = xr[1] - xr[3] - xr[5] + xr[7] + xi[1] + xi[3] - xi[5] - xi[7];
    int32_t c = xr[6] - xr[2] + xi[0] - xi[4];
    int32_t d = -xr[1] - xr[3] + xr[5] + xr[7] + xi[1] - xi[3] - xi[5] + xi[7];
    *yr = (int16_t)(a + ((b * 23170 + 16384) >> 15));
    *yi = (int16_t)(c + ((d * 23170 + 16384) >> 15));
}

static void IRAM_ATTR blkPush() {
    uint32_t h = g_qHead;
    uint32_t used = h - g_qTail;
    if (used >= kBlkQ) {
        g_cs.drops = g_cs.drops + 1;
        return;
    }
    BlkRec& r = g_q[h % kBlkQ];
    r.idx = (uint64_t)g_cr.curBlk * kBurstN;
    for (uint32_t k = 0; k < 2 * kGroups; k++) r.y[k] = g_cr.y[k];
    capMemw();
    g_qHead = h + 1;
    g_cs.blocks = g_cs.blocks + 1;
    if (used + 1 > g_cs.qMax) g_cs.qMax = used + 1;
}

__attribute__((optimize("O3"))) static void IRAM_ATTR capConsume(uint32_t bank, uint64_t p, uint64_t p1) {
    const volatile uint32_t* base = (const volatile uint32_t*)kSamplesAddr + bank * kBankW;
    while (p < p1) {
        uint32_t blk = (uint32_t)(p >> 9);
        uint32_t at = (uint32_t)p & (kBurstN - 1);
        uint64_t nextBlk = (uint64_t)(blk + 1) << 9;
        if (at == 0) {
            g_cr.curBlk = blk;
            g_cr.cnt = 0;
        }
        if ((blk & (g_cr.keep - 1)) || blk != g_cr.curBlk || at != g_cr.cnt) {
            p = nextBlk < p1 ? nextBlk : p1;
            continue;
        }
        uint32_t off = at & (kDec - 1);
        uint32_t g = at / kDec;
        if (off == 0 && p1 - p >= kDec) {
            decGroup((const uint32_t*)base + ((uint32_t)p & kBankMaskW), &g_cr.y[g], &g_cr.y[kGroups + g]);
            p += kDec;
            g_cr.cnt += kDec;
        } else {
            uint32_t n = kDec - off;
            if ((uint64_t)n > p1 - p) n = (uint32_t)(p1 - p);
            for (uint32_t i = 0; i < n; i++) g_cr.tmp[off + i] = base[((uint32_t)p + i) & kBankMaskW];
            p += n;
            g_cr.cnt += n;
            if (off + n == kDec) decGroup(g_cr.tmp, &g_cr.y[g], &g_cr.y[kGroups + g]);
        }
        if (g_cr.cnt == kBurstN) {
            blkPush();
            g_cr.cnt = 0;
            g_cr.curBlk = ~0u;
        }
    }
}

static void IRAM_ATTR capMark(uint32_t bank, uint32_t start) {
    volatile uint32_t* w = (volatile uint32_t*)kSamplesAddr + bank * kBankW;
    for (uint32_t k = 0; k < 3 * kZone; k++) w[(start + k) & kBankMaskW] = kMarkWord;
}

static void IRAM_ATTR capFinish(uint32_t bank, uint64_t a0, uint64_t a1) {
    const volatile uint32_t* w = (const volatile uint32_t*)kSamplesAddr + bank * kBankW;
    uint32_t zs = (uint32_t)a1 & kBankMaskW;
    uint32_t first = ~0u;
    uint32_t last = ~0u;
    for (uint32_t k = 0; k < 3 * kZone; k++) {
        if (w[(zs + k) & kBankMaskW] == kMarkWord) {
            if (first == ~0u) first = k;
            last = k;
        }
    }
    bool ok = first < 2 * kZone && last + 1 >= 2 * kZone && last + 1 < 3 * kZone;
    for (uint32_t k = first; ok && k <= last; k++) ok = w[(zs + k) & kBankMaskW] == kMarkWord;
    if (ok)
        capConsume(bank, a0 + (last + 1 - 2 * kZone), a1 + first);
    else
        g_cs.bad = g_cs.bad + 1;
    capMark(bank, ((uint32_t)a1 + 2 * kSession) & kBankMaskW);
}

static inline __attribute__((always_inline)) void capSelect(uint32_t v) {
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, v);
    capMemw();
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, v);
    capMemw();
}

static void IRAM_ATTR capStream() {
    volatile uint32_t* win = (volatile uint32_t*)kSamplesAddr;
    regWrite(kDumpCtrl, 0);
    for (uint32_t i = 0; i < 2 * kBankW; i++) win[i] = kMarkWord;
    capSelect(g_cr.sel[0]);
    const uint32_t ctrl = BIT(16) | kBankW | BIT(17);
    regWrite(kDumpCtrl, ctrl | BIT(18));
    regWrite(kDumpCtrl, ctrl);
    regWrite(kDumpCtrl, ctrl | BIT(31));
    g_capT0Us = esp_timer_get_time();
    uint32_t lastPtr = 0;
    uint32_t lastCc = esp_cpu_get_cycle_count();
    uint64_t pos = 0;
    uint64_t a0 = 0;
    uint64_t a1 = kSession;
    uint32_t rf = 0;
    while (g_capWant) {
        while (1) {
            uint32_t p = regRead(kDumpStatus) & kBankMaskW;
            uint32_t cc = esp_cpu_get_cycle_count();
            uint32_t d = (p - lastPtr) & kBankMaskW;
            uint32_t est = (cc - lastCc) / g_cr.cpp;
            if (est > kBankW / 2) d += ((est - d + kBankW / 2) / kBankW) * kBankW;
            pos += d;
            lastPtr = p;
            lastCc = cc;
            if (pos >= a1 || !g_capWant) break;
            uint32_t t = esp_cpu_get_cycle_count();
            while (esp_cpu_get_cycle_count() - t < 64) {
            }
        }
        if (!g_capWant) break;
        capSelect(g_cr.sel[rf ^ 1]);
        uint32_t late = (uint32_t)(pos - a1);
        if (late > g_cs.lateMax) g_cs.lateMax = late;
        uint32_t t0 = esp_cpu_get_cycle_count();
        capFinish(rf, a0, a1);
        uint32_t work = esp_cpu_get_cycle_count() - t0;
        if (work > g_cs.workMax) g_cs.workMax = work;
        g_cs.workSum = g_cs.workSum + work;
        g_cs.sessions = g_cs.sessions + 1;
        rf ^= 1;
        a0 = a1;
        a1 += kSession;
    }
    regWrite(kDumpCtrl, 0);
    uint32_t t = esp_cpu_get_cycle_count();
    while (esp_cpu_get_cycle_count() - t < 2400) {
    }
    capSelect(g_cr.owner);
}

static void IRAM_ATTR intWdtSet(bool on) {
    WRITE_PERI_REG(TIMG_WDTWPROTECT_REG(1), 0x50D83AA1u);
    if (on) {
        WRITE_PERI_REG(TIMG_WDTFEED_REG(1), 1);
        SET_PERI_REG_MASK(TIMG_WDTCONFIG0_REG(1), TIMG_WDT_EN);
    } else {
        CLEAR_PERI_REG_MASK(TIMG_WDTCONFIG0_REG(1), TIMG_WDT_EN);
    }
    WRITE_PERI_REG(TIMG_WDTWPROTECT_REG(1), 0);
}

void IRAM_ATTR capRun() {
    uint32_t owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
    uint32_t bytes = regRead(kDumpBytes);
    uint32_t base = owner & ~DPORT_MAC_DUMP_MODE_M;
    g_cr.sel[0] = base | (2u << DPORT_MAC_DUMP_MODE_S);
    g_cr.sel[1] = base | (1u << DPORT_MAC_DUMP_MODE_S);
    g_cr.owner = owner;
    g_cr.cpp = g_cpuMHz / 16;
    g_cr.keep = g_keep;
    g_cr.curBlk = ~0u;
    g_cr.cnt = 0;
    regWrite(kDumpBytes, 0x03020100u);
    g_capRunning = true;
    uint32_t level = portSET_INTERRUPT_MASK_FROM_ISR();
    intWdtSet(false);
    capStream();
    xthal_set_ccompare(0, esp_cpu_get_cycle_count() + g_cpuMHz * (1000000u / configTICK_RATE_HZ));
    intWdtSet(true);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
    regWrite(kDumpBytes, bytes);
    while (g_qTail != g_qHead) vTaskDelay(1);
    vTaskDelay(2);
    g_capRunning = false;
    g_state = kIdle;
    g_run = 0;
    detReset();
    g_par = g_parSaved;
}

void capPrint() {
    uint32_t n = g_cs.sessions;
    uint32_t budget = kSession * (g_cpuMHz / 16);
    Serial.printf("cont run=%d keep=%lu sessions=%lu bad=%lu late_max_pairs=%lu work_avg=%lu work_max=%lu budget=%lu blocks=%lu drops=%lu q_max=%lu/%lu\n",
                  (int)g_capRunning, (unsigned long)g_keep, (unsigned long)n, (unsigned long)g_cs.bad, (unsigned long)g_cs.lateMax,
                  (unsigned long)(n ? (uint32_t)(g_cs.workSum / n) : 0), (unsigned long)g_cs.workMax, (unsigned long)budget,
                  (unsigned long)g_cs.blocks, (unsigned long)g_cs.drops, (unsigned long)g_cs.qMax, (unsigned long)kBlkQ);
}

void capZero() {
    g_cs.sessions = 0;
    g_cs.bad = 0;
    g_cs.lateMax = 0;
    g_cs.workMax = 0;
    g_cs.workSum = 0;
    g_cs.drops = 0;
    g_cs.qMax = 0;
    g_cs.blocks = 0;
}

void contBlock(const BlkRec& r) {
    float yr[kGroups];
    float yi[kGroups];
    for (uint32_t m = 0; m < kGroups; m++) {
        yr[m] = (float)r.y[m];
        yi[m] = (float)r.y[kGroups + m];
    }
    float zr = 0;
    float zi = 0;
    float pe = 0;
    for (uint32_t m = 0; m < kGroups; m++) {
        pe += yr[m] * yr[m] + yi[m] * yi[m];
        if (m) {
            zr += yr[m] * yr[m - 1] + yi[m] * yi[m - 1];
            zi += yi[m] * yr[m - 1] - yr[m] * yi[m - 1];
        }
    }
    float fe = atan2f(zi, zr) * kDecRate / (2.0f * (float)M_PI);
    if (kInvert) fe = -fe;
    float p = pe / (float)kGroups / (float)(kDec * kDec);
    iqPack(yr, yi);
    double tUs = (double)(r.idx + kBurstN / 2) / 16.0;
    uint32_t histN = kHistMax / g_keep;
    g_hist_b[g_hPos] = {tUs, fe, p, g_iqLast};
    g_hPos = (g_hPos + 1) % histN;
    if (g_hFill < histN) g_hFill++;
    if (g_state == kRec) {
        if (g_recCount < kIqMax) {
            iqAt(g_iqW, g_recCount) = g_iqLast;
            g_bursts[g_recCount++] = {(float)(tUs - g_baseUs), fe, p};
        }
        if (tUs - g_trigUs >= (double)g_detMs * 1000.0 || g_recCount >= kIqMax) finishFrame("time");
        return;
    }
    if ((r.idx / kBurstN) & 3u) return;
    if (g_pn <= 0.0f) g_pn = p;
    if (g_pp <= 0.0f) g_pp = p;
    g_pn += 0.01f * (p - g_pn);
    if (!detPush(tUs, fe, p, g_iqLast)) return;
    uint32_t first = (g_hPos + histN - g_hFill) % histN;
    g_baseUs = g_hist_b[first].t;
    for (uint32_t k = 0; k < g_hFill; k++) {
        const HistRec& h = g_hist_b[(first + k) % histN];
        g_bursts[k] = {(float)(h.t - g_baseUs), h.f, h.p};
        iqAt(g_iqW, k) = h.q;
    }
    g_recCount = g_hFill;
    g_quiet = 0;
    g_trigUs = tUs;
    g_detTrig++;
    g_state = kRec;
    detReset();
}

void blockTask(void*) {
    uint32_t seen = 0;
    uint32_t seenMs = 0;
    while (1) {
        while (g_qTail != g_qHead) {
            capMemw();
            contBlock(g_q[g_qTail % kBlkQ]);
            capMemw();
            g_qTail = g_qTail + 1;
        }
        if (g_capRunning) {
            if (g_cs.sessions != seen || !seenMs) {
                seen = g_cs.sessions;
                seenMs = millis();
            } else if (millis() - seenMs > 1000) {
                seenMs = millis();
                Serial.printf("cont stalled ctrl=0x%08lx status=0x%08lx\n", (unsigned long)regRead(kDumpCtrl), (unsigned long)regRead(kDumpStatus));
            }
        } else {
            seenMs = 0;
        }
        vTaskDelay(1);
    }
}

void contAlloc() {
    g_q = (BlkRec*)heap_caps_malloc(kBlkQ * sizeof(BlkRec), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    g_hist_b = (HistRec*)heap_caps_malloc(kHistMax * sizeof(HistRec), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    Serial.printf("dbg cont_alloc q=%p hist=%p\n", g_q, g_hist_b);
}

bool contStart() {
    if (!g_det || !g_q || !g_hist_b) return false;
    g_qTail = g_qHead;
    g_hPos = 0;
    g_hFill = 0;
    g_state = kIdle;
    detReset();
    capZero();
    g_parSaved = g_par;
    g_par = 0;
    g_capWant = true;
    return true;
}
#endif
