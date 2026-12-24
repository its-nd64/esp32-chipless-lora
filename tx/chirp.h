#pragma once
void statBegin() {
    memset(&g_acc, 0, sizeof(g_acc));
    const float edgesUs[7] = {0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 50.0f};
    for (int i = 0; i < 7; i++) g_acc.edge[i] = (uint32_t)lroundf(edgesUs[i] * (float)g_cpuMHz);
    memset(g_wr, 0, sizeof(g_wr));
    g_wrMulti = 0;
    g_symIdx = 0;
    g_stat = true;
}

void statEnd(ChirpStats& out) {
    g_stat = false;
    double mhz = (double)g_cpuMHz;
    out.steps = g_acc.steps;
    out.stepUs = g_stepUs;
    out.meanLateUs = g_acc.steps ? (float)((double)g_acc.sum / g_acc.steps / mhz) : 0.0f;
    out.rmsLateUs = g_acc.steps ? (float)(sqrt((double)g_acc.sumSq / g_acc.steps) / mhz) : 0.0f;
    out.maxLateUs = (float)((double)g_acc.maxLate / mhz);
    for (int i = 0; i < 8; i++) out.hist[i] = g_acc.hist[i];
}

}

bool chirpBegin(const ChirpConfig& cfg) {
    if (g_on) chirpEnd();
    if (cfg.sf < 5 || cfg.sf > 12) return fail("sf out of range");
    if (cfg.bwHz < 1000) return fail("bandwidth too small");
    if (cfg.minStepUs < 1.0f) return fail("min step too small");
    g_cfg = cfg;
    if (!setTiming()) return false;

    esp_phy_rftest_config(1);
    esp_phy_enable(PHY_MODEM_WIFI);
    esp_phy_wifi_tx_tone(1, kToneChan, 0);
    ram_start_tx_tone(1, 0, cfg.atten, 0, 0, 0);
    phy_wifi_pll_track_en = 0;
    phy_bt_pll_track_en = 0;
    phy_force_wifi_chan_en = 1;
    force_hw_set_freq_flag = 1;
    phy_set_most_tpw_disbg = 1;
    delay(20);

    uint32_t hw = readWord();
    uint32_t base = cfg.baseWordOverride ? cfg.baseWordOverride : hw;
    g_rawBase = (uint32_t)((int64_t)base + cfg.centerOffsetLsb);
    g_last = hw;
    g_hw = hw;
    if (!applyTable()) return false;
    g_on = true;
    carrierOff();
    return true;
}

bool chirpSetMode(uint8_t sf, uint32_t bwHz) {
    if (!g_on) return fail("not started");
    const ChirpConfig old = g_cfg;
    g_cfg.sf = sf;
    g_cfg.bwHz = bwHz;
    if (setTiming() && applyTable()) return true;
    g_cfg = old;
    if (!setTiming() || !applyTable()) chirpEnd();
    return false;
}

bool chirpCw(bool on) {
    if (!g_on) return fail("not started");
    if (on) frameCarrierOn();
    else frameCarrierOff();
    return true;
}

bool chirpSetAtten(uint8_t a) {
    if (!g_on) return fail("not started");
    volatile uint32_t* r = (volatile uint32_t*)0x3ff460b8u;
    uint32_t v = *r;
    v &= ~(0xFFu << 10);
    v |= (((uint32_t)(-(int32_t)a)) & 0xFFu) << 10;
    *r = v;
    g_cfg.atten = a;
    return true;
}

uint8_t chirpAtten() {
    return g_cfg.atten;
}

void chirpEnd() {
    if (!g_on) return;
    carrierOn();
    phy_dis_hw_set_freq();
    pllPut(g_base);
    anaWait();
    esp_phy_wifi_tx_tone(0, kToneChan, 0);
    if (g_tbl) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
    }
    g_on = false;
}

bool chirpSendFrame(const uint16_t* symbols, size_t count) {
    if (!g_on) return fail("not started");
    if (count && !symbols) return fail("null symbols");
    if (chirpFrameMs(count) > (float)g_cfg.maxFrameMs) return fail("frame longer than maxFrameMs");
    statBegin();
    frameCarrierOn();
    intWdtSet(false);
    portENTER_CRITICAL(&g_mux);
    playFrame(symbols, count);
    portEXIT_CRITICAL(&g_mux);
    intWdtSet(true);
    frameCarrierOff();
    statEnd(g_lastStats);
    return true;
}

bool chirpMeasureJitter(uint32_t symbols, ChirpStats& out) {
    if (!g_on) return fail("not started");
    if (symbols == 0) return fail("zero symbols");
    if ((float)symbols * g_symUs / 1000.0f > (float)g_cfg.maxFrameMs) return fail("measurement longer than maxFrameMs");
    statBegin();
    frameCarrierOn();
    intWdtSet(false);
    portENTER_CRITICAL(&g_mux);
    playRepeat(symbols);
    portEXIT_CRITICAL(&g_mux);
    intWdtSet(true);
    frameCarrierOff();
    statEnd(out);
    return true;
}

float chirpSymbolUs() {
    return g_symUs;
}

float chirpStepUs() {
    return g_stepUs;
}

uint32_t chirpStepsPerSymbol() {
    return g_M;
}

float chirpFrameMs(size_t count) {
    return ((float)g_cfg.preambleSyms + 2.25f + (float)kSfdFull + (float)count) * g_symUs / 1000.0f;
}

const char* chirpError() {
    return g_err;
}

const ChirpStats& chirpLastStats() {
    return g_lastStats;
}

uint32_t chirpFrameCycles() {
    return g_t1Cyc - g_t0Cyc;
}

uint32_t chirpCpuMHz() {
    return g_cpuMHz;
}

const uint32_t* chirpSymLate(uint32_t* n) {
    *n = g_symIdx;
    return g_symLate;
}

void chirpWriteCounts(uint32_t* out4) {
    out4[0] = g_wr[0];
    out4[1] = g_wr[1];
    out4[2] = g_wr[2];
    out4[3] = g_wrMulti;
}

uint32_t chirpReadWord() {
    return readWord();
}

uint32_t chirpBaseWord() {
    return g_base;
}

void chirpPrintInfo() {
    Serial.printf("dbg tx cfg sf=%u bw=%lu pre=%u sync=%u/%u atten=%u base_override=%lu center_off_lsb=%ld min_step_us=%.2f invert=%d max_frame_ms=%lu tone_chan=%lu\n",
                  (unsigned)g_cfg.sf, (unsigned long)g_cfg.bwHz, (unsigned)g_cfg.preambleSyms, (unsigned)g_cfg.sync0,
                  (unsigned)g_cfg.sync1, (unsigned)g_cfg.atten, (unsigned long)g_cfg.baseWordOverride, (long)g_cfg.centerOffsetLsb,
                  g_cfg.minStepUs, (int)g_cfg.invert, (unsigned long)g_cfg.maxFrameMs, (unsigned long)kToneChan);
    Serial.printf("dbg tx timing cpu_mhz=%lu N=%lu M=%lu sym_cyc=%lu q=%lu r=%lu sym_us=%.3f step_us=%.3f step_hz=%.1f lsb_hz=%.3f\n",
                  (unsigned long)g_cpuMHz, (unsigned long)g_N, (unsigned long)g_M, (unsigned long)g_symCyc, (unsigned long)g_q,
                  (unsigned long)g_r, g_symUs, g_stepUs, (double)g_cfg.bwHz / (double)g_M, kLsbHz);
    Serial.printf("dbg tx pll hw_word=0x%06lx base=0x%06lx two_base=0x%06lx readback=0x%06lx last_written=0x%06lx align_shift_lsb=%ld\n", (unsigned long)g_hw,
                  (unsigned long)g_base, (unsigned long)g_twoBase, (unsigned long)readWord(), (unsigned long)g_last, (long)g_alignShift);
    Serial.printf("dbg tx table min=0x%06lx max=0x%06lx span_lsb=%lu q_max_hz=%.1f q_rms_hz=%.1f first=0x%06lx mid=0x%06lx last=0x%06lx\n",
                  (unsigned long)g_tblMin, (unsigned long)g_tblMax, (unsigned long)(g_tblMax - g_tblMin), g_qMaxHz, g_qRmsHz,
                  g_tbl ? (unsigned long)g_tbl[0] : 0ul, g_tbl ? (unsigned long)g_tbl[g_M / 2] : 0ul,
                  g_tbl ? (unsigned long)g_tbl[g_M - 1] : 0ul);
}

void chirpBench() {
    if (!g_on) {
        Serial.println("dbg tx bench: not started");
        return;
    }
    const uint32_t n = 2000;
    const uint32_t a = g_base & 0xFFu;
    const uint32_t b = (a == 255u) ? a - 1u : a + 1u;
    const double mhz = (double)g_cpuMHz;
    portENTER_CRITICAL(&g_mux);
    phy_dis_hw_set_freq();
    anaWait();
    uint32_t t0 = esp_cpu_get_cycle_count();
    for (uint32_t i = 0; i < n; i++) anaPut(5, (i & 1u) ? b : a);
    uint32_t t1 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t t2 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t t3 = esp_cpu_get_cycle_count();
    anaPut(5, a);
    uint32_t t4 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t r0 = esp_cpu_get_cycle_count();
    for (uint32_t i = 0; i < n / 4; i++) rom_i2c_writeReg(kBlock, kHost, 5, (i & 1u) ? b : a);
    uint32_t r1 = esp_cpu_get_cycle_count();
    phy_dis_hw_set_freq();
    anaPut(5, a);
    anaWait();
    portEXIT_CRITICAL(&g_mux);
    g_last = g_base;
    Serial.printf("dbg tx bench direct_issue_us=%.3f direct_total_us=%.3f idle_store_us=%.3f rom_us=%.3f n=%lu cpu_mhz=%lu\n",
                  (double)(t1 - t0) / n / mhz, (double)(t2 - t0) / n / mhz, (double)(t4 - t3) / mhz,
                  (double)(r1 - r0) / (n / 4) / mhz, (unsigned long)n, (unsigned long)g_cpuMHz);
}

