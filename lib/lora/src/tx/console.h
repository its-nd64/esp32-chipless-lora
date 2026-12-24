#pragma once
void printStats(const char* label, const ChirpStats& st) {
    Serial.printf("dbg tx %s steps=%lu step_us=%.3f late_mean_us=%.3f late_rms_us=%.3f late_max_us=%.3f hist[<0.1,<0.5,<1,<2,<5,<10,<50,>=50us]=%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                  label, (unsigned long)st.steps, st.stepUs, st.meanLateUs, st.rmsLateUs, st.maxLateUs, (unsigned long)st.hist[0],
                  (unsigned long)st.hist[1], (unsigned long)st.hist[2], (unsigned long)st.hist[3], (unsigned long)st.hist[4],
                  (unsigned long)st.hist[5], (unsigned long)st.hist[6], (unsigned long)st.hist[7]);
    uint32_t n = 0;
    const uint32_t* late = chirpSymLate(&n);
    Serial.printf("dbg tx %s max_late_per_call_us(%lu):", label, (unsigned long)n);
    for (uint32_t i = 0; i < n; i++) Serial.printf(" %.2f", (double)late[i] / (double)chirpCpuMHz());
    Serial.println();
}

void sendPayload(const uint8_t* p, size_t n, const char* tag) {
    uint16_t syms[kMaxSyms];
    int ns = loraEncode(p, (unsigned)n, curSf(), g_cr, kCrc, kLdro, syms, kMaxSyms);
    if (ns < 0) {
        Serial.println("tx encode failed");
        return;
    }
    s_frameId++;
    if (s_verbose) {
        Serial.printf("dbg tx FRAME %lu up_ms=%lu tag=%s len=%u syms=%d exp_frame_ms=%.3f heap=%lu text=\"", (unsigned long)s_frameId,
                      (unsigned long)millis(), tag, (unsigned)n, ns, chirpFrameMs((size_t)ns), (unsigned long)ESP.getFreeHeap());
        for (size_t i = 0; i < n; i++) Serial.write((p[i] >= 32 && p[i] < 127) ? p[i] : '.');
        Serial.print("\" hex=");
        for (size_t i = 0; i < n; i++) Serial.printf("%02x", p[i]);
        Serial.printf(" crc=0x%04x\n", g_dbgCrc);
        Serial.print("dbg tx hdr_nibs:");
        for (unsigned i = 0; i < curSf() - 2u; i++) Serial.printf(" %x", g_dbgFirst[i]);
        Serial.printf("\ndbg tx data_nibs(%u, whitened+crc):", g_dbgCnt);
        for (unsigned i = 0; i < g_dbgCnt; i++) Serial.printf(" %x", g_dbgNibs[i]);
        Serial.println();
        Serial.print("dbg tx syms:");
        for (int i = 0; i < ns; i++) Serial.printf(" %u", (unsigned)syms[i]);
        Serial.println();
        Serial.flush();
    }
    uint32_t m0 = micros();
    bool ok = chirpSendFrame(syms, (size_t)ns);
    uint32_t m1 = micros();
    if (ok) s_sent++;
    else s_failed++;
    if (!ok) {
        Serial.printf("tx failed len=%u err=%s\n", (unsigned)n, chirpError());
        return;
    }
    double cycUs = (double)chirpFrameCycles() / (double)chirpCpuMHz();
    double expUs = (double)chirpFrameMs((size_t)ns) * 1000.0;
    double wallUs = (double)(m1 - m0);
    s_wallErrSum += cycUs - expUs;
    s_wallErrN++;
    const ChirpStats& st = chirpLastStats();
    if (st.maxLateUs > s_lateMaxAll) s_lateMaxAll = st.maxLateUs;
    if (s_verbose) {
        Serial.printf("tx sent len=%u syms=%d frame_ms=%.1f wall_us=%.0f cyc_minus_exp_us=%.1f\n", (unsigned)n, ns,
                      chirpFrameMs((size_t)ns), wallUs, cycUs - expUs);
        printStats("frame", st);
    }
}

void printTotals() {
    Serial.printf("tx st sent=%lu failed=%lu late_max_us=%.2f atten=%u beacon=%d rate_ms=%lu fixed=%d min_heap=%lu up_ms=%lu\n",
                  (unsigned long)s_sent, (unsigned long)s_failed, s_lateMaxAll, (unsigned)chirpAtten(), (int)s_beaconOn,
                  (unsigned long)s_beaconMs, (int)s_fixed, (unsigned long)ESP.getMinFreeHeap(), (unsigned long)millis());
}

void printAppInfo() {
    Serial.printf("dbg tx app sf=%u bw=%lu pre=%u sync=%u/%u cr=%u crc=%d ldro=%d max_syms=%d beacon_ms=%lu reset_reason=%d heap=%lu\n",
                  (unsigned)curSf(), (unsigned long)curBw(), (unsigned)kPreamble, (unsigned)kSync0, (unsigned)kSync1, (unsigned)g_cr,
                  (int)kCrc, (int)kLdro, kMaxSyms, (unsigned long)kBeaconMs, (int)esp_reset_reason(), (unsigned long)ESP.getFreeHeap());
}

unsigned maxLen(const Mode& m) {
    uint8_t data[255] = {};
    uint16_t syms[kMaxSyms];
    float symMs = (float)(1u << m.sf) * 1000.0f / (float)m.bwHz;
    for (unsigned n = 255; n > 0; n--) {
        int ns = loraEncode(data, n, m.sf, g_cr, kCrc, kLdro, syms, kMaxSyms);
        if (ns > 0 && ((float)kPreamble + 2.25f + (float)kSfdFull + (float)ns) * symMs <= (float)g_cfg.maxFrameMs) return n;
    }
    return 0;
}

void printModes() {
    for (size_t i = 0; i < kModeCount; i++)
        Serial.printf("%c%2u sf=%u bw=%lu max_len=%u\n", i == g_mode ? '*' : ' ', (unsigned)i, (unsigned)kModes[i].sf,
                      (unsigned long)kModes[i].bwHz, maxLen(kModes[i]));
}

void setMode(const char* arg) {
    char* end = nullptr;
    unsigned long i = strtoul(arg, &end, 10);
    while (*end == ' ') end++;
    if (end == arg || *end || i >= kModeCount) {
        Serial.println("tx bad mode");
        return;
    }
    if (!chirpSetMode(kModes[i].sf, kModes[i].bwHz)) {
        Serial.printf("tx mode failed: %s\n", chirpError());
        return;
    }
    g_mode = i;
    Serial.printf("tx mode=%lu sf=%u bw=%lu sym_us=%.1f steps=%lu\n", i, (unsigned)curSf(), (unsigned long)curBw(),
                  chirpSymbolUs(), (unsigned long)chirpStepsPerSymbol());
}

bool handleCmd(char* s) {
    char* sp = strchr(s, ' ');
    size_t cl = sp ? (size_t)(sp - s) : strlen(s);
    char* arg = sp ? sp + 1 : s + cl;
    auto is = [&](const char* w) { return cl == strlen(w) && !strncmp(s, w, cl); };
    if (is("i")) {
        printAppInfo();
        chirpPrintInfo();
    } else if (is("m")) {
        if (*arg) setMode(arg);
        else printModes();
        s_lastBeacon = millis();
    } else if (is("j")) {
        unsigned n = (unsigned)atoi(arg);
        if (n == 0) n = 20;
        ChirpStats st;
        if (chirpMeasureJitter(n, st)) {
            char lab[24];
            snprintf(lab, sizeof(lab), "jitter%u", n);
            printStats(lab, st);
        } else {
            Serial.printf("dbg tx jitter failed: %s\n", chirpError());
        }
    } else if (is("bench")) {
        bool was = s_beaconOn;
        s_beaconOn = false;
        chirpBench();
        s_beaconOn = was;
        s_lastBeacon = millis();
    } else if (is("b")) {
        s_beaconOn = !s_beaconOn;
        Serial.printf("tx beacon=%d\n", (int)s_beaconOn);
    } else if (is("rate") && *arg) {
        s_beaconMs = (uint32_t)atoi(arg);
        if (s_beaconMs < 150) s_beaconMs = 150;
        Serial.printf("tx rate_ms=%lu\n", (unsigned long)s_beaconMs);
    } else if (is("fix") && *arg) {
        strncpy(s_fixText, arg, sizeof(s_fixText) - 1);
        s_fixText[sizeof(s_fixText) - 1] = 0;
        s_fixed = true;
        Serial.printf("tx fixed=\"%s\"\n", s_fixText);
    } else if (is("nofix")) {
        s_fixed = false;
        Serial.println("tx fixed off");
    } else if (is("sym")) {
        uint16_t syms[kMaxSyms];
        int ns = 0;
        char* tok = strtok(arg, " ,");
        while (tok && ns < kMaxSyms) {
            syms[ns++] = (uint16_t)(atoi(tok) & ((1 << curSf()) - 1));
            tok = strtok(nullptr, " ,");
        }
        if (ns == 0) {
            Serial.println("tx sym needs values");
            return true;
        }
        uint32_t m0 = micros();
        bool ok = chirpSendFrame(syms, (size_t)ns);
        uint32_t m1 = micros();
        Serial.printf("tx raw %s syms=%d wall_us=%lu\n", ok ? "sent" : "failed", ns, (unsigned long)(m1 - m0));
        if (ok && s_verbose) printStats("raw", chirpLastStats());
    } else if (is("cr") && *arg) {
        int v = atoi(arg);
        if (v >= 1 && v <= 4) {
            g_cr = (uint8_t)v;
            Serial.printf("tx cr=4/%d\n", 4 + v);
        } else {
            Serial.println("tx cr needs 1..4");
        }
    } else if (is("cw") && *arg) {
        bool on = atoi(arg) != 0;
        if (on) s_beaconOn = false;
        bool ok = chirpCw(on);
        Serial.printf("tx cw=%d %s\n", (int)on, ok ? "ok" : "failed");
    } else if (is("att")) {
        if (*arg) {
            int v = atoi(arg);
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            bool ok = chirpSetAtten((uint8_t)v);
            Serial.printf("tx atten=%u %s\n", (unsigned)chirpAtten(), ok ? "ok" : "failed");
        } else {
            Serial.printf("tx atten=%u\n", (unsigned)chirpAtten());
        }
        s_lastBeacon = millis();
    } else if (is("v")) {
        s_verbose = !s_verbose;
        Serial.printf("tx verbose=%d\n", (int)s_verbose);
    } else if (is("st")) {
        printTotals();
    } else {
        return false;
    }
    return true;
