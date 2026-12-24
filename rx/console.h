#pragma once
static const char* cmdSkipSpace(const char* s) {
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static bool cmdLong(const char* s, long* out, const char** end = nullptr) {
    char* e = nullptr;
    errno = 0;
    long v = strtol(s, &e, 10);
    if (e == s || errno == ERANGE) return false;
    if (end) *end = e;
    else if (*cmdSkipSpace(e)) return false;
    *out = v;
    return true;
}

static bool cmdFloat(const char* s, float* out) {
    char* e = nullptr;
    errno = 0;
    float v = strtof(s, &e);
    if (e == s || errno == ERANGE || !isfinite((double)v) || *cmdSkipSpace(e)) return false;
    *out = v;
    return true;
}

static bool cmdFloatPair(const char* s, float* a, float* b) {
    char* e = nullptr;
    errno = 0;
    float x = strtof(s, &e);
    if (e == s || errno == ERANGE || !isfinite((double)x)) return false;
    const char* p = cmdSkipSpace(e);
    if (!*p) return false;
    errno = 0;
    char* e2 = nullptr;
    float y = strtof(p, &e2);
    if (e2 == p || errno == ERANGE || !isfinite((double)y) || *cmdSkipSpace(e2)) return false;
    *a = x;
    *b = y;
    return true;
}

template <typename T>
static bool cmdBit(const char* s, T* out) {
    long v;
    if (!cmdLong(s, &v) || (v != 0 && v != 1)) return false;
    *out = (T)(v != 0);
    return true;
}

void handleCmd(char* s) {
#ifdef CONT_MODE
    if (!strncmp(s, "cont ", 5)) {
        bool on = false;
        if (!cmdBit(cmdSkipSpace(s + 5), &on)) {
            Serial.println("cont needs 0|1");
            return;
        }
        if (on && !g_capRunning) {
            if (!contStart()) {
                Serial.printf("cont failed det=%d q=%p hist=%p\n", (int)g_det, g_q, g_hist_b);
                return;
            }
        } else if (!on && g_capRunning) {
            g_capStopReq = true;
        }
        Serial.printf("dbg cmd cont=%d keep=%lu\n", (int)on, (unsigned long)g_keep);
        return;
    }
    if (!strncmp(s, "keep ", 5)) {
        long k = 0;
        if (g_capRunning || !cmdLong(cmdSkipSpace(s + 5), &k) || (k != 1 && k != 2 && k != 4)) {
            Serial.println("keep needs 1|2|4 while cont is 0");
            return;
        }
        g_keep = (uint32_t)k;
        Serial.printf("dbg cmd keep=%lu\n", (unsigned long)g_keep);
        return;
    }
    if (g_capRunning && (!strncmp(s, "ffttest", 7) || !strncmp(s, "coh", 3) || !strncmp(s, "cap ", 4) || !strncmp(s, "par ", 4) ||
                         !strncmp(s, "det ", 4))) {
        Serial.println("send cont 0 first");
        return;
    }
#endif
    if (!strncmp(s, "ffttest", 7) && (s[7] == 0 || s[7] == ' ')) {
        if (g_fftBusy) {
            Serial.println("ffttest busy");
            return;
        }
        long n = s[7] ? 0 : 2000;
        if (s[7]) {
            const char* arg = cmdSkipSpace(s + 8);
            if (*arg && !cmdLong(arg, &n)) {
                Serial.println("ffttest needs an integer");
                return;
            }
        }
        if (n < 200) n = 200;
        if (n > 200000) n = 200000;
        g_fftTestN = (uint32_t)n;
        g_fftBusy = true;
        Serial.printf("ffttest start n=%lu\n", (unsigned long)g_fftTestN);
        if (xTaskCreatePinnedToCore(fftCoord, "fftc", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
            g_fftBusy = false;
            Serial.println("ffttest create failed");
        }
        return;
    }
    if (!strcmp(s, "fftst")) {
        fftPrintShadow();
        return;
    }
    if (!strncmp(s, "det", 3) && (s[3] == 0 || s[3] == ' ')) {
        if (s[3] == ' ') {
            if (!cmdBit(cmdSkipSpace(s + 4), &g_det)) {
                Serial.println("det needs 0|1");
                return;
            }
            detReset();
            enterBoot();
        }
        Serial.printf("dbg cmd det=%d k=%.2f ms=%.0f trig=%lu peak=%.2f\n", (int)g_det, g_detK, g_detMs, (unsigned long)g_detTrig,
                      g_detPeak);
        g_detPeak = 0;
        return;
    }
    if (!strncmp(s, "detk ", 5)) {
        float v;
        if (!cmdFloat(cmdSkipSpace(s + 5), &v) || v <= 0.0f) {
            Serial.println("detk needs a finite positive value");
            return;
        }
        g_detK = v;
        Serial.printf("dbg cmd detk=%.2f\n", g_detK);
        return;
    }
    if (!strncmp(s, "detms ", 6)) {
        float v;
        if (!cmdFloat(cmdSkipSpace(s + 6), &v) || v <= 0.0f) {
            Serial.println("detms needs a finite positive value");
            return;
        }
        g_detMs = v;
        Serial.printf("dbg cmd detms=%.0f\n", g_detMs);
        return;
    }
    if (!strncmp(s, "par ", 4)) {
        if (!cmdBit(cmdSkipSpace(s + 4), &g_par)) {
            Serial.println("par needs 0|1");
            return;
        }
        g_parHelp = 0;
        g_parSelf = 0;
        zeroStats();
        Serial.printf("dbg cmd par=%d\n", g_par);
        return;
    }
    if (!strncmp(s, "asm ", 4)) {
        long mode;
        if (!cmdLong(cmdSkipSpace(s + 4), &mode) || mode < 0 || mode > 3) {
            Serial.println("asm needs 0..3");
            return;
        }
        g_fftMode = (int)mode;
        for (int c = 0; c < 2; c++) {
            g_fftCmp[c] = 0;
            g_fftDiff[c] = 0;
            g_fftRel[c] = 0.0f;
        }
        zeroStats();
        Serial.printf("dbg cmd asm=%d\n", g_fftMode);
        return;
    }
    if (!strncmp(s, "soft ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &g_soft)) {
            Serial.println("soft needs 0|1");
            return;
        }
        Serial.printf("dbg cmd soft=%d\n", (int)g_soft);
        return;
    }
    if (!strncmp(s, "dc ", 3)) {
        long mode;
        if (!cmdLong(cmdSkipSpace(s + 3), &mode) || mode < 0 || mode > 2) {
            Serial.println("dc needs 0..2");
            return;
        }
        g_dcMode = (int)mode;
        Serial.printf("dbg cmd dc=%d\n", g_dcMode);
        return;
    }
    if (!strncmp(s, "cmp ", 4)) {
        if (!cmdBit(cmdSkipSpace(s + 4), &g_cmp)) {
            Serial.println("cmp needs 0|1");
            return;
        }
        g_cmpBoth = g_cmpOld = g_cmpDc = g_cmpNone = 0;
        Serial.printf("dbg cmd cmp=%d\n", (int)g_cmp);
        return;
    }
    if (!strncmp(s, "exp ", 4)) {
        strncpy(g_expText, s + 4, sizeof(g_expText) - 1);
        g_expText[sizeof(g_expText) - 1] = 0;
        g_expSet = true;
        Serial.printf("dbg cmd exp=\"%s\"\n", g_expText);
    } else if (!strncmp(s, "g ", 2)) {
        long gain;
        if (!cmdLong(cmdSkipSpace(s + 2), &gain) || gain < 0 || gain > 255) {
            Serial.println("g needs 0..255");
            return;
        }
        g_manualGain = (int)gain;
        g_agcOn = false;
        applyGain();
        enterBoot();
        Serial.printf("dbg cmd gain=%d reg=0x%08lx agc off recalibrating\n", g_manualGain, (unsigned long)regRead(kRxGain));
    } else if (!strncmp(s, "agc", 3) && (s[3] == 0 || s[3] == ' ')) {
        const char* a = s + (s[3] ? 4 : 3);
        long x = 0;
        long y = 0;
        float lo = 0;
        float hi = 0;
        if (!strncmp(a, "win ", 4)) {
            if (cmdFloatPair(cmdSkipSpace(a + 4), &lo, &hi) && lo > 0.0f && hi > 1.5f * lo) {
                g_agcLo = lo;
                g_agcHi = hi;
            } else {
                Serial.println("agc win needs finite lo hi with hi > 1.5*lo");
            }
        } else {
            const char* p = cmdSkipSpace(a);
            int n = 0;
            if (*p) {
                const char* end = nullptr;
                if (cmdLong(p, &x, &end)) {
                    p = cmdSkipSpace(end);
                    if (!*p) n = 1;
                    else {
                        const char* end2 = nullptr;
                        if (cmdLong(p, &y, &end2) && !*cmdSkipSpace(end2)) n = 2;
                    }
                }
            }
            if (n == 1 && (x == 0 || x == 1)) {
                g_agcOn = x != 0;
                if (g_agcOn) {
                    agcReset();
                    enterBoot();
                }
            } else if (n == 2 && x >= 0 && x <= 255 && y >= 0 && y <= 255 && x < y) {
                g_agcGMin = (int)x;
                g_agcGMax = (int)y;
                agcReset();
            } else if (*a) {
                Serial.println("agc needs 0|1, gmin gmax, or win lo hi");
            }
        }
        Serial.printf("agc on=%d gain=%d range=%d..%d ceil=%d win=%.0f..%.0f\n", (int)g_agcOn, g_manualGain, g_agcGMin, g_agcGMax,
                      g_agcCeil, (double)g_agcLo, (double)g_agcHi);
    } else if (!strncmp(s, "est", 3) && (s[3] == 0 || s[3] == ' ')) {
        if (s[3] == ' ') {
            if (!cmdBit(cmdSkipSpace(s + 4), &g_estFft)) {
                Serial.println("est needs 0|1");
                return;
            }
        }
        Serial.printf("est fft=%d fftN=%lu groups=%lu chirp_rate_hz_per_s=%.3g last_sign=%d\n", (int)g_estFft, (unsigned long)kFftN,
                      (unsigned long)kGroups, (double)kChirpRate, g_fftSign);
    } else if (!strncmp(s, "coh", 3) && (s[3] == 0 || s[3] == ' ')) {
        const char* arg = cmdSkipSpace(s + 3);
        long n = 64;
        if (*arg && !cmdLong(arg, &n)) {
            Serial.println("coh needs an integer");
            return;
        }
        if (n < 8) n = 64;
        if (n > (int)kCohMax) n = (int)kCohMax;
        g_cohTarget = (uint32_t)n;
        g_cohK = 0;
        g_cohOn = true;
        Serial.printf("coh capturing %d bursts, needs steady tone\n", (int)n);
    } else if (!strncmp(s, "say ", 4)) {
        char up[96];
        size_t k = 0;
        for (const char* c = s + 4; *c && k < sizeof(up) - 1; c++) up[k++] = (char)toupper((unsigned char)*c);
        up[k] = 0;
        for (int i = 1; i <= 5; i++) Serial.printf("\a!!! ACTION NEEDED (%d/5): %s !!!\n", i, up);
    } else if (!strncmp(s, "snap ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &lb::snapSyms)) {
            Serial.println("snap needs 0|1");
            return;
        }
        Serial.printf("dbg cmd snap=%d\n", (int)lb::snapSyms);
    } else if (!strncmp(s, "fast ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &lb::fastSearch)) {
            Serial.println("fast needs 0|1");
            return;
        }
        Serial.printf("dbg cmd fast=%d\n", (int)lb::fastSearch);
    } else if (!strncmp(s, "bm ", 3)) {
        if (!cmdBit(cmdSkipSpace(s + 3), &lb::burstModel)) {
            Serial.println("bm needs 0|1");
            return;
        }
        Serial.printf("dbg cmd bm=%d\n", (int)lb::burstModel);
    } else if (!strncmp(s, "cap ", 4)) {
        const char* p = cmdSkipSpace(s + 4);
        const char* end = nullptr;
        long n = 0;
        unsigned long long rb = kRateBits;
        bool valid = cmdLong(p, &n, &end);
        if (valid) {
            p = cmdSkipSpace(end);
            if (*p) {
                char* e = nullptr;
                errno = 0;
                rb = strtoull(p, &e, 16);
                valid = e != p && errno != ERANGE && !*cmdSkipSpace(e) && rb != 0 &&
                        rb <= 0xffffffffULL && (rb & ~0x00030000ULL) == 0;
            }
        }
        if (!valid || n < 64 || n > 8192) {
            Serial.println("cap needs n=64..8192 [ratebits_hex]");
            return;
        }
        g_capReqRb = (uint32_t)rb;
        g_capReqN = (uint32_t)n;
    } else if (!strncmp(s, "wrap ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &lb::wrapErase)) {
            Serial.println("wrap needs 0|1");
            return;
        }
        Serial.printf("dbg cmd wrap_erase=%d\n", (int)lb::wrapErase);
    } else if (!strncmp(s, "dn ", 3)) {
        if (!cmdBit(cmdSkipSpace(s + 3), &g_dnLimit)) {
            Serial.println("dn needs 0|1");
            return;
        }
        Serial.printf("dbg cmd dn_limit=%d\n", (int)g_dnLimit);
    } else if (!strncmp(s, "auto ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &lb::autoEra)) {
            Serial.println("auto needs 0|1");
            return;
        }
        Serial.printf("dbg cmd auto=%d\n", (int)lb::autoEra);
    } else if (!strncmp(s, "era ", 4)) {
        float v;
        if (!cmdFloat(cmdSkipSpace(s + 4), &v) || v <= 0.0f) {
            Serial.println("era needs a finite positive value");
            return;
        }
        lb::eraRatio = v;
        Serial.printf("dbg cmd era=%.2f\n", (double)lb::eraRatio);
    } else if (!strncmp(s, "gate ", 5)) {
        if (!cmdBit(cmdSkipSpace(s + 5), &lb::gateAttempts)) {
            Serial.println("gate needs 0|1");
            return;
        }
        Serial.printf("dbg cmd gate=%d\n", (int)lb::gateAttempts);
    } else if (!strncmp(s, "q ", 2)) {
        if (!cmdBit(cmdSkipSpace(s + 2), &g_terse)) {
            Serial.println("q needs 0|1");
            return;
        }
        Serial.printf("dbg cmd terse=%d\n", (int)g_terse);
    } else if (!strncmp(s, "trk ", 4)) {
        float v;
        if (!cmdFloat(cmdSkipSpace(s + 4), &v)) {
            Serial.println("trk needs a finite value");
            return;
        }
        lb::trackGain = v;
        if (lb::trackGain < 0.0f) lb::trackGain = 0.0f;
        if (lb::trackGain > 0.5f) lb::trackGain = 0.5f;
        Serial.printf("dbg cmd track_gain=%.3f\n", (double)lb::trackGain);
    } else if (!strcmp(s, "expoff")) {
        g_expSet = false;
        Serial.println("dbg cmd expoff");
    } else if (!strcmp(s, "x")) {
        g_dumpRawNext = true;
        Serial.println("dbg cmd dump raw next frame");
    } else if (!strcmp(s, "X")) {
        g_dumpRawAll = !g_dumpRawAll;
        Serial.printf("dbg cmd dump_raw_all=%d\n", (int)g_dumpRawAll);
    } else if (!strcmp(s, "d")) {
        g_dumpNext = true;
        Serial.println("dbg cmd dump next frame");
    } else if (!strcmp(s, "D")) {
        g_dumpAll = !g_dumpAll;
        Serial.printf("dbg cmd dump_all=%d\n", (int)g_dumpAll);
    } else if (!strcmp(s, "v")) {
        g_symTable = !g_symTable;
        Serial.printf("dbg cmd sym_table=%d\n", (int)g_symTable);
    } else if (!strcmp(s, "z")) {
        zeroStats();
    } else if (!strcmp(s, "st")) {
        printStatus(true);
    } else if (!strcmp(s, "i")) {
        printInfo();
    } else {
        Serial.printf("dbg cmd unknown \"%s\" (x, X, par 0|1, asm 0..3, ffttest [n], fftst, cap n [ratebits_hex], est 0|1, auto 0|1, wrap 0|1, dn 0|1, coh [n], exp text, expoff, d, D, v, z, st, i, g n, agc, trk x, snap x, gate x, fast x, q x, say text)\n", s);
    }
}

void pollSerial() {
    if (g_cmdReady) {
        handleCmd(g_cmdRun);
        g_cmdReady = false;
    }
}

