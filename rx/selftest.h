#pragma once
typedef void (*FftFn)(const float*, const float*, float*, float*);
volatile FftFn g_fnAsm = fft32Asm;
volatile FftFn g_fnCpp = fft32Cpp;

inline uint32_t fftRand(uint32_t* s) {
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

void fftInput(FftBuf* b, uint32_t c, uint32_t* seed) {
    for (int m = 0; m < 32; m++) b->inR[m] = b->inI[m] = 0.0f;
    if (c < 32) {
        b->inR[c] = 1.0f;
    } else if (c < 64) {
        b->inI[c - 32] = 1.0f;
    } else if (c < 96) {
        for (int m = 0; m < 32; m++) {
            float a = 2.0f * (float)M_PI * (float)(((c - 64) * m) & 31) / 32.0f;
            b->inR[m] = 127.0f * cosf(a);
            b->inI[m] = 127.0f * sinf(a);
        }
    } else if (c == 96) {
    } else {
        static const float kAmp[] = {1.0f, 127.0f, 1e-20f, 1e20f, 0.001f, 4000.0f};
        float amp = kAmp[c % 6];
        bool rail = c % 11 == 0;
        for (int m = 0; m < 32; m++) {
            int32_t x = (int32_t)fftRand(seed);
            int32_t y = (int32_t)fftRand(seed);
            b->inR[m] = rail ? (x < 0 ? -127.0f : 127.0f) : amp * ((float)x * (1.0f / 2147483648.0f));
            b->inI[m] = rail ? (y < 0 ? -127.0f : 127.0f) : amp * ((float)y * (1.0f / 2147483648.0f));
        }
    }
}

void fftRef(const FftBuf* b, const double* cs, const double* sn, float* outR, float* outI) {
    for (int k = 0; k < 32; k++) {
        double sr = 0, si = 0;
        for (int m = 0; m < 32; m++) {
            int t = (k * m) & 31;
            double xr = b->inR[m], xi = b->inI[m];
            sr += xr * cs[t] - xi * sn[t];
            si += xr * sn[t] + xi * cs[t];
        }
        outR[k] = (float)sr;
        outI[k] = (float)si;
    }
}

uint32_t fftCycles(FftFn fn, FftBuf* b, float* outR, float* outI) {
    uint32_t best = 0xffffffffu;
    for (int i = 0; i < 64; i++) {
        portDISABLE_INTERRUPTS();
        uint32_t a = esp_cpu_get_cycle_count();
        fn(b->inR, b->inI, outR, outI);
        uint32_t c = esp_cpu_get_cycle_count() - a;
        portENABLE_INTERRUPTS();
        if (c < best) best = c;
    }
    return best;
}

void fftRun(int slot) {
    FftJob* j = &g_fftJob[slot];
    FftBuf* b = &g_fftBuf[slot];
    double cs[32], sn[32];
    for (int t = 0; t < 32; t++) {
        cs[t] = cos(-2.0 * M_PI * t / 32.0);
        sn[t] = sin(-2.0 * M_PI * t / 32.0);
    }
    uint32_t* guards[7] = {b->g0, b->g1, b->g2, b->g3, b->g4, b->g5, b->g6};
    for (int i = 0; i < 7; i++)
        for (int k = 0; k < 4; k++) guards[i][k] = kGuard;
    uint32_t seed = j->seed;
    float keepR[32], keepI[32], refR[32], refI[32];
    for (uint32_t c = 0; c < j->n; c++) {
        fftInput(b, c, &seed);
        memcpy(keepR, b->inR, sizeof(keepR));
        memcpy(keepI, b->inI, sizeof(keepI));
        for (int m = 0; m < 32; m++) b->aR[m] = b->aI[m] = b->cR[m] = b->cI[m] = NAN;
        g_fnAsm(b->inR, b->inI, b->aR, b->aI);
        g_fnCpp(b->inR, b->inI, b->cR, b->cI);
        float rel = fftRel(b->aR, b->aI, b->cR, b->cI);
        if (!(rel <= j->relAc)) j->relAc = rel;
        if (!(rel <= 1e-5f)) j->mism++;
        if (c < 160) {
            fftRef(b, cs, sn, refR, refI);
            float ra = fftRel(b->aR, b->aI, refR, refI);
            float rc = fftRel(b->cR, b->cI, refR, refI);
            if (c != 96) {
                if (!(ra <= j->relAref)) j->relAref = ra;
                if (!(rc <= j->relCref)) j->relCref = rc;
                j->refN++;
            }
        }
        if (memcmp(keepR, b->inR, sizeof(keepR)) || memcmp(keepI, b->inI, sizeof(keepI))) j->inMod++;
        for (int i = 0; i < 7; i++)
            for (int k = 0; k < 4; k++)
                if (guards[i][k] != kGuard) {
                    j->guard++;
                    guards[i][k] = kGuard;
                }
        j->cases++;
        if (c % 32 == 31) vTaskDelay(1);
    }
    fftInput(b, 103, &seed);
    j->cycAsm = fftCycles(g_fnAsm, b, b->aR, b->aI);
    j->cycCpp = fftCycles(g_fnCpp, b, b->cR, b->cI);
}

void fftWorker(void* arg) {
    int slot = (int)(intptr_t)arg;
    fftRun(slot);
    g_fftJob[slot].done = true;
    vTaskDelete(nullptr);
}

bool fftStart(int core, uint32_t seed) {
    FftJob* j = &g_fftJob[core];
    memset(j, 0, sizeof(*j));
    j->n = g_fftTestN;
    j->seed = seed;
    if (xTaskCreatePinnedToCore(fftWorker, "fftw", 6144, (void*)(intptr_t)core, 1, nullptr, core) == pdPASS) return true;
    j->done = true;
    Serial.printf("ffttest worker create failed core=%d\n", core);
    return false;
}

void fftReport(const char* phase, int core) {
    FftJob* j = &g_fftJob[core];
    Serial.printf("ffttest %s core=%d cases=%lu mism=%lu guard=%lu in_mod=%lu asm_cpp=%.3g asm_dft=%.3g cpp_dft=%.3g ref_n=%lu cyc_asm=%lu cyc_cpp=%lu\n",
                  phase, core, (unsigned long)j->cases, (unsigned long)j->mism, (unsigned long)j->guard, (unsigned long)j->inMod,
                  (double)j->relAc, (double)j->relAref, (double)j->relCref, (unsigned long)j->refN, (unsigned long)j->cycAsm,
                  (unsigned long)j->cycCpp);
}

void fftCoord(void*) {
    for (int core = 0; core < 2; core++) {
        if (fftStart(core, 0x1234567u + core)) {
            while (!g_fftJob[core].done) vTaskDelay(pdMS_TO_TICKS(10));
            fftReport("solo", core);
        }
    }
    bool a = fftStart(0, 0x89abcdefu);
    bool b = fftStart(1, 0x2468ace1u);
    while (!g_fftJob[0].done || !g_fftJob[1].done) vTaskDelay(pdMS_TO_TICKS(10));
    if (a) fftReport("both", 0);
    if (b) fftReport("both", 1);
    Serial.println("ffttest done");
    g_fftBusy = false;
    vTaskDelete(nullptr);
}

void fftPrintShadow() {
    Serial.printf("fftst mode=%d c0 n=%lu diff=%lu max=%.3g c1 n=%lu diff=%lu max=%.3g ok=%lu bad=%lu\n", g_fftMode,
                  (unsigned long)g_fftCmp[0], (unsigned long)g_fftDiff[0], (double)g_fftRel[0], (unsigned long)g_fftCmp[1],
                  (unsigned long)g_fftDiff[1], (double)g_fftRel[1], (unsigned long)g_framesOk, (unsigned long)g_framesBad);
}

