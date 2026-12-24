#pragma once
__attribute__((optimize("O3"))) void IRAM_ATTR fineUp(const Job& jb, float w0, int sym, float fc, uint32_t first, float* out) {
    const float slope = (float)kBwHz / kDcT / kDecRate;
    const float reach = kFineDt * (float)kFineT;
    int32_t par[kGroups + 1], pai[kGroups + 1], pbr[kGroups + 1], pbi[kGroups + 1];
    const IqRec* iq = jobIq(jb);
    for (uint32_t i = first; i < jb.iqN; i++) {
        float tb = jb.b[i].t;
        if (w0 + reach - tb + kDcT < -kDcHalf) break;
        const IqRec& q = iq[i];
        float u = (-kDcHalf - (w0 - tb)) * (1.0f / kDcT);
        float f0 = ((float)kBwHz * (u + (float)sym * (1.0f / (float)(1 << kSF)) - 0.5f) + fc) * (1.0f / kDecRate);
        uint32_t inc = phaseStep(f0 + 0.5f * slope);
        uint32_t dinc = phaseStep(slope);
        uint32_t ph = 0;
        int32_t ar = 0, ai = 0, br = 0, bi = 0;
        for (int m = 0; m < (int)kGroups; m++) {
            par[m] = ar;
            pai[m] = ai;
            pbr[m] = br;
            pbi[m] = bi;
            int32_t r, im;
            mixOne(q.v, m, ph, &r, &im);
            int32_t n = -(m & 1);
            ar += r;
            ai += im;
            br += (r ^ n) - n;
            bi += (im ^ n) - n;
            ph += inc;
            inc += dinc;
        }
        par[kGroups] = ar;
        pai[kGroups] = ai;
        pbr[kGroups] = br;
        pbi[kGroups] = bi;
        for (int it = -kFineT; it <= kFineT; it++) {
            float w = w0 + kFineDt * (float)it;
            if (w - tb > kDcHalf || w - tb + kDcT < -kDcHalf) continue;
            DcSeg g;
            if (!dcSeg(tb, w, &g)) continue;
            float mwr = kDcHalf + g.d + kDcT - (float)(2 * sym);
            int mw = ceilFast(mwr);
            if (mw > g.hi) mw = g.hi;
            if (mw < g.lo) mw = g.lo;
            out[it + kFineT] += splitEnergy(par[mw] - par[g.lo], pai[mw] - pai[g.lo], pbr[g.hi] - pbr[mw], pbi[g.hi] - pbi[mw], mw < g.hi, mwr, q.scale);
        }
    }
}

typedef void (*ParFn)(void*, int);
ParFn g_parFn = nullptr;
void* g_parArg = nullptr;
std::atomic<int> g_parState{0};
volatile int g_par = 1;
uint32_t g_parHelp = 0;
uint32_t g_parSelf = 0;

void parPoll() {
    int want = 1;
    if (!g_parState.compare_exchange_strong(want, 2)) return;
    g_parFn(g_parArg, 1);
    g_parState.store(0);
}

void parRun(ParFn fn, void* arg) {
    if (!g_par) {
        fn(arg, 0);
        fn(arg, 1);
        return;
    }
    g_parFn = fn;
    g_parArg = arg;
    g_parState.store(1);
    fn(arg, 0);
    int want = 1;
    if (g_parState.compare_exchange_strong(want, 2)) {
        fn(arg, 1);
        g_parState.store(0);
        g_parSelf++;
        return;
    }
    while (g_parState.load() != 0) {
    }
    g_parHelp++;
}

struct CoarseArg {
    const Job* jb;
    float tau;
    float fc;
    float (*e)[4];
};

void coarseHalf(void* p, int half) {
    const CoarseArg& a = *(const CoarseArg*)p;
    const Job& jb = *a.jb;
    uint32_t first = 0;
    const int last = kCoarseHi - kCoarseLo;
    for (int n = half; n < kWinN; n += 2) {
        float w0 = (a.tau + (float)(n + kCoarseLo)) * kDcT;
        first = firstBurst(jb, w0, first);
        a.e[n][0] = n < last + (int)kPreamble ? corrWin(jb, w0, 0, false, a.fc, first) : 0.0f;
        a.e[n][1] = n >= (int)kPreamble && n <= last + (int)kPreamble ? corrWin(jb, w0, kSync0, false, a.fc, first) : 0.0f;
        a.e[n][2] = n >= (int)kPreamble + 1 && n <= last + (int)kPreamble + 1 ? corrWin(jb, w0, kSync1, false, a.fc, first) : 0.0f;
        a.e[n][3] = n >= (int)kPreamble + 2 ? corrWin(jb, w0, 0, true, a.fc, first) : 0.0f;
    }
}

void coarseSearch(const Job& jb, float tau, float fc, float* bestTs, float* best) {
    static float e[kWinN][4];
    CoarseArg arg = {&jb, tau, fc, e};
    parRun(coarseHalf, &arg);
    for (int k = 0; k <= kCoarseHi - kCoarseLo; k++) {
        float sc = 0;
        for (int j = 0; j < (int)kPreamble; j++) sc += e[k + j][0];
        sc += e[k + kPreamble][1] + e[k + kPreamble + 1][2] + e[k + kPreamble + 2][3] + e[k + kPreamble + 3][3];
        if (sc > *best) {
            *best = sc;
            *bestTs = (tau + (float)(k + kCoarseLo)) * kDcT;
        }
    }
}

struct FineArg {
    const Job* jb;
    float ts0;
    float fc0;
    float (*sc)[2 * kFineT + 1];
};

void fineHalf(void* p, int half) {
    const FineArg& a = *(const FineArg*)p;
    const Job& jb = *a.jb;
    const float shift = (float)kBwHz / kDcT;
    uint32_t first = 0;
    for (int j = 0; j < kPreWin; j++) {
        float w0 = a.ts0 + (float)j * kDcT;
        first = firstBurst(jb, w0 - kFineDt * (float)kFineT, first);
        int fIt[2 * kFineT + 1];
        if (j >= (int)kPreamble + 2)
            for (int it = -kFineT; it <= kFineT; it++) fIt[it + kFineT] = firstBurst(jb, w0 + kFineDt * (float)it, first);
        for (int ie = -kFineF + half; ie <= kFineF; ie += 2) {
            float base = a.fc0 + kFineDf * (float)ie;
            if (j < (int)kPreamble + 2) {
                fineUp(jb, w0, preSym(j), base, first, a.sc[ie + kFineF]);
                continue;
            }
            for (int it = -kFineT; it <= kFineT; it++) {
                float dt = kFineDt * (float)it;
                a.sc[ie + kFineF][it + kFineT] += corrWin(jb, w0 + dt, 0, true, base + dt * shift, fIt[it + kFineT]);
            }
        }
    }
}

void fineSearch(const Job& jb, float ts0, float fc0, float* bestTs, float* bestFc, float* best) {
    float sc[2 * kFineF + 1][2 * kFineT + 1] = {};
    const float shift = (float)kBwHz / kDcT;
    FineArg arg = {&jb, ts0, fc0, sc};
    parRun(fineHalf, &arg);
    for (int it = -kFineT; it <= kFineT; it++) {
        for (int ie = -kFineF; ie <= kFineF; ie++) {
            float v = sc[ie + kFineF][it + kFineT];
            if (v > *best) {
                *best = v;
                *bestTs = ts0 + kFineDt * (float)it;
                *bestFc = fc0 + kFineDf * (float)ie + kFineDt * (float)it * shift;
            }
        }
    }
}

constexpr uint32_t kDetBatch = 16;

struct DetArg {
    const Job* jb;
    uint32_t first;
    uint32_t n;
    bool down;
    float (*F)[kDetBins];
};

void detHalf(void* p, int half) {
    const DetArg& a = *(const DetArg*)p;
    const IqRec* iq = jobIq(*a.jb);
    for (uint32_t j = (uint32_t)half; j < a.n; j += 2) {
        uint32_t i = a.first + j;
        detSpectrum(iq[i], gridPhase((double)a.jb->b[i].t), a.down, a.F[j]);
    }
}

bool corrSync(const Job& jb, lb::Result* r) {
    memset(r, 0, sizeof(*r));
    const uint32_t sm = jb.stride ? jb.stride : 1;
    if (jb.iqN < 2 * kDetWin * sm) return false;
    uint32_t pt = pfNow();
    static float spec[kDetBatch][kDetBins];
    float S[kDetBins] = {};
    for (uint32_t base = 0; base < kDetWin * sm; base += kDetBatch) {
        uint32_t left = kDetWin * sm - base;
        DetArg arg = {&jb, base, left < kDetBatch ? left : kDetBatch, false, spec};
        parRun(detHalf, &arg);
        for (uint32_t n = 0; n < arg.n; n++)
            for (int k = 0; k < kDetBins; k++) S[k] += spec[n][k];
    }
    float fu = detFreq(S, nullptr);
    const uint32_t kRun = 5 * sm;
    float ring[20][kDetBins] = {};
    float fd = 0;
    float top = 0;
    uint32_t end = jb.iqN < 90 * sm ? jb.iqN : 90 * sm;
    for (uint32_t i = 8 * sm; i < end; i++) {
        uint32_t n = (i - 8 * sm) % kDetBatch;
        if (n == 0) {
            DetArg arg = {&jb, i, end - i < kDetBatch ? end - i : kDetBatch, true, spec};
            parRun(detHalf, &arg);
        }
        memcpy(ring[i % kRun], spec[n], sizeof(spec[n]));
        for (int k = 0; k < kDetBins; k++) {
            S[k] = 0;
            for (uint32_t j = 0; j < kRun; j++) S[k] += ring[j][k];
        }
        float quality = 0;
        float f = detFreq(S, &quality);
        if (i >= 8 * sm + kRun && quality > top) {
            top = quality;
            fd = f;
        }
    }
    float sum = fu + fd;
    sum -= 500000.0f * floorf(sum / 500000.0f + 0.5f);
    float fc = 0.5f * sum;
    float alt = fc + (fc < g_fcPrior ? 250000.0f : -250000.0f);
    if (fabsf(alt - g_fcPrior) < fabsf(fc - g_fcPrior)) fc = alt;
    float tau = (fd - fc) / (float)kBwHz;
    tau -= floorf(tau);
    float bestTs = 0;
    top = -1.0f;
    pfAdd(kPfDet, &pt);
    coarseSearch(jb, tau, fc, &bestTs, &top);
    pfAdd(kPfCoarse, &pt);
    fineSearch(jb, bestTs, fc, &bestTs, &fc, &top);
    pfAdd(kPfFine, &pt);
    r->tsUs = bestTs;
    r->fcHz = fc;
    r->tdatUs = bestTs + ((float)kPreamble + 4.25f) * kDcT;
    r->fcM = 100;
    r->snapSx = 1.0f;
    return true;
}

void pfPrint() {
    float k = 1.0f / ((float)g_cpuMHz * 1000.0f);
    Serial.printf("prof det=%.2f coarse=%.2f fine=%.2f pre=%.2f mix=%.2f fft=%.2f cand=%.2f llr=%.2f soft=%.2f hard=%.2f pass=%lu sym=%lu burst=%lu stage=%lu help=%lu self=%lu\n",
                  g_pf[kPfDet] * k, g_pf[kPfCoarse] * k, g_pf[kPfFine] * k, g_pf[kPfPre] * k, g_pf[kPfMix] * k, g_pf[kPfFft] * k,
                  g_pf[kPfCand] * k, g_pf[kPfLlr] * k, g_pf[kPfSoft] * k, g_pf[kPfHard] * k,
                  (unsigned long)g_pfPass, (unsigned long)g_pfSym, (unsigned long)g_pfBurst, (unsigned long)g_stageN, (unsigned long)g_parHelp, (unsigned long)g_parSelf);
}

void dumpRawFrame(const Job& jb) {
    float gdb = (float)jb.gain * 10.0f * log10f(kAgcStepRatio);
    float rssi = jb.ps > 0.0f ? 10.0f * log10f(jb.ps) - gdb + kRssiOffsetDb : -999.0f;
    float snr = jb.pn > 0.0f && jb.ps - jb.pn > 0.0f ? 10.0f * log10f((jb.ps - jb.pn) / jb.pn) : -99.0f;
    const IqRec* iq = jobIq(jb);
    Serial.printf("RAW_BEGIN id=%lu n=%lu iqN=%lu ok=%d header=%d pass=%lu rssi=%.9g snr=%.9g gain=%d fc=%.9g stage=%lu ts=%.9g\n",
                  (unsigned long)jb.frameId, (unsigned long)jb.n, (unsigned long)jb.iqN, (int)g_res->ok,
                  (int)g_res->headerOk, (unsigned long)g_pfPass, (double)rssi, (double)snr, jb.gain,
                  (double)g_res->fcHz, (unsigned long)g_stageN, (double)g_res->tsUs);
    for (uint32_t i = 0; i < jb.n; i++)
        Serial.printf("B,%lu,%.9g,%.9g,%.9g\n", (unsigned long)i, (double)jb.b[i].t, (double)jb.b[i].f, (double)jb.b[i].p);
    for (uint32_t i = 0; i < jb.iqN; i++) {
        Serial.printf("Q,%lu,%.9g,", (unsigned long)i, (double)iq[i].scale);
        for (uint32_t j = 0; j < 2 * kGroups; j++) Serial.printf("%02x", (unsigned)(uint8_t)iq[i].v[j]);
        Serial.println();
    }
    Serial.println("RAW_END");
}

bool runDecoders(const Job& jb, float* syncMs, float* dcMs) {
    int n = (int)jb.n;
    bool oldOk = false;
    *syncMs = 0;
    *dcMs = 0;
    g_stageN = 0;
    g_stageCopyMs = 0;
    if (g_stageB && (uint32_t)n == jb.iqN && jb.iqN >= 16 && jb.iqN <= g_stageCap && (!g_det || jb.iqN >= 2 * kDetWin)) {
        uint32_t c0 = micros();
        memcpy(g_stageB, jb.b, jb.iqN * sizeof(lb::Burst));
        memcpy(g_stageIQ, g_iq[jb.iqBank], jb.iqN * sizeof(IqRec));
        g_stageCopyMs = (float)(micros() - c0) / 1000.0f;
        g_stageN = jb.iqN;
    }
    Job sj = jb;
    if (g_stageN) sj.b = g_stageB;
    if (g_det) {
        uint32_t a = micros();
        bool sy = corrSync(sj, g_res);
        uint32_t b = micros();
        bool got = sy && dcDecode(sj, g_res);
        *syncMs = (float)(b - a) / 1000.0f;
        *dcMs = (float)(micros() - b) / 1000.0f;
        if (got) g_fcPrior += 0.2f * (g_res->fcHz - g_fcPrior);
        return got;
    }
    if (g_cmp || g_dcMode == 0) {
        lb::syncOnly = false;
        oldOk = lb::decodeFrame(sj.b, n, sj.thr, g_prm, g_res, g_scratch);
        if (!g_cmp) return oldOk;
    }
    bool oldHdr = g_cmp && g_res->headerOk;
    uint32_t t0 = micros();
    lb::syncOnly = true;
    lb::decodeFrame(sj.b, n, sj.thr, g_prm, g_res, g_scratch);
    lb::syncOnly = false;
    uint32_t t1 = micros();
    bool ok = dcDecode(sj, g_res);
    *syncMs = (float)(t1 - t0) / 1000.0f;
    *dcMs = (float)(micros() - t1) / 1000.0f;
    if (g_cmp) {
        if (n >= 300 && (oldHdr || g_res->headerOk)) {
            if (oldOk && ok) g_cmpBoth++;
            else if (oldOk) g_cmpOld++;
            else if (ok) g_cmpDc++;
            else g_cmpNone++;
            Serial.printf("cmp old=%d dc=%d sum both=%lu old_only=%lu dc_only=%lu none=%lu\n", (int)oldOk, (int)ok,
                          (unsigned long)g_cmpBoth, (unsigned long)g_cmpOld, (unsigned long)g_cmpDc, (unsigned long)g_cmpNone);
        }
    } else if (!ok && g_dcMode == 2) {
        ok = lb::decodeFrame(sj.b, n, sj.thr, g_prm, g_res, g_scratch);
    }
    return ok;
}

#ifdef CONT_MODE
void capPrint();
#endif
void pollSerial();

void decodeJob(const Job& jb) {
    uint32_t n = jb.n;
    float thr = jb.thr;
    if (!g_terse) {
        Serial.printf("dbg FRAME %lu up_ms=%lu why=%s n=%lu rec=%lu quiet=%lu thr=%.3g pp=%.3g fc_park=%.0f heap=%lu\n",
                      (unsigned long)jb.frameId, (unsigned long)millis(), jb.why, (unsigned long)n, (unsigned long)jb.rec,
                      (unsigned long)jb.quiet, thr, jb.pp, jb.fc, (unsigned long)ESP.getFreeHeap());
        printBurstStats(jb.b, n, thr);
    }
    uint32_t t0 = micros();
#ifdef CONT_MODE
    int64_t decStartUs = esp_timer_get_time();
#endif
    float syncMs = 0;
    float dcMs = 0;
    memset(g_pf, 0, sizeof(g_pf));
    g_pfPass = g_pfSym = g_pfBurst = 0;
    bool ok = runDecoders(jb, &syncMs, &dcMs);
    uint32_t dt = micros() - t0;
    if (g_det) pfPrint();
    if (g_res->headerOk) g_hdrOk++;
    if (g_res->headerOk && g_res->fcHz != 0.0f) g_fc = g_fc == 0.0f ? g_res->fcHz : 0.8f * g_fc + 0.2f * g_res->fcHz;
    if (!g_terse) {
        Serial.printf("dbg fit fc=%.1f fc_med=%.1f fc_cnt=%d/%d ts_us=%.1f td_us=%.1f first_idx=%d sync_cost0=%.4g sync_cost=%.4g res_slope_hz_per_sym=%.2f res_icpt=%.1f res_n=%d tdat_us=%.1f decode_us=%lu\n",
                      g_res->fcHz, g_res->fcMedian, g_res->fcCnt, g_res->fcM, g_res->tsUs, g_res->tdUs, g_res->firstIdx,
                      g_res->syncCost0, g_res->syncCost, g_res->resSlope, g_res->resIcpt, g_res->resN, g_res->tdatUs, (unsigned long)dt);
        Serial.print("dbg seg(j:n,mean,rms):");
        for (int j = 0; j < 13; j++) Serial.printf(" %d:%u,%.0f,%.0f", j, (unsigned)g_res->segN[j], g_res->segMean[j], g_res->segRms[j]);
        Serial.println();
    }
    if (!g_terse) {
        int sc = g_res->symbolCount;
        int ens = 0;
        const char* src = "none";
        char text[64];
        text[0] = 0;
        unsigned cr = g_res->headerOk ? g_res->header.cr : 4;
        if (g_expSet) {
            ens = loraEncode((const uint8_t*)g_expText, (unsigned)strlen(g_expText), kSF, cr, true, kLdro, g_exp, 900);
            src = "fixed";
            strncpy(text, g_expText, sizeof(text) - 1);
            text[sizeof(text) - 1] = 0;
        } else if (ok) {
            ens = loraEncode(g_res->payload, g_res->header.length, kSF, g_res->header.cr, g_res->header.crc, kLdro, g_exp, 900);
            src = "decoded";
        } else if (g_haveN || g_res->headerOk) {
            int best = 1 << 30;
            uint16_t tmp[900];
            uint32_t lim = g_haveN ? g_lastN + 60 : 999;
            for (uint32_t cn = g_haveN ? g_lastN : 0; cn <= lim; cn++) {
                char cand[24];
                int cl = snprintf(cand, sizeof(cand), "LORA %lu", (unsigned long)cn);
                if (g_res->headerOk && cl != (int)g_res->header.length) continue;
                int tn = loraEncode((const uint8_t*)cand, (unsigned)cl, kSF, cr, true, kLdro, tmp, 900);
                if (tn < 0) continue;
                int cmp = tn < sc ? tn : sc;
                if (cmp <= 0) continue;
                int s2 = 0;
                for (int i = 0; i < cmp; i++) s2 += abs(circErr(g_res->symbols[i], tmp[i], 1 << kSF));
                int score = s2 * 1000 / cmp;
                if (score < best) {
                    best = score;
                    memcpy(g_exp, tmp, (size_t)tn * sizeof(uint16_t));
                    ens = tn;
                    strcpy(text, cand);
                }
            }
            if (ens) src = best <= 3000 ? "guess" : "guess_weak";
        }
        Serial.print("dbg syms:");
        for (int i = 0; i < sc; i++) {
            if (lb::symIsBad(g_res, i)) Serial.print(" x");
            else Serial.printf(" %u", (unsigned)g_res->symbols[i]);
        }
        Serial.println();
        if (ens > 0) {
            Serial.printf("dbg exp src=%s text=\"%s\" exp_syms=%d rx_syms=%d:", src, text, ens, sc);
            for (int i = 0; i < ens; i++) Serial.printf(" %u", (unsigned)g_exp[i]);
            Serial.println();
            int cmp = ens < sc ? ens : sc;
            int N = 1 << kSF;
            double se = 0, sq = 0, sx = 0, sxx = 0, sxe = 0, hq = 0, pq = 0;
            int nz = 0, mx = 0, hn = 0, pn = 0;
            Serial.print("dbg err:");
            for (int i = 0; i < cmp; i++) {
                if (lb::symIsBad(g_res, i)) {
                    Serial.print(" x");
                    continue;
                }
                int e = circErr(g_res->symbols[i], g_exp[i], N);
                Serial.printf(" %d", e);
                se += e;
                sq += (double)e * e;
                sx += i;
                sxx += (double)i * i;
                sxe += (double)i * e;
                if (e) nz++;
                if (abs(e) > mx) mx = abs(e);
                if (i < 8) {
                    hq += (double)e * e;
                    hn++;
                } else {
                    pq += (double)e * e;
                    pn++;
                }
                int hi = e < -5 ? 0 : (e > 5 ? 10 : e + 5);
                g_errHist[hi]++;
                g_errSum += e;
                g_errSq += (double)e * e;
                g_errCnt++;
            }
            Serial.println();
            double den = cmp * sxx - sx * sx;
            double slope = cmp > 2 && den > 1e-9 ? (cmp * sxe - sx * se) / den : 0.0;
            Serial.printf("dbg errsum src=%s cmp=%d mean=%.3f rms=%.3f nz=%d maxabs=%d slope_per_sym=%.4f hdr_rms=%.3f pay_rms=%.3f%s\n", src, cmp,
                          cmp ? se / cmp : 0.0, cmp ? sqrt(sq / cmp) : 0.0, nz, mx, slope, hn ? sqrt(hq / hn) : 0.0,
                          pn ? sqrt(pq / pn) : 0.0, ens != sc ? " SYMCOUNT_MISMATCH" : "");
            if (g_symTable) {
                Serial.println("S,idx,rx,exp,err,k,rms_hz,rms2_hz,ratio,frac,bias_hz");
                for (int i = 0; i < cmp; i++) {
                    int k = g_res->symK[i] ? g_res->symK[i] : 1;
                    float r1 = sqrtf(fmaxf(g_res->symCost[i], 0.0f) / k);
                    float r2 = sqrtf(g_res->symCost2[i] / k);
                    Serial.printf("S,%d,%u,%u,%d,%d,%.0f,%.0f,%.2f,%.2f,%.0f\n", i, (unsigned)g_res->symbols[i], (unsigned)g_exp[i],
                                  circErr(g_res->symbols[i], g_exp[i], N), k, r1, r2, r1 > 1.0f ? r2 / r1 : 0.0f, g_res->symFrac[i],
                                  g_res->symBias[i]);
                }
            }
        }
    }
    float gdb = (float)jb.gain * 10.0f * log10f(kAgcStepRatio);
    float rssi = jb.ps > 0.0f ? 10.0f * log10f(jb.ps) - gdb + kRssiOffsetDb : -999.0f;
    float rssiPk = jb.pk > 0.0f ? 10.0f * log10f(jb.pk) - gdb + kRssiOffsetDb : -999.0f;
    float nfl = jb.pn > 0.0f ? 10.0f * log10f(jb.pn) - gdb + kRssiOffsetDb : -999.0f;
    float sn = jb.ps - jb.pn;
    float snr = (jb.pn > 0.0f && sn > 0.0f) ? 10.0f * log10f(sn / jb.pn) : -99.0f;
    if (ok) {
        g_framesOk++;
        Serial.printf("rx ok len=%u cr=%u crc=%d corrected=%u fc=%.0f bursts=%lu syms=%d era=%d decode_ms=%.1f",
                      (unsigned)g_res->header.length, (unsigned)g_res->header.cr, (int)g_res->header.crc,
                      (unsigned)g_res->header.corrected, g_res->fcHz, (unsigned long)n, g_res->symbolCount, lb::eraCount(g_res),
                      dt / 1000.0f);
        Serial.printf(" ratio=%.2f sync_ms=%.1f dc_ms=%.1f", (double)g_res->usedRatio, syncMs, dcMs);
        printPayload(g_res->payload, g_res->header.length);
        Serial.println();
        Serial.printf("rx tel rssi=%.1f rssi_pk=%.1f noise=%.1f snr=%.1f gain=%d\n", rssi, rssiPk, nfl, snr, jb.gain);
        if (g_res->header.length >= 6 && g_res->header.length < 20 && !memcmp(g_res->payload, "LORA ", 5)) {
            char nb[24];
            memcpy(nb, g_res->payload + 5, g_res->header.length - 5);
            nb[g_res->header.length - 5] = 0;
            g_lastN = strtoul(nb, nullptr, 10);
            g_haveN = true;
        }
    } else {
        g_framesBad++;
        Serial.printf("rx tel rssi=%.1f rssi_pk=%.1f noise=%.1f snr=%.1f gain=%d\n", rssi, rssiPk, nfl, snr, jb.gain);
        Serial.printf("rx fail header=%d len=%u cr=%u crc=%d corrected=%u bursts=%lu syms=%d era=%d decode_ms=%.1f", (int)g_res->headerOk,
                      g_res->headerOk ? (unsigned)g_res->header.length : 0u, g_res->headerOk ? (unsigned)g_res->header.cr : 0u,
                      g_res->headerOk ? (int)g_res->header.crc : 0, g_res->headerOk ? (unsigned)g_res->header.corrected : 0u,
                      (unsigned long)n, g_res->symbolCount, lb::eraCount(g_res), dt / 1000.0f);
        Serial.printf(" sync_ms=%.1f dc_ms=%.1f\n", syncMs, dcMs);
    }
#ifdef CONT_MODE
    if (jb.stride) {
        float k = 1.0f / ((float)g_cpuMHz * 1000.0f);
        float syncRest = syncMs - (g_pf[kPfDet] + g_pf[kPfCoarse] + g_pf[kPfFine]) * k;
        Serial.printf("lat trig_after_start_ms=%.2f rec_ms=%.2f cap_lag_ms=%.2f queue_ms=%.2f stage_ms=%.2f sync_ms=%.2f sync_other_ms=%.2f dc_ms=%.2f decode_ms=%.2f",
                      (jb.trigRel - g_res->tsUs) / 1000.0f, jb.recMs, jb.lagMs, (float)(decStartUs - jb.finishUs) / 1000.0f, g_stageCopyMs,
                      syncMs, syncRest, dcMs, dt / 1000.0f);
        if (ok) {
            double T = (double)(1u << kSF) / (double)kBwHz * 1e6;
            double endUs = jb.baseUs + g_res->tsUs + ((double)kPreamble + 4.25 + g_res->symbolCount) * T;
            Serial.printf(" end_to_print_ms=%.2f", ((double)(esp_timer_get_time() - g_capT0Us) - endUs) / 1000.0);
        }
        Serial.println();
        capPrint();
    }
#endif
    if (g_dumpNext || g_dumpAll) {
        g_dumpNext = false;
        dumpBursts(jb.b, n);
    }
    if (g_dumpRawNext || g_dumpRawAll) {
        g_dumpRawNext = false;
        dumpRawFrame(jb);
    }
}

void printStatus(bool full);
void printInfo();

void cohReport() {
    uint32_t n = g_cohK;
    double c = 0, sn = 0, dts = 0, dtmin = 1e18, dtmax = 0, ps = 0, fs = 0, fq = 0;
    uint32_t m = 0;
    for (uint32_t i = 0; i + 1 < n; i++) {
        double dt = g_cohT[i + 1] - g_cohT[i];
        double f = 0.5 * ((double)g_cohFr[i] + (double)g_cohFr[i + 1]);
        double res = (double)g_cohPh[i + 1] - (double)g_cohPh[i] - 2.0 * M_PI * f * dt * 1e-6;
        c += cos(res);
        sn += sin(res);
        dts += dt;
        if (dt < dtmin) dtmin = dt;
        if (dt > dtmax) dtmax = dt;
        ps += g_cohP[i];
        fs += g_cohFr[i];
        fq += (double)g_cohFr[i] * g_cohFr[i];
        m++;
    }
    if (!m) {
        Serial.println("coh no data");
        return;
    }
    double R = sqrt(c * c + sn * sn) / m;
    double ang = atan2(sn, c);
    double sd = R > 1e-9 ? sqrt(-2.0 * log(R)) * 180.0 / M_PI : 180.0;
    double dtm = dts / m;
    double fm = fs / m;
    double fsd = sqrt(fmax(fq / m - fm * fm, 0.0));
    Serial.printf("coh pairs=%lu dt_us=%.1f/%.1f/%.1f R=%.3f res_sd_deg=%.1f res_mean_deg=%.1f df_hz=%.1f f_mean=%.0f f_sd=%.1f p_mean=%.4g\n",
                  (unsigned long)m, dtm, dtmin, dtmax, R, sd, ang * 180.0 / M_PI, ang / (2.0 * M_PI * dtm * 1e-6), fm, fsd, ps / m);
}

#ifdef CONT_MODE
void capZero();
#endif

void zeroStats() {
    memset(g_errHist, 0, sizeof(g_errHist));
    g_errSum = 0;
    g_errSq = 0;
    g_errCnt = 0;
    g_framesOk = 0;
    g_framesBad = 0;
    g_hdrOk = 0;
    g_dtLongMax = 0;
    g_dtLongN = 0;
    g_drops = 0;
    g_cmpBoth = g_cmpOld = g_cmpDc = g_cmpNone = 0;
#ifdef CONT_MODE
    capZero();
#endif
    Serial.println("dbg cmd stats zeroed");
}

void readSerial() {
    while (!g_cmdReady && Serial.available()) {
        int c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (g_cmdLen) {
                g_cmd[g_cmdLen] = 0;
                g_cmdLen = 0;
                if (!strcmp(g_cmd, "st")) printStatus(true);
                else if (!strcmp(g_cmd, "i")) printInfo();
                else if (!strcmp(g_cmd, "z")) zeroStats();
                else {
                    memcpy(g_cmdRun, g_cmd, strlen(g_cmd) + 1);
                    g_cmdReady = true;
                }
            }
        } else if (g_cmdLen < sizeof(g_cmd) - 1) {
            g_cmd[g_cmdLen++] = (char)c;
        }
    }
}

void agcFlush() {
    if (!g_agcMsgPending) return;
    g_agcMsgPending = false;
    int gain = g_agcMsgGain;
    int why = g_agcMsgWhy;
    float pp = g_agcMsgPp;
    const char* w = why == 1 ? "low" : why == 2 ? "high" : "sat";
    Serial.printf("agc gain=%d pp=%.4g why=%s\n", gain, (double)pp, w);
}

