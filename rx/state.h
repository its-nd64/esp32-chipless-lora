#pragma once
void decodeTask(void*) {
    while (1) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5)) == 0) {
            agcFlush();
            readSerial();
#ifdef CONT_MODE
            if (g_capRunning) {
                pollSerial();
                if (g_capStopReq) {
                    g_capStopReq = false;
                    g_capWant = false;
                }
            }
#endif
            if (g_state != kRec && millis() - g_lastStatus >= kStatusMs) {
                g_lastStatus = millis();
                printStatus(false);
            }
            continue;
        }
        decodeJob(g_job);
        g_decBusy = false;
        readSerial();
#ifdef CONT_MODE
        if (g_capRunning) pollSerial();
#endif
        vTaskDelay(1);
    }
}

void agcTick();

void detStart(double tUs) {
    g_offCnt = 0;
    g_trigUs = tUs;
    g_baseUs = g_detP[g_detIdx].t;
    for (uint32_t k = 0; k < kDetWin; k++) {
        uint32_t j = (g_detIdx + k) % kDetWin;
        g_bursts[k] = {(float)(g_detP[j].t - g_baseUs), g_detP[j].f, g_detP[j].p};
        iqAt(g_iqW, k) = g_detIq[j];
    }
    g_recCount = kDetWin;
    g_quiet = 0;
    g_detTrig++;
    g_state = kRec;
    detReset();
}

void finishFrame(const char* why) {
    uint32_t n = g_recCount > g_quiet ? g_recCount - g_quiet : 0;
    g_state = kIdle;
    g_run = 0;
    g_offCnt = 0;
    if (n < kMinBursts) {
        g_shortFrames++;
        return;
    }
    float psig = g_pp;
    float ppk = 0.0f;
    float pnoise = g_pn;
    {
        double sum = 0;
        uint32_t cnt = 0;
        uint32_t e = n > 10 ? n - 10 : n;
        for (uint32_t i = 10 < e ? 10 : 0; i < e; i++) {
            sum += g_bursts[i].p;
            if (g_bursts[i].p > ppk) ppk = g_bursts[i].p;
            cnt++;
        }
        if (cnt) psig = (float)(sum / (double)cnt);
        if (cnt) g_pp += 0.2f * ((float)(sum / (double)cnt) - g_pp);
        g_thr = sqrtf(g_pn * g_pp);
        if (g_agcOn) agcTick();
    }
    g_frameId++;
    if (g_decBusy) {
        g_drops = g_drops + 1;
        return;
    }
    g_job = {g_bursts, n, g_recCount, g_quiet, g_thr, g_pp, g_fc, psig, pnoise, ppk, g_manualGain, g_frameId, why, g_iqW, n < kIqMax ? n : kIqMax};
#ifdef CONT_MODE
    if (g_capRunning) {
        double lastUs = g_baseUs + g_bursts[n - 1].t;
        g_job.stride = 4 / g_keep;
        g_job.trigRel = (float)(g_trigUs - g_baseUs);
        g_job.recMs = (float)((lastUs - g_trigUs) / 1000.0);
        g_job.finishUs = esp_timer_get_time();
        g_job.lagMs = (float)(((double)(g_job.finishUs - g_capT0Us) - lastUs) / 1000.0);
        g_job.baseUs = g_baseUs;
    }
#endif
    g_iqW ^= 1u;
    lb::Burst* t = g_bursts;
    g_bursts = g_burstsAlt;
    g_burstsAlt = t;
    g_decBusy = true;
    xTaskNotifyGive(g_decTask);
}

void enterBoot() {
    memset(g_hist, 0, sizeof(g_hist));
    g_histN = 0;
    g_bootN = 0;
    g_bootRej = 0;
    g_offCnt = 0;
    g_run = 0;
    g_lastBootWait = millis();
    g_lastRejMsg = 0;
    g_state = kBoot;
}

void startRec() {
    g_offCnt = 0;
    g_baseUs = g_pend[0].t;
    for (uint32_t k = 0; k < kTrigRun; k++) g_bursts[k] = {(float)(g_pend[k].t - g_baseUs), g_pend[k].f, g_pend[k].p};
    g_recCount = kTrigRun;
    memcpy(g_iq[g_iqW], g_iqPend, kTrigRun * sizeof(IqRec));
    g_quiet = 0;
    g_state = kRec;
}

void agcQueue(int gain, int why, float pp) {
    g_agcMsgGain = gain;
    g_agcMsgWhy = why;
    g_agcMsgPp = pp;
    g_agcMsgPending = true;
}

void agcReset() {
    g_agcLast = millis();
    g_agcUpPrev = 0.0f;
    g_agcDir = 0;
    g_agcHits = 0;
    g_agcCeil = g_agcGMax;
    g_agcSeed = true;
}

bool agcSeedJump() {
    if (!g_agcOn || !g_agcSeed) return false;
    g_agcSeed = false;
    if (g_pp <= 0.0f) return false;
    float target = sqrtf(g_agcLo * g_agcHi);
    int d = (int)lroundf(logf(target / g_pp) / logf(kAgcStepRatio));
    if (d > kAgcSeedMax) d = kAgcSeedMax;
    if (d < -kAgcSeedMax) d = -kAgcSeedMax;
    int hi = g_agcCeil < g_agcGMax ? g_agcCeil : g_agcGMax;
    int ng = g_manualGain + d;
    if (ng < g_agcGMin) ng = g_agcGMin;
    if (ng > hi) ng = hi;
    if (ng == g_manualGain) return false;
    g_manualGain = ng;
    applyGain();
    Serial.printf("agc seed gain=%d pp=%.4g\n", ng, (double)g_pp);
    enterBoot();
    return true;
}

void agcTick() {
    uint32_t now = millis();
    if (now - g_agcLast < kAgcPeriodMs) return;
    g_agcLast = now;
    float pp = g_pp;
    int cur = g_manualGain;
    int ng = cur;
    int why = 0;
    int hi = g_agcCeil < g_agcGMax ? g_agcCeil : g_agcGMax;
    if (g_agcUpPrev > 0.0f && pp < 0.8f * g_agcUpPrev) {
        ng = cur - 1;
        g_agcCeil = ng;
        why = 3;
        g_agcHits = 0;
        g_agcDir = 0;
    } else if (cur < g_agcGMin) {
        ng = cur + 2 > g_agcGMin ? g_agcGMin : cur + 2;
        why = 1;
    } else if (cur > hi) {
        ng = cur - 2 < hi ? hi : cur - 2;
        why = 2;
    } else {
        int d = pp > g_agcHi ? -1 : (pp < g_agcLo ? 1 : 0);
        if (d == 0) {
            g_agcDir = 0;
            g_agcHits = 0;
        } else {
            if (d == g_agcDir) g_agcHits++;
            else {
                g_agcDir = d;
                g_agcHits = 1;
            }
            if (g_agcHits >= 2) {
                int step = d > 0 ? (pp < 0.4f * g_agcLo ? 2 : 1) : (pp > 2.0f * g_agcHi ? 2 : 1);
                ng = cur + d * step;
                why = d > 0 ? 1 : 2;
                g_agcHits = 0;
                g_agcDir = 0;
            }
        }
    }
    if (ng < g_agcGMin && why != 3) ng = g_agcGMin;
    if (ng > hi) ng = hi;
    g_agcUpPrev = 0.0f;
    if (ng == cur) return;
    g_manualGain = ng;
    applyGain();
    if (ng > cur && why != 3) g_agcUpPrev = pp;
    g_pp *= powf(kAgcStepRatio, (float)(ng - cur));
    g_pn *= powf(kAgcStepRatio, (float)(ng - cur));
    g_thr = sqrtf(g_pn * g_pp);
    agcQueue(ng, why, pp);
}

int histIdx(float p) {
    if (!(p > 0.0f)) return 0;
    int i = (int)floorf(2.0f * log2f(p)) + 8;
    if (i < 0) return 0;
    if (i >= (int)kHistBins) return (int)kHistBins - 1;
    return i;
}

float histVal(int i) {
    return powf(2.0f, ((float)(i - 8) + 0.5f) * 0.5f);
}

void pulseCalibrate() {
    uint32_t n = g_histN;
    uint32_t tlo = n * 5 / 100;
    uint32_t thi = n * 98 / 100;
    uint32_t c = 0;
    int lo = -1;
    int hi = -1;
    for (int i = 0; i < (int)kHistBins; i++) {
        c += g_hist[i];
        if (lo < 0 && c > tlo) lo = i;
        if (hi < 0 && c > thi) {
            hi = i;
            break;
        }
    }
    if (lo < 0) lo = 0;
    if (hi < 0) hi = (int)kHistBins - 1;
    memset(g_hist, 0, sizeof(g_hist));
    g_histN = 0;
    float plo = histVal(lo);
    float phi = histVal(hi);
    bool accept = phi >= kBootPMin && phi >= kPulseRatio * plo;
    if (!accept) {
        Serial.printf("dbg boot_cal pulse rejected p_lo=%.4g p_hi=%.4g ratio=%.2f\n", (double)plo, (double)phi, (double)(phi / plo));
        return;
    }
    g_pn = plo;
    g_pp = phi;
    g_thr = sqrtf(plo * phi);
    g_fc = 0;
    Serial.printf("dbg boot_cal pulse noise=%.4g sig=%.4g thr=%.4g ratio=%.1f gainreg=0x%08lx\n", (double)plo, (double)phi, (double)g_thr,
                  (double)(phi / plo), (unsigned long)regRead(kRxGain));
    g_deadTries = 0;
    if (agcSeedJump()) return;
    g_bootRej = 0;
    g_offCnt = 0;
    g_run = 0;
    g_state = kIdle;
}

void onBurst(double tUs, float fe, float p) {
    if (g_det && g_state == kBoot) {
        if (g_pn <= 0.0f) g_pn = p;
        if (g_pp <= 0.0f) g_pp = p;
        g_state = kIdle;
    }
    if (g_det && g_state == kIdle) {
        g_pn += 0.01f * (p - g_pn);
        if (detPush(tUs, fe, p, g_iqLast)) detStart(tUs);
        return;
    }
    if (g_state == kBoot) {
        g_hist[histIdx(p)]++;
        g_histN++;
        g_bootF[g_bootN] = fe;
        g_bootP[g_bootN] = p;
        g_bootN++;
        if (g_bootN >= kBootBursts) {
            float pmin = g_bootP[0], pmax = g_bootP[0];
            for (uint32_t i = 1; i < kBootBursts; i++) {
                if (g_bootP[i] < pmin) pmin = g_bootP[i];
                if (g_bootP[i] > pmax) pmax = g_bootP[i];
            }
            float srt[kBootBursts];
            memcpy(srt, g_bootF, sizeof(srt));
            medianOf(srt, kBootBursts);
            float fspan = srt[kBootBursts - 1 - kBootTrim] - srt[kBootTrim];
            float pratio = pmin > 0.0f ? pmax / pmin : 1e9f;
            g_bootN = 0;
            uint32_t now = millis();
            if (fspan < 1.0f && pratio < 1.01f && now - g_lastGainFix >= 500) {
                g_lastGainFix = now;
                g_deadTries++;
                if (g_deadTries >= 2) {
                    if (g_agcOn && g_manualGain > g_agcGMin) {
                        g_manualGain = g_manualGain - kAgcDeadStep < g_agcGMin ? g_agcGMin : g_manualGain - kAgcDeadStep;
                        g_agcCeil = g_manualGain;
                    }
                    prepareRx();
                    Serial.printf("dbg dead_capture rx re-prepared try=%lu gain=%d reg=0x%08lx\n", (unsigned long)g_deadTries, g_manualGain, (unsigned long)regRead(kRxGain));
                } else {
                    applyGain();
                    Serial.printf("dbg dead_capture gain reapplied reg=0x%08lx\n", (unsigned long)regRead(kRxGain));
                }
            }
            if (g_bootRej == 0) g_lastBootWait = now;
            g_bootRej++;
        }
        if (g_state == kBoot && g_histN >= kPulseWin) pulseCalibrate();
        return;
    }
    if (g_state == kIdle) {
        if (p > g_thr) {
            g_pend[g_run] = {tUs, fe, p};
            g_iqPend[g_run] = g_iqLast;
            g_run++;
            if (g_run >= kTrigRun) startRec();
            return;
        }
        if (g_run) g_falseTrig++;
        g_run = 0;
        g_pn += 0.01f * (p - g_pn);
        g_thr = sqrtf(g_pn * g_pp);
        return;
    }
    if (g_recCount < kIqMax) iqAt(g_iqW, g_recCount) = g_iqLast;
    if (g_recCount < kCap) g_bursts[g_recCount++] = {(float)(tUs - g_baseUs), fe, p};
    if (g_det) {
        if (tUs - g_trigUs >= (double)g_detMs * 1000.0 || g_recCount >= kCap) finishFrame("time");
        return;
    }
    bool parked = p < g_thr;
    g_quiet = parked ? g_quiet + 1 : 0;
    if (g_quiet >= kEndRun) finishFrame("quiet");
    else if (g_recCount >= kCap) {
        g_capEnds++;
        finishFrame("cap");
        enterBoot();
    }
}

