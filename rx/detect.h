#pragma once
__attribute__((optimize("O3"))) void IRAM_ATTR dcPart(const float* re, const float* im, int lo, int hi, int tw, float* er, float* ei, float* orr, float* oi) {
    float a = 0, b = 0, c = 0, d = 0;
    uint32_t step = (uint32_t)tw & (kDcFft - 1);
    uint32_t k0 = (uint32_t)(tw * lo) & (kDcFft - 1);
    float kr = g_dcWr[k0];
    float ki = g_dcWi[k0];
    const float wr = g_dcWr[step];
    const float wi = g_dcWi[step];
    for (int m = lo; m < hi; m++) {
        float pr = re[m] * kr - im[m] * ki;
        float pi = re[m] * ki + im[m] * kr;
        if (m & 1) {
            c += pr;
            d += pi;
        } else {
            a += pr;
            b += pi;
        }
        float nr = kr * wr - ki * wi;
        float ni = kr * wi + ki * wr;
        kr = nr;
        ki = ni;
    }
    *er = a;
    *ei = b;
    *orr = c;
    *oi = d;
}

inline float splitEnergy(int32_t ar, int32_t ai, int32_t br, int32_t bi, bool turn, float mwr, float scale) {
    float sr = (float)ar * kQ;
    float si = (float)ai * kQ;
    if (turn) {
        float cr, ci;
        dcTurn(mwr, &cr, &ci);
        float x = (float)br * kQ;
        float y = (float)bi * kQ;
        sr += cr * x - ci * y;
        si += cr * y + ci * x;
    }
    return (sr * sr + si * si) * scale * scale;
}

__attribute__((optimize("O3"))) float IRAM_ATTR corrWin(const Job& jb, float w0, int sym, bool down, float fc, uint32_t first) {
    const float slope = (float)kBwHz / kDcT / kDecRate;
    float score = 0;
    const IqRec* iq = jobIq(jb);
    for (uint32_t i = first; i < jb.iqN; i++) {
        if (w0 - jb.b[i].t + kDcT < -kDcHalf) break;
        DcSeg g;
        if (!dcSeg(jb.b[i].t, w0, &g)) continue;
        const IqRec& q = iq[i];
        float u = ((float)g.lo - kDcHalf - g.d) * (1.0f / kDcT);
        uint32_t inc, dinc;
        float mwr = 0;
        int mw = g.hi;
        if (!down) {
            float f0 = ((float)kBwHz * (u + (float)sym * (1.0f / (float)(1 << kSF)) - 0.5f) + fc) * (1.0f / kDecRate);
            inc = phaseStep(f0 + 0.5f * slope);
            dinc = phaseStep(slope);
            mwr = kDcHalf + g.d + kDcT - (float)(2 * sym);
            mw = ceilFast(mwr);
            if (mw > g.hi) mw = g.hi;
            if (mw < g.lo) mw = g.lo;
        } else {
            float f0 = ((float)kBwHz * (0.5f - u) + fc) * (1.0f / kDecRate);
            inc = phaseStep(f0 - 0.5f * slope);
            dinc = phaseStep(-slope);
        }
        int32_t ar = 0, ai = 0, br = 0, bi = 0;
        uint32_t ph = 0;
        for (int m = g.lo; m < mw; m++) {
            int32_t r, im;
            mixOne(q.v, m, ph, &r, &im);
            ar += r;
            ai += im;
            ph += inc;
            inc += dinc;
        }
        for (int m = mw; m < g.hi; m++) {
            int32_t r, im;
            mixOne(q.v, m, ph, &r, &im);
            int32_t n = -(m & 1);
            br += (r ^ n) - n;
            bi += (im ^ n) - n;
            ph += inc;
            inc += dinc;
        }
        score += splitEnergy(ar, ai, br, bi, mw < g.hi, mwr, q.scale);
    }
    return score;
}

inline uint32_t firstBurst(const Job& jb, float w0, uint32_t first) {
    while (first < jb.iqN && w0 - jb.b[first].t > kDcHalf) first++;
    return first;
}

inline int preSym(int j) { return j == (int)kPreamble ? kSync0 : j == (int)kPreamble + 1 ? kSync1 : 0; }

float dcPreamble(const Job& jb, float ts, float fc) {
    float score = 0;
    uint32_t first = 0;
    for (int j = 1; j < (int)kPreamble + 2; j++) {
        float w0 = ts + (float)j * kDcT;
        first = firstBurst(jb, w0, first);
        score += corrWin(jb, w0, preSym(j), false, fc, first);
    }
    return score;
}

__attribute__((optimize("O3"))) bool IRAM_ATTR dcSymbol(const Job& jb, float w0, float fc, uint32_t* first, uint16_t* sym, float* ratio, int8_t* llr) {
    float e[kCand];
    float re[kGroups];
    float im[kGroups];
    float er[32];
    float ei[32];
    float orr[32];
    float oi[32];
    float tr[kGroups];
    float ti[kGroups];
    for (int c = 0; c < kCand; c++) e[c] = 0.0f;
    while (*first < jb.iqN && w0 - jb.b[*first].t > kDcHalf) (*first)++;
    bool any = false;
    const IqRec* iq = jobIq(jb);
    for (uint32_t i = *first; i < jb.iqN; i++) {
        if (w0 - jb.b[i].t + kDcT < -kDcHalf) break;
        DcSeg g;
        if (!dcSeg(jb.b[i].t, w0, &g)) continue;
        any = true;
        uint32_t pt = pfNow();
        g_pfBurst++;
        const IqRec& q = iq[i];
        dcBase(q, g, fc, kSymOff, re, im, tr, ti);
        for (int m = 0; m < g.lo; m++) re[m] = im[m] = tr[m] = ti[m] = 0.0f;
        for (int m = g.hi; m < (int)kGroups; m++) re[m] = im[m] = tr[m] = ti[m] = 0.0f;
        pfAdd(kPfMix, &pt);
        fft32(re, im, er, ei);
        fft32(tr, ti, orr, oi);
        pfAdd(kPfFft, &pt);
        float mwr = kDcHalf + g.d + kDcT - (float)(2 * kSymOff);
        int mw0 = ceilFast(mwr);
        float cr, ci;
        dcTurn(mwr, &cr, &ci);
        int nA = mw0 - g.hi >= 0 ? ((mw0 - g.hi) >> 3) + 1 : 0;
        int nB = (mw0 - g.lo + 7) >> 3;
        if (nA > kCand) nA = kCand;
        if (nB < nA) nB = nA;
        if (nB > kCand) nB = kCand;
        float w = q.scale * q.scale;
        for (int c = 0; c < nA; c++) {
            const float* xr = (c & 1) ? orr : er;
            const float* xi = (c & 1) ? oi : ei;
            int k = c >> 1;
            e[c] += (xr[k] * xr[k] + xi[k] * xi[k]) * w;
        }
        for (int c = nB; c < kCand; c++) {
            const float* xr = (c & 1) ? orr : er;
            const float* xi = (c & 1) ? oi : ei;
            int k = (c >> 1) + 16;
            e[c] += (xr[k] * xr[k] + xi[k] * xi[k]) * w;
        }
        for (int c = nA; c < nB; c++) {
            const float* xr = (c & 1) ? orr : er;
            const float* xi = (c & 1) ? oi : ei;
            int k = c >> 1;
            int mw = mw0 - 8 * c;
            float pr, pi, qr, qi, ar, ai, br, bi;
            if (mw - g.lo <= g.hi - mw) {
                dcPart(re, im, g.lo, mw, c, &pr, &pi, &qr, &qi);
                ar = pr + qr;
                ai = pi + qi;
                br = xr[k + 16] - (pr - qr);
                bi = xi[k + 16] - (pi - qi);
            } else {
                dcPart(re, im, mw, g.hi, c, &pr, &pi, &qr, &qi);
                br = pr - qr;
                bi = pi - qi;
                ar = xr[k] - (pr + qr);
                ai = xi[k] - (pi + qi);
            }
            float sr = ar + cr * br - ci * bi;
            float si = ai + cr * bi + ci * br;
            e[c] += (sr * sr + si * si) * w;
        }
        pfAdd(kPfCand, &pt);
    }
    if (!any) {
        *sym = 0;
        *ratio = -1.0f;
        for (int b = 0; b < kDcBits; b++) llr[b] = 0;
        return false;
    }
    g_pfSym++;
    uint32_t pl = pfNow();
    float mean = 1e-9f;
    for (int c = 0; c < kCand; c++) mean += e[c] * (1.0f / kCand);
    float norm = 4.0f / mean;
    static_assert(kCand == 32 && kDcBits == 5, "llr fold");
    uint32_t t[kCand];
    memcpy(t, e, sizeof(t));
    for (int bit = kDcBits - 1; bit >= 0; bit--) {
        int h = 1 << bit;
        uint32_t u0 = 0, u1 = 0;
        for (int c = 0; c < h; c++) {
            uint32_t lo = t[c];
            uint32_t hi = t[2 * h - 1 - c];
            u0 = lo > u0 ? lo : u0;
            u1 = hi > u1 ? hi : u1;
            t[c] = lo > hi ? lo : hi;
        }
        float m0, m1;
        memcpy(&m0, &u0, sizeof(m0));
        memcpy(&m1, &u1, sizeof(m1));
        float v = (m1 - m0) * norm;
        llr[bit] = (int8_t)(v > 127.0f ? 127 : v < -127.0f ? -127 : (int)v);
    }
    uint32_t bits[kCand];
    memcpy(bits, e, sizeof(bits));
    int best = 0;
    uint32_t top = bits[0];
    uint32_t next = 0;
    for (int c = 1; c < kCand; c++) {
        uint32_t v = bits[c];
        if (v > top) {
            next = top;
            top = v;
            best = c;
        } else if (v > next) {
            next = v;
        }
    }
    float second;
    memcpy(&second, &next, sizeof(second));
    if (second < 1e-9f) second = 1e-9f;
    *sym = (uint16_t)(best * kStepSym + kSymOff);
    *ratio = e[best] / second;
    pfAdd(kPfLlr, &pl);
    return true;
}

bool dcDecode(const Job& jb, lb::Result* r) {
    static const float kRatios[] = {1.0f, 1.1f, 1.25f, 1.5f, 1.8f};
    static const float kNudge[] = {0.0f, 3000.0f, -3000.0f};
    static uint16_t hard[kDcMaxSym];
    static float ratio[kDcMaxSym];
    static uint8_t bad[kDcMaxSym];
    if (r->fcM < 8 || r->tdatUs <= 0.0f || jb.iqN < 16) return false;
    float T = (float)(1 << kSF) / (float)kBwHz * 1e6f;
    uint32_t pt = pfNow();
    float off = 0;
    float top = -1.0f;
    for (int k = -9; k <= 12; k += 3) {
        float e = 1000.0f * (float)k;
        float sc = dcPreamble(jb, r->tsUs, r->fcHz + e);
        if (sc > top) {
            top = sc;
            off = e;
        }
    }
    float mid = off;
    for (int k = -2; k <= 2; k++) {
        if (!k) continue;
        float e = mid + 1000.0f * (float)k;
        float sc = dcPreamble(jb, r->tsUs, r->fcHz + e);
        if (sc > top) {
            top = sc;
            off = e;
        }
    }
    pfAdd(kPfPre, &pt);
    float tEnd = jb.b[jb.iqN - 1].t;
    constexpr unsigned kNudgeCount = sizeof(kNudge) / sizeof(kNudge[0]);
    int nudgeOrder[kNudgeCount] = {0, 1, 2};
    for (unsigned pass = 0; pass < kNudgeCount; pass++) {
        if (pass == 1) {
            uint32_t retryPt = pfNow();
            float scorePos = dcPreamble(jb, r->tsUs, r->fcHz + off + kNudge[1]);
            float scoreNeg = dcPreamble(jb, r->tsUs, r->fcHz + off + kNudge[2]);
            if (scoreNeg > scorePos) {
                nudgeOrder[1] = 2;
                nudgeOrder[2] = 1;
            }
            pfAdd(kPfPre, &retryPt);
        }
        float nudge = kNudge[nudgeOrder[pass]];
        g_pfPass++;
        float fc = r->fcHz + off + nudge;
        uint32_t first = 0;
        int count = 0;
        int total = 8;
        bool header = false;
        bool softHeaderOk = false;
        int headerRatio = -1;
        lb::Header h = {};
        while (count < total && r->tdatUs + (float)count * T < tEnd) {
            dcSymbol(jb, r->tdatUs + (float)count * T, fc, &first, &hard[count], &ratio[count], g_llr[count]);
            count++;
            if (count == 8 && !header) {
                softHeaderOk = g_soft && softHeader(&h);
                header = softHeaderOk;
                for (unsigned ri = 0; ri < sizeof(kRatios) / sizeof(kRatios[0]); ri++) {
                    if (header) break;
                    float rt = kRatios[ri];
                    uint8_t extra[8];
                    for (int i = 0; i < 8; i++) bad[i] = ratio[i] < rt ? 1 : 0;
                    if (lb::decodeHeader(hard, bad, 8, kSF, &h, extra)) {
                        header = true;
                        headerRatio = (int)ri;
                        break;
                    }
                }
                if (!header) break;
                unsigned rows = kLdro ? kSF - 2u : (unsigned)kSF;
                unsigned have = kSF - 7u;
                unsigned need = h.length * 2u + (h.crc ? 4u : 0u);
                unsigned blocks = need > have ? (need - have + rows - 1u) / rows : 0u;
                total = 8 + (int)(blocks * (4u + h.cr));
                if (total > kDcMaxSym) total = kDcMaxSym;
            }
        }
        if (!header) continue;
        r->headerOk = true;
        r->header = h;
        if (count < total) continue;
        if (g_soft && softHeaderOk) {
            lb::Header out = {};
            pt = pfNow();
            bool sok = softDecode(count, h, &out, r->payload);
            pfAdd(kPfSoft, &pt);
            if (sok) {
                r->ok = true;
                r->header = out;
                r->usedRatio = 0.0f;
                r->fcHz = fc;
                r->symbolCount = count;
                for (int i = 0; i < count; i++) {
                    r->symbols[i] = hard[i];
                    r->symCost[i] = 0.0f;
                }
                return true;
            }
        }
        pt = pfNow();
        for (unsigned ri = 0; ri < sizeof(kRatios) / sizeof(kRatios[0]); ri++) {
            if (headerRatio >= 0 && (int)ri < headerRatio) continue;
            float rt = kRatios[ri];
            for (int i = 0; i < count; i++) bad[i] = ratio[i] < rt ? 1 : 0;
            lb::Header out = {};
            bool hok = false;
            if (lb::decodeCodec(hard, bad, count, kSF, kLdro, &out, r->payload, &hok) && (out.crc || (rt == 1.0f && nudge == 0.0f))) {
                r->ok = true;
                r->header = out;
                r->usedRatio = rt;
                r->fcHz = fc;
                r->symbolCount = count;
                for (int i = 0; i < count; i++) {
                    r->symbols[i] = hard[i];
                    r->symCost[i] = bad[i] ? -1.0f : 0.0f;
                }
                pfAdd(kPfHard, &pt);
                return true;
            }
        }
        pfAdd(kPfHard, &pt);
    }
    return false;
}

constexpr uint32_t kDetWin = 24;
constexpr int kDetBins = 32;
bool g_det = true;
#ifdef CONT_MODE
volatile bool g_capWant = false;
volatile bool g_capRunning = false;
volatile bool g_capStopReq = false;
uint32_t g_keep = 4;
int64_t g_capT0Us = 0;
#endif
float g_stageCopyMs = 0;
float g_detK = 2.0f;
float g_detMs = 42.0f;
float g_fcPrior = 105000.0f;
Pending g_detP[kDetWin];
IqRec g_detIq[kDetWin];
float g_detF[kDetWin][kDetBins];
float g_detSum[kDetBins];
uint32_t g_detIdx = 0;
uint32_t g_detFill = 0;
uint32_t g_detHits = 0;
uint32_t g_detTrig = 0;
float g_detPeak = 0;
double g_detLast = 0;
double g_trigUs = 0;

__attribute__((optimize("O3"))) void IRAM_ATTR detSpectrum(const IqRec& q, float u0, bool down, float* F) {
    float re[kGroups];
    float im[kGroups];
    float er[32];
    float ei[32];
    float orr[32];
    float oi[32];
    float sign = down ? -1.0f : 1.0f;
    float slope = sign * (float)kBwHz / kDcT / kDecRate;
    float f0 = sign * (float)kBwHz * (u0 - 0.5f) / kDecRate;
    uint32_t inc = (uint32_t)(int32_t)((f0 + 0.5f * slope) * 4294967296.0f);
    uint32_t dinc = (uint32_t)(int32_t)(slope * 4294967296.0f);
    uint32_t ph = 0;
    for (int m = 0; m < (int)kGroups; m++) {
        int32_t r, i;
        mixOne(q.v, m, ph, &r, &i);
        re[m] = (float)r * kQ;
        im[m] = (float)i * kQ;
        ph += inc;
        inc += dinc;
    }
    float mwr = (1.0f - u0) * kDcT;
    if (mwr < (float)kGroups) {
        float cr, ci;
        dcTurn(mwr, &cr, &ci);
        if (down) ci = -ci;
        for (int m = ceilFast(mwr); m < (int)kGroups; m++) {
            float a = (m & 1) ? -re[m] : re[m];
            float b = (m & 1) ? -im[m] : im[m];
            re[m] = a * cr - b * ci;
            im[m] = a * ci + b * cr;
        }
    }
    float tr[kGroups];
    float ti[kGroups];
    for (int m = 0; m < (int)kGroups; m++) {
        float rr = re[m], ii = im[m];
        tr[m] = rr * g_dcWr[m] - ii * g_dcWi[m];
        ti[m] = rr * g_dcWi[m] + ii * g_dcWr[m];
    }
    fft32(re, im, er, ei);
    fft32(tr, ti, orr, oi);
    float total = 1e-9f;
    for (int k = 0; k < 16; k++) {
        F[2 * k] = er[k] * er[k] + ei[k] * ei[k] + er[k + 16] * er[k + 16] + ei[k + 16] * ei[k + 16];
        F[2 * k + 1] = orr[k] * orr[k] + oi[k] * oi[k] + orr[k + 16] * orr[k + 16] + oi[k + 16] * oi[k + 16];
        total += F[2 * k] + F[2 * k + 1];
    }
    float g = 1.0f / total;
    for (int k = 0; k < kDetBins; k++) F[k] *= g;
}

inline float gridPhase(double tUs) {
    double x = (tUs - 15.5) * (1.0 / 256.0);
    return (float)(x - floor(x));
}

void detReset() {
    g_detIdx = 0;
    g_detFill = 0;
    g_detHits = 0;
    memset(g_detSum, 0, sizeof(g_detSum));
}

bool IRAM_ATTR detPush(double tUs, float fe, float p, const IqRec& q) {
    if (tUs - g_detLast > 1000.0) detReset();
    g_detLast = tUs;
    uint32_t i = g_detIdx;
    float* F = g_detF[i];
    if (g_detFill == kDetWin)
        for (int k = 0; k < kDetBins; k++) g_detSum[k] -= F[k];
    g_detP[i] = {tUs, fe, p};
    g_detIq[i] = q;
    detSpectrum(q, gridPhase(tUs), false, F);
    for (int k = 0; k < kDetBins; k++) g_detSum[k] += F[k];
    g_detIdx = (i + 1) % kDetWin;
    if (g_detFill < kDetWin) g_detFill++;
    if (!g_detIdx) {
        for (int k = 0; k < kDetBins; k++) {
            float a = 0;
            for (uint32_t j = 0; j < kDetWin; j++) a += g_detF[j][k];
            g_detSum[k] = a;
        }
    }
    if (g_detFill < kDetWin) return false;
    float top = 0;
    for (int k = 0; k < kDetBins; k++)
        if (g_detSum[k] > top) top = g_detSum[k];
    float metric = top * ((float)kDetBins / (float)kDetWin);
    if (metric > g_detPeak) g_detPeak = metric;
    g_detHits = metric > g_detK ? g_detHits + 1 : 0;
    return g_detHits >= 2;
}

float detFreq(const float* S, float* quality) {
    int best = 0;
    float total = 1e-9f;
    for (int k = 0; k < kDetBins; k++) {
        total += S[k];
        if (S[k] > S[best]) best = k;
    }
    float a = S[(best + kDetBins - 1) % kDetBins];
    float b = S[best];
    float c = S[(best + 1) % kDetBins];
    float den = a - 2.0f * b + c;
    float d = den < -1e-9f ? 0.5f * (a - c) / den : 0.0f;
    if (quality) *quality = b / total;
    float f = ((float)best + d) * 15625.0f;
    return f - 500000.0f * floorf(f / 500000.0f + 0.5f);
}

constexpr int kCoarseLo = -13;
constexpr int kCoarseHi = 17;
constexpr int kPreWin = (int)kPreamble + 4;
constexpr int kWinN = kCoarseHi - kCoarseLo + kPreWin;
constexpr int kFineT = 3;
constexpr int kFineF = 2;
constexpr float kFineDt = 3.0f;
constexpr float kFineDf = 3000.0f;

