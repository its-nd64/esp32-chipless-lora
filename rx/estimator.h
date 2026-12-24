#pragma once
constexpr uint32_t pow2Ge(uint32_t v) {
    uint32_t p = 1;
    while (p < v) p <<= 1;
    return p;
}
constexpr uint32_t kFftN = pow2Ge(2 * kGroups);
constexpr float kChirpRate = (float)kBwHz * (float)kBwHz / (float)(1u << kSF);
static_assert(kFftN <= 256, "fft size");
float g_fftWr[kFftN / 2];
float g_fftWi[kFftN / 2];
uint16_t g_fftRev[kFftN];
float g_refC[kGroups];
float g_refS[kGroups];
float g_fftRe[kFftN];
float g_fftIm[kFftN];
volatile bool g_estFft = false;
volatile bool g_dnLimit = true;
int g_fftSign = 0;
float g_fftPeak = 0;

void fftInit() {
    for (uint32_t i = 0; i < kFftN / 2; i++) {
        float a = -2.0f * (float)M_PI * (float)i / (float)kFftN;
        g_fftWr[i] = cosf(a);
        g_fftWi[i] = sinf(a);
    }
    uint32_t bits = 0;
    while ((1u << bits) < kFftN) bits++;
    for (uint32_t i = 0; i < kFftN; i++) {
        uint32_t r = 0;
        for (uint32_t b = 0; b < bits; b++)
            if (i & (1u << b)) r |= 1u << (bits - 1 - b);
        g_fftRev[i] = (uint16_t)r;
    }
    for (uint32_t m = 0; m < kGroups; m++) {
        float tc = ((float)m - 0.5f * (float)(kGroups - 1)) / kDecRate;
        float ph = (float)M_PI * kChirpRate * tc * tc;
        g_refC[m] = cosf(ph);
        g_refS[m] = sinf(ph);
    }
}

void fftRun(float* re, float* im) {
    for (uint32_t i = 0; i < kFftN; i++) {
        uint32_t j = g_fftRev[i];
        if (j > i) {
            float t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }
    for (uint32_t len = 2; len <= kFftN; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t step = kFftN / len;
        for (uint32_t i = 0; i < kFftN; i += len) {
            for (uint32_t k = 0; k < half; k++) {
                float wr = g_fftWr[k * step];
                float wi = g_fftWi[k * step];
                uint32_t a = i + k;
                uint32_t b = a + half;
                float tr = re[b] * wr - im[b] * wi;
                float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

float fftEst(const float* yr, const float* yi, bool tryDownchirp = true) {
    float bestP = -1.0f;
    float bestF = 0.0f;
    int bestS = 0;
    int sgMin = tryDownchirp ? -1 : 1;
    for (int sg = 1; sg >= sgMin; sg -= 2) {
        float fs = (float)sg;
        for (uint32_t m = 0; m < kGroups; m++) {
            g_fftRe[m] = yr[m] * g_refC[m] + fs * yi[m] * g_refS[m];
            g_fftIm[m] = yi[m] * g_refC[m] - fs * yr[m] * g_refS[m];
        }
        for (uint32_t m = kGroups; m < kFftN; m++) {
            g_fftRe[m] = 0.0f;
            g_fftIm[m] = 0.0f;
        }
        fftRun(g_fftRe, g_fftIm);
        uint32_t kb = 0;
        float pb = -1.0f;
        for (uint32_t k = 0; k < kFftN; k++) {
            float p = g_fftRe[k] * g_fftRe[k] + g_fftIm[k] * g_fftIm[k];
            if (p > pb) {
                pb = p;
                kb = k;
            }
        }
        if (pb > bestP) {
            uint32_t k0 = (kb + kFftN - 1) % kFftN;
            uint32_t k2 = (kb + 1) % kFftN;
            float a = sqrtf(g_fftRe[k0] * g_fftRe[k0] + g_fftIm[k0] * g_fftIm[k0]);
            float b = sqrtf(pb);
            float c = sqrtf(g_fftRe[k2] * g_fftRe[k2] + g_fftIm[k2] * g_fftIm[k2]);
            float den = a - 2.0f * b + c;
            float d = fabsf(den) > 1e-12f ? 0.5f * (a - c) / den : 0.0f;
            if (d > 0.5f) d = 0.5f;
            if (d < -0.5f) d = -0.5f;
            float kk = (float)kb + d;
            if (kk > (float)kFftN * 0.5f) kk -= (float)kFftN;
            bestF = kk * kDecRate / (float)kFftN;
            bestP = pb;
            bestS = sg;
        }
    }
    g_fftSign = bestS;
    g_fftPeak = bestP;
    return bestF;
}

constexpr uint32_t kIqMax = kCap;
struct IqRec {
    float scale;
    int8_t v[2 * kGroups];
};
IqRec* g_iq[2] = {};
uint32_t g_iqW = 0;
inline IqRec& iqAt(uint32_t bank, uint32_t i) { return g_iq[bank][i]; }
lb::Burst* g_stageB = nullptr;
IqRec* g_stageIQ = nullptr;
uint32_t g_stageN = 0;
inline const IqRec* jobIq(const Job& jb) { return g_stageN ? g_stageIQ : g_iq[jb.iqBank]; }
uint32_t g_stageCap = 0;
bool stageAlloc() {
    static const uint32_t caps[] = {kStageMax, 640, 512, 420, 400};
    for (uint32_t c : caps) {
        g_stageB = (lb::Burst*)heap_caps_malloc(c * sizeof(lb::Burst), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        g_stageIQ = (IqRec*)heap_caps_malloc(c * sizeof(IqRec), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (g_stageB && g_stageIQ) {
            g_stageCap = c;
            return true;
        }
        heap_caps_free(g_stageB);
        heap_caps_free(g_stageIQ);
        g_stageB = nullptr;
        g_stageIQ = nullptr;
    }
    return false;
}
void* psAlloc(size_t bytes) { return heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
bool iqAlloc() {
    for (uint32_t k = 0; k < 2; k++) {
        g_iq[k] = (IqRec*)psAlloc(kIqMax * sizeof(IqRec));
        if (!g_iq[k]) return false;
    }
    return true;
}
IqRec g_iqPend[16];
IqRec g_iqLast;

void IRAM_ATTR iqPack(const float* yr, const float* yi) {
    float peak = 1e-9f;
    for (uint32_t m = 0; m < kGroups; m++) {
        float ar = __builtin_fabsf(yr[m]);
        float ai = __builtin_fabsf(yi[m]);
        if (ar > peak) peak = ar;
        if (ai > peak) peak = ai;
    }
    float g = 127.0f / peak;
    g_iqLast.scale = peak * (1.0f / 127.0f);
    for (uint32_t m = 0; m < kGroups; m++) {
        float r = yr[m] * g;
        float i = (kInvert ? -yi[m] : yi[m]) * g;
        g_iqLast.v[2 * m] = (int8_t)(int)(r >= 0.0f ? r + 0.5f : r - 0.5f);
        g_iqLast.v[2 * m + 1] = (int8_t)(int)(i >= 0.0f ? i + 0.5f : i - 0.5f);
    }
}

void estimate(float* fe, float* pw) {
    static_assert(kMixN == 8 && kDec == 16, "estimate mixer");
    constexpr float kH = 0.70710678f;
    float yr[kGroups];
    float yi[kGroups];
    for (uint32_t m = 0; m < kGroups; m++) {
        const volatile uint32_t* s = kSamples + kDec * m;
        int32_t xr[8];
        int32_t xi[8];
        for (uint32_t q = 0; q < 8; q++) {
            uint32_t w0 = s[q];
            uint32_t w1 = s[q + 8];
            xr[q] = ((int32_t)(w0 << 22) >> 22) + ((int32_t)(w1 << 22) >> 22);
            int32_t qq = ((int32_t)(w0 << 12) >> 22) + ((int32_t)(w1 << 12) >> 22);
            xi[q] = kNegQ ? -qq : qq;
        }
        yr[m] = (float)(xr[0] - xr[4] + xi[2] - xi[6]) + kH * (float)(xr[1] - xr[3] - xr[5] + xr[7] + xi[1] + xi[3] - xi[5] - xi[7]);
        yi[m] = (float)(xr[6] - xr[2] + xi[0] - xi[4]) + kH * (float)(-xr[1] - xr[3] + xr[5] + xr[7] + xi[1] - xi[3] - xi[5] + xi[7]);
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
    float th = atan2f(zi, zr);
    if (g_cohOn) {
        float sr = 0;
        float si = 0;
        for (uint32_t m = 0; m < kGroups; m++) {
            float c = cosf(th * (float)m);
            float sn = -sinf(th * (float)m);
            sr += yr[m] * c - yi[m] * sn;
            si += yr[m] * sn + yi[m] * c;
        }
        g_cohSr = sr;
        g_cohSi = si;
        g_cohF = th * kDecRate / (2.0f * (float)M_PI);
    }
    if (g_state != kBoot) iqPack(yr, yi);
    bool tryDown = !(g_dnLimit && g_state == kRec && g_recCount > 30);
    float f = g_estFft ? fftEst(yr, yi, tryDown) : th * kDecRate / (2.0f * (float)M_PI);
    *fe = kInvert ? -f : f;
    *pw = pe / (float)kGroups / (float)(kDec * kDec);
}

float medianOf(float* a, uint32_t n) {
    for (uint32_t i = 1; i < n; i++) {
        float v = a[i];
        uint32_t j = i;
        while (j > 0 && a[j - 1] > v) {
            a[j] = a[j - 1];
            j--;
        }
        a[j] = v;
    }
    return a[n / 2];
}

void printPayload(const uint8_t* p, unsigned n) {
    Serial.print(" text=\"");
    for (unsigned i = 0; i < n; i++) Serial.write((p[i] >= 32 && p[i] < 127) ? p[i] : '.');
    Serial.print("\" hex=");
    for (unsigned i = 0; i < n; i++) Serial.printf("%02x", p[i]);
}

void printBurstStats(const lb::Burst* bs, uint32_t n, float thr) {
    double dtMin = 1e9, dtMax = 0, dtSum = 0;
    float pMin = 1e30f, pMax = 0, pSum = 0, fMin = 1e30f, fMax = -1e30f;
    uint32_t below = 0;
    for (uint32_t i = 0; i < n; i++) {
        const lb::Burst& x = bs[i];
        if (x.p < pMin) pMin = x.p;
        if (x.p > pMax) pMax = x.p;
        if (x.f < fMin) fMin = x.f;
        if (x.f > fMax) fMax = x.f;
        pSum += x.p;
        if (x.p < thr) below++;
        if (i) {
            double dt = x.t - bs[i - 1].t;
            if (dt < dtMin) dtMin = dt;
            if (dt > dtMax) dtMax = dt;
            dtSum += dt;
        }
    }
    double dtMean = n > 1 ? dtSum / (n - 1) : 0;
    Serial.printf("dbg bursts n=%lu span_us=%.0f dt_min=%.1f dt_mean=%.1f dt_max=%.1f p_min=%.3g p_mean=%.3g p_max=%.3g below_thr=%lu f_min=%.0f f_max=%.0f\n",
                  (unsigned long)n, n ? (double)(bs[n - 1].t - bs[0].t) : 0.0, dtMin, dtMean, dtMax, pMin,
                  n ? pSum / n : 0.0f, pMax, (unsigned long)below, fMin, fMax);
    uint32_t gaps = 0;
    Serial.print("dbg gaps(idx:dt_us):");
    for (uint32_t i = 1; i < n; i++) {
        double dt = bs[i].t - bs[i - 1].t;
        if (dt > 1.6 * dtMean) {
            gaps++;
            if (gaps <= 12) Serial.printf(" %lu:%.0f", (unsigned long)i, dt);
        }
    }
    Serial.printf(" total=%lu\n", (unsigned long)gaps);
}

void dumpBursts(const lb::Burst* bs, uint32_t n) {
    Serial.printf("BURST_BEGIN id=%lu n=%lu ts=%.1f fc=%.1f\n", (unsigned long)g_frameId, (unsigned long)n, g_res->tsUs, g_res->fcHz);
    for (uint32_t i = 0; i < n; i++)
        Serial.printf("B,%lu,%.1f,%.0f,%.5g\n", (unsigned long)i, bs[i].t, bs[i].f, bs[i].p);
    Serial.println("BURST_END");
}

constexpr int kStepSym = kLdro ? 4 : 1;
