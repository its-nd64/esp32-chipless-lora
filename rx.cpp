#include "xtensa/hal.h"
#include "atomic"
#include "Arduino.h"
#include "math.h"
#include "stdint.h"
#include "string.h"
#include "stdlib.h"
#include "stdio.h"
#include "ctype.h"
#include "errno.h"
#include "sys/lock.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_private/phy.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "soc/timer_group_reg.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/dport_access.h"
#include "soc/dport_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "math.h"
#include "stddef.h"
#include "stdint.h"
#include "string.h"

namespace lb {

inline float trackGain = 0.1f;
inline bool snapSyms = true;
inline bool gateAttempts = true;
inline bool fastSearch = true;
inline bool burstModel = true;
inline float eraRatio = 1.2f;
inline bool autoEra = true;
inline bool wrapErase = true;
inline bool syncOnly = false;

constexpr int kMaxSym = 840;

struct Burst {
    float t;
    float f;
    float p;
};

struct Params {
    uint8_t sf;
    float bwHz;
    uint8_t preamble;
    uint8_t sync0;
    uint8_t sync1;
    bool ldro;
    float tsLo;
    float tsHi;
    float burstUs;
    float decHz;
};

struct Header {
    uint8_t length;
    uint8_t cr;
    bool crc;
    uint8_t corrected;
};

struct Result {
    bool ok;
    bool headerOk;
    float fcHz;
    float tsUs;
    int symbolCount;
    uint16_t symbols[kMaxSym];
    Header header;
    uint8_t payload[255];
    float thr;
    int firstIdx;
    float tdUs;
    float tdatUs;
    float syncCost0;
    float syncCost;
    float fcMedian;
    int fcCnt;
    int fcM;
    float resSlope;
    float resIcpt;
    int resN;
    uint16_t segN[13];
    float segMean[13];
    float segRms[13];
    uint8_t symK[kMaxSym];
    float symCost[kMaxSym];
    float symCost2[kMaxSym];
    float symFrac[kMaxSym];
    float symBias[kMaxSym];
    float symEst[kMaxSym];
    float snapSx;
    float snapSy;
    int snapN;
    float usedRatio;
};

inline bool symIsBad(const Result* r, int i) { return r->symCost[i] < 0.0f; }

inline int eraCount(const Result* r) {
    int c = 0;
    for (int i = 0; i < r->symbolCount; i++)
        if (symIsBad(r, i)) c++;
    return c;
}

inline unsigned bitOf(unsigned x, unsigned k) { return (x >> k) & 1u; }

inline uint8_t whiteNext(uint8_t x) {
    return (uint8_t)((x << 1) | (((x >> 7) ^ (x >> 5) ^ (x >> 4) ^ (x >> 3)) & 1));
}

inline uint16_t payloadCrc(const uint8_t* p, unsigned n) {
    if (!p || n == 0) return 0;
    uint16_t crc = 0;
    for (unsigned j = 0; j + 2 < n; j++) {
        crc ^= (uint16_t)p[j] << 8;
        for (unsigned b = 0; b < 8; b++) crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    uint16_t hi = n >= 2 ? p[n - 2] : 0;
    return (uint16_t)(crc ^ p[n - 1] ^ (uint16_t)(hi << 8));
}

inline void headerNibbles(unsigned n, unsigned cr, bool crc, uint8_t h[5]) {
    unsigned a = n >> 4, b = n & 15, c = cr * 2 + (crc ? 1 : 0);
    h[0] = a;
    h[1] = b;
    h[2] = c;
    h[3] = bitOf(a, 3) ^ bitOf(a, 2) ^ bitOf(a, 1) ^ bitOf(a, 0);
    unsigned c3 = bitOf(a, 3) ^ bitOf(b, 3) ^ bitOf(b, 2) ^ bitOf(b, 1) ^ bitOf(c, 0);
    unsigned c2 = bitOf(a, 2) ^ bitOf(b, 3) ^ bitOf(b, 0) ^ bitOf(c, 3) ^ bitOf(c, 1);
    unsigned c1 = bitOf(a, 1) ^ bitOf(b, 2) ^ bitOf(b, 0) ^ bitOf(c, 2) ^ bitOf(c, 1) ^ bitOf(c, 0);
    unsigned c0 = bitOf(a, 0) ^ bitOf(b, 1) ^ bitOf(c, 3) ^ bitOf(c, 2) ^ bitOf(c, 1) ^ bitOf(c, 0);
    h[4] = c3 * 8 + c2 * 4 + c1 * 2 + c0;
}

inline uint8_t hammingEnc(unsigned nib, unsigned cr) {
    unsigned a = bitOf(nib, 0), b = bitOf(nib, 1), c = bitOf(nib, 2), d = bitOf(nib, 3);
    if (cr == 1) return (uint8_t)(a * 16 + b * 8 + c * 4 + d * 2 + (a ^ b ^ c ^ d));
    unsigned full = a * 128 + b * 64 + c * 32 + d * 16 + (a ^ b ^ c) * 8 + (b ^ c ^ d) * 4 + (a ^ b ^ d) * 2 + (a ^ c ^ d);
    return (uint8_t)(full >> (4 - cr));
}

inline bool hammingDec(unsigned cw, unsigned era, unsigned cr, uint8_t* nib, unsigned* corrected) {
    unsigned keep = ~era;
    unsigned e = (unsigned)__builtin_popcount(era);
    unsigned dmin = cr < 3 ? 2u : cr;
    if (e >= dmin) return false;
    unsigned t = (dmin - 1u - e) / 2u;
    unsigned best = 99, count = 0, val = 0;
    for (unsigned j = 0; j < 16; j++) {
        unsigned d = (unsigned)__builtin_popcount((cw ^ hammingEnc(j, cr)) & keep);
        if (d < best) {
            best = d;
            count = 1;
            val = j;
        } else if (d == best) {
            count++;
        }
    }
    if (count != 1 || best > t) return false;
    *nib = (uint8_t)val;
    *corrected += best;
    return true;
}

inline unsigned grayIn(unsigned s, unsigned sf) {
    unsigned x = (s + (1u << sf) - 1u) & ((1u << sf) - 1u);
    return x ^ (x >> 1);
}

inline bool decodeBlock(const uint16_t* s, const uint8_t* bad, unsigned rows, unsigned cr, unsigned sf, uint8_t* nib, unsigned* corrected) {
    unsigned mapped[8];
    unsigned era = 0;
    const unsigned mask = (1u << sf) - 1u;
    for (unsigned i = 0; i < 4 + cr; i++) {
        if (bad[i]) era |= 1u << (3u + cr - i);
        if (rows == sf - 2) {
            unsigned r = ((s[i] + 1u) & mask) >> 2;
            mapped[i] = (r ^ (r >> 1)) << 2;
        } else {
            mapped[i] = grayIn(s[i], sf);
        }
    }
    for (unsigned k = 0; k < rows; k++) {
        unsigned cw = 0;
        for (unsigned i = 0; i < 4 + cr; i++) {
            unsigned j = (i + 2 * rows - k - 1) % rows;
            cw = cw * 2 + bitOf(mapped[i], sf - 1 - j);
        }
        if (!hammingDec(cw, era, cr, nib + k, corrected)) return false;
    }
    return true;
}

inline bool decodeHeader(const uint16_t* s, const uint8_t* bad, int count, unsigned sf, Header* h, uint8_t* extra) {
    if (count < 8) return false;
    uint8_t nib[12];
    unsigned corrected = 0;
    if (!decodeBlock(s, bad, sf - 2, 4, sf, nib, &corrected)) return false;
    unsigned length = nib[0] * 16u + nib[1], cr = nib[2] >> 1;
    bool crc = nib[2] & 1;
    if (!length || cr < 1 || cr > 4) return false;
    uint8_t expect[5];
    headerNibbles(length, cr, crc, expect);
    if (memcmp(nib, expect, 5)) return false;
    h->length = (uint8_t)length;
    h->cr = (uint8_t)cr;
    h->crc = crc;
    h->corrected = (uint8_t)corrected;
    for (unsigned i = 5; i < sf - 2; i++) extra[i - 5] = nib[i];
    return true;
}

inline bool decodeCodec(const uint16_t* s, const uint8_t* bad, int count, unsigned sf, bool ldro, Header* h, uint8_t* out, bool* headerOk) {
    uint8_t nibs[560];
    uint8_t extra[8];
    *headerOk = false;
    if (!decodeHeader(s, bad, count, sf, h, extra)) return false;
    *headerOk = true;
    unsigned rows = ldro ? sf - 2 : sf;
    unsigned have = sf - 7, need = h->length * 2u + (h->crc ? 4u : 0u);
    for (unsigned i = 0; i < have; i++) nibs[i] = extra[i];
    unsigned pos = 8;
    unsigned corrected = h->corrected;
    while (have < need) {
        if ((int)(pos + 4 + h->cr) > count) return false;
        if (have + rows > sizeof(nibs)) return false;
        if (!decodeBlock(s + pos, bad + pos, rows, h->cr, sf, nibs + have, &corrected)) return false;
        have += rows;
        pos += 4 + h->cr;
    }
    h->corrected = (uint8_t)corrected;
    uint8_t w = 0xFF;
    for (unsigned j = 0; j < h->length; j++) {
        out[j] = (uint8_t)((nibs[2 * j] + nibs[2 * j + 1] * 16) ^ w);
        w = whiteNext(w);
    }
    if (h->crc) {
        unsigned chk = 0;
        for (unsigned j = 0; j < 4; j++) chk |= (unsigned)nibs[h->length * 2 + j] << (4 * j);
        if (chk != payloadCrc(out, h->length)) return false;
    }
    return true;
}

inline float floorFast(float x) {
    int i = (int)x;
    return (float)(i - (x < (float)i ? 1 : 0));
}

inline float fracf(float x) { return x - floorFast(x); }

inline void snapSymbols(Result* r, int n, unsigned N) {
    while (r->snapN < n) {
        if (!symIsBad(r, r->snapN)) {
            float a = 0.5f * (float)M_PI * (r->symEst[r->snapN] - 1.0f);
            r->snapSx += cosf(a);
            r->snapSy += sinf(a);
        }
        r->snapN++;
    }
    float bias = atan2f(r->snapSy, r->snapSx) * 2.0f / (float)M_PI;
    int mask = (int)N - 1;
    for (int i = 0; i < n; i++) {
        if (symIsBad(r, i)) {
            r->symbols[i] = 0;
            continue;
        }
        int k = (int)floorf((r->symEst[i] - bias - 1.0f) / 4.0f + 0.5f);
        r->symbols[i] = (uint16_t)((k * 4 + 1) & mask);
    }
}

struct BurstTab {
    float c[512];
    float s[512];
    float bw;
    float dec;
};

inline const BurstTab& burstTab(const Params& p) {
    static BurstTab t = {{0}, {0}, 0.0f, 0.0f};
    if (t.bw != p.bwHz || t.dec != p.decHz) {
        for (int i = 0; i < 512; i++) {
            float x = ((float)i + 0.5f) / 512.0f;
            float th = 2.0f * (float)M_PI * p.bwHz * (x - 0.5f) / p.decHz;
            t.c[i] = cosf(th);
            t.s[i] = sinf(th);
        }
        t.bw = p.bwHz;
        t.dec = p.decHz;
    }
    return t;
}

inline float burstPredHz(float sc, float ss, const float* cu, int nc, float off, const BurstTab& t, float decHz) {
    for (int q = 0; q < nc; q++) {
        float x = cu[q] + off;
        if (x >= 1.0f) x -= 1.0f;
        int ix = (int)(x * 512.0f);
        if (ix > 511) ix = 511;
        sc += t.c[ix];
        ss += t.s[ix];
    }
    return atan2f(ss, sc) * decHz / (2.0f * (float)M_PI);
}

inline float wrapHz(float r, float decHz) {
    float x = r * (decHz == 1000000.0f ? 1e-6f : 1.0f / decHz);
    return r - decHz * floorFast(x + 0.5f);
}

inline float frameX(float tau, float T, const Params& p) {
    if (tau < 0.0f) return 0.5f;
    int j = (int)floorf(tau / T);
    float u = tau / T - (float)j;
    float n = (float)(1u << p.sf);
    if (j >= (int)p.preamble + 2) return 1.0f - u;
    float shift = 0;
    if (j == (int)p.preamble) shift = (float)p.sync0 / n;
    else if (j == (int)p.preamble + 1) shift = (float)p.sync1 / n;
    float x = u + shift;
    return x - floorf(x);
}

inline float invSym(float T) { return T == 256.0f ? 0.00390625f : 1.0f / T; }

inline float frameModel(float tau, float T, const Params& p) {
    float x = tau * invSym(T);
    int j = (int)floorFast(x);
    float u = x - (float)j;
    if (j >= p.preamble + 2) return p.bwHz * (0.5f - u);
    if (j == p.preamble) u = fracf(u + (float)p.sync0 / (float)(1u << p.sf));
    else if (j == p.preamble + 1) u = fracf(u + (float)p.sync1 / (float)(1u << p.sf));
    return p.bwHz * (u - 0.5f);
}

inline bool burstOn(const Params& p) { return burstModel && p.burstUs > 0.0f && p.decHz > 0.0f; }

inline __attribute__((optimize("O3"))) float frameRes(float f, float tau, float T, const Params& p) {
    if (!burstOn(p)) return wrapHz(f - frameModel(tau, T, p), p.decHz);
    float hB = 0.5f * p.burstUs;
    float t0 = tau - hB;
    float t1 = tau + hB;
    if (t0 < 0.0f) return wrapHz(f - frameModel(t1 - 0.5f * p.burstUs, T, p), p.decHz);
    float f0 = frameModel(t0, T, p);
    float f1 = frameModel(t1, T, p);
    int j0 = (int)floorFast(t0 * invSym(T));
    int j1 = (int)floorFast(t1 * invSym(T));
    bool down0 = j0 >= (int)p.preamble + 2;
    bool down1 = j1 >= (int)p.preamble + 2;
    if (down0 == down1 && ((!down0 && f1 >= f0) || (down0 && f1 <= f0))) {
        return wrapHz(f - frameModel(tau, T, p), p.decHz);
    }
    float fL = frameModel(t0 + 0.25f * p.burstUs, T, p);
    float fR = frameModel(t1 - 0.25f * p.burstUs, T, p);
    float rL = wrapHz(f - fL, p.decHz);
    float rR = wrapHz(f - fR, p.decHz);
    return fabsf(rL) <= fabsf(rR) ? rL : rR;
}

inline bool frameEnd(float tau, float T, const Params& p) { return tau + 0.5f * p.burstUs >= 12.25f * T; }

inline float quickSelect(float* a, int n, int k) {
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        float pv = a[(lo + hi) / 2];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < pv) i++;
            while (a[j] > pv) j--;
            if (i <= j) {
                float tmp = a[i];
                a[i] = a[j];
                a[j] = tmp;
                i++;
                j--;
            }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else break;
    }
    return a[k];
}

struct SyncFit {
    float cost;
    float ts;
    float fc;
};

inline __attribute__((optimize("O3"))) SyncFit syncSearch(const Burst* b, int n, float centre, float lo, float hi, float step, float T, const Params& p, float* scratch, float clipHz = 3000.0f) {
    SyncFit best = {1e30f, centre, 0};
    const float clip = clipHz * clipHz;
    for (float ts = centre + lo; ts < centre + hi; ts += step) {
        int m = 0;
        for (int i = 0; i < n; i++) {
            float tau = b[i].t - ts;
            if (tau < 0.1f * T) continue;
            if (frameEnd(tau, T, p)) break;
            scratch[m++] = frameRes(b[i].f, tau, T, p);
        }
        if (m < 8) continue;
        float c = quickSelect(scratch, m, m / 2);
        float cost = 0;
        for (int i = 0; i < m; i++) {
            float r = scratch[i] - c;
            float q = r * r;
            cost += q < clip ? q : clip;
        }
        if (cost < best.cost) best = {cost, ts, c};
    }
    return best;
}

inline bool retryDecode(Result* r, int n, const Params& p) {
    static const float ratios[] = {1.0f, 1.1f, 1.35f, 1.5f, 1.8f};
    static uint16_t val[kMaxSym];
    static uint8_t bad[kMaxSym];
    unsigned N = 1u << p.sf;
    float bias = atan2f(r->snapSy, r->snapSx) * 2.0f / (float)M_PI;
    for (float ratio : ratios) {
        for (int i = 0; i < n; i++) {
            float c = r->symCost[i];
            float best = c < 0.0f ? -c - 1.0f : c;
            bad[i] = (r->symCost2[i] <= 0.0f || r->symCost2[i] < ratio * best) ? 1 : 0;
            if (bad[i]) {
                val[i] = 0;
            } else if (snapSyms && p.ldro) {
                int k = (int)floorf((r->symEst[i] - bias - 1.0f) / 4.0f + 0.5f);
                val[i] = (uint16_t)((k * 4 + 1) & (int)(N - 1));
            } else {
                val[i] = (uint16_t)((int)floorf(r->symEst[i] + 0.5f) & (int)(N - 1));
            }
        }
        Header h = {};
        bool hok;
        if (decodeCodec(val, bad, n, p.sf, p.ldro, &h, r->payload, &hok) && h.crc) {
            r->header = h;
            r->usedRatio = ratio;
            return true;
        }
    }
    return false;
}

inline bool decodeFrame(const Burst* b, int n, float powerThreshold, const Params& p, Result* res, float* scratch) {
    memset(res, 0, sizeof(*res));
    unsigned N = 1u << p.sf;
    float T = (float)N / p.bwHz * 1e6f;
    res->thr = powerThreshold;
    int first = -1;
    for (int i = 0; i < n; i++)
        if (b[i].p > powerThreshold) {
            first = i;
            break;
        }
    res->firstIdx = first;
    if (first < 0) return false;
    float td = b[first].t;
    res->tdUs = td;
    float cs = (p.tsHi - p.tsLo) > 500.0f ? 8.0f : 1.0f;
    SyncFit s = syncSearch(b, n, td, p.tsLo, p.tsHi, cs, T, p, scratch, 20000.0f);
    if (s.cost >= 1e29f) return false;
    if (cs > 1.0f) s = syncSearch(b, n, s.ts, -cs, cs + 1.0f, 1.0f, T, p, scratch, 6000.0f);
    res->syncCost0 = s.cost;
    s = syncSearch(b, n, s.ts, -2.0f, 2.0f, 0.25f, T, p, scratch, 3000.0f);
    res->syncCost = s.cost;
    int m = 0;
    for (int i = 0; i < n; i++) {
        float tau = b[i].t - s.ts;
        if (tau < 0.1f * T || frameEnd(tau, T, p)) continue;
        scratch[m++] = frameRes(b[i].f, tau, T, p);
    }
    res->fcM = m;
    if (m < 8) return false;
    float c = quickSelect(scratch, m, m / 2);
    float acc = 0;
    int cnt = 0;
    for (int i = 0; i < m; i++)
        if (fabsf(scratch[i] - c) < 4000.0f) {
            acc += scratch[i];
            cnt++;
        }
    float fc = cnt ? acc / cnt : c;
    for (int i = 0; i < m; i++) scratch[i] = fabsf(scratch[i] - c);
    float sigma = 1.4826f * quickSelect(scratch, m, m / 2);
    float symClipHz = fminf(fmaxf(3.0f * sigma, 3000.0f), 9000.0f);
    res->fcHz = fc;
    res->tsUs = s.ts;
    res->fcMedian = c;
    res->fcCnt = cnt;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    int rn = 0;
    for (int i = 0; i < n; i++) {
        float tau = b[i].t - s.ts;
        if (tau < 0.1f * T || frameEnd(tau, T, p)) continue;
        int j = (int)(tau / T);
        if (j > 12) j = 12;
        float r = frameRes(b[i].f - fc, tau, T, p);
        res->segN[j]++;
        res->segMean[j] += r;
        res->segRms[j] += r * r;
        double x = tau / T;
        sx += x;
        sy += r;
        sxx += x * x;
        sxy += x * r;
        rn++;
    }
    for (int j = 0; j < 13; j++) {
        if (res->segN[j]) {
            res->segMean[j] /= (float)res->segN[j];
            res->segRms[j] = sqrtf(res->segRms[j] / (float)res->segN[j]);
        }
    }
    res->resN = rn;
    double den = (double)rn * sxx - sx * sx;
    if (rn > 2 && den > 1e-9) {
        res->resSlope = (float)(((double)rn * sxy - sx * sy) / den);
        res->resIcpt = (float)((sy - (double)res->resSlope * sx) / rn);
    }
    float tdat = s.ts + 12.25f * T;
    res->tdatUs = tdat;
    if (syncOnly) return false;
    const float clip = symClipHz * symClipHz;
    const float hB = 0.5f * p.burstUs;
    const bool bm = burstModel && p.burstUs > 0.0f && p.decHz > 0.0f;
    int idx = 0;
    while (idx < n && b[idx].t + hB < tdat) idx++;
    int sym = 0;
    int maxSym = (int)(sizeof(res->symbols) / sizeof(res->symbols[0]));
    float costs[256];
    bool diag = N <= 256;
    int totalSyms = 0;
    int gapRun = 0;
    uint8_t bad[sizeof(res->symbols) / sizeof(res->symbols[0])];
    const int maxGap = 6;
    const float tEnd = b[n - 1].t;
    while (sym < maxSym) {
        float w0 = tdat + sym * T, w1 = w0 + T;
        if (w0 >= tEnd) break;
        int a = idx;
        while (a < n && b[a].t + hB < w0) a++;
        int e = a;
        float psum = 0;
        while (e < n && b[e].t + hB < w1) {
            psum += b[e].p;
            e++;
        }
        int k = e - a;
        idx = a;
        bool weak = k < 1 || psum / (float)k < powerThreshold * 0.5f;
        if (weak) {
            if (++gapRun > maxGap) break;
            res->symK[sym] = (uint8_t)(k > 255 ? 255 : k);
            res->symCost[sym] = -1.0f;
            bad[sym] = 1;
            res->symbols[sym++] = 0;
            res->symbolCount = sym;
        } else {
            gapRun = 0;
            float bestCost = 1e30f;
            unsigned bestS = 0;
            float cb[96], cc[96];
            int kk = k > 96 ? 96 : k;
            const int kb = k > 32 ? 32 : k;
            float bu[32], bf[32], bFracIn[32], bPrevF[32];
            bool bHasPrev[32];
            const float du = hB / T;
            if (bm) {
                for (int i = 0; i < kb; i++) {
                    float bt = b[a + i].t;
                    float t0 = bt - hB;
                    float t1 = bt + hB;
                    bf[i] = b[a + i].f - fc;
                    if (t0 >= w0) {
                        bu[i] = (bt - w0) / T;
                        bFracIn[i] = 1.0f;
                        bHasPrev[i] = false;
                        bPrevF[i] = 0.0f;
                    } else {
                        bFracIn[i] = (t1 - w0) / p.burstUs;
                        bu[i] = 0.5f * (t1 - w0) / T;
                        if (sym == 0) {
                            bHasPrev[i] = true;
                            bPrevF[i] = frameModel(0.5f * (t0 + w0) - s.ts, T, p);
                        } else if (!bad[sym - 1]) {
                            bHasPrev[i] = true;
                            float uPrev = 0.5f * ((t0 - (w0 - T)) + T) / T;
                            bPrevF[i] = p.bwHz * (fracf(uPrev + (float)res->symbols[sym - 1] / (float)N) - 0.5f);
                        } else {
                            bHasPrev[i] = false;
                            bPrevF[i] = 0.0f;
                        }
                    }
                }
            }
            if (fastSearch) {
                for (int i = 0; i < kk; i++) {
                    cb[i] = fracf((b[a + i].t - w0) / T);
                    cc[i] = b[a + i].f - fc + 0.5f * p.bwHz;
                }
            }
            bool wrapAmbig = false;
            for (unsigned sv = 0; sv < N; sv++) {
                float cost = 0;
                float off = (float)sv / (float)N;
                if (bm) {
                    for (int i = 0; i < kb; i++) {
                        float r;
                        if (bFracIn[i] >= 1.0f) {
                            float x0 = fracf(bu[i] - du + off);
                            float x1 = fracf(bu[i] + du + off);
                            if (x0 <= x1) {
                                float fp = p.bwHz * (fracf(bu[i] + off) - 0.5f);
                                r = wrapHz(bf[i] - fp, p.decHz);
                            } else {
                                float wL = (1.0f - x0) / (2.0f * du);
                                float fpL = p.bwHz * (0.5f * (x0 + 1.0f) - 0.5f);
                                float fpR = p.bwHz * (0.5f * x1 - 0.5f);
                                float rL = wrapHz(bf[i] - fpL, p.decHz);
                                float rR = wrapHz(bf[i] - fpR, p.decHz);
                                if (wL > 0.75f) r = rL;
                                else if (wL < 0.25f) r = rR;
                                else r = fabsf(rL) <= fabsf(rR) ? rL : rR;
                            }
                        } else {
                            float fp = p.bwHz * (fracf(bu[i] + off) - 0.5f);
                            float rCurr = wrapHz(bf[i] - fp, p.decHz);
                            if (bFracIn[i] >= 0.80f) {
                                r = rCurr;
                            } else if (bHasPrev[i]) {
                                float rPrev = wrapHz(bf[i] - bPrevF[i], p.decHz);
                                if (bFracIn[i] <= 0.35f) {
                                    r = (kb > 1) ? 0.0f : rCurr;
                                } else {
                                    r = fabsf(rCurr) <= fabsf(rPrev) ? rCurr : rPrev;
                                }
                            } else {
                                r = (kb > 1 && bFracIn[i] <= 0.35f) ? 0.0f : rCurr;
                            }
                        }
                        float q = r * r;
                        cost += q < clip ? q : clip;
                    }
                } else if (fastSearch) {
                    for (int i = 0; i < kk; i++) {
                        float x = cb[i] + off;
                        if (x >= 1.0f) x -= 1.0f;
                        float r = wrapHz(cc[i] - p.bwHz * x, p.decHz);
                        float q = r * r;
                        cost += q < clip ? q : clip;
                    }
                } else {
                    for (int i = a; i < e; i++) {
                        float u = (b[i].t - w0) / T + off;
                        float r = wrapHz(b[i].f - fc - p.bwHz * (fracf(u) - 0.5f), p.decHz);
                        float q = r * r;
                        cost += q < clip ? q : clip;
                    }
                }
                if (diag) costs[sv] = cost;
                if (cost < bestCost) {
                    bestCost = cost;
                    bestS = sv;
                }
            }
            float second = bestCost;
            float frac = 0;
            if (diag) {
                second = 1e30f;
                for (unsigned sv = 0; sv < N; sv++) {
                    unsigned d = sv > bestS ? sv - bestS : bestS - sv;
                    if (N - d < d) d = N - d;
                    if (d >= 3 && costs[sv] < second) second = costs[sv];
                }
                float cm = costs[(bestS + N - 1) % N];
                float cp = costs[(bestS + 1) % N];
                float dn = cm - 2.0f * bestCost + cp;
                if (dn > 1e-6f) frac = 0.5f * (cm - cp) / dn;
                if (frac > 1.0f) frac = 1.0f;
                if (frac < -1.0f) frac = -1.0f;
            }
            if (bm && kb == 1 && bFracIn[0] >= 1.0f) {
                float off = (float)bestS / (float)N;
                float x0 = fracf(bu[0] - du + off);
                float x1 = fracf(bu[0] + du + off);
                if (x0 > x1) {
                    float wL = (1.0f - x0) / (2.0f * du);
                    if (wL >= 0.15f && wL <= 0.85f) wrapAmbig = true;
                }
            }
            bool eraSym = (wrapErase && wrapAmbig) || (diag && eraRatio > 0.0f && second < eraRatio * bestCost);
            if (bm && trackGain > 0.0f && !eraSym) {
                float off = (float)bestS / (float)N;
                float bsum = 0;
                int bn = 0;
                for (int i = 0; i < kb; i++) {
                    if (bFracIn[i] < 1.0f) continue;
                    float x0 = fracf(bu[i] - du + off);
                    float x1 = fracf(bu[i] + du + off);
                    if (x0 > x1) continue;
                    float fp = p.bwHz * (fracf(bu[i] + off) - 0.5f);
                    float r = wrapHz(bf[i] - fp, p.decHz);
                    if (fabsf(r) < 2000.0f) {
                        bsum += r;
                        bn++;
                    }
                }
                if (bn >= 1) fc += 0.5f * trackGain * (bsum / (float)bn);
            } else if (!bm && trackGain > 0.0f && !eraSym) {
                float off = (float)bestS / (float)N;
                float bsum = 0;
                int bn = 0;
                for (int i = a; i < e; i++) {
                    float u = (b[i].t - w0) / T + off;
                    float r = wrapHz(b[i].f - fc - p.bwHz * (fracf(u) - 0.5f), p.decHz);
                    if (fabsf(r) < 2000.0f) {
                        bsum += r;
                        bn++;
                    }
                }
                if (bn >= 4) fc += trackGain * (bsum / (float)bn);
            }
            float bias = 0;
            if (bm) {
                float off = (float)bestS / (float)N;
                for (int i = 0; i < kb; i++) {
                    float fp = p.bwHz * (fracf(bu[i] + off) - 0.5f);
                    bias += wrapHz(bf[i] - fp, p.decHz);
                }
                bias /= (float)kb;
            } else {
                float off = (float)bestS / (float)N;
                for (int i = a; i < e; i++) {
                    float u = (b[i].t - w0) / T + off;
                    bias += wrapHz(b[i].f - fc - p.bwHz * (fracf(u) - 0.5f), p.decHz);
                }
                bias /= (float)k;
            }
            res->symK[sym] = (uint8_t)(k > 255 ? 255 : k);
            res->symCost[sym] = eraSym ? -(bestCost + 1.0f) : bestCost;
            res->symCost2[sym] = second;
            res->symFrac[sym] = frac;
            res->symBias[sym] = bias;
            res->symEst[sym] = (float)bestS + frac;
            bad[sym] = eraSym ? 1 : 0;
            res->symbols[sym++] = (uint16_t)bestS;
            res->symbolCount = sym;
        }
        if (sym >= 8) {
            if (gateAttempts && totalSyms) {
                if (sym < totalSyms) continue;
                if (sym > totalSyms + 4) break;
            }
            if (snapSyms && p.ldro) snapSymbols(res, sym, N);
            bool hok;
            if (decodeCodec(res->symbols, bad, sym, p.sf, p.ldro, &res->header, res->payload, &hok)) {
                res->ok = true;
                res->headerOk = true;
                res->usedRatio = eraRatio;
                return true;
            }
            if (autoEra && N <= 256 && retryDecode(res, sym, p)) {
                res->ok = true;
                res->headerOk = true;
                return true;
            }
            res->headerOk = hok;
            if (hok && gateAttempts && !totalSyms) {
                unsigned rows = p.ldro ? p.sf - 2u : (unsigned)p.sf;
                unsigned have = p.sf - 7u;
                unsigned need = res->header.length * 2u + (res->header.crc ? 4u : 0u);
                unsigned blocks = need > have ? (need - have + rows - 1u) / rows : 0u;
                totalSyms = 8 + (int)(blocks * (4u + res->header.cr));
            }
        }
    }
    return false;
}

}

SOC_RESERVE_MEMORY_REGION(0x3ffe8000, 0x3fff8000, esp32_rf_dump);

extern "C" {
unsigned ram_chip_i2c_readReg(unsigned, unsigned, unsigned);
void ram_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
void rom_pbus_workmode(void);
void rom_pbus_xpd_rx_on(int);
void rom_pbus_xpd_tx_off(void);
void rom_set_rxclk_en(int);
void set_chanfreq(unsigned mhz, unsigned mode);
void rom_set_rf_freq_offset(unsigned crystal, unsigned mhz, int offset);
void set_rx_gain_table(unsigned mhz, unsigned mode);
extern uint32_t chip7_sleep_params[];
}

static inline __attribute__((always_inline)) uint32_t regRead(uint32_t r) { return *(volatile uint32_t*)r; }
static inline __attribute__((always_inline)) void regWrite(uint32_t r, uint32_t v) { *(volatile uint32_t*)r = v; }
static inline __attribute__((always_inline)) void regSetBit(uint32_t r, uint32_t b) { regWrite(r, regRead(r) | b); }
static inline __attribute__((always_inline)) void regClrBit(uint32_t r, uint32_t b) { regWrite(r, regRead(r) & ~b); }

namespace {

constexpr uint8_t kSF = 7;
constexpr uint32_t kBwHz = 500000;
constexpr uint8_t kPreamble = 8;
constexpr uint16_t kSync0 = 8;
constexpr uint16_t kSync1 = 16;
constexpr bool kLdro = true;

struct SfRow {
    uint8_t sf;
    uint16_t bins;
    bool ldro;
    uint8_t hdrRows;
    uint8_t payRows;
    uint8_t payRowsLdro;
};

constexpr SfRow kSfTable[8] = {
    {5, 32, false, 3, 5, 3},
    {6, 64, false, 4, 6, 4},
    {7, 128, false, 5, 7, 5},
    {8, 256, false, 6, 8, 6},
    {9, 512, false, 7, 9, 7},
    {10, 1024, false, 8, 10, 8},
    {11, 2048, true, 9, 11, 9},
    {12, 4096, true, 10, 12, 10},
};

constexpr const SfRow& sfRow(uint8_t sf) { return kSfTable[sf - 5]; }
constexpr uint32_t sfSymNs(uint8_t sf) { return (uint32_t)(((uint64_t)1 << sf) * 1000000000ull / kBwHz); }

static_assert(kSF >= 5 && kSF <= 12, "sf 5..12");
static_assert(sfRow(kSF).sf == kSF && sfRow(kSF).bins == (1u << kSF), "sf table");

constexpr float kFs = 16e6f;
constexpr uint32_t kRateBits = BIT(16);
constexpr uint32_t kBurstN = 512;
constexpr uint32_t kDec = 16;
constexpr uint32_t kMixN = 8;
constexpr uint32_t kGroups = kBurstN / kDec;
constexpr float kDecRate = 1e6f;
static_assert(kBurstN % kDec == 0, "burst");
static_assert(kDec % kMixN == 0, "mix");
constexpr uint32_t kLoMhz = 2435;
constexpr bool kInvert = false;
constexpr bool kNegQ = true;
constexpr int kManualGain = 60;
constexpr uint32_t kPostUs = 2;
constexpr uint32_t kCapTimeoutUs = 500;

constexpr uint32_t kDumpCtrl = 0x60033d90u;
constexpr uint32_t kDumpStatus = 0x60033d94u;
constexpr uint32_t kDumpBytes = 0x60033dc4u;
constexpr uint32_t kRxGain = 0x3ff5c02cu;
constexpr uintptr_t kSamplesAddr = 0x3ffe8000u;
constexpr unsigned kLoBlock = 0x65;
constexpr unsigned kLoHost = 4;
constexpr unsigned kLoReg = 0;
constexpr unsigned kLoMask = 0x10;

constexpr uint32_t kCap = 6144;
constexpr uint32_t kScratchN = 1200;
constexpr uint32_t kStageMax = 720;
constexpr uint32_t kBootBursts = 24;
constexpr float kBootPMin = 5.0f;
constexpr uint32_t kBootTrim = 2;
constexpr uint32_t kAgcPeriodMs = 5000;
constexpr float kAgcStepRatio = 1.26f;
constexpr float kRssiOffsetDb = 0.0f;
constexpr int kAgcSeedMax = 6;
constexpr int kAgcDeadStep = 4;
constexpr uint32_t kBootMsgMs = 2000;
constexpr float kTrigDevHz = 8000.0f;
constexpr float kParkDevHz = 3000.0f;
constexpr float kEndDevHz = 5000.0f;
constexpr uint32_t kTrigRun = 3;
constexpr uint32_t kEndRun = 20;
constexpr uint32_t kMinBursts = 60;
constexpr uint32_t kHistBins = 64;
constexpr uint32_t kPulseWin = 4096;
constexpr float kPulseRatio = 8.0f;
constexpr float kPulseTsLo = 250.0f;
constexpr float kPulseTsHi = 900.0f;
constexpr uint32_t kStatusMs = 5000;
constexpr uint32_t kDecStack = 16384;
constexpr UBaseType_t kDecPrio = 1;
constexpr BaseType_t kDecCore = 0;

enum State { kBoot, kIdle, kRec };

struct Pending {
    double t;
    float f;
    float p;
};

struct Job {
    lb::Burst* b;
    uint32_t n;
    uint32_t rec;
    uint32_t quiet;
    float thr;
    float pp;
    float fc;
    float ps;
    float pn;
    float pk;
    int gain;
    uint32_t frameId;
    const char* why;
    uint32_t iqBank;
    uint32_t iqN;
    uint32_t stride;
    float trigRel;
    float recMs;
    float lagMs;
    double baseUs;
    int64_t finishUs;
};

struct LoPlan {
    unsigned mhz;
    int offsetKhz;
    bool alternate;
};

const volatile uint32_t* const kSamples = (const volatile uint32_t*)kSamplesAddr;

lb::Params g_prm = {kSF, kBwHz, kPreamble, kSync0, kSync1, kLdro, kPulseTsLo, kPulseTsHi, kBurstN / kFs * 1e6f, kDecRate};
lb::Burst* g_bursts = nullptr;
lb::Burst* g_burstsAlt = nullptr;
Job g_job;
volatile bool g_decBusy = false;
TaskHandle_t g_decTask = nullptr;
volatile uint32_t g_drops = 0;
uint32_t g_lastGainFix = 0;
uint32_t g_deadTries = 0;
volatile bool g_terse = true;
float* g_scratch = nullptr;
lb::Result* g_res = nullptr;

float g_ec[kDec];
float g_es[kDec];

State g_state = kBoot;
uint32_t g_bootN = 0;
uint32_t g_bootRej = 0;
uint32_t g_offCnt = 0;
uint32_t g_lastBootWait = 0;
uint32_t g_lastRejMsg = 0;
float g_bootF[kBootBursts];
float g_bootP[kBootBursts];
float g_fc = 0;
float g_pp = 0;
float g_pn = 0;
float g_thr = 0;
uint32_t g_hist[kHistBins];
uint32_t g_histN = 0;
uint32_t g_run = 0;
Pending g_pend[kTrigRun];
uint32_t g_recCount = 0;
uint32_t g_quiet = 0;
double g_baseUs = 0;

uint32_t g_cpuMHz = 240;
uint32_t g_lastCyc = 0;
double g_hiCyc = 0;
double g_lastT = 0;
double g_dtSum = 0;
uint32_t g_dtN = 0;
double g_procSum = 0;
uint32_t g_procN = 0;
uint32_t g_framesOk = 0;
uint32_t g_framesBad = 0;
uint32_t g_capFail = 0;
uint32_t g_lastStatus = 0;
uint32_t g_lastFailMsg = 0;
bool g_ready = false;
unsigned g_freqMhz = kLoMhz;

uint16_t g_exp[900];
char g_expText[64];
bool g_expSet = false;
bool g_dumpNext = false;
bool g_dumpAll = false;
bool g_dumpRawNext = false;
bool g_dumpRawAll = false;
bool g_symTable = false;
int g_manualGain = kManualGain;
bool g_agcOn = true;
bool g_agcSeed = true;
int g_agcGMin = 50;
int g_agcGMax = 75;
int g_agcCeil = 75;
float g_agcLo = 1000.0f;
float g_agcHi = 2500.0f;
float g_agcUpPrev = 0.0f;
int g_agcDir = 0;
int g_agcHits = 0;
uint32_t g_agcLast = 0;
volatile bool g_agcMsgPending = false;
volatile int g_agcMsgGain = 0;
volatile int g_agcMsgWhy = 0;
volatile float g_agcMsgPp = 0;
uint32_t g_frameId = 0;
uint32_t g_lastN = 0;
bool g_haveN = false;
uint32_t g_errHist[11];
double g_errSum = 0;
double g_errSq = 0;
uint32_t g_errCnt = 0;
uint32_t g_hdrOk = 0;
uint32_t g_shortFrames = 0;
uint32_t g_falseTrig = 0;
uint32_t g_capEnds = 0;
double g_nMean = 0;
double g_nM2 = 0;
uint32_t g_nN = 0;
double g_pSum = 0;
double g_dtMin = 1e9;
double g_dtMax = 0;
double g_dtLongMax = 0;
uint32_t g_dtLongN = 0;
double g_procMax = 0;
double g_capSum = 0;
uint32_t g_capMax = 0;
uint32_t g_capN = 0;
uint32_t g_lastRes = 0;
uint32_t g_rateBitsCur = kRateBits;
uint32_t g_capTimeoutCur = kCapTimeoutUs;
uint32_t g_capDoneCyc = 0;
volatile uint32_t g_capReqN = 0;
volatile uint32_t g_capReqRb = 0;
uint32_t g_lastSt = 0;
char g_cmd[96];
size_t g_cmdLen = 0;
char g_cmdRun[96];
volatile bool g_cmdReady = false;

unsigned grayInv(unsigned x) {
    unsigned b = x;
    for (unsigned k = 1; (x >> k); k++) b ^= x >> k;
    return b;
}

unsigned grayOut(unsigned x, unsigned sf) {
    unsigned b = x;
    for (unsigned k = 1; (x >> k); k++) b ^= x >> k;
    return (b + 1) & ((1u << sf) - 1);
}

void encodeBlock(const uint8_t* nibs, unsigned rows, unsigned cr, unsigned sf, bool header, uint16_t* out) {
    uint8_t c[12];
    for (unsigned j = 0; j < rows; j++) c[j] = lb::hammingEnc(nibs[j], cr);
    for (unsigned i = 0; i < 4 + cr; i++) {
        unsigned s = 0;
        for (unsigned j = 0; j < rows; j++) {
            unsigned k = (i + rows * 2 - j - 1) % rows;
            s = s * 2 + lb::bitOf(c[k], 3 + cr - i);
        }
        if (rows == sf - 2) out[i] = (uint16_t)((4u * grayInv(s) + 1u) & ((1u << sf) - 1u));
        else out[i] = (uint16_t)grayOut(s, sf);
    }
}

int loraEncode(const uint8_t* payload, unsigned n, unsigned sf, unsigned cr, bool crc, bool ldro, uint16_t* syms, int maxSyms) {
    if (n < 1 || n > 255 || cr < 1 || cr > 4 || sf < 7 || sf > 12) return -1;
    uint8_t nibs[520];
    unsigned cnt = 0;
    uint8_t w = 0xFF;
    for (unsigned j = 0; j < n; j++) {
        uint8_t x = payload[j] ^ w;
        w = lb::whiteNext(w);
        nibs[cnt++] = x & 15;
        nibs[cnt++] = x >> 4;
    }
    if (crc) {
        unsigned chk = lb::payloadCrc(payload, n);
        for (unsigned j = 0; j < 4; j++) nibs[cnt++] = (chk >> (4 * j)) & 15;
    }
    unsigned hrows = sf - 2;
    unsigned take = hrows - 5;
    unsigned avail = cnt < take ? cnt : take;
    uint8_t first[12];
    memset(first, 0, sizeof(first));
    lb::headerNibbles(n, cr, crc, first);
    memcpy(first + 5, nibs, avail);
    if (maxSyms < 8) return -1;
    encodeBlock(first, hrows, 4, sf, true, syms);
    int ns = 8;
    unsigned rows = ldro ? sf - 2 : sf;
    unsigned start = take < cnt ? take : cnt;
    unsigned restN = cnt - start;
    unsigned padded = ((restN + rows - 1) / rows) * rows;
    for (unsigned j = 0; j < padded; j += rows) {
        uint8_t blk[12];
        for (unsigned r = 0; r < rows; r++) {
            unsigned idx = start + j + r;
            blk[r] = idx < cnt ? nibs[idx] : 0;
        }
        if (ns + (int)(4 + cr) > maxSyms) return -1;
        encodeBlock(blk, rows, cr, sf, false, syms + ns);
        ns += 4 + cr;
    }
    return ns;
}

int circErr(int rx, int ex, int N) {
    int e = (rx - ex) % N;
    if (e < 0) e += N;
    if (e >= N / 2) e -= N;
    return e;
}


LoPlan loPlan(unsigned mhz) {
    bool alt = mhz >= 1842 && mhz < 2210;
    unsigned khz = mhz * (alt ? 1200u : 1000u);
    return {khz / 1000u, (int)(khz % 1000u), alt};
}

bool loSelect(bool alternate) {
    unsigned old = ram_chip_i2c_readReg(kLoBlock, kLoHost, kLoReg);
    unsigned value = (old & ~kLoMask) | (alternate ? kLoMask : 0u);
    if (value != old) ram_chip_i2c_writeReg(kLoBlock, kLoHost, kLoReg, value);
    return value != old;
}

void directRetune(const LoPlan& plan) {
    unsigned xtal = rtc_clk_xtal_freq_get();
    unsigned cap = ram_chip_i2c_readReg(0x62, 1, 0);
    ram_chip_i2c_writeReg(0x62, 1, 0, cap & ~0x80u);
    rom_set_rf_freq_offset(xtal == 26 ? 1 : xtal == 24 ? 2 : 0, plan.mhz, (plan.offsetKhz * 1024 + 500) / 1000);
}

void rxRecalibrate(unsigned mhz) {
    _lock_t lock = phy_get_lock();
    _lock_acquire(&lock);
    regClrBit(kRxGain, BIT(23));
    LoPlan plan = loPlan(mhz);
    directRetune(plan);
    loSelect(plan.alternate);
    chip7_sleep_params[0] &= ~0x20320u;
    set_rx_gain_table(plan.mhz, 0);
    _lock_release(&lock);
}

void applyGain() {
    uint32_t gain = regRead(kRxGain);
    if (g_manualGain < 0)
        regClrBit(kRxGain, BIT(23));
    else
        regWrite(kRxGain, (gain & 0x7fffffu) | ((uint32_t)g_manualGain << 24) | BIT(23));
}

void tuneRx(unsigned mhz) {
    rxRecalibrate(mhz);
    LoPlan plan = loPlan(mhz);
    loSelect(false);
    bool channel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) directRetune(plan);
}

void prepareRx() {
    tuneRx(g_freqMhz);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    applyGain();
    if (loSelect(loPlan(g_freqMhz).alternate)) esp_rom_delay_us(3000);
}

bool rxInit() {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        e = nvs_flash_init();
    }
    if (e != ESP_OK) return false;
    e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return false;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK) return false;
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK) return false;
    if (esp_wifi_set_mode(WIFI_MODE_NULL) != ESP_OK) return false;
    if (esp_wifi_start() != ESP_OK) return false;
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_wifi_set_promiscuous(true) != ESP_OK) return false;
    if (esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
    prepareRx();
    return true;
}

bool captureBurst(uint32_t n, uint32_t* startCyc) {
    uint32_t owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
    uint32_t bytes = regRead(kDumpBytes);
    regWrite(kDumpCtrl, 0);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, (owner & ~DPORT_MAC_DUMP_MODE_M) | (3u << DPORT_MAC_DUMP_MODE_S));
    regWrite(kDumpBytes, 0x03020100u);
    regWrite(kDumpCtrl, n | BIT(31) | g_rateBitsCur);
    uint32_t t0 = esp_cpu_get_cycle_count();
    regSetBit(kDumpCtrl, BIT(19));
    regClrBit(kDumpCtrl, BIT(19));
    uint32_t limit = g_capTimeoutCur * g_cpuMHz;
    while (!(regRead(kDumpCtrl) & BIT(18))) {
        if (esp_cpu_get_cycle_count() - t0 > limit) break;
    }
    g_capDoneCyc = esp_cpu_get_cycle_count();
    uint32_t result = regRead(kDumpCtrl);
    uint32_t status = regRead(kDumpStatus);
    g_lastRes = result;
    g_lastSt = status;
    regWrite(kDumpCtrl, 0);
    if (kPostUs) esp_rom_delay_us(kPostUs);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
    regWrite(kDumpBytes, bytes);
    *startCyc = t0;
    return (result & BIT(18)) && (status & 0x7fff) == n;
}

double unwrapUs(uint32_t c) {
    if (c < g_lastCyc) g_hiCyc += 4294967296.0;
    g_lastCyc = c;
    return (g_hiCyc + (double)c) / (double)g_cpuMHz;
}

constexpr uint32_t kCohMax = 256;
volatile bool g_cohOn = false;
uint32_t g_cohTarget = 0;
uint32_t g_cohK = 0;
float g_cohSr = 0;
float g_cohSi = 0;
float g_cohF = 0;
double g_cohT[kCohMax];
float g_cohPh[kCohMax];
float g_cohFr[kCohMax];
float g_cohP[kCohMax];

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
constexpr int kCand = (1 << kSF) / kStepSym;
constexpr int kSymOff = kLdro ? 1 : 0;
constexpr uint32_t kDcFft = 64;
static_assert(kSF == 7 && kBwHz == 500000 && kLdro, "dechirp decoder supports sf7 bw500k ldro");
constexpr int kDcMaxSym = lb::kMaxSym;
DRAM_ATTR float g_dcWr[kDcFft];
DRAM_ATTR float g_dcWi[kDcFft];
constexpr uint32_t kNco = 1024;
float g_nco[kNco + kNco / 4];
uint8_t g_rev32[32];
int g_dcMode = 1;
bool g_cmp = false;
uint32_t g_cmpBoth = 0;
uint32_t g_cmpOld = 0;
uint32_t g_cmpDc = 0;
uint32_t g_cmpNone = 0;

enum { kPfDet, kPfCoarse, kPfFine, kPfPre, kPfMix, kPfFft, kPfCand, kPfLlr, kPfSoft, kPfHard, kPfN };
uint32_t g_pf[kPfN];
uint32_t g_pfPass = 0;
uint32_t g_pfSym = 0;
uint32_t g_pfBurst = 0;

inline __attribute__((always_inline)) uint32_t pfNow() {
#ifdef __XTENSA__
    uint32_t c;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(c));
    return c;
#else
    return 0;
#endif
}

inline __attribute__((always_inline)) void pfAdd(int k, uint32_t* t) {
    uint32_t n = pfNow();
    g_pf[k] += n - *t;
    *t = n;
}

struct DcSeg {
    int lo;
    int hi;
    float d;
};

constexpr float kQ = 1.0f / 16384.0f;
DRAM_ATTR int16_t g_ncoI[kNco + kNco / 4];
uint8_t g_hamTab[5][16];

inline uint32_t phaseStep(float cyc) {
    cyc -= floorf(cyc + 0.5f);
    return (uint32_t)(int32_t)(cyc * 2147483648.0f) << 1;
}

inline __attribute__((always_inline)) void mixOne(const int8_t* v, int m, uint32_t ph, int32_t* r, int32_t* i) {
    uint32_t k = ph >> 22;
    int32_t c = g_ncoI[k + kNco / 4];
    int32_t s = g_ncoI[k];
    int32_t x = v[2 * m];
    int32_t y = v[2 * m + 1];
    *r = x * c + y * s;
    *i = y * c - x * s;
}

inline __attribute__((always_inline)) void mix4(const int8_t* v, int m, uint32_t* ph, uint32_t* inc, uint32_t dinc, float* re, float* im,
                                                float* tr, float* ti) {
    uint32_t p = *ph;
    uint32_t n = *inc;
    int32_t r0, i0, r1, i1, r2, i2, r3, i3;
    mixOne(v, m + 0, p, &r0, &i0);
    p += n;
    n += dinc;
    mixOne(v, m + 1, p, &r1, &i1);
    p += n;
    n += dinc;
    mixOne(v, m + 2, p, &r2, &i2);
    p += n;
    n += dinc;
    mixOne(v, m + 3, p, &r3, &i3);
    p += n;
    n += dinc;
    float rr0 = (float)r0 * kQ, ii0 = (float)i0 * kQ;
    float rr1 = (float)r1 * kQ, ii1 = (float)i1 * kQ;
    float rr2 = (float)r2 * kQ, ii2 = (float)i2 * kQ;
    float rr3 = (float)r3 * kQ, ii3 = (float)i3 * kQ;
    re[m + 0] = rr0;
    im[m + 0] = ii0;
    tr[m + 0] = rr0 * g_dcWr[m + 0] - ii0 * g_dcWi[m + 0];
    ti[m + 0] = rr0 * g_dcWi[m + 0] + ii0 * g_dcWr[m + 0];
    re[m + 1] = rr1;
    im[m + 1] = ii1;
    tr[m + 1] = rr1 * g_dcWr[m + 1] - ii1 * g_dcWi[m + 1];
    ti[m + 1] = rr1 * g_dcWi[m + 1] + ii1 * g_dcWr[m + 1];
    re[m + 2] = rr2;
    im[m + 2] = ii2;
    tr[m + 2] = rr2 * g_dcWr[m + 2] - ii2 * g_dcWi[m + 2];
    ti[m + 2] = rr2 * g_dcWi[m + 2] + ii2 * g_dcWr[m + 2];
    re[m + 3] = rr3;
    im[m + 3] = ii3;
    tr[m + 3] = rr3 * g_dcWr[m + 3] - ii3 * g_dcWi[m + 3];
    ti[m + 3] = rr3 * g_dcWi[m + 3] + ii3 * g_dcWr[m + 3];
    *ph = p;
    *inc = n;
}

void dcInit() {
    for (uint32_t i = 0; i < kDcFft; i++) {
        float a = -2.0f * (float)M_PI * (float)i / (float)kDcFft;
        g_dcWr[i] = cosf(a);
        g_dcWi[i] = sinf(a);
    }
    for (uint32_t i = 0; i < kNco + kNco / 4; i++) g_nco[i] = sinf(2.0f * (float)M_PI * (float)i / (float)kNco);
    for (uint32_t i = 0; i < kNco + kNco / 4; i++) g_ncoI[i] = (int16_t)lrintf(g_nco[i] * 16384.0f);
    for (uint32_t i = 0; i < 32; i++) {
        uint32_t r = 0;
        for (uint32_t b = 0; b < 5; b++)
            if (i & (1u << b)) r |= 1u << (4 - b);
        g_rev32[i] = (uint8_t)r;
    }
    for (unsigned cr = 1; cr <= 4; cr++)
        for (unsigned v = 0; v < 16; v++) g_hamTab[cr][v] = lb::hammingEnc(v, cr);
}

constexpr float kDcT = 256.0f;
constexpr float kDcHalf = 0.5f * (float)(kGroups - 1);

inline int ceilFast(float x) {
    int i = (int)x;
    return i + (x > (float)i ? 1 : 0);
}

constexpr int kDcBits = kSF - 2;
bool g_soft = true;
int8_t g_llr[kDcMaxSym][kDcBits];

bool softBlock(int start, unsigned cr, uint8_t* nib) {
    constexpr unsigned rows = kDcBits;
    for (unsigned k = 0; k < rows; k++) {
        int l[8];
        for (unsigned i = 0; i < 4 + cr; i++) {
            unsigned j = (i + 2 * rows - k - 1) % rows;
            l[i] = g_llr[start + i][rows - 1 - j];
        }
        int best = -1000000;
        unsigned val = 0;
        for (unsigned v = 0; v < 16; v++) {
            unsigned cw = g_hamTab[cr][v];
            int score = 0;
            for (unsigned i = 0; i < 4 + cr; i++) score += (cw >> (3 + cr - i)) & 1u ? l[i] : -l[i];
            if (score > best) {
                best = score;
                val = v;
            }
        }
        nib[k] = (uint8_t)val;
    }
    return true;
}

bool softHeader(lb::Header* h) {
    uint8_t nib[kDcBits];
    softBlock(0, 4, nib);
    unsigned length = nib[0] * 16u + nib[1], cr = nib[2] >> 1;
    bool crc = nib[2] & 1;
    if (!length || cr < 1 || cr > 4) return false;
    uint8_t expect[5];
    lb::headerNibbles(length, cr, crc, expect);
    if (memcmp(nib, expect, 5)) return false;
    h->length = (uint8_t)length;
    h->cr = (uint8_t)cr;
    h->crc = crc;
    h->corrected = 0;
    return true;
}

bool softDecode(int count, const lb::Header& header, lb::Header* h, uint8_t* out) {
    static uint8_t nibs[560];
    if (count < 8 || !header.crc) return false;
    *h = header;
    h->corrected = 0;
    unsigned need = h->length * 2u + 4u;
    unsigned have = 0;
    int pos = 8;
    while (have < need) {
        if (pos + 4 + h->cr > count || have + kDcBits > sizeof(nibs)) return false;
        softBlock(pos, h->cr, nibs + have);
        have += kDcBits;
        pos += 4 + h->cr;
    }
    uint8_t w = 0xFF;
    for (unsigned j = 0; j < h->length; j++) {
        out[j] = (uint8_t)((nibs[2 * j] + nibs[2 * j + 1] * 16) ^ w);
        w = lb::whiteNext(w);
    }
    unsigned chk = 0;
    for (unsigned j = 0; j < 4; j++) chk |= (unsigned)nibs[h->length * 2 + j] << (4 * j);
    return chk == lb::payloadCrc(out, h->length);
}

bool dcSeg(float tb, float w0, DcSeg* g) {
    g->d = w0 - tb;
    g->lo = ceilFast(g->d + kDcHalf);
    g->hi = ceilFast(g->d + kDcT + kDcHalf);
    if (g->lo < 0) g->lo = 0;
    if (g->hi > (int)kGroups) g->hi = kGroups;
    return g->hi - g->lo >= 4;
}

__attribute__((optimize("O3"))) void IRAM_ATTR dcBase(const IqRec& q, const DcSeg& g, float fc, int sym, float* re, float* im, float* tr, float* ti) {
    float u = ((float)g.lo - kDcHalf - g.d) * (1.0f / kDcT);
    float f0 = ((float)kBwHz * (u + (float)sym * (1.0f / (float)(1 << kSF)) - 0.5f) + fc) * (1.0f / kDecRate);
    uint32_t inc = (uint32_t)(int32_t)((f0 + (float)kBwHz / kDcT / kDecRate * 0.5f) * 4294967296.0f);
    const uint32_t dinc = (uint32_t)((float)kBwHz / kDcT / kDecRate * 4294967296.0f);
    uint32_t ph = 0;
    int m = g.lo;
    const int hi = g.hi;
    const int8_t* v = q.v;
    while (m + 4 <= hi) {
        mix4(v, m, &ph, &inc, dinc, re, im, tr, ti);
        m += 4;
    }
    while (m < hi) {
        int32_t r, i;
        mixOne(v, m, ph, &r, &i);
        float rr = (float)r * kQ;
        float ii = (float)i * kQ;
        re[m] = rr;
        im[m] = ii;
        tr[m] = rr * g_dcWr[m] - ii * g_dcWi[m];
        ti[m] = rr * g_dcWi[m] + ii * g_dcWr[m];
        ph += inc;
        inc += dinc;
        m++;
    }
}

inline void dcTurn(float mwr, float* cr, float* ci) {
    float x = mwr * 0.5f;
    x -= floorf(x);
    uint32_t k = (uint32_t)(x * (float)kNco + 0.5f) & (kNco - 1);
    *cr = g_nco[k + kNco / 4];
    *ci = -g_nco[k];
}

#ifdef __XTENSA__
DRAM_ATTR const float g_tw32[60] = {
    0.707106781f, -0.707106781f, 0.923879533f, -0.382683432f, -0.382683432f, -0.923879533f,
    0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f,
    0.382683432f, -0.923879533f, -0.923879533f, -0.382683432f, 0.707106781f, -0.707106781f,
    0.923879533f, -0.382683432f, -0.382683432f, -0.923879533f, 0.707106781f, -0.707106781f,
    -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, 0.382683432f, -0.923879533f,
    -0.923879533f, -0.382683432f, 0.980785280f, -0.195090322f, 0.923879533f, -0.382683432f,
    0.831469612f, -0.555570233f, 0.707106781f, -0.707106781f, 0.555570233f, -0.831469612f,
    0.382683432f, -0.923879533f, 0.195090322f, -0.980785280f, -0.195090322f, -0.980785280f,
    -0.382683432f, -0.923879533f, -0.555570233f, -0.831469612f, -0.707106781f, -0.707106781f,
    -0.831469612f, -0.555570233f, -0.923879533f, -0.382683432f, -0.980785280f, -0.195090322f
};

__attribute__((noinline)) void IRAM_ATTR fft32Asm(const float* inR, const float* inI, float* outR, float* outI) {
    __asm__ __volatile__(
        "lsi f0, %[ir], 0\n"
        "lsi f4, %[ii], 0\n"
        "lsi f1, %[ir], 64\n"
        "lsi f5, %[ii], 64\n"
        "lsi f2, %[ir], 32\n"
        "lsi f6, %[ii], 32\n"
        "lsi f3, %[ir], 96\n"
        "lsi f7, %[ii], 96\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 4\n"
        "ssi f5, %[xi], 4\n"
        "ssi f2, %[xr], 8\n"
        "ssi f6, %[xi], 8\n"
        "ssi f3, %[xr], 12\n"
        "ssi f7, %[xi], 12\n"
        "lsi f0, %[ir], 16\n"
        "lsi f4, %[ii], 16\n"
        "lsi f1, %[ir], 80\n"
        "lsi f5, %[ii], 80\n"
        "lsi f2, %[ir], 48\n"
        "lsi f6, %[ii], 48\n"
        "lsi f3, %[ir], 112\n"
        "lsi f7, %[ii], 112\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 16\n"
        "ssi f4, %[xi], 16\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 24\n"
        "ssi f6, %[xi], 24\n"
        "ssi f3, %[xr], 28\n"
        "ssi f7, %[xi], 28\n"
        "lsi f0, %[ir], 8\n"
        "lsi f4, %[ii], 8\n"
        "lsi f1, %[ir], 72\n"
        "lsi f5, %[ii], 72\n"
        "lsi f2, %[ir], 40\n"
        "lsi f6, %[ii], 40\n"
        "lsi f3, %[ir], 104\n"
        "lsi f7, %[ii], 104\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 32\n"
        "ssi f4, %[xi], 32\n"
        "ssi f1, %[xr], 36\n"
        "ssi f5, %[xi], 36\n"
        "ssi f2, %[xr], 40\n"
        "ssi f6, %[xi], 40\n"
        "ssi f3, %[xr], 44\n"
        "ssi f7, %[xi], 44\n"
        "lsi f0, %[ir], 24\n"
        "lsi f4, %[ii], 24\n"
        "lsi f1, %[ir], 88\n"
        "lsi f5, %[ii], 88\n"
        "lsi f2, %[ir], 56\n"
        "lsi f6, %[ii], 56\n"
        "lsi f3, %[ir], 120\n"
        "lsi f7, %[ii], 120\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 48\n"
        "ssi f4, %[xi], 48\n"
        "ssi f1, %[xr], 52\n"
        "ssi f5, %[xi], 52\n"
        "ssi f2, %[xr], 56\n"
        "ssi f6, %[xi], 56\n"
        "ssi f3, %[xr], 60\n"
        "ssi f7, %[xi], 60\n"
        "lsi f0, %[ir], 4\n"
        "lsi f4, %[ii], 4\n"
        "lsi f1, %[ir], 68\n"
        "lsi f5, %[ii], 68\n"
        "lsi f2, %[ir], 36\n"
        "lsi f6, %[ii], 36\n"
        "lsi f3, %[ir], 100\n"
        "lsi f7, %[ii], 100\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 64\n"
        "ssi f4, %[xi], 64\n"
        "ssi f1, %[xr], 68\n"
        "ssi f5, %[xi], 68\n"
        "ssi f2, %[xr], 72\n"
        "ssi f6, %[xi], 72\n"
        "ssi f3, %[xr], 76\n"
        "ssi f7, %[xi], 76\n"
        "lsi f0, %[ir], 20\n"
        "lsi f4, %[ii], 20\n"
        "lsi f1, %[ir], 84\n"
        "lsi f5, %[ii], 84\n"
        "lsi f2, %[ir], 52\n"
        "lsi f6, %[ii], 52\n"
        "lsi f3, %[ir], 116\n"
        "lsi f7, %[ii], 116\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 80\n"
        "ssi f4, %[xi], 80\n"
        "ssi f1, %[xr], 84\n"
        "ssi f5, %[xi], 84\n"
        "ssi f2, %[xr], 88\n"
        "ssi f6, %[xi], 88\n"
        "ssi f3, %[xr], 92\n"
        "ssi f7, %[xi], 92\n"
        "lsi f0, %[ir], 12\n"
        "lsi f4, %[ii], 12\n"
        "lsi f1, %[ir], 76\n"
        "lsi f5, %[ii], 76\n"
        "lsi f2, %[ir], 44\n"
        "lsi f6, %[ii], 44\n"
        "lsi f3, %[ir], 108\n"
        "lsi f7, %[ii], 108\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 96\n"
        "ssi f4, %[xi], 96\n"
        "ssi f1, %[xr], 100\n"
        "ssi f5, %[xi], 100\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 108\n"
        "ssi f7, %[xi], 108\n"
        "lsi f0, %[ir], 28\n"
        "lsi f4, %[ii], 28\n"
        "lsi f1, %[ir], 92\n"
        "lsi f5, %[ii], 92\n"
        "lsi f2, %[ir], 60\n"
        "lsi f6, %[ii], 60\n"
        "lsi f3, %[ir], 124\n"
        "lsi f7, %[ii], 124\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 112\n"
        "ssi f4, %[xi], 112\n"
        "ssi f1, %[xr], 116\n"
        "ssi f5, %[xi], 116\n"
        "ssi f2, %[xr], 120\n"
        "ssi f6, %[xi], 120\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        "lsi f0, %[xr], 0\n"
        "lsi f4, %[xi], 0\n"
        "lsi f1, %[xr], 16\n"
        "lsi f5, %[xi], 16\n"
        "lsi f2, %[xr], 32\n"
        "lsi f6, %[xi], 32\n"
        "lsi f3, %[xr], 48\n"
        "lsi f7, %[xi], 48\n"
        "sub.s f15, f0, f1\n"
        "sub.s f14, f4, f5\n"
        "add.s f0, f0, f1\n"
        "add.s f4, f4, f5\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f3\n"
        "sub.s f14, f6, f7\n"
        "add.s f2, f2, f3\n"
        "add.s f6, f6, f7\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "sub.s f15, f1, f7\n"
        "add.s f14, f5, f3\n"
        "add.s f1, f1, f7\n"
        "sub.s f5, f5, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 16\n"
        "ssi f5, %[xi], 16\n"
        "ssi f2, %[xr], 32\n"
        "ssi f6, %[xi], 32\n"
        "ssi f3, %[xr], 48\n"
        "ssi f7, %[xi], 48\n"
        "lsi f0, %[xr], 4\n"
        "lsi f4, %[xi], 4\n"
        "lsi f1, %[xr], 20\n"
        "lsi f5, %[xi], 20\n"
        "lsi f2, %[xr], 36\n"
        "lsi f6, %[xi], 36\n"
        "lsi f3, %[xr], 52\n"
        "lsi f7, %[xi], 52\n"
        "lsi f8, %[tw], 0\n"
        "lsi f9, %[tw], 4\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 8\n"
        "lsi f9, %[tw], 12\n"
        "lsi f10, %[tw], 16\n"
        "lsi f11, %[tw], 20\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 4\n"
        "ssi f4, %[xi], 4\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 36\n"
        "ssi f6, %[xi], 36\n"
        "ssi f3, %[xr], 52\n"
        "ssi f7, %[xi], 52\n"
        "lsi f0, %[xr], 8\n"
        "lsi f4, %[xi], 8\n"
        "lsi f1, %[xr], 24\n"
        "lsi f5, %[xi], 24\n"
        "lsi f2, %[xr], 40\n"
        "lsi f6, %[xi], 40\n"
        "lsi f3, %[xr], 56\n"
        "lsi f7, %[xi], 56\n"
        "sub.s f15, f0, f5\n"
        "add.s f14, f4, f1\n"
        "add.s f0, f0, f5\n"
        "sub.s f4, f4, f1\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f7\n"
        "add.s f14, f6, f3\n"
        "add.s f2, f2, f7\n"
        "sub.s f6, f6, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "lsi f8, %[tw], 24\n"
        "lsi f9, %[tw], 28\n"
        "lsi f10, %[tw], 32\n"
        "lsi f11, %[tw], 36\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 8\n"
        "ssi f4, %[xi], 8\n"
        "ssi f1, %[xr], 24\n"
        "ssi f5, %[xi], 24\n"
        "ssi f2, %[xr], 40\n"
        "ssi f6, %[xi], 40\n"
        "ssi f3, %[xr], 56\n"
        "ssi f7, %[xi], 56\n"
        "lsi f0, %[xr], 12\n"
        "lsi f4, %[xi], 12\n"
        "lsi f1, %[xr], 28\n"
        "lsi f5, %[xi], 28\n"
        "lsi f2, %[xr], 44\n"
        "lsi f6, %[xi], 44\n"
        "lsi f3, %[xr], 60\n"
        "lsi f7, %[xi], 60\n"
        "lsi f8, %[tw], 40\n"
        "lsi f9, %[tw], 44\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 48\n"
        "lsi f9, %[tw], 52\n"
        "lsi f10, %[tw], 56\n"
        "lsi f11, %[tw], 60\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 12\n"
        "ssi f4, %[xi], 12\n"
        "ssi f1, %[xr], 28\n"
        "ssi f5, %[xi], 28\n"
        "ssi f2, %[xr], 44\n"
        "ssi f6, %[xi], 44\n"
        "ssi f3, %[xr], 60\n"
        "ssi f7, %[xi], 60\n"
        "lsi f0, %[xr], 64\n"
        "lsi f4, %[xi], 64\n"
        "lsi f1, %[xr], 80\n"
        "lsi f5, %[xi], 80\n"
        "lsi f2, %[xr], 96\n"
        "lsi f6, %[xi], 96\n"
        "lsi f3, %[xr], 112\n"
        "lsi f7, %[xi], 112\n"
        "sub.s f15, f0, f1\n"
        "sub.s f14, f4, f5\n"
        "add.s f0, f0, f1\n"
        "add.s f4, f4, f5\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f3\n"
        "sub.s f14, f6, f7\n"
        "add.s f2, f2, f3\n"
        "add.s f6, f6, f7\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "sub.s f15, f1, f7\n"
        "add.s f14, f5, f3\n"
        "add.s f1, f1, f7\n"
        "sub.s f5, f5, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "ssi f0, %[xr], 64\n"
        "ssi f4, %[xi], 64\n"
        "ssi f1, %[xr], 80\n"
        "ssi f5, %[xi], 80\n"
        "ssi f2, %[xr], 96\n"
        "ssi f6, %[xi], 96\n"
        "ssi f3, %[xr], 112\n"
        "ssi f7, %[xi], 112\n"
        "lsi f0, %[xr], 68\n"
        "lsi f4, %[xi], 68\n"
        "lsi f1, %[xr], 84\n"
        "lsi f5, %[xi], 84\n"
        "lsi f2, %[xr], 100\n"
        "lsi f6, %[xi], 100\n"
        "lsi f3, %[xr], 116\n"
        "lsi f7, %[xi], 116\n"
        "lsi f8, %[tw], 64\n"
        "lsi f9, %[tw], 68\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 72\n"
        "lsi f9, %[tw], 76\n"
        "lsi f10, %[tw], 80\n"
        "lsi f11, %[tw], 84\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 68\n"
        "ssi f4, %[xi], 68\n"
        "ssi f1, %[xr], 84\n"
        "ssi f5, %[xi], 84\n"
        "ssi f2, %[xr], 100\n"
        "ssi f6, %[xi], 100\n"
        "ssi f3, %[xr], 116\n"
        "ssi f7, %[xi], 116\n"
        "lsi f0, %[xr], 72\n"
        "lsi f4, %[xi], 72\n"
        "lsi f1, %[xr], 88\n"
        "lsi f5, %[xi], 88\n"
        "lsi f2, %[xr], 104\n"
        "lsi f6, %[xi], 104\n"
        "lsi f3, %[xr], 120\n"
        "lsi f7, %[xi], 120\n"
        "sub.s f15, f0, f5\n"
        "add.s f14, f4, f1\n"
        "add.s f0, f0, f5\n"
        "sub.s f4, f4, f1\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f7\n"
        "add.s f14, f6, f3\n"
        "add.s f2, f2, f7\n"
        "sub.s f6, f6, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "lsi f8, %[tw], 88\n"
        "lsi f9, %[tw], 92\n"
        "lsi f10, %[tw], 96\n"
        "lsi f11, %[tw], 100\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 72\n"
        "ssi f4, %[xi], 72\n"
        "ssi f1, %[xr], 88\n"
        "ssi f5, %[xi], 88\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 120\n"
        "ssi f7, %[xi], 120\n"
        "lsi f0, %[xr], 76\n"
        "lsi f4, %[xi], 76\n"
        "lsi f1, %[xr], 92\n"
        "lsi f5, %[xi], 92\n"
        "lsi f2, %[xr], 108\n"
        "lsi f6, %[xi], 108\n"
        "lsi f3, %[xr], 124\n"
        "lsi f7, %[xi], 124\n"
        "lsi f8, %[tw], 104\n"
        "lsi f9, %[tw], 108\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 112\n"
        "lsi f9, %[tw], 116\n"
        "lsi f10, %[tw], 120\n"
        "lsi f11, %[tw], 124\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 76\n"
        "ssi f4, %[xi], 76\n"
        "ssi f1, %[xr], 92\n"
        "ssi f5, %[xi], 92\n"
        "ssi f2, %[xr], 108\n"
        "ssi f6, %[xi], 108\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        "lsi f0, %[xr], 0\n"
        "lsi f4, %[xi], 0\n"
        "lsi f1, %[xr], 4\n"
        "lsi f5, %[xi], 4\n"
        "lsi f2, %[xr], 64\n"
        "lsi f6, %[xi], 64\n"
        "lsi f3, %[xr], 68\n"
        "lsi f7, %[xi], 68\n"
        "lsi f8, %[tw], 128\n"
        "lsi f9, %[tw], 132\n"
        "mul.s f10, f3, f8\n"
        "mul.s f11, f3, f9\n"
        "msub.s f10, f7, f9\n"
        "madd.s f11, f7, f8\n"
        "sub.s f3, f1, f10\n"
        "sub.s f7, f5, f11\n"
        "add.s f1, f1, f10\n"
        "add.s f5, f5, f11\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 4\n"
        "ssi f5, %[xi], 4\n"
        "ssi f2, %[xr], 64\n"
        "ssi f6, %[xi], 64\n"
        "ssi f3, %[xr], 68\n"
        "ssi f7, %[xi], 68\n"
        "lsi f0, %[xr], 8\n"
        "lsi f4, %[xi], 8\n"
        "lsi f1, %[xr], 12\n"
        "lsi f5, %[xi], 12\n"
        "lsi f2, %[xr], 72\n"
        "lsi f6, %[xi], 72\n"
        "lsi f3, %[xr], 76\n"
        "lsi f7, %[xi], 76\n"
        "lsi f8, %[tw], 136\n"
        "lsi f9, %[tw], 140\n"
        "lsi f10, %[tw], 144\n"
        "lsi f11, %[tw], 148\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 8\n"
        "ssi f4, %[xi], 8\n"
        "ssi f1, %[xr], 12\n"
        "ssi f5, %[xi], 12\n"
        "ssi f2, %[xr], 72\n"
        "ssi f6, %[xi], 72\n"
        "ssi f3, %[xr], 76\n"
        "ssi f7, %[xi], 76\n"
        "lsi f0, %[xr], 16\n"
        "lsi f4, %[xi], 16\n"
        "lsi f1, %[xr], 20\n"
        "lsi f5, %[xi], 20\n"
        "lsi f2, %[xr], 80\n"
        "lsi f6, %[xi], 80\n"
        "lsi f3, %[xr], 84\n"
        "lsi f7, %[xi], 84\n"
        "lsi f8, %[tw], 152\n"
        "lsi f9, %[tw], 156\n"
        "lsi f10, %[tw], 160\n"
        "lsi f11, %[tw], 164\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 16\n"
        "ssi f4, %[xi], 16\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 80\n"
        "ssi f6, %[xi], 80\n"
        "ssi f3, %[xr], 84\n"
        "ssi f7, %[xi], 84\n"
        "lsi f0, %[xr], 24\n"
        "lsi f4, %[xi], 24\n"
        "lsi f1, %[xr], 28\n"
        "lsi f5, %[xi], 28\n"
        "lsi f2, %[xr], 88\n"
        "lsi f6, %[xi], 88\n"
        "lsi f3, %[xr], 92\n"
        "lsi f7, %[xi], 92\n"
        "lsi f8, %[tw], 168\n"
        "lsi f9, %[tw], 172\n"
        "lsi f10, %[tw], 176\n"
        "lsi f11, %[tw], 180\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 24\n"
        "ssi f4, %[xi], 24\n"
        "ssi f1, %[xr], 28\n"
        "ssi f5, %[xi], 28\n"
        "ssi f2, %[xr], 88\n"
        "ssi f6, %[xi], 88\n"
        "ssi f3, %[xr], 92\n"
        "ssi f7, %[xi], 92\n"
        "lsi f0, %[xr], 32\n"
        "lsi f4, %[xi], 32\n"
        "lsi f1, %[xr], 36\n"
        "lsi f5, %[xi], 36\n"
        "lsi f2, %[xr], 96\n"
        "lsi f6, %[xi], 96\n"
        "lsi f3, %[xr], 100\n"
        "lsi f7, %[xi], 100\n"
        "lsi f8, %[tw], 184\n"
        "lsi f9, %[tw], 188\n"
        "mul.s f10, f3, f8\n"
        "mul.s f11, f3, f9\n"
        "msub.s f10, f7, f9\n"
        "madd.s f11, f7, f8\n"
        "sub.s f3, f1, f10\n"
        "sub.s f7, f5, f11\n"
        "add.s f1, f1, f10\n"
        "add.s f5, f5, f11\n"
        "sub.s f15, f0, f6\n"
        "add.s f14, f4, f2\n"
        "add.s f0, f0, f6\n"
        "sub.s f4, f4, f2\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "ssi f0, %[xr], 32\n"
        "ssi f4, %[xi], 32\n"
        "ssi f1, %[xr], 36\n"
        "ssi f5, %[xi], 36\n"
        "ssi f2, %[xr], 96\n"
        "ssi f6, %[xi], 96\n"
        "ssi f3, %[xr], 100\n"
        "ssi f7, %[xi], 100\n"
        "lsi f0, %[xr], 40\n"
        "lsi f4, %[xi], 40\n"
        "lsi f1, %[xr], 44\n"
        "lsi f5, %[xi], 44\n"
        "lsi f2, %[xr], 104\n"
        "lsi f6, %[xi], 104\n"
        "lsi f3, %[xr], 108\n"
        "lsi f7, %[xi], 108\n"
        "lsi f8, %[tw], 192\n"
        "lsi f9, %[tw], 196\n"
        "lsi f10, %[tw], 200\n"
        "lsi f11, %[tw], 204\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 40\n"
        "ssi f4, %[xi], 40\n"
        "ssi f1, %[xr], 44\n"
        "ssi f5, %[xi], 44\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 108\n"
        "ssi f7, %[xi], 108\n"
        "lsi f0, %[xr], 48\n"
        "lsi f4, %[xi], 48\n"
        "lsi f1, %[xr], 52\n"
        "lsi f5, %[xi], 52\n"
        "lsi f2, %[xr], 112\n"
        "lsi f6, %[xi], 112\n"
        "lsi f3, %[xr], 116\n"
        "lsi f7, %[xi], 116\n"
        "lsi f8, %[tw], 208\n"
        "lsi f9, %[tw], 212\n"
        "lsi f10, %[tw], 216\n"
        "lsi f11, %[tw], 220\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 48\n"
        "ssi f4, %[xi], 48\n"
        "ssi f1, %[xr], 52\n"
        "ssi f5, %[xi], 52\n"
        "ssi f2, %[xr], 112\n"
        "ssi f6, %[xi], 112\n"
        "ssi f3, %[xr], 116\n"
        "ssi f7, %[xi], 116\n"
        "lsi f0, %[xr], 56\n"
        "lsi f4, %[xi], 56\n"
        "lsi f1, %[xr], 60\n"
        "lsi f5, %[xi], 60\n"
        "lsi f2, %[xr], 120\n"
        "lsi f6, %[xi], 120\n"
        "lsi f3, %[xr], 124\n"
        "lsi f7, %[xi], 124\n"
        "lsi f8, %[tw], 224\n"
        "lsi f9, %[tw], 228\n"
        "lsi f10, %[tw], 232\n"
        "lsi f11, %[tw], 236\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 56\n"
        "ssi f4, %[xi], 56\n"
        "ssi f1, %[xr], 60\n"
        "ssi f5, %[xi], 60\n"
        "ssi f2, %[xr], 120\n"
        "ssi f6, %[xi], 120\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        :
        : [ir] "a"(inR), [ii] "a"(inI), [xr] "a"(outR), [xi] "a"(outI), [tw] "a"(g_tw32)
        : "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11", "f12", "f13", "f14", "f15", "memory");
}
#endif

__attribute__((optimize("O3"))) void dcFft32(float* re, float* im) {
    float r0 = re[0], i0 = im[0];
    float r1 = re[1], i1 = im[1];
    float r2 = re[2], i2 = im[2];
    float r3 = re[3], i3 = im[3];
    float r4 = re[4], i4 = im[4];
    float r5 = re[5], i5 = im[5];
    float r6 = re[6], i6 = im[6];
    float r7 = re[7], i7 = im[7];
    float r8 = re[8], i8 = im[8];
    float r9 = re[9], i9 = im[9];
    float r10 = re[10], i10 = im[10];
    float r11 = re[11], i11 = im[11];
    float r12 = re[12], i12 = im[12];
    float r13 = re[13], i13 = im[13];
    float r14 = re[14], i14 = im[14];
    float r15 = re[15], i15 = im[15];
    float r16 = re[16], i16 = im[16];
    float r17 = re[17], i17 = im[17];
    float r18 = re[18], i18 = im[18];
    float r19 = re[19], i19 = im[19];
    float r20 = re[20], i20 = im[20];
    float r21 = re[21], i21 = im[21];
    float r22 = re[22], i22 = im[22];
    float r23 = re[23], i23 = im[23];
    float r24 = re[24], i24 = im[24];
    float r25 = re[25], i25 = im[25];
    float r26 = re[26], i26 = im[26];
    float r27 = re[27], i27 = im[27];
    float r28 = re[28], i28 = im[28];
    float r29 = re[29], i29 = im[29];
    float r30 = re[30], i30 = im[30];
    float r31 = re[31], i31 = im[31];
    float tr, ti;
    tr = r1; ti = i1;
    r1 = r0 - tr; i1 = i0 - ti; r0 += tr; i0 += ti;
    tr = r3; ti = i3;
    r3 = r2 - tr; i3 = i2 - ti; r2 += tr; i2 += ti;
    tr = r5; ti = i5;
    r5 = r4 - tr; i5 = i4 - ti; r4 += tr; i4 += ti;
    tr = r7; ti = i7;
    r7 = r6 - tr; i7 = i6 - ti; r6 += tr; i6 += ti;
    tr = r9; ti = i9;
    r9 = r8 - tr; i9 = i8 - ti; r8 += tr; i8 += ti;
    tr = r11; ti = i11;
    r11 = r10 - tr; i11 = i10 - ti; r10 += tr; i10 += ti;
    tr = r13; ti = i13;
    r13 = r12 - tr; i13 = i12 - ti; r12 += tr; i12 += ti;
    tr = r15; ti = i15;
    r15 = r14 - tr; i15 = i14 - ti; r14 += tr; i14 += ti;
    tr = r17; ti = i17;
    r17 = r16 - tr; i17 = i16 - ti; r16 += tr; i16 += ti;
    tr = r19; ti = i19;
    r19 = r18 - tr; i19 = i18 - ti; r18 += tr; i18 += ti;
    tr = r21; ti = i21;
    r21 = r20 - tr; i21 = i20 - ti; r20 += tr; i20 += ti;
    tr = r23; ti = i23;
    r23 = r22 - tr; i23 = i22 - ti; r22 += tr; i22 += ti;
    tr = r25; ti = i25;
    r25 = r24 - tr; i25 = i24 - ti; r24 += tr; i24 += ti;
    tr = r27; ti = i27;
    r27 = r26 - tr; i27 = i26 - ti; r26 += tr; i26 += ti;
    tr = r29; ti = i29;
    r29 = r28 - tr; i29 = i28 - ti; r28 += tr; i28 += ti;
    tr = r31; ti = i31;
    r31 = r30 - tr; i31 = i30 - ti; r30 += tr; i30 += ti;
    tr = r2; ti = i2;
    r2 = r0 - tr; i2 = i0 - ti; r0 += tr; i0 += ti;
    tr = i3; ti = -r3;
    r3 = r1 - tr; i3 = i1 - ti; r1 += tr; i1 += ti;
    tr = r6; ti = i6;
    r6 = r4 - tr; i6 = i4 - ti; r4 += tr; i4 += ti;
    tr = i7; ti = -r7;
    r7 = r5 - tr; i7 = i5 - ti; r5 += tr; i5 += ti;
    tr = r10; ti = i10;
    r10 = r8 - tr; i10 = i8 - ti; r8 += tr; i8 += ti;
    tr = i11; ti = -r11;
    r11 = r9 - tr; i11 = i9 - ti; r9 += tr; i9 += ti;
    tr = r14; ti = i14;
    r14 = r12 - tr; i14 = i12 - ti; r12 += tr; i12 += ti;
    tr = i15; ti = -r15;
    r15 = r13 - tr; i15 = i13 - ti; r13 += tr; i13 += ti;
    tr = r18; ti = i18;
    r18 = r16 - tr; i18 = i16 - ti; r16 += tr; i16 += ti;
    tr = i19; ti = -r19;
    r19 = r17 - tr; i19 = i17 - ti; r17 += tr; i17 += ti;
    tr = r22; ti = i22;
    r22 = r20 - tr; i22 = i20 - ti; r20 += tr; i20 += ti;
    tr = i23; ti = -r23;
    r23 = r21 - tr; i23 = i21 - ti; r21 += tr; i21 += ti;
    tr = r26; ti = i26;
    r26 = r24 - tr; i26 = i24 - ti; r24 += tr; i24 += ti;
    tr = i27; ti = -r27;
    r27 = r25 - tr; i27 = i25 - ti; r25 += tr; i25 += ti;
    tr = r30; ti = i30;
    r30 = r28 - tr; i30 = i28 - ti; r28 += tr; i28 += ti;
    tr = i31; ti = -r31;
    r31 = r29 - tr; i31 = i29 - ti; r29 += tr; i29 += ti;
    tr = r4; ti = i4;
    r4 = r0 - tr; i4 = i0 - ti; r0 += tr; i0 += ti;
    tr = 0.707106781f * (r5 + i5); ti = 0.707106781f * (i5 - r5);
    r5 = r1 - tr; i5 = i1 - ti; r1 += tr; i1 += ti;
    tr = i6; ti = -r6;
    r6 = r2 - tr; i6 = i2 - ti; r2 += tr; i2 += ti;
    tr = 0.707106781f * (i7 - r7); ti = -0.707106781f * (r7 + i7);
    r7 = r3 - tr; i7 = i3 - ti; r3 += tr; i3 += ti;
    tr = r12; ti = i12;
    r12 = r8 - tr; i12 = i8 - ti; r8 += tr; i8 += ti;
    tr = 0.707106781f * (r13 + i13); ti = 0.707106781f * (i13 - r13);
    r13 = r9 - tr; i13 = i9 - ti; r9 += tr; i9 += ti;
    tr = i14; ti = -r14;
    r14 = r10 - tr; i14 = i10 - ti; r10 += tr; i10 += ti;
    tr = 0.707106781f * (i15 - r15); ti = -0.707106781f * (r15 + i15);
    r15 = r11 - tr; i15 = i11 - ti; r11 += tr; i11 += ti;
    tr = r20; ti = i20;
    r20 = r16 - tr; i20 = i16 - ti; r16 += tr; i16 += ti;
    tr = 0.707106781f * (r21 + i21); ti = 0.707106781f * (i21 - r21);
    r21 = r17 - tr; i21 = i17 - ti; r17 += tr; i17 += ti;
    tr = i22; ti = -r22;
    r22 = r18 - tr; i22 = i18 - ti; r18 += tr; i18 += ti;
    tr = 0.707106781f * (i23 - r23); ti = -0.707106781f * (r23 + i23);
    r23 = r19 - tr; i23 = i19 - ti; r19 += tr; i19 += ti;
    tr = r28; ti = i28;
    r28 = r24 - tr; i28 = i24 - ti; r24 += tr; i24 += ti;
    tr = 0.707106781f * (r29 + i29); ti = 0.707106781f * (i29 - r29);
    r29 = r25 - tr; i29 = i25 - ti; r25 += tr; i25 += ti;
    tr = i30; ti = -r30;
    r30 = r26 - tr; i30 = i26 - ti; r26 += tr; i26 += ti;
    tr = 0.707106781f * (i31 - r31); ti = -0.707106781f * (r31 + i31);
    r31 = r27 - tr; i31 = i27 - ti; r27 += tr; i27 += ti;
    tr = r8; ti = i8;
    r8 = r0 - tr; i8 = i0 - ti; r0 += tr; i0 += ti;
    tr = r9 * 0.923879533f - i9 * -0.382683432f; ti = r9 * -0.382683432f + i9 * 0.923879533f;
    r9 = r1 - tr; i9 = i1 - ti; r1 += tr; i1 += ti;
    tr = 0.707106781f * (r10 + i10); ti = 0.707106781f * (i10 - r10);
    r10 = r2 - tr; i10 = i2 - ti; r2 += tr; i2 += ti;
    tr = r11 * 0.382683432f - i11 * -0.923879533f; ti = r11 * -0.923879533f + i11 * 0.382683432f;
    r11 = r3 - tr; i11 = i3 - ti; r3 += tr; i3 += ti;
    tr = i12; ti = -r12;
    r12 = r4 - tr; i12 = i4 - ti; r4 += tr; i4 += ti;
    tr = r13 * -0.382683432f - i13 * -0.923879533f; ti = r13 * -0.923879533f + i13 * -0.382683432f;
    r13 = r5 - tr; i13 = i5 - ti; r5 += tr; i5 += ti;
    tr = 0.707106781f * (i14 - r14); ti = -0.707106781f * (r14 + i14);
    r14 = r6 - tr; i14 = i6 - ti; r6 += tr; i6 += ti;
    tr = r15 * -0.923879533f - i15 * -0.382683432f; ti = r15 * -0.382683432f + i15 * -0.923879533f;
    r15 = r7 - tr; i15 = i7 - ti; r7 += tr; i7 += ti;
    tr = r24; ti = i24;
    r24 = r16 - tr; i24 = i16 - ti; r16 += tr; i16 += ti;
    tr = r25 * 0.923879533f - i25 * -0.382683432f; ti = r25 * -0.382683432f + i25 * 0.923879533f;
    r25 = r17 - tr; i25 = i17 - ti; r17 += tr; i17 += ti;
    tr = 0.707106781f * (r26 + i26); ti = 0.707106781f * (i26 - r26);
    r26 = r18 - tr; i26 = i18 - ti; r18 += tr; i18 += ti;
    tr = r27 * 0.382683432f - i27 * -0.923879533f; ti = r27 * -0.923879533f + i27 * 0.382683432f;
    r27 = r19 - tr; i27 = i19 - ti; r19 += tr; i19 += ti;
    tr = i28; ti = -r28;
    r28 = r20 - tr; i28 = i20 - ti; r20 += tr; i20 += ti;
    tr = r29 * -0.382683432f - i29 * -0.923879533f; ti = r29 * -0.923879533f + i29 * -0.382683432f;
    r29 = r21 - tr; i29 = i21 - ti; r21 += tr; i21 += ti;
    tr = 0.707106781f * (i30 - r30); ti = -0.707106781f * (r30 + i30);
    r30 = r22 - tr; i30 = i22 - ti; r22 += tr; i22 += ti;
    tr = r31 * -0.923879533f - i31 * -0.382683432f; ti = r31 * -0.382683432f + i31 * -0.923879533f;
    r31 = r23 - tr; i31 = i23 - ti; r23 += tr; i23 += ti;
    tr = r16; ti = i16;
    r16 = r0 - tr; i16 = i0 - ti; r0 += tr; i0 += ti;
    tr = r17 * 0.980785280f - i17 * -0.195090322f; ti = r17 * -0.195090322f + i17 * 0.980785280f;
    r17 = r1 - tr; i17 = i1 - ti; r1 += tr; i1 += ti;
    tr = r18 * 0.923879533f - i18 * -0.382683432f; ti = r18 * -0.382683432f + i18 * 0.923879533f;
    r18 = r2 - tr; i18 = i2 - ti; r2 += tr; i2 += ti;
    tr = r19 * 0.831469612f - i19 * -0.555570233f; ti = r19 * -0.555570233f + i19 * 0.831469612f;
    r19 = r3 - tr; i19 = i3 - ti; r3 += tr; i3 += ti;
    tr = 0.707106781f * (r20 + i20); ti = 0.707106781f * (i20 - r20);
    r20 = r4 - tr; i20 = i4 - ti; r4 += tr; i4 += ti;
    tr = r21 * 0.555570233f - i21 * -0.831469612f; ti = r21 * -0.831469612f + i21 * 0.555570233f;
    r21 = r5 - tr; i21 = i5 - ti; r5 += tr; i5 += ti;
    tr = r22 * 0.382683432f - i22 * -0.923879533f; ti = r22 * -0.923879533f + i22 * 0.382683432f;
    r22 = r6 - tr; i22 = i6 - ti; r6 += tr; i6 += ti;
    tr = r23 * 0.195090322f - i23 * -0.980785280f; ti = r23 * -0.980785280f + i23 * 0.195090322f;
    r23 = r7 - tr; i23 = i7 - ti; r7 += tr; i7 += ti;
    tr = i24; ti = -r24;
    r24 = r8 - tr; i24 = i8 - ti; r8 += tr; i8 += ti;
    tr = r25 * -0.195090322f - i25 * -0.980785280f; ti = r25 * -0.980785280f + i25 * -0.195090322f;
    r25 = r9 - tr; i25 = i9 - ti; r9 += tr; i9 += ti;
    tr = r26 * -0.382683432f - i26 * -0.923879533f; ti = r26 * -0.923879533f + i26 * -0.382683432f;
    r26 = r10 - tr; i26 = i10 - ti; r10 += tr; i10 += ti;
    tr = r27 * -0.555570233f - i27 * -0.831469612f; ti = r27 * -0.831469612f + i27 * -0.555570233f;
    r27 = r11 - tr; i27 = i11 - ti; r11 += tr; i11 += ti;
    tr = 0.707106781f * (i28 - r28); ti = -0.707106781f * (r28 + i28);
    r28 = r12 - tr; i28 = i12 - ti; r12 += tr; i12 += ti;
    tr = r29 * -0.831469612f - i29 * -0.555570233f; ti = r29 * -0.555570233f + i29 * -0.831469612f;
    r29 = r13 - tr; i29 = i13 - ti; r13 += tr; i13 += ti;
    tr = r30 * -0.923879533f - i30 * -0.382683432f; ti = r30 * -0.382683432f + i30 * -0.923879533f;
    r30 = r14 - tr; i30 = i14 - ti; r14 += tr; i14 += ti;
    tr = r31 * -0.980785280f - i31 * -0.195090322f; ti = r31 * -0.195090322f + i31 * -0.980785280f;
    r31 = r15 - tr; i31 = i15 - ti; r15 += tr; i15 += ti;
    re[0] = r0; im[0] = i0;
    re[1] = r1; im[1] = i1;
    re[2] = r2; im[2] = i2;
    re[3] = r3; im[3] = i3;
    re[4] = r4; im[4] = i4;
    re[5] = r5; im[5] = i5;
    re[6] = r6; im[6] = i6;
    re[7] = r7; im[7] = i7;
    re[8] = r8; im[8] = i8;
    re[9] = r9; im[9] = i9;
    re[10] = r10; im[10] = i10;
    re[11] = r11; im[11] = i11;
    re[12] = r12; im[12] = i12;
    re[13] = r13; im[13] = i13;
    re[14] = r14; im[14] = i14;
    re[15] = r15; im[15] = i15;
    re[16] = r16; im[16] = i16;
    re[17] = r17; im[17] = i17;
    re[18] = r18; im[18] = i18;
    re[19] = r19; im[19] = i19;
    re[20] = r20; im[20] = i20;
    re[21] = r21; im[21] = i21;
    re[22] = r22; im[22] = i22;
    re[23] = r23; im[23] = i23;
    re[24] = r24; im[24] = i24;
    re[25] = r25; im[25] = i25;
    re[26] = r26; im[26] = i26;
    re[27] = r27; im[27] = i27;
    re[28] = r28; im[28] = i28;
    re[29] = r29; im[29] = i29;
    re[30] = r30; im[30] = i30;
    re[31] = r31; im[31] = i31;
}

void fft32Cpp(const float* inR, const float* inI, float* outR, float* outI) {
    for (int m = 0; m < 32; m++) {
        int r = g_rev32[m];
        outR[r] = inR[m];
        outI[r] = inI[m];
    }
    dcFft32(outR, outI);
}
volatile int g_fftMode = 1;
volatile uint32_t g_fftCmp[2];
volatile uint32_t g_fftDiff[2];
volatile float g_fftRel[2];

__attribute__((noinline)) float fftRel(const float* ar, const float* ai, const float* br, const float* bi) {
    float peak = 1e-30f;
    float err = 0.0f;
    for (int k = 0; k < 32; k++) {
        float m = fabsf(br[k]);
        if (m > peak) peak = m;
        m = fabsf(bi[k]);
        if (m > peak) peak = m;
        float d = fabsf(ar[k] - br[k]);
        if (!(d <= err)) err = d;
        d = fabsf(ai[k] - bi[k]);
        if (!(d <= err)) err = d;
    }
    return err / peak;
}

#ifdef __XTENSA__
__attribute__((noinline)) void fft32Shadow(const float* inR, const float* inI, float* outR, float* outI, bool useAsm) {
    float xr[32];
    float xi[32];
    float* ar = useAsm ? outR : xr;
    float* ai = useAsm ? outI : xi;
    float* cr = useAsm ? xr : outR;
    float* ci = useAsm ? xi : outI;
    fft32Asm(inR, inI, ar, ai);
    fft32Cpp(inR, inI, cr, ci);
    float rel = fftRel(ar, ai, cr, ci);
    int core = xPortGetCoreID();
    g_fftCmp[core] = g_fftCmp[core] + 1;
    if (!(rel <= 1e-5f)) g_fftDiff[core] = g_fftDiff[core] + 1;
    if (!(rel <= g_fftRel[core])) g_fftRel[core] = rel;
}
#endif

inline void fft32(const float* inR, const float* inI, float* outR, float* outI) {
#ifdef __XTENSA__
    int mode = g_fftMode;
    if (mode == 1) {
        fft32Asm(inR, inI, outR, outI);
        return;
    }
    if (mode > 1) {
        fft32Shadow(inR, inI, outR, outI, mode == 2);
        return;
    }
#endif
    fft32Cpp(inR, inI, outR, outI);
}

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

void printInfo() {
    Serial.printf("dbg info sf=%u bw=%.0f pre=%u sync=%u/%u ldro=%d fs=%.0f burstN=%lu dec=%lu groups=%lu decrate=%.0f lo_mhz=%lu\n",
                  (unsigned)kSF, (double)kBwHz, (unsigned)kPreamble, (unsigned)kSync0, (unsigned)kSync1, (int)kLdro, kFs, (unsigned long)kBurstN,
                  (unsigned long)kDec, (unsigned long)kGroups, kDecRate, (unsigned long)kLoMhz);
    Serial.printf("dbg info invert=%d negq=%d manual_gain=%d post_us=%lu cap_timeout_us=%lu cap=%lu boot_bursts=%lu trig_dev=%.0f park_dev=%.0f end_dev=%.0f trig_run=%lu end_run=%lu min_bursts=%lu track_gain=%.3f\n",
                  (int)kInvert, (int)kNegQ, g_manualGain, (unsigned long)kPostUs, (unsigned long)kCapTimeoutUs, (unsigned long)kCap,
                  (unsigned long)kBootBursts, kTrigDevHz, kParkDevHz, kEndDevHz, (unsigned long)kTrigRun, (unsigned long)kEndRun,
                  (unsigned long)kMinBursts, (double)lb::trackGain);
    Serial.printf("dbg info cpu_mhz=%lu xtal_mhz=%lu heap=%lu min_heap=%lu reset_reason=%d res_bytes=%lu exp_set=%d dump_all=%d sym_table=%d\n",
                  (unsigned long)g_cpuMHz, (unsigned long)rtc_clk_xtal_freq_get(), (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getMinFreeHeap(), (int)esp_reset_reason(), (unsigned long)sizeof(lb::Result), (int)g_expSet,
                  (int)g_dumpAll, (int)g_symTable);
    Serial.printf("dbg info dump_ctrl=0x%08lx dump_status=0x%08lx rx_gain_reg=0x%08lx\n", (unsigned long)regRead(kDumpCtrl),
                  (unsigned long)regRead(kDumpStatus), (unsigned long)regRead(kRxGain));
}

void printStatus(bool full) {
    Serial.printf("status period_us=%.1f proc_us=%.1f fc=%.0f pp=%.3g ok=%lu bad=%lu gain=%d agc=%d\n", g_dtN ? g_dtSum / g_dtN : 0.0,
                  g_procN ? g_procSum / g_procN : 0.0, g_fc, g_pp, (unsigned long)g_framesOk, (unsigned long)g_framesBad, g_manualGain, (int)g_agcOn);
#ifdef CONT_MODE
    if (g_capRunning) capPrint();
#endif
    if (full) {
        Serial.printf("dbg status2 dt_min=%.1f dt_max=%.1f proc_max=%.1f cap_cyc_mean=%.0f cap_cyc_max=%lu cap_fail=%lu park_n=%lu park_dev_mean=%.1f park_dev_rms=%.1f park_p_mean=%.3g short=%lu false_trig=%lu cap_ends=%lu hdr_ok=%lu heap=%lu state=%d drops=%lu\n",
                      g_dtMin < 1e8 ? g_dtMin : 0.0, g_dtMax, g_procMax, g_capN ? g_capSum / g_capN : 0.0, (unsigned long)g_capMax,
                      (unsigned long)g_capFail, (unsigned long)g_nN, g_nMean, g_nN > 1 ? sqrt(g_nM2 / (g_nN - 1)) : 0.0,
                      g_nN ? g_pSum / g_nN : 0.0, (unsigned long)g_shortFrames, (unsigned long)g_falseTrig, (unsigned long)g_capEnds,
                      (unsigned long)g_hdrOk, (unsigned long)ESP.getFreeHeap(), (int)g_state, (unsigned long)g_drops);
        Serial.printf("dbg long_gap n=%lu max_us=%.1f\n", (unsigned long)g_dtLongN, g_dtLongMax);
        Serial.printf("dbg errstats n=%lu mean=%.3f rms=%.3f hist[-5..5]=", (unsigned long)g_errCnt, g_errCnt ? g_errSum / g_errCnt : 0.0,
                      g_errCnt ? sqrt(g_errSq / g_errCnt) : 0.0);
        for (int i = 0; i < 11; i++) Serial.printf("%s%lu", i ? "," : "", (unsigned long)g_errHist[i]);
        Serial.println();
        Serial.printf("dbg mode=%s pn=%.4g thr=%.4g\n", "pulse", (double)g_pn, (double)g_thr);
    }
    g_dtSum = 0;
    g_dtN = 0;
    g_procSum = 0;
    g_procN = 0;
    g_dtMin = 1e9;
    g_dtMax = 0;
    g_dtLongMax = 0;
    g_dtLongN = 0;
    g_procMax = 0;
    g_capSum = 0;
    g_capMax = 0;
    g_capN = 0;
    g_nN = 0;
    g_nMean = 0;
    g_nM2 = 0;
    g_pSum = 0;
}

constexpr uint32_t kGuard = 0xA5C3F00Du;

struct FftBuf {
    uint32_t g0[4];
    float inR[32];
    uint32_t g1[4];
    float inI[32];
    uint32_t g2[4];
    float aR[32];
    uint32_t g3[4];
    float aI[32];
    uint32_t g4[4];
    float cR[32];
    uint32_t g5[4];
    float cI[32];
    uint32_t g6[4];
};

struct FftJob {
    uint32_t n;
    uint32_t seed;
    uint32_t cases;
    uint32_t mism;
    uint32_t guard;
    uint32_t inMod;
    uint32_t refN;
    float relAc;
    float relAref;
    float relCref;
    uint32_t cycAsm;
    uint32_t cycCpp;
    volatile bool done;
};

FftBuf g_fftBuf[2];
FftJob g_fftJob[2];
volatile bool g_fftBusy = false;
uint32_t g_fftTestN = 2000;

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

}

void serialInitTask(void* done) {
    Serial.begin(115200);
    xTaskNotifyGive((TaskHandle_t)done);
    vTaskDelete(nullptr);
}

void setup() {
    psramInit();
    xTaskCreatePinnedToCore(serialInitTask, "ser", 4096, xTaskGetCurrentTaskHandle(), 3, nullptr, 0);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    Serial.printf("psram size:%lu free:%lu largest:%lu\n", (unsigned long)ESP.getPsramSize(), (unsigned long)ESP.getFreePsram(), (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    g_cpuMHz = getCpuFrequencyMhz();
    Serial.printf("dbg boot reset_reason=%d cpu_mhz=%lu heap=%lu\n", (int)esp_reset_reason(), (unsigned long)g_cpuMHz,
                  (unsigned long)ESP.getFreeHeap());
#ifdef CONT_MODE
    contAlloc();
#endif
    if (!stageAlloc()) Serial.printf("dbg stage disabled free=%lu largest_internal=%lu\n", (unsigned long)ESP.getFreeHeap(),
                                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    else Serial.printf("dbg stage ready max=%lu\n", (unsigned long)g_stageCap);
    for (uint32_t r = 0; r < kDec; r++) {
        float th = 2.0f * (float)M_PI * (float)r / (float)kMixN;
        g_ec[r] = cosf(th);
        g_es[r] = -sinf(th);
    }
    fftInit();
    dcInit();
    g_bursts = (lb::Burst*)psAlloc(sizeof(lb::Burst) * kCap);
    g_scratch = (float*)heap_caps_malloc(sizeof(float) * kScratchN, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    g_burstsAlt = (lb::Burst*)psAlloc(sizeof(lb::Burst) * kCap);
    g_res = (lb::Result*)psAlloc(sizeof(lb::Result));
    Serial.printf("dbg alloc bursts=%p scratch=%p res=%p res_bytes=%lu\n", g_bursts, g_scratch, g_res, (unsigned long)sizeof(lb::Result));
    if (!g_bursts || !g_burstsAlt || !g_scratch || !g_res) {
        Serial.println("alloc failed");
        return;
    }
    if (!iqAlloc()) {
        Serial.printf("iq alloc failed free=%lu largest=%lu\n", (unsigned long)ESP.getFreePsram(),
                      (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        return;
    }
    Serial.printf("dbg iq_ready heap=%lu psram_free=%lu\n", (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getFreePsram());
    if (!rxInit()) {
        Serial.println("rx init failed");
        return;
    }
    if (xTaskCreatePinnedToCore(decodeTask, "dec", kDecStack, nullptr, kDecPrio, &g_decTask, kDecCore) != pdPASS) {
        Serial.println("decode task failed");
        return;
    }
#ifdef CONT_MODE
    if (xTaskCreatePinnedToCore(blockTask, "blk", 6144, nullptr, 5, nullptr, kDecCore) != pdPASS) {
        Serial.println("block task failed");
        return;
    }
#endif
    Serial.printf("dbg heap_after_init=%lu largest=%lu\n", (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    Serial.printf("rx ready sf=%u bw=%.0f lo_mhz=%lu ldro=%d burst=%lu samples at %.0f MS/s\n",
                  (unsigned)kSF, (double)kBwHz, (unsigned long)kLoMhz, (int)kLdro, (unsigned long)kBurstN, kFs / 1e6f);
    delay(100);
    applyGain();
    agcReset();
    g_lastStatus = millis();
    g_ready = true;
}

void capTest(uint32_t n, uint32_t rb) {
    uint32_t savedRb = g_rateBitsCur;
    uint32_t savedTo = g_capTimeoutCur;
    g_rateBitsCur = rb;
    g_capTimeoutCur = 60000;
    uint32_t ns[2] = {n / 2, n};
    double dur[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
        uint32_t cyc = 0;
        bool ok = captureBurst(ns[i], &cyc);
        dur[i] = (double)(g_capDoneCyc - cyc) / (double)g_cpuMHz;
        Serial.printf("cap n=%lu rb=0x%lx ok=%d ctrl=0x%08lx status=0x%08lx dur_us=%.1f first=0x%08lx last=0x%08lx\n", (unsigned long)ns[i],
                      (unsigned long)rb, (int)ok, (unsigned long)g_lastRes, (unsigned long)g_lastSt, dur[i], (unsigned long)kSamples[0],
                      (unsigned long)kSamples[ns[i] - 1]);
    }
    double dd = dur[1] - dur[0];
    if (dd > 0.0) Serial.printf("cap fs_est=%.3f MS/s latency_us=%.1f\n", (double)(ns[1] - ns[0]) / dd, dur[1] - (double)ns[1] / ((double)(ns[1] - ns[0]) / dd));
    g_rateBitsCur = savedRb;
    g_capTimeoutCur = savedTo;
}

void loop() {
    parPoll();
    if (!g_ready) {
        delay(1000);
        return;
    }
    pollSerial();
#ifdef CONT_MODE
    if (g_capWant) {
        capRun();
        return;
    }
#endif
    if (g_capReqN) {
        uint32_t n = g_capReqN;
        g_capReqN = 0;
        capTest(n, g_capReqRb);
        return;
    }
    uint32_t cyc = 0;
    if (!captureBurst(kBurstN, &cyc)) {
        g_capFail++;
        if (g_capFail <= 5 || millis() - g_lastFailMsg > 2000) {
            g_lastFailMsg = millis();
            Serial.printf("capture failures=%lu ctrl=0x%08lx status=0x%08lx\n", (unsigned long)g_capFail, (unsigned long)g_lastRes,
                          (unsigned long)g_lastSt);
        }
        return;
    }
    uint32_t c0 = esp_cpu_get_cycle_count();
    float fe;
    float pw;
    estimate(&fe, &pw);
    uint32_t c1 = esp_cpu_get_cycle_count();
    uint32_t capCyc = c0 - cyc;
    g_capSum += capCyc;
    g_capN++;
    if (capCyc > g_capMax) g_capMax = capCyc;
    double tUs = unwrapUs(cyc) + 0.5 * (double)kBurstN / (double)kFs * 1e6;
    if (g_lastT > 0.0) {
        double dt = tUs - g_lastT;
        if (dt < 5000.0) {
            g_dtSum += dt;
            g_dtN++;
            if (dt < g_dtMin) g_dtMin = dt;
            if (dt > g_dtMax) g_dtMax = dt;
        } else {
            g_dtLongN++;
            if (dt > g_dtLongMax) g_dtLongMax = dt;
        }
    }
    g_lastT = tUs;
    double pu = (double)(c1 - c0) / (double)g_cpuMHz;
    g_procSum += pu;
    g_procN++;
    if (pu > g_procMax) g_procMax = pu;
    if (g_cohOn) {
        g_cohT[g_cohK] = tUs;
        g_cohPh[g_cohK] = atan2f(g_cohSi, g_cohSr);
        g_cohFr[g_cohK] = g_cohF;
        g_cohP[g_cohK] = pw;
        g_cohK++;
        if (g_cohK >= g_cohTarget) {
            g_cohOn = false;
            cohReport();
        }
        return;
    }
    onBurst(tUs, fe, pw);
}