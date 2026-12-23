#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#define IRAM_ATTR
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT 0
#define MALLOC_CAP_SPIRAM 0
#include <chrono>
double nowus(){return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void* heap_caps_malloc(size_t n,int){return malloc(n);}
struct Ser{void printf(const char*f,...){va_list a;va_start(a,f);vprintf(f,a);va_end(a);}} Serial;
uint32_t micros(){return 0;}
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

constexpr uint8_t kSF=7;constexpr uint32_t kBwHz=500000;constexpr bool kLdro=true;constexpr bool kInvert=false;
constexpr uint8_t kPreamble=8;constexpr uint16_t kSync0=8,kSync1=16;constexpr uint32_t kGroups=32;constexpr float kDecRate=1e6f;
constexpr uint32_t kCap=6144;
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
};

lb::Params g_prm={kSF,kBwHz,kPreamble,kSync0,kSync1,kLdro,250.f,900.f,32.f,kDecRate};
lb::Result* g_res; float* g_scratch;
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

constexpr int kStepSym = kLdro ? 4 : 1;
constexpr int kCand = (1 << kSF) / kStepSym;
constexpr int kSymOff = kLdro ? 1 : 0;
constexpr uint32_t kDcFft = 64;
static_assert(kSF == 7 && kBwHz == 500000 && kLdro, "dechirp decoder supports sf7 bw500k ldro");
constexpr int kDcMaxSym = lb::kMaxSym;
float g_dcWr[kDcFft];
float g_dcWi[kDcFft];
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
int16_t g_ncoI[kNco + kNco / 4];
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

__attribute__((optimize("O3"))) void IRAM_ATTR dcBase(const IqRec& q, const DcSeg& g, float fc, int sym, float* re, float* im) {
    float u = ((float)g.lo - kDcHalf - g.d) * (1.0f / kDcT);
    float f0 = ((float)kBwHz * (u + (float)sym * (1.0f / (float)(1 << kSF)) - 0.5f) + fc) * (1.0f / kDecRate);
    uint32_t inc = (uint32_t)(int32_t)((f0 + (float)kBwHz / kDcT / kDecRate * 0.5f) * 4294967296.0f);
    const uint32_t dinc = (uint32_t)((float)kBwHz / kDcT / kDecRate * 4294967296.0f);
    uint32_t ph = 0;
    for (int m = g.lo; m < g.hi; m++) {
        int32_t r, i;
        mixOne(q.v, m, ph, &r, &i);
        re[m] = (float)r * kQ;
        im[m] = (float)i * kQ;
        ph += inc;
        inc += dinc;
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
    uint32_t k = (uint32_t)(tw * lo) & (kDcFft - 1);
    for (int m = lo; m < hi; m++) {
        float pr = re[m] * g_dcWr[k] - im[m] * g_dcWi[k];
        float pi = re[m] * g_dcWi[k] + im[m] * g_dcWr[k];
        if (m & 1) {
            c += pr;
            d += pi;
        } else {
            a += pr;
            b += pi;
        }
        k += step;
        if (k >= kDcFft) k -= kDcFft;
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
        dcBase(q, g, fc, kSymOff, re, im);
        pfAdd(kPfMix, &pt);
        for (int m = 0; m < g.lo; m++) re[m] = im[m] = tr[m] = ti[m] = 0.0f;
        for (int m = g.lo; m < g.hi; m++) {
            tr[m] = re[m] * g_dcWr[m] - im[m] * g_dcWi[m];
            ti[m] = re[m] * g_dcWi[m] + im[m] * g_dcWr[m];
        }
        for (int m = g.hi; m < (int)kGroups; m++) re[m] = im[m] = tr[m] = ti[m] = 0.0f;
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
        tr[m] = re[m] * g_dcWr[m] - im[m] * g_dcWi[m];
        ti[m] = re[m] * g_dcWi[m] + im[m] * g_dcWr[m];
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
constexpr int kCoarseHi = 11;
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

void coarseSearch(const Job& jb, float tau, float fc, float* bestTs, float* best) {
    static float e[kWinN][4];
    uint32_t first = 0;
    for (int n = 0; n < kWinN; n++) {
        int at = n + kCoarseLo;
        float w0 = (tau + (float)at) * kDcT;
        first = firstBurst(jb, w0, first);
        int last = kCoarseHi - kCoarseLo;
        e[n][0] = n < last + (int)kPreamble ? corrWin(jb, w0, 0, false, fc, first) : 0.0f;
        e[n][1] = n >= (int)kPreamble && n <= last + (int)kPreamble ? corrWin(jb, w0, kSync0, false, fc, first) : 0.0f;
        e[n][2] = n >= (int)kPreamble + 1 && n <= last + (int)kPreamble + 1 ? corrWin(jb, w0, kSync1, false, fc, first) : 0.0f;
        e[n][3] = n >= (int)kPreamble + 2 ? corrWin(jb, w0, 0, true, fc, first) : 0.0f;
    }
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

void fineSearch(const Job& jb, float ts0, float fc0, float* bestTs, float* bestFc, float* best) {
    float sc[2 * kFineF + 1][2 * kFineT + 1] = {};
    const float shift = (float)kBwHz / kDcT;
    uint32_t first = 0;
    for (int j = 0; j < kPreWin; j++) {
        float w0 = ts0 + (float)j * kDcT;
        first = firstBurst(jb, w0 - kFineDt * (float)kFineT, first);
        int fIt[2 * kFineT + 1];
        if (j >= (int)kPreamble + 2)
            for (int it = -kFineT; it <= kFineT; it++) fIt[it + kFineT] = firstBurst(jb, w0 + kFineDt * (float)it, first);
        for (int ie = -kFineF; ie <= kFineF; ie++) {
            float base = fc0 + kFineDf * (float)ie;
            if (j < (int)kPreamble + 2) {
                fineUp(jb, w0, preSym(j), base, first, sc[ie + kFineF]);
                continue;
            }
            for (int it = -kFineT; it <= kFineT; it++) {
                float dt = kFineDt * (float)it;
                sc[ie + kFineF][it + kFineT] += corrWin(jb, w0 + dt, 0, true, base + dt * shift, fIt[it + kFineT]);
            }
        }
    }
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

bool corrSync(const Job& jb, lb::Result* r) {
    memset(r, 0, sizeof(*r));
    if (jb.iqN < 2 * kDetWin) return false;
    uint32_t pt = pfNow();
    float F[kDetBins];
    float S[kDetBins] = {};
    const IqRec* iq = jobIq(jb);
    for (uint32_t i = 0; i < kDetWin; i++) {
        detSpectrum(iq[i], gridPhase((double)jb.b[i].t), false, F);
        for (int k = 0; k < kDetBins; k++) S[k] += F[k];
    }
    float fu = detFreq(S, nullptr);
    constexpr uint32_t kRun = 5;
    float ring[kRun][kDetBins] = {};
    float fd = 0;
    float top = 0;
    uint32_t end = jb.iqN < 90 ? jb.iqN : 90;
    for (uint32_t i = 8; i < end; i++) {
        detSpectrum(iq[i], gridPhase((double)jb.b[i].t), true, ring[i % kRun]);
        for (int k = 0; k < kDetBins; k++) {
            S[k] = 0;
            for (uint32_t j = 0; j < kRun; j++) S[k] += ring[j][k];
        }
        float quality = 0;
        float f = detFreq(S, &quality);
        if (i >= 8 + kRun && quality > top) {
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

bool runDecoders(const Job& jb, float* syncMs, float* dcMs) {
    int n = (int)jb.n;
    bool oldOk = false;
    *syncMs = 0;
    *dcMs = 0;
    if (g_det) {
        uint32_t a = micros();
        bool sy = corrSync(jb, g_res);
        uint32_t b = micros();
        bool got = sy && dcDecode(jb, g_res);
        *syncMs = (float)(b - a) / 1000.0f;
        *dcMs = (float)(micros() - b) / 1000.0f;
        if (got) g_fcPrior += 0.2f * (g_res->fcHz - g_fcPrior);
        return got;
    }
    if (g_cmp || g_dcMode == 0) {
        lb::syncOnly = false;
        oldOk = lb::decodeFrame(jb.b, n, jb.thr, g_prm, g_res, g_scratch);
        if (!g_cmp) return oldOk;
    }
    bool oldHdr = g_cmp && g_res->headerOk;
    uint32_t t0 = micros();
    lb::syncOnly = true;
    lb::decodeFrame(jb.b, n, jb.thr, g_prm, g_res, g_scratch);
    lb::syncOnly = false;
    uint32_t t1 = micros();
    bool ok = dcDecode(jb, g_res);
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
        ok = lb::decodeFrame(jb.b, n, jb.thr, g_prm, g_res, g_scratch);
    }
    return ok;
}



struct RawMeta {
    unsigned long id, n, iqN, pass, stage;
    int ok, header, gain;
    float rssi, snr, fc, ts;
};

static bool replayLineEnd(const char* s, int pos) {
    if (pos < 0) return false;
    while (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r' || s[pos] == '\n') pos++;
    return s[pos] == 0;
}

static int replayHexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool replayFinite(float x) { return isfinite((double)x); }

int replayMain(const char* path) {
    FILE* f = fopen(path, "r");
    if (!f) { printf("REPLAY_ERROR open=%s\n", path); return 1; }
    static lb::Burst b[kCap];
    static bool bSeen[kCap] = {};
    static bool qSeen[kCap] = {};
    iqAlloc();
    dcInit();
    detReset();
    g_fcPrior = 105000.0f;
    g_res = nullptr;
    char line[1024];
    RawMeta meta = {};
    unsigned long nb = 0, nq = 0, count = 0, errors = 0;
    bool have = false;
    while (fgets(line, sizeof(line), f)) {
        if (!strncmp(line, "RAW_BEGIN", 9)) {
            if (have) {
                printf("REPLAY_ERROR duplicate_begin\n");
                errors++;
            }
            have = true;
            nb = nq = 0;
            memset(bSeen, 0, sizeof(bSeen));
            memset(qSeen, 0, sizeof(qSeen));
            RawMeta next = {};
            int used = -1;
            int fields = sscanf(line, "RAW_BEGIN id=%lu n=%lu iqN=%lu ok=%d header=%d pass=%lu rssi=%f snr=%f gain=%d fc=%f stage=%lu ts=%f%n",
                                &next.id, &next.n, &next.iqN, &next.ok, &next.header, &next.pass,
                                &next.rssi, &next.snr, &next.gain, &next.fc, &next.stage, &next.ts, &used);
            if (fields != 12 || !replayLineEnd(line, used) || next.n == 0 || next.iqN == 0 ||
                next.n > kCap || next.iqN > kCap || !replayFinite(next.rssi) || !replayFinite(next.snr) ||
                !replayFinite(next.fc) || !replayFinite(next.ts)) {
                printf("REPLAY_ERROR header fields=%d\n", fields);
                errors++;
                have = false;
                continue;
            }
            meta = next;
            continue;
        }
        if (!strncmp(line, "B,", 2)) {
            if (!have) continue;
            unsigned long idx;
            float t, freq, p;
            int used = -1;
            bool valid = sscanf(line, "B,%lu,%f,%f,%f%n", &idx, &t, &freq, &p, &used) == 4 &&
                         replayLineEnd(line, used) && idx < meta.n && !bSeen[idx] &&
                         replayFinite(t) && replayFinite(freq) && replayFinite(p);
            if (!valid) {
                printf("REPLAY_ERROR burst\n");
                errors++;
                have = false;
                continue;
            }
            b[idx].t = t; b[idx].f = freq; b[idx].p = p;
            bSeen[idx] = true;
            nb++;
            continue;
        }
        if (!strncmp(line, "Q,", 2)) {
            if (!have) continue;
            unsigned long idx;
            float scale;
            char hex[256];
            int used = -1;
            bool valid = sscanf(line, "Q,%lu,%f,%255s%n", &idx, &scale, hex, &used) == 3 &&
                         replayLineEnd(line, used) && idx < meta.iqN && !qSeen[idx] && replayFinite(scale) &&
                         strlen(hex) == 4 * kGroups;
            for (uint32_t j = 0; valid && j < 4 * kGroups; j++) valid = replayHexDigit(hex[j]) >= 0;
            if (!valid) {
                printf("REPLAY_ERROR iq\n");
                errors++;
                have = false;
                continue;
            }
            for (uint32_t j = 0; j < 2 * kGroups; j++) {
                int hi = replayHexDigit(hex[2 * j]);
                int lo = replayHexDigit(hex[2 * j + 1]);
                g_iq[0][idx].v[j] = (int8_t)((hi << 4) | lo);
            }
            g_iq[0][idx].scale = scale;
            qSeen[idx] = true;
            nq++;
            continue;
        }
        if (!strncmp(line, "RAW_END", 7)) {
            if (!replayLineEnd(line, 7)) {
                printf("REPLAY_ERROR end\n");
                errors++;
                have = false;
                continue;
            }
            if (!have) continue;
            if (nb != meta.n || nq != meta.iqN) {
                printf("REPLAY_ERROR id=%lu n=%lu iqN=%lu nb=%lu nq=%lu\n", meta.id, meta.n, meta.iqN, nb, nq);
                errors++;
                have = false;
                continue;
            }
            static lb::Result r;
            memset(&r, 0, sizeof(r));
            g_res = &r;
            Job jb = {};
            jb.b = b; jb.n = meta.n; jb.iqN = meta.iqN; jb.iqBank = 0; jb.frameId = meta.id; jb.gain = meta.gain;
            g_pfPass = 0; g_stageN = 0;
            bool sy = corrSync(jb, &r);
            bool ok = sy && dcDecode(jb, &r);
            unsigned long replay_pass = g_pfPass;
            printf("REPLAY id=%lu chip_ok=%d replay_ok=%d sy=%d chip_header=%d replay_header=%d chip_pass=%lu replay_pass=%lu rssi=%.9g snr=%.9g gain=%d fc=%.9g stage=%lu replay_fc=%.9g replay_ts=%.9g replay_syms=%d\n",
                   meta.id, meta.ok, (int)ok, (int)sy, meta.header, (int)r.headerOk, meta.pass, replay_pass,
                   (double)meta.rssi, (double)meta.snr, meta.gain, (double)meta.fc, meta.stage,
                   (double)r.fcHz, (double)r.tsUs, r.symbolCount);
            count++;
            have = false;
        }
    }
    if (have) {
        printf("REPLAY_ERROR missing_end id=%lu\n", meta.id);
        errors++;
    }
    fclose(f);
    printf("REPLAY_DONE count=%lu\n", count);
    return errors ? 1 : 0;
}

int main(int c,char**v){
    if (c >= 3 && !strcmp(v[1], "replay")) return replayMain(v[2]);
    double noise=atof(v[1]); int trials=atoi(v[2]);
    static lb::Burst b[1200]; static lb::Result r; g_res=&r;
    const char* msg="0123456789 the quick brown fox 9876543";
    uint16_t ref[600]; int nref=loraEncode((const uint8_t*)msg,strlen(msg),7,4,true,true,ref,600);
    iqAlloc(); dcInit(); srand(7);
    auto urand=[](){return (rand()+1.0)/(RAND_MAX+2.0);};
    int trig=0,ok=0,fa=0; double tS=0,tD=0, abst=1000; long idle=0;
    for(int tr=0;tr<trials;tr++){
        double T=256, bw=500000, fc=105000+(urand()-0.5)*30000, gap=8000+urand()*3000, t0=abst+gap;
        detReset(); bool rec=false; int n=0; double base=0, trigT=0, tEnd=t0+(12.25+nref)*T+4000;
        for(double t=abst+urand()*100;t<tEnd;t+=(rec?102:120)+(urand()-0.5)*4){
            float yr[32],yi[32]; double ph=urand()*6.28; double pe=0;
            for(int m=0;m<32;m++){
                double tau=t+m-15.5-t0; double f=fc; bool on=tau>=-500 && tau<(12.25+nref)*T;
                if(on){
                    if(tau<10*T){int j=floor(tau/T); double u=tau/T-j; double sh=j==8?8/128.0:j==9?16/128.0:0; f+=bw*(fmod(u+sh,1.0)-0.5);}
                    else if(tau<12.25*T){double u=fmod(tau/T,1.0); f+=bw*(0.5-u);}
                    else {int sy=(tau-12.25*T)/T; double u=(tau-12.25*T)/T-sy; f+=bw*(fmod(u+ref[sy]/128.0,1.0)-0.5);}
                }
                ph+=2*M_PI*f/1e6;
                double g=sqrt(-2*log(urand()))*noise*0.707, a=2*M_PI*urand();
                yr[m]=(on?cos(ph):0)+g*cos(a); yi[m]=(on?sin(ph):0)+g*sin(a); pe+=yr[m]*yr[m]+yi[m]*yi[m];
            }
            iqPack(yr,yi);
            if(!rec){
                idle++;
                if(detPush(t,0,pe/32,g_iqLast)){
                    if(t<t0-500){fa++; detReset(); continue;}
                    rec=true; trigT=t; base=g_detP[g_detIdx].t;
                    for(uint32_t k=0;k<kDetWin;k++){uint32_t j=(g_detIdx+k)%kDetWin; b[k]={(float)(g_detP[j].t-base),0,g_detP[j].p}; iqAt(0,k)=g_detIq[j];}
                    n=kDetWin;
                }
            } else {
                if(n<1000){iqAt(0,n)=g_iqLast; b[n]={(float)(t-base),0,(float)(pe/32)}; n++;}
                if(t-trigT>=42000) break;
            }
        }
        abst=tEnd+100;
        if(!rec) continue;
        trig++;
        Job jb={}; jb.b=b; jb.n=n; jb.iqN=n; jb.iqBank=0;
        double a0=nowus(); bool sy=corrSync(jb,g_res); double a1=nowus(); bool d=sy&&dcDecode(jb,g_res); double a2=nowus();
        tS+=a1-a0; tD+=a2-a1;
        if(d && !memcmp(g_res->payload,msg,38)) ok++;
    }
    printf("noise=%.2f snr=%.1f detected=%d/%d decoded=%d false=%d per %ld idle bursts sync_us=%.0f dc_us=%.0f\n",noise,-20*log10(noise),trig,trials,ok,fa,idle,tS/(trig?trig:1),tD/(trig?trig:1));
    return 0;
}
