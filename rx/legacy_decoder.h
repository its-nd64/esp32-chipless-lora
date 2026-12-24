#pragma once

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
