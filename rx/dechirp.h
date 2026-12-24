#pragma once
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

