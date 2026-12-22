#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include <sys/lock.h>
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_private/phy.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/dport_access.h"
#include "soc/dport_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>

namespace lb {

inline bool burstModel = true;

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
    uint8_t symBad[kMaxSym];
    float usedRatio;
};

inline bool symIsBad(const Result* r, int i) { return r->symBad[i] != 0; }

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
    h->corrected = corrected > 255u ? 255 : (uint8_t)corrected;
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

inline float fracf(float x) { return x - floorf(x); }

inline float wrapHz(float r, float decHz) { return r - decHz * roundf(r / decHz); }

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

inline float frameModel(float tau, float T, const Params& p) {
    int j = (int)floorf(tau / T);
    float u = tau / T - (float)j;
    float n = (float)(1u << p.sf);
    if (j >= p.preamble + 2) return p.bwHz * (0.5f - u);
    float shift = 0;
    if (j == p.preamble) shift = (float)p.sync0 / n;
    else if (j == p.preamble + 1) shift = (float)p.sync1 / n;
    return p.bwHz * (fracf(u + shift) - 0.5f);
}

inline bool burstOn(const Params& p) { return burstModel && p.burstUs > 0.0f && p.decHz > 0.0f; }

inline float frameRes(float f, float tau, float T, const Params& p) {
    if (!burstOn(p)) return wrapHz(f - frameModel(tau, T, p), p.decHz);
    float hB = 0.5f * p.burstUs;
    float t0 = tau - hB;
    float t1 = tau + hB;
    if (t0 < 0.0f) return wrapHz(f - frameModel(t1 - 0.5f * p.burstUs, T, p), p.decHz);
    float f0 = frameModel(t0, T, p);
    float f1 = frameModel(t1, T, p);
    int j0 = (int)floorf(t0 / T);
    int j1 = (int)floorf(t1 / T);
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

inline SyncFit syncSearch(const Burst* b, int n, float centre, float lo, float hi, float step, float T, const Params& p, float* scratch, float clipHz = 3000.0f) {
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

inline bool syncFrame(const Burst* b, int n, float powerThreshold, const Params& p, Result* res, float* scratch) {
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
    float cs = (p.tsHi - p.tsLo) > 500.0f ? 4.0f : 1.0f;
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
    return true;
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

State g_state = kBoot;
uint32_t g_bootN = 0;
uint32_t g_bootRej = 0;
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
    REG_CLR_BIT(kRxGain, BIT(23));
    LoPlan plan = loPlan(mhz);
    directRetune(plan);
    loSelect(plan.alternate);
    chip7_sleep_params[0] &= ~0x20320u;
    set_rx_gain_table(plan.mhz, 0);
    _lock_release(&lock);
}

void applyGain() {
    uint32_t gain = REG_READ(kRxGain);
    if (g_manualGain < 0)
        REG_CLR_BIT(kRxGain, BIT(23));
    else
        REG_WRITE(kRxGain, (gain & 0x7fffffu) | ((uint32_t)g_manualGain << 24) | BIT(23));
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
    uint32_t bytes = REG_READ(kDumpBytes);
    REG_WRITE(kDumpCtrl, 0);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, (owner & ~DPORT_MAC_DUMP_MODE_M) | (3u << DPORT_MAC_DUMP_MODE_S));
    REG_WRITE(kDumpBytes, 0x03020100u);
    REG_WRITE(kDumpCtrl, n | BIT(31) | g_rateBitsCur);
    uint32_t t0 = esp_cpu_get_cycle_count();
    REG_SET_BIT(kDumpCtrl, BIT(19));
    REG_CLR_BIT(kDumpCtrl, BIT(19));
    uint32_t limit = g_capTimeoutCur * g_cpuMHz;
    while (!(REG_READ(kDumpCtrl) & BIT(18))) {
        if (esp_cpu_get_cycle_count() - t0 > limit) break;
    }
    g_capDoneCyc = esp_cpu_get_cycle_count();
    uint32_t result = REG_READ(kDumpCtrl);
    uint32_t status = REG_READ(kDumpStatus);
    g_lastRes = result;
    g_lastSt = status;
    REG_WRITE(kDumpCtrl, 0);
    if (kPostUs) esp_rom_delay_us(kPostUs);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
    REG_WRITE(kDumpBytes, bytes);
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
float g_dcWr[kDcFft];
float g_dcWi[kDcFft];
uint8_t g_dcRev[kDcFft];

struct DcSeg {
    int lo;
    int hi;
    float d;
};

void dcInit() {
    for (uint32_t i = 0; i < kDcFft; i++) {
        float a = -2.0f * (float)M_PI * (float)i / (float)kDcFft;
        g_dcWr[i] = cosf(a);
        g_dcWi[i] = sinf(a);
        uint32_t r = 0;
        for (uint32_t b = 0; b < 6; b++)
            if (i & (1u << b)) r |= 1u << (5 - b);
        g_dcRev[i] = (uint8_t)r;
    }
}

void IRAM_ATTR dcFft(float* re, float* im) {
    for (uint32_t i = 0; i < kDcFft; i++) {
        uint32_t j = g_dcRev[i];
        if (j > i) {
            float t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }
    for (uint32_t len = 2; len <= kDcFft; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t step = kDcFft / len;
        for (uint32_t k = 0; k < half; k++) {
            float wr = g_dcWr[k * step];
            float wi = g_dcWi[k * step];
            for (uint32_t a = k; a < kDcFft; a += len) {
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

bool dcSeg(float tb, float w0, float T, DcSeg* g) {
    float half = 0.5f * (float)(kGroups - 1);
    g->d = w0 - tb;
    g->lo = (int)ceilf(g->d + half);
    g->hi = (int)ceilf(g->d + T + half);
    if (g->lo < 0) g->lo = 0;
    if (g->hi > (int)kGroups) g->hi = kGroups;
    return g->hi - g->lo >= 4;
}

void IRAM_ATTR dcBase(const IqRec& q, const DcSeg& g, float T, float fc, int sym, float* re, float* im) {
    const float slope = (float)kBwHz / T / kDecRate;
    float u = ((float)g.lo - 0.5f * (float)(kGroups - 1) - g.d) / T;
    float f0 = ((float)kBwHz * (u + (float)sym / (float)(1 << kSF) - 0.5f) + fc) / kDecRate;
    float a = 2.0f * (float)M_PI * (f0 + 0.5f * slope);
    float b = 2.0f * (float)M_PI * slope;
    float wr = cosf(a);
    float wi = -sinf(a);
    float dr = cosf(b);
    float di = -sinf(b);
    float zr = q.scale;
    float zi = 0.0f;
    for (int m = g.lo; m < g.hi; m++) {
        float x = (float)q.v[2 * m];
        float y = (float)q.v[2 * m + 1];
        re[m] = x * zr - y * zi;
        im[m] = x * zi + y * zr;
        float t = zr * wr - zi * wi;
        zi = zr * wi + zi * wr;
        zr = t;
        t = wr * dr - wi * di;
        wi = wr * di + wi * dr;
        wr = t;
    }
}

float dcSplit(const float* re, const float* im, const DcSeg& g, float mwr, int tw) {
    int mw = (int)ceilf(mwr);
    float cr = cosf((float)M_PI * mwr);
    float ci = -sinf((float)M_PI * mwr);
    float ar = 0, ai = 0, br = 0, bi = 0;
    for (int m = g.lo; m < g.hi; m++) {
        uint32_t k = (uint32_t)(tw * m) & (kDcFft - 1);
        float pr = re[m] * g_dcWr[k] - im[m] * g_dcWi[k];
        float pi = re[m] * g_dcWi[k] + im[m] * g_dcWr[k];
        if (m < mw) {
            ar += pr;
            ai += pi;
        } else if (m & 1) {
            br -= pr;
            bi -= pi;
        } else {
            br += pr;
            bi += pi;
        }
    }
    float sr = ar + cr * br - ci * bi;
    float si = ai + cr * bi + ci * br;
    return sr * sr + si * si;
}

float dcPreamble(const Job& jb, float ts, float T, float fc) {
    float re[kGroups];
    float im[kGroups];
    float score = 0;
    uint32_t first = 0;
    float half = 0.5f * (float)(kGroups - 1);
    for (int j = 1; j < (int)kPreamble + 2; j++) {
        int sym = j == (int)kPreamble ? kSync0 : j == (int)kPreamble + 1 ? kSync1 : 0;
        float w0 = ts + (float)j * T;
        while (first < jb.iqN && w0 - jb.b[first].t > half) first++;
        for (uint32_t i = first; i < jb.iqN; i++) {
            if (w0 - jb.b[i].t + T < -half) break;
            DcSeg g;
            if (!dcSeg(jb.b[i].t, w0, T, &g)) continue;
            dcBase(iqAt(jb.iqBank, i), g, T, fc, sym, re, im);
            float mwr = half + g.d + (1.0f - (float)sym / (float)(1 << kSF)) * T;
            score += dcSplit(re, im, g, mwr, 0);
        }
    }
    return score;
}

bool dcSymbol(const Job& jb, float w0, float T, float fc, uint32_t* first, uint16_t* sym, float* ratio) {
    float e[kCand];
    float re[kGroups];
    float im[kGroups];
    float xr[kDcFft];
    float xi[kDcFft];
    float half = 0.5f * (float)(kGroups - 1);
    for (int c = 0; c < kCand; c++) e[c] = 0.0f;
    while (*first < jb.iqN && w0 - jb.b[*first].t > half) (*first)++;
    bool any = false;
    for (uint32_t i = *first; i < jb.iqN; i++) {
        if (w0 - jb.b[i].t + T < -half) break;
        DcSeg g;
        if (!dcSeg(jb.b[i].t, w0, T, &g)) continue;
        any = true;
        dcBase(iqAt(jb.iqBank, i), g, T, fc, kSymOff, re, im);
        memset(xr, 0, sizeof(xr));
        memset(xi, 0, sizeof(xi));
        for (int m = g.lo; m < g.hi; m++) {
            xr[m] = re[m];
            xi[m] = im[m];
        }
        dcFft(xr, xi);
        for (int c = 0; c < kCand; c++) {
            float mwr = half + g.d + (1.0f - (float)(c * kStepSym + kSymOff) / (float)(1 << kSF)) * T;
            int mw = (int)ceilf(mwr);
            if (mw >= g.hi) {
                e[c] += xr[c] * xr[c] + xi[c] * xi[c];
            } else if (mw <= g.lo) {
                int k = c + (int)kDcFft / 2;
                e[c] += xr[k] * xr[k] + xi[k] * xi[k];
            } else {
                e[c] += dcSplit(re, im, g, mwr, c);
            }
        }
    }
    if (!any) {
        *sym = 0;
        *ratio = -1.0f;
        return false;
    }
    int best = 0;
    for (int c = 1; c < kCand; c++)
        if (e[c] > e[best]) best = c;
    float second = 1e-9f;
    for (int c = 0; c < kCand; c++)
        if (c != best && e[c] > second) second = e[c];
    *sym = (uint16_t)(best * kStepSym + kSymOff);
    *ratio = e[best] / second;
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
    float off = 0;
    float top = -1.0f;
    for (int k = -10; k <= 12; k++) {
        float e = 1000.0f * (float)k;
        float sc = dcPreamble(jb, r->tsUs, T, r->fcHz + e);
        if (sc > top) {
            top = sc;
            off = e;
        }
    }
    float tEnd = jb.b[jb.iqN - 1].t;
    for (float nudge : kNudge) {
        float fc = r->fcHz + off + nudge;
        uint32_t first = 0;
        int count = 0;
        int total = 8;
        bool header = false;
        lb::Header h = {};
        while (count < total && r->tdatUs + (float)count * T < tEnd) {
            dcSymbol(jb, r->tdatUs + (float)count * T, T, fc, &first, &hard[count], &ratio[count]);
            count++;
            if (count == 8 && !header) {
                for (float rt : kRatios) {
                    uint8_t extra[8];
                    for (int i = 0; i < 8; i++) bad[i] = ratio[i] < rt ? 1 : 0;
                    if (lb::decodeHeader(hard, bad, 8, kSF, &h, extra)) {
                        header = true;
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
        for (float rt : kRatios) {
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
                    r->symBad[i] = bad[i];
                }
                return true;
            }
        }
    }
    return false;
}

bool runDecoders(const Job& jb, float* syncMs, float* dcMs) {
    uint32_t t0 = micros();
    bool synced = lb::syncFrame(jb.b, (int)jb.n, jb.thr, g_prm, g_res, g_scratch);
    uint32_t t1 = micros();
    bool ok = synced && dcDecode(jb, g_res);
    *syncMs = (float)(t1 - t0) / 1000.0f;
    *dcMs = (float)(micros() - t1) / 1000.0f;
    return ok;
}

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
    float syncMs = 0;
    float dcMs = 0;
    bool ok = runDecoders(jb, &syncMs, &dcMs);
    uint32_t dt = micros() - t0;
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
                Serial.println("S,idx,rx,exp,err");
                for (int i = 0; i < cmp; i++)
                    Serial.printf("S,%d,%u,%u,%d\n", i, (unsigned)g_res->symbols[i], (unsigned)g_exp[i], circErr(g_res->symbols[i], g_exp[i], N));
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
    if (g_dumpNext || g_dumpAll) {
        g_dumpNext = false;
        dumpBursts(jb.b, n);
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

void zeroStats() {
    memset(g_errHist, 0, sizeof(g_errHist));
    g_errSum = 0;
    g_errSq = 0;
    g_errCnt = 0;
    g_framesOk = 0;
    g_framesBad = 0;
    g_hdrOk = 0;
    g_drops = 0;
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
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5)) == 0) {
            agcFlush();
            readSerial();
            if (g_state != kRec && millis() - g_lastStatus >= kStatusMs) {
                g_lastStatus = millis();
                printStatus(false);
            }
            continue;
        }
        decodeJob(g_job);
        g_decBusy = false;
        readSerial();
        vTaskDelay(1);
    }
}

void agcTick();

void finishFrame(const char* why) {
    uint32_t n = g_recCount > g_quiet ? g_recCount - g_quiet : 0;
    g_state = kIdle;
    g_run = 0;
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
        g_drops++;
        return;
    }
    g_job = {g_bursts, n, g_recCount, g_quiet, g_thr, g_pp, g_fc, psig, pnoise, ppk, g_manualGain, g_frameId, why, g_iqW, n < kIqMax ? n : kIqMax};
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
    g_run = 0;
    g_state = kBoot;
}

void startRec() {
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
                  (double)(phi / plo), (unsigned long)REG_READ(kRxGain));
    g_deadTries = 0;
    if (agcSeedJump()) return;
    g_bootRej = 0;
    g_run = 0;
    g_state = kIdle;
}

void onBurst(double tUs, float fe, float p) {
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
                    Serial.printf("dbg dead_capture rx re-prepared try=%lu gain=%d reg=0x%08lx\n", (unsigned long)g_deadTries, g_manualGain, (unsigned long)REG_READ(kRxGain));
                } else {
                    applyGain();
                    Serial.printf("dbg dead_capture gain reapplied reg=0x%08lx\n", (unsigned long)REG_READ(kRxGain));
                }
            }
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
    bool parked = p < g_thr;
    g_quiet = parked ? g_quiet + 1 : 0;
    if (g_quiet >= kEndRun) finishFrame("quiet");
    else if (g_recCount >= kCap) {
        g_capEnds++;
        finishFrame("cap");
        enterBoot();
    }
}

void printInfo() {
    Serial.printf("dbg info sf=%u bw=%.0f pre=%u sync=%u/%u ldro=%d fs=%.0f burstN=%lu dec=%lu groups=%lu decrate=%.0f lo_mhz=%lu\n",
                  (unsigned)kSF, (double)kBwHz, (unsigned)kPreamble, (unsigned)kSync0, (unsigned)kSync1, (int)kLdro, kFs, (unsigned long)kBurstN,
                  (unsigned long)kDec, (unsigned long)kGroups, kDecRate, (unsigned long)kLoMhz);
    Serial.printf("dbg info invert=%d negq=%d manual_gain=%d post_us=%lu cap_timeout_us=%lu cap=%lu boot_bursts=%lu trig_dev=%.0f park_dev=%.0f end_dev=%.0f trig_run=%lu end_run=%lu min_bursts=%lu\n",
                  (int)kInvert, (int)kNegQ, g_manualGain, (unsigned long)kPostUs, (unsigned long)kCapTimeoutUs, (unsigned long)kCap,
                  (unsigned long)kBootBursts, kTrigDevHz, kParkDevHz, kEndDevHz, (unsigned long)kTrigRun, (unsigned long)kEndRun,
                  (unsigned long)kMinBursts);
    Serial.printf("dbg info cpu_mhz=%lu xtal_mhz=%lu heap=%lu min_heap=%lu reset_reason=%d res_bytes=%lu exp_set=%d dump_all=%d sym_table=%d\n",
                  (unsigned long)g_cpuMHz, (unsigned long)rtc_clk_xtal_freq_get(), (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getMinFreeHeap(), (int)esp_reset_reason(), (unsigned long)sizeof(lb::Result), (int)g_expSet,
                  (int)g_dumpAll, (int)g_symTable);
    Serial.printf("dbg info dump_ctrl=0x%08lx dump_status=0x%08lx rx_gain_reg=0x%08lx\n", (unsigned long)REG_READ(kDumpCtrl),
                  (unsigned long)REG_READ(kDumpStatus), (unsigned long)REG_READ(kRxGain));
}

void printStatus(bool full) {
    Serial.printf("status period_us=%.1f proc_us=%.1f fc=%.0f pp=%.3g ok=%lu bad=%lu gain=%d agc=%d\n", g_dtN ? g_dtSum / g_dtN : 0.0,
                  g_procN ? g_procSum / g_procN : 0.0, g_fc, g_pp, (unsigned long)g_framesOk, (unsigned long)g_framesBad, g_manualGain, (int)g_agcOn);
    if (full) {
        Serial.printf("dbg status2 dt_min=%.1f dt_max=%.1f proc_max=%.1f cap_cyc_mean=%.0f cap_cyc_max=%lu cap_fail=%lu park_n=%lu park_dev_mean=%.1f park_dev_rms=%.1f park_p_mean=%.3g short=%lu false_trig=%lu cap_ends=%lu hdr_ok=%lu heap=%lu state=%d drops=%lu\n",
                      g_dtMin < 1e8 ? g_dtMin : 0.0, g_dtMax, g_procMax, g_capN ? g_capSum / g_capN : 0.0, (unsigned long)g_capMax,
                      (unsigned long)g_capFail, (unsigned long)g_nN, g_nMean, g_nN > 1 ? sqrt(g_nM2 / (g_nN - 1)) : 0.0,
                      g_nN ? g_pSum / g_nN : 0.0, (unsigned long)g_shortFrames, (unsigned long)g_falseTrig, (unsigned long)g_capEnds,
                      (unsigned long)g_hdrOk, (unsigned long)ESP.getFreeHeap(), (int)g_state, (unsigned long)g_drops);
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
    g_procMax = 0;
    g_capSum = 0;
    g_capMax = 0;
    g_capN = 0;
    g_nN = 0;
    g_nMean = 0;
    g_nM2 = 0;
    g_pSum = 0;
}

void handleCmd(char* s) {
    if (!strncmp(s, "exp ", 4)) {
        strncpy(g_expText, s + 4, sizeof(g_expText) - 1);
        g_expText[sizeof(g_expText) - 1] = 0;
        g_expSet = true;
        Serial.printf("dbg cmd exp=\"%s\"\n", g_expText);
    } else if (!strncmp(s, "g ", 2)) {
        g_manualGain = atoi(s + 2);
        if (g_manualGain > 255) g_manualGain = 255;
        if (g_manualGain < 0) g_manualGain = 0;
        g_agcOn = false;
        applyGain();
        enterBoot();
        Serial.printf("dbg cmd gain=%d reg=0x%08lx agc off recalibrating\n", g_manualGain, (unsigned long)REG_READ(kRxGain));
    } else if (!strncmp(s, "agc", 3) && (s[3] == 0 || s[3] == ' ')) {
        const char* a = s + (s[3] ? 4 : 3);
        int x = 0;
        int y = 0;
        float lo = 0;
        float hi = 0;
        if (!strncmp(a, "win ", 4)) {
            if (sscanf(a + 4, "%f %f", &lo, &hi) == 2 && lo > 0.0f && hi > 1.5f * lo) {
                g_agcLo = lo;
                g_agcHi = hi;
            } else {
                Serial.println("agc win needs lo hi with hi > 1.5*lo");
            }
        } else {
            int n = *a ? sscanf(a, "%d %d", &x, &y) : 0;
            if (n == 1) {
                g_agcOn = x != 0;
                if (g_agcOn) {
                    agcReset();
                    enterBoot();
                }
            } else if (n == 2 && x >= 0 && y <= 255 && x < y) {
                g_agcGMin = x;
                g_agcGMax = y;
                agcReset();
            } else if (n >= 1) {
                Serial.println("agc needs 0|1, gmin gmax, or win lo hi");
            }
        }
        Serial.printf("agc on=%d gain=%d range=%d..%d ceil=%d win=%.0f..%.0f\n", (int)g_agcOn, g_manualGain, g_agcGMin, g_agcGMax,
                      g_agcCeil, (double)g_agcLo, (double)g_agcHi);
    } else if (!strncmp(s, "est", 3) && (s[3] == 0 || s[3] == ' ')) {
        if (s[3] == ' ') g_estFft = atoi(s + 4) != 0;
        Serial.printf("est fft=%d fftN=%lu groups=%lu chirp_rate_hz_per_s=%.3g last_sign=%d\n", (int)g_estFft, (unsigned long)kFftN,
                      (unsigned long)kGroups, (double)kChirpRate, g_fftSign);
    } else if (!strncmp(s, "coh", 3) && (s[3] == 0 || s[3] == ' ')) {
        int n = atoi(s + 3);
        if (n < 8) n = 64;
        if (n > (int)kCohMax) n = (int)kCohMax;
        g_cohTarget = (uint32_t)n;
        g_cohK = 0;
        g_cohOn = true;
        Serial.printf("coh capturing %d bursts, needs steady tone\n", n);
    } else if (!strncmp(s, "say ", 4)) {
        char up[96];
        size_t k = 0;
        for (const char* c = s + 4; *c && k < sizeof(up) - 1; c++) up[k++] = (char)toupper((unsigned char)*c);
        up[k] = 0;
        for (int i = 1; i <= 5; i++) Serial.printf("\a!!! ACTION NEEDED (%d/5): %s !!!\n", i, up);
    } else if (!strncmp(s, "bm ", 3)) {
        lb::burstModel = atoi(s + 3) != 0;
        Serial.printf("dbg cmd bm=%d\n", (int)lb::burstModel);
    } else if (!strncmp(s, "cap ", 4)) {
        char* e1 = nullptr;
        long n = strtol(s + 4, &e1, 10);
        unsigned long rb = (e1 && *e1) ? strtoul(e1, nullptr, 16) : (unsigned long)kRateBits;
        if (n < 64) n = 64;
        if (n > 8192) n = 8192;
        g_capReqRb = (uint32_t)rb;
        g_capReqN = (uint32_t)n;
    } else if (!strncmp(s, "dn ", 3)) {
        g_dnLimit = atoi(s + 3) != 0;
        Serial.printf("dbg cmd dn_limit=%d\n", (int)g_dnLimit);
    } else if (!strncmp(s, "q ", 2)) {
        g_terse = atoi(s + 2) != 0;
        Serial.printf("dbg cmd terse=%d\n", (int)g_terse);
    } else if (!strcmp(s, "expoff")) {
        g_expSet = false;
        Serial.println("dbg cmd expoff");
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
        Serial.printf("dbg cmd unknown \"%s\" (cap n [ratebits_hex], est 0|1, bm 0|1, dn 0|1, coh n, exp text, expoff, d, D, v, z, st, i, g n, agc, q x, say text)\n", s);
    }
}

void pollSerial() {
    if (g_cmdReady) {
        handleCmd(g_cmdRun);
        g_cmdReady = false;
    }
}

}

void setup() {
    psramInit();
    Serial.begin(115200);
    Serial.printf("psram size:%lu free:%lu largest:%lu\n", (unsigned long)ESP.getPsramSize(), (unsigned long)ESP.getFreePsram(), (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    g_cpuMHz = getCpuFrequencyMhz();
    Serial.printf("dbg boot reset_reason=%d cpu_mhz=%lu heap=%lu\n", (int)esp_reset_reason(), (unsigned long)g_cpuMHz,
                  (unsigned long)ESP.getFreeHeap());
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
    if (!g_ready) {
        delay(1000);
        return;
    }
    pollSerial();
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