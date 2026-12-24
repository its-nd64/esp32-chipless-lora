#include "Arduino.h"
#include "math.h"
#include "stddef.h"
#include "stdint.h"
#include "string.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_phy_init.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/timer_group_reg.h"

namespace lb {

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

}

constexpr int kSfdFull = 2;

struct ChirpConfig {
    uint8_t sf = 7;
    uint32_t bwHz = 62500;
    uint16_t preambleSyms = 8;
    uint16_t sync0 = 24;
    uint16_t sync1 = 32;
    int32_t centerOffsetLsb = 0;
    uint32_t baseWordOverride = 0;
    float minStepUs = 2.0f;
    uint8_t atten = 100;
    uint32_t maxFrameMs = 500;
    bool invert = false;
    bool allowCoarse = false;
    bool alignCarry = true;
};

struct ChirpStats {
    uint32_t steps;
    float stepUs;
    float meanLateUs;
    float rmsLateUs;
    float maxLateUs;
    uint32_t hist[8];
};

bool chirpBegin(const ChirpConfig& cfg);
bool chirpSetMode(uint8_t sf, uint32_t bwHz);
bool chirpSetAtten(uint8_t a);
bool chirpCw(bool on);
uint8_t chirpAtten();
void chirpEnd();
bool chirpSendFrame(const uint16_t* symbols, size_t count);
bool chirpMeasureJitter(uint32_t symbols, ChirpStats& out);
float chirpSymbolUs();
float chirpStepUs();
uint32_t chirpStepsPerSymbol();
float chirpFrameMs(size_t count);
const char* chirpError();
const ChirpStats& chirpLastStats();
uint32_t chirpFrameCycles();
uint32_t chirpCpuMHz();
const uint32_t* chirpSymLate(uint32_t* n);
void chirpWriteCounts(uint32_t* out4);
uint32_t chirpReadWord();
uint32_t chirpBaseWord();
void chirpPrintInfo();
void chirpBench();

extern "C" {
void esp_phy_rftest_config(uint32_t mode);
void esp_phy_wifi_tx_tone(uint32_t start, uint32_t chan, uint32_t backoff);
void ram_start_tx_tone(uint32_t a, uint32_t b, uint32_t atten, uint32_t c, uint32_t d, uint32_t e);
void rom_i2c_writeReg(uint32_t block, uint32_t host, uint32_t reg, uint32_t data);
uint32_t rom_i2c_readReg(uint32_t block, uint32_t host, uint32_t reg);
void phy_dis_hw_set_freq(void);
void ram_pbus_force_test(int block, int sub, int value);
extern uint8_t phy_wifi_pll_track_en;
extern uint8_t phy_bt_pll_track_en;
extern uint8_t phy_force_wifi_chan_en;
extern uint8_t force_hw_set_freq_flag;
extern uint8_t phy_set_most_tpw_disbg;
}

namespace {

constexpr uint32_t kBlock = 0x63;
constexpr uint32_t kHost = 0;
constexpr double kLsbHz = 40000000.0 / 65536.0 * 0.75;
constexpr uint32_t kMaxSteps = 20000;
constexpr uint32_t kToneChan = 6;

struct Acc {
    uint64_t sum;
    uint64_t sumSq;
    uint32_t maxLate;
    uint32_t steps;
    uint32_t hist[8];
    uint32_t edge[7];
};

ChirpConfig g_cfg;
uint32_t* g_tbl = nullptr;
uint32_t g_N = 0;
uint32_t g_M = 0;
uint32_t g_base = 0;
uint32_t g_twoBase = 0;
uint32_t g_symCyc = 0;
uint32_t g_q = 0;
uint32_t g_r = 0;
uint32_t g_cpuMHz = 0;
uint32_t g_last = 0;
uint32_t g_next = 0;
uint32_t g_rem = 0;
float g_symUs = 0;
float g_stepUs = 0;
bool g_on = false;
bool g_stat = false;
const char* g_err = "";
Acc g_acc;
uint32_t g_symLate[1024];
uint32_t g_symIdx = 0;
uint32_t g_wr[3];
uint32_t g_wrMulti = 0;
uint32_t g_t0Cyc = 0;
uint32_t g_t1Cyc = 0;
ChirpStats g_lastStats;
uint32_t g_hw = 0;
uint32_t g_rawBase = 0;
double g_qMaxHz = 0;
double g_qRmsHz = 0;
uint32_t g_tblMin = 0;
uint32_t g_tblMax = 0;
int32_t g_alignShift = 0;
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

void intWdtSet(bool on) {
    WRITE_PERI_REG(TIMG_WDTWPROTECT_REG(1), 0x50D83AA1u);
    if (on) {
        WRITE_PERI_REG(TIMG_WDTFEED_REG(1), 1);
        SET_PERI_REG_MASK(TIMG_WDTCONFIG0_REG(1), TIMG_WDT_EN);
    } else {
        CLEAR_PERI_REG_MASK(TIMG_WDTCONFIG0_REG(1), TIMG_WDT_EN);
    }
    WRITE_PERI_REG(TIMG_WDTWPROTECT_REG(1), 0);
}

bool fail(const char* msg) {
    g_err = msg;
    return false;
}

constexpr uint32_t kAnaMaster = 0x3ff4e000u + 4u * kHost;
constexpr uint32_t kAnaBusy = 0x02000000u;
constexpr uint32_t kAnaWrite = 0x01000000u;

inline __attribute__((always_inline)) void anaWait() {
    volatile uint32_t* r = (volatile uint32_t*)kAnaMaster;
    while (*r & kAnaBusy) {
    }
}

inline __attribute__((always_inline)) void anaPut(uint32_t reg, uint32_t val) {
    volatile uint32_t* r = (volatile uint32_t*)kAnaMaster;
    while (*r & kAnaBusy) {
    }
    *r = kAnaWrite | (val << 16) | (reg << 8) | kBlock;
}

typedef int (*PbusRd)(int, int);
const PbusRd pbusRd = (PbusRd)0x40004414;
volatile uint32_t& toneReg = *(volatile uint32_t*)0x600060b8;
const uint8_t kCarBlk[5] = {4, 5, 1, 1, 0};
const uint8_t kCarSub[5] = {1, 1, 1, 2, 1};
const uint8_t kCarOnOrder[5] = {4, 2, 3, 0, 1};
uint16_t g_pbusSave[5];
bool g_carrierIsOff = false;

IRAM_ATTR void carrierOff() {
    if (g_carrierIsOff) return;
    for (int i = 0; i < 5; i++) g_pbusSave[i] = (uint16_t)pbusRd(kCarBlk[i], kCarSub[i]);
    toneReg &= ~(1u << 18);
    for (int i = 0; i < 5; i++) ram_pbus_force_test(kCarBlk[i], kCarSub[i], 0);
    g_carrierIsOff = true;
}

IRAM_ATTR void carrierOn() {
    if (!g_carrierIsOff) return;
    for (int i = 0; i < 5; i++) {
        int k = kCarOnOrder[i];
        ram_pbus_force_test(kCarBlk[k], kCarSub[k], g_pbusSave[k]);
    }
    toneReg |= 1u << 18;
    g_carrierIsOff = false;
}

void frameCarrierOn() {
    carrierOn();
    phy_dis_hw_set_freq();
    delayMicroseconds(500);
}

void frameCarrierOff() {
    carrierOff();
}

uint32_t readWord() {
    anaWait();
    uint32_t a = rom_i2c_readReg(kBlock, kHost, 3) & 0xFF;
    uint32_t b = rom_i2c_readReg(kBlock, kHost, 4) & 0xFF;
    uint32_t c = rom_i2c_readReg(kBlock, kHost, 5) & 0xFF;
    phy_dis_hw_set_freq();
    return (a << 16) | (b << 8) | c;
}

inline __attribute__((always_inline)) void pllPut(uint32_t w) {
    uint32_t d = w ^ g_last;
    uint32_t k = 0;
    if (d & 0xFF0000u) {
        anaPut(3, (w >> 16) & 0xFF);
        if (g_stat) g_wr[0]++;
        k++;
    }
    if (d & 0x00FF00u) {
        anaPut(4, (w >> 8) & 0xFF);
        if (g_stat) g_wr[1]++;
        k++;
    }
    if (d & 0x0000FFu) {
        anaPut(5, w & 0xFF);
        if (g_stat) g_wr[2]++;
        k++;
    }
    if (g_stat && k > 1) g_wrMulti++;
    g_last = w;
}

inline __attribute__((always_inline)) uint32_t shiftOf(uint32_t s) {
    uint32_t v = s & (g_N - 1);
    uint32_t sh = (uint32_t)(((uint64_t)v * g_M + g_N / 2) / g_N);
    return sh >= g_M ? 0 : sh;
}

IRAM_ATTR void playSteps(uint32_t startIdx, uint32_t count, bool down) {
    uint32_t idx = startIdx;
    uint32_t next = g_next;
    uint32_t rem = g_rem;
    const uint32_t M = g_M;
    const uint32_t q = g_q;
    const uint32_t r = g_r;
    const uint32_t twoBase = g_twoBase;
    const uint32_t* tbl = g_tbl;
    const bool stat = g_stat;
    uint32_t mx = 0;
    for (uint32_t j = 0; j < count; j++) {
        uint32_t now;
        do {
            now = esp_cpu_get_cycle_count();
        } while ((int32_t)(now - next) < 0);
        if (stat) {
            uint32_t late = now - next;
            if (late > mx) mx = late;
            g_acc.steps++;
            g_acc.sum += late;
            g_acc.sumSq += (uint64_t)late * late;
            if (late > g_acc.maxLate) g_acc.maxLate = late;
            uint32_t b = 0;
            while (b < 7 && late >= g_acc.edge[b]) b++;
            g_acc.hist[b]++;
        }
        uint32_t w = tbl[idx];
        if (down) w = twoBase - w;
        pllPut(w);
        next += q;
        rem += r;
        if (rem >= M) {
            rem -= M;
            next++;
        }
        if (++idx == M) idx = 0;
    }
    g_next = next;
    g_rem = rem;
    if (stat && g_symIdx < 1024) g_symLate[g_symIdx++] = mx;
}

IRAM_ATTR void playFrame(const uint16_t* sym, size_t count) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_symIdx = 0;
    g_t0Cyc = esp_cpu_get_cycle_count();
    g_next = g_t0Cyc + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < g_cfg.preambleSyms; i++) playSteps(0, M, false);
    playSteps(shiftOf(g_cfg.sync0), M, false);
    playSteps(shiftOf(g_cfg.sync1), M, false);
    for (int i = 0; i < kSfdFull; i++) playSteps(0, M, true);
    playSteps(0, M / 4, true);
    for (size_t i = 0; i < count; i++) playSteps(shiftOf(sym[i]), M, false);
    pllPut(g_base);
    anaWait();
    g_t1Cyc = esp_cpu_get_cycle_count();
}

IRAM_ATTR void playRepeat(uint32_t symbols) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_next = esp_cpu_get_cycle_count() + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < symbols; i++) playSteps(0, M, false);
    pllPut(g_base);
    anaWait();
}

bool buildTable(uint32_t base) {
    g_tbl = (uint32_t*)heap_caps_malloc((size_t)g_M * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_tbl) return fail("table alloc failed");
    double halfLsb = (double)g_cfg.bwHz * 0.5 / kLsbHz;
    if ((double)base < halfLsb + 4.0 || (double)base + halfLsb + 4.0 > 16777215.0) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
        return fail("base word too close to register edge");
    }
    double qMax = 0;
    double qSq = 0;
    uint32_t tMin = 0xFFFFFFFFu;
    uint32_t tMax = 0;
    for (uint32_t j = 0; j < g_M; j++) {
        double u = ((double)j + 0.5) / (double)g_M;
        double f = (u - 0.5) * (double)g_cfg.bwHz;
        long off = lround(f / kLsbHz);
        if (g_cfg.invert) off = -off;
        g_tbl[j] = (uint32_t)((long)base + off);
        double actual = (double)(g_cfg.invert ? -off : off) * kLsbHz;
        double err = actual - f;
        if (fabs(err) > qMax) qMax = fabs(err);
        qSq += err * err;
        if (g_tbl[j] < tMin) tMin = g_tbl[j];
        if (g_tbl[j] > tMax) tMax = g_tbl[j];
    }
    g_qMaxHz = qMax;
    g_qRmsHz = sqrt(qSq / (double)g_M);
    g_tblMin = tMin;
    g_tblMax = tMax;
    return true;
}

bool setTiming() {
    g_N = 1u << g_cfg.sf;
    g_cpuMHz = getCpuFrequencyMhz();
    double symUs = (double)g_N * 1e6 / (double)g_cfg.bwHz;
    uint32_t M = (uint32_t)(symUs / (double)g_cfg.minStepUs);
    if (M < 8) return fail("too few steps per symbol");
    if (M > kMaxSteps) return fail("too many steps per symbol");
    if (M < g_N && !g_cfg.allowCoarse) return fail("steps per symbol below symbol alphabet");
    g_M = M;
    g_symUs = (float)symUs;
    g_stepUs = (float)(symUs / (double)M);
    g_symCyc = (uint32_t)((uint64_t)g_N * g_cpuMHz * 1000000ull / g_cfg.bwHz);
    g_q = g_symCyc / M;
    g_r = g_symCyc % M;
    return true;
}

bool applyTable() {
    uint32_t base = g_rawBase;
    g_alignShift = 0;
    if (g_cfg.alignCarry) {
        uint32_t half = (uint32_t)ceil((double)g_cfg.bwHz * 0.5 / kLsbHz) + 2;
        uint32_t span = 2 * half;
        if (span <= 252) {
            uint32_t lo = (base - half) & 0xFFu;
            if (lo + span > 255) {
                uint32_t down = lo - (255 - span);
                uint32_t up = 256 - lo;
                int32_t shift = (down <= up) ? -(int32_t)down : (int32_t)up;
                base = (uint32_t)((int64_t)base + shift);
                g_alignShift = shift;
            }
        }
    }
    if (g_tbl) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
    }
    if (!buildTable(base)) return false;
    g_base = base;
    g_twoBase = 2 * base;
    pllPut(g_base);
    anaWait();
    return true;
}

void statBegin() {
    memset(&g_acc, 0, sizeof(g_acc));
    const float edgesUs[7] = {0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 50.0f};
    for (int i = 0; i < 7; i++) g_acc.edge[i] = (uint32_t)lroundf(edgesUs[i] * (float)g_cpuMHz);
    memset(g_wr, 0, sizeof(g_wr));
    g_wrMulti = 0;
    g_symIdx = 0;
    g_stat = true;
}

void statEnd(ChirpStats& out) {
    g_stat = false;
    double mhz = (double)g_cpuMHz;
    out.steps = g_acc.steps;
    out.stepUs = g_stepUs;
    out.meanLateUs = g_acc.steps ? (float)((double)g_acc.sum / g_acc.steps / mhz) : 0.0f;
    out.rmsLateUs = g_acc.steps ? (float)(sqrt((double)g_acc.sumSq / g_acc.steps) / mhz) : 0.0f;
    out.maxLateUs = (float)((double)g_acc.maxLate / mhz);
    for (int i = 0; i < 8; i++) out.hist[i] = g_acc.hist[i];
}

}

bool chirpBegin(const ChirpConfig& cfg) {
    if (g_on) chirpEnd();
    if (cfg.sf < 5 || cfg.sf > 12) return fail("sf out of range");
    if (cfg.bwHz < 1000) return fail("bandwidth too small");
    if (cfg.minStepUs < 1.0f) return fail("min step too small");
    g_cfg = cfg;
    if (!setTiming()) return false;

    esp_phy_rftest_config(1);
    esp_phy_enable(PHY_MODEM_WIFI);
    esp_phy_wifi_tx_tone(1, kToneChan, 0);
    ram_start_tx_tone(1, 0, cfg.atten, 0, 0, 0);
    phy_wifi_pll_track_en = 0;
    phy_bt_pll_track_en = 0;
    phy_force_wifi_chan_en = 1;
    force_hw_set_freq_flag = 1;
    phy_set_most_tpw_disbg = 1;
    delay(20);

    uint32_t hw = readWord();
    uint32_t base = cfg.baseWordOverride ? cfg.baseWordOverride : hw;
    g_rawBase = (uint32_t)((int64_t)base + cfg.centerOffsetLsb);
    g_last = hw;
    g_hw = hw;
    if (!applyTable()) return false;
    g_on = true;
    carrierOff();
    return true;
}

bool chirpSetMode(uint8_t sf, uint32_t bwHz) {
    if (!g_on) return fail("not started");
    const ChirpConfig old = g_cfg;
    g_cfg.sf = sf;
    g_cfg.bwHz = bwHz;
    if (setTiming() && applyTable()) return true;
    g_cfg = old;
    if (!setTiming() || !applyTable()) chirpEnd();
    return false;
}

bool chirpCw(bool on) {
    if (!g_on) return fail("not started");
    if (on) frameCarrierOn();
    else frameCarrierOff();
    return true;
}

bool chirpSetAtten(uint8_t a) {
    if (!g_on) return fail("not started");
    volatile uint32_t* r = (volatile uint32_t*)0x3ff460b8u;
    uint32_t v = *r;
    v &= ~(0xFFu << 10);
    v |= (((uint32_t)(-(int32_t)a)) & 0xFFu) << 10;
    *r = v;
    g_cfg.atten = a;
    return true;
}

uint8_t chirpAtten() {
    return g_cfg.atten;
}

void chirpEnd() {
    if (!g_on) return;
    carrierOn();
    phy_dis_hw_set_freq();
    pllPut(g_base);
    anaWait();
    esp_phy_wifi_tx_tone(0, kToneChan, 0);
    if (g_tbl) {
        heap_caps_free(g_tbl);
        g_tbl = nullptr;
    }
    g_on = false;
}

bool chirpSendFrame(const uint16_t* symbols, size_t count) {
    if (!g_on) return fail("not started");
    if (count && !symbols) return fail("null symbols");
    if (chirpFrameMs(count) > (float)g_cfg.maxFrameMs) return fail("frame longer than maxFrameMs");
    statBegin();
    frameCarrierOn();
    intWdtSet(false);
    portENTER_CRITICAL(&g_mux);
    playFrame(symbols, count);
    portEXIT_CRITICAL(&g_mux);
    intWdtSet(true);
    frameCarrierOff();
    statEnd(g_lastStats);
    return true;
}

bool chirpMeasureJitter(uint32_t symbols, ChirpStats& out) {
    if (!g_on) return fail("not started");
    if (symbols == 0) return fail("zero symbols");
    if ((float)symbols * g_symUs / 1000.0f > (float)g_cfg.maxFrameMs) return fail("measurement longer than maxFrameMs");
    statBegin();
    frameCarrierOn();
    intWdtSet(false);
    portENTER_CRITICAL(&g_mux);
    playRepeat(symbols);
    portEXIT_CRITICAL(&g_mux);
    intWdtSet(true);
    frameCarrierOff();
    statEnd(out);
    return true;
}

float chirpSymbolUs() {
    return g_symUs;
}

float chirpStepUs() {
    return g_stepUs;
}

uint32_t chirpStepsPerSymbol() {
    return g_M;
}

float chirpFrameMs(size_t count) {
    return ((float)g_cfg.preambleSyms + 2.25f + (float)kSfdFull + (float)count) * g_symUs / 1000.0f;
}

const char* chirpError() {
    return g_err;
}

const ChirpStats& chirpLastStats() {
    return g_lastStats;
}

uint32_t chirpFrameCycles() {
    return g_t1Cyc - g_t0Cyc;
}

uint32_t chirpCpuMHz() {
    return g_cpuMHz;
}

const uint32_t* chirpSymLate(uint32_t* n) {
    *n = g_symIdx;
    return g_symLate;
}

void chirpWriteCounts(uint32_t* out4) {
    out4[0] = g_wr[0];
    out4[1] = g_wr[1];
    out4[2] = g_wr[2];
    out4[3] = g_wrMulti;
}

uint32_t chirpReadWord() {
    return readWord();
}

uint32_t chirpBaseWord() {
    return g_base;
}

void chirpPrintInfo() {
    Serial.printf("dbg tx cfg sf=%u bw=%lu pre=%u sync=%u/%u atten=%u base_override=%lu center_off_lsb=%ld min_step_us=%.2f invert=%d max_frame_ms=%lu tone_chan=%lu\n",
                  (unsigned)g_cfg.sf, (unsigned long)g_cfg.bwHz, (unsigned)g_cfg.preambleSyms, (unsigned)g_cfg.sync0,
                  (unsigned)g_cfg.sync1, (unsigned)g_cfg.atten, (unsigned long)g_cfg.baseWordOverride, (long)g_cfg.centerOffsetLsb,
                  g_cfg.minStepUs, (int)g_cfg.invert, (unsigned long)g_cfg.maxFrameMs, (unsigned long)kToneChan);
    Serial.printf("dbg tx timing cpu_mhz=%lu N=%lu M=%lu sym_cyc=%lu q=%lu r=%lu sym_us=%.3f step_us=%.3f step_hz=%.1f lsb_hz=%.3f\n",
                  (unsigned long)g_cpuMHz, (unsigned long)g_N, (unsigned long)g_M, (unsigned long)g_symCyc, (unsigned long)g_q,
                  (unsigned long)g_r, g_symUs, g_stepUs, (double)g_cfg.bwHz / (double)g_M, kLsbHz);
    Serial.printf("dbg tx pll hw_word=0x%06lx base=0x%06lx two_base=0x%06lx readback=0x%06lx last_written=0x%06lx align_shift_lsb=%ld\n", (unsigned long)g_hw,
                  (unsigned long)g_base, (unsigned long)g_twoBase, (unsigned long)readWord(), (unsigned long)g_last, (long)g_alignShift);
    Serial.printf("dbg tx table min=0x%06lx max=0x%06lx span_lsb=%lu q_max_hz=%.1f q_rms_hz=%.1f first=0x%06lx mid=0x%06lx last=0x%06lx\n",
                  (unsigned long)g_tblMin, (unsigned long)g_tblMax, (unsigned long)(g_tblMax - g_tblMin), g_qMaxHz, g_qRmsHz,
                  g_tbl ? (unsigned long)g_tbl[0] : 0ul, g_tbl ? (unsigned long)g_tbl[g_M / 2] : 0ul,
                  g_tbl ? (unsigned long)g_tbl[g_M - 1] : 0ul);
}

void chirpBench() {
    if (!g_on) {
        Serial.println("dbg tx bench: not started");
        return;
    }
    const uint32_t n = 2000;
    const uint32_t a = g_base & 0xFFu;
    const uint32_t b = (a == 255u) ? a - 1u : a + 1u;
    const double mhz = (double)g_cpuMHz;
    portENTER_CRITICAL(&g_mux);
    phy_dis_hw_set_freq();
    anaWait();
    uint32_t t0 = esp_cpu_get_cycle_count();
    for (uint32_t i = 0; i < n; i++) anaPut(5, (i & 1u) ? b : a);
    uint32_t t1 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t t2 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t t3 = esp_cpu_get_cycle_count();
    anaPut(5, a);
    uint32_t t4 = esp_cpu_get_cycle_count();
    anaWait();
    uint32_t r0 = esp_cpu_get_cycle_count();
    for (uint32_t i = 0; i < n / 4; i++) rom_i2c_writeReg(kBlock, kHost, 5, (i & 1u) ? b : a);
    uint32_t r1 = esp_cpu_get_cycle_count();
    phy_dis_hw_set_freq();
    anaPut(5, a);
    anaWait();
    portEXIT_CRITICAL(&g_mux);
    g_last = g_base;
    Serial.printf("dbg tx bench direct_issue_us=%.3f direct_total_us=%.3f idle_store_us=%.3f rom_us=%.3f n=%lu cpu_mhz=%lu\n",
                  (double)(t1 - t0) / n / mhz, (double)(t2 - t0) / n / mhz, (double)(t4 - t3) / mhz,
                  (double)(r1 - r0) / (n / 4) / mhz, (unsigned long)n, (unsigned long)g_cpuMHz);
}

namespace {

struct Mode {
    uint8_t sf;
    uint32_t bwHz;
};

constexpr Mode kModes[] = {
    {7, 31250},
    {8, 31250},
    {9, 31250},
    {7, 41667},
    {8, 41667},
    {9, 41667},
    {7, 62500},
    {8, 62500},
    {9, 62500},
    {10, 62500},
    {7, 125000},
    {8, 125000},
    {9, 125000},
    {10, 125000},
    {11, 125000},
    {7, 250000},
    {8, 250000},
    {9, 250000},
    {10, 250000},
    {11, 250000},
    {12, 250000},
    {7, 500000},
    {8, 500000},
    {9, 500000},
    {10, 500000},
    {11, 500000},
    {12, 500000},
};
constexpr size_t kModeCount = sizeof(kModes) / sizeof(kModes[0]);
size_t g_mode = 21;

uint8_t curSf() { return kModes[g_mode].sf; }
uint32_t curBw() { return kModes[g_mode].bwHz; }

constexpr uint8_t kPreamble = 8;
constexpr uint16_t kSync0 = 8;
constexpr uint16_t kSync1 = 16;
uint8_t g_cr = 4;
constexpr bool kCrc = true;
constexpr bool kLdro = true;

constexpr int kMaxSyms = 900;
constexpr uint32_t kBeaconMs = 491;

uint8_t g_dbgNibs[520];
unsigned g_dbgCnt = 0;
unsigned g_dbgCrc = 0;
uint8_t g_dbgFirst[12];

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
    g_dbgCrc = 0;
    if (crc) {
        unsigned chk = lb::payloadCrc(payload, n);
        g_dbgCrc = chk;
        for (unsigned j = 0; j < 4; j++) nibs[cnt++] = (chk >> (4 * j)) & 15;
    }
    g_dbgCnt = cnt;
    memcpy(g_dbgNibs, nibs, cnt);
    unsigned hrows = sf - 2;
    unsigned take = hrows - 5;
    unsigned avail = cnt < take ? cnt : take;
    uint8_t first[12];
    memset(first, 0, sizeof(first));
    lb::headerNibbles(n, cr, crc, first);
    memcpy(first + 5, nibs, avail);
    memcpy(g_dbgFirst, first, sizeof(first));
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

char s_line[256];
size_t s_len = 0;
bool s_ready = false;
uint32_t s_counter = 0;
uint32_t s_lastBeacon = 0;
uint32_t s_beaconMs = kBeaconMs;
bool s_beaconOn = true;
bool s_verbose = false;
bool s_fixed = true;
char s_fixText[64] = "0123456789 the quick brown fox 9876543";
uint32_t s_frameId = 0;
uint32_t s_sent = 0;
uint32_t s_failed = 0;
float s_lateMaxAll = 0;
double s_wallErrSum = 0;
uint32_t s_wallErrN = 0;

void printStats(const char* label, const ChirpStats& st) {
    Serial.printf("dbg tx %s steps=%lu step_us=%.3f late_mean_us=%.3f late_rms_us=%.3f late_max_us=%.3f hist[<0.1,<0.5,<1,<2,<5,<10,<50,>=50us]=%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                  label, (unsigned long)st.steps, st.stepUs, st.meanLateUs, st.rmsLateUs, st.maxLateUs, (unsigned long)st.hist[0],
                  (unsigned long)st.hist[1], (unsigned long)st.hist[2], (unsigned long)st.hist[3], (unsigned long)st.hist[4],
                  (unsigned long)st.hist[5], (unsigned long)st.hist[6], (unsigned long)st.hist[7]);
    uint32_t n = 0;
    const uint32_t* late = chirpSymLate(&n);
    Serial.printf("dbg tx %s max_late_per_call_us(%lu):", label, (unsigned long)n);
    for (uint32_t i = 0; i < n; i++) Serial.printf(" %.2f", (double)late[i] / (double)chirpCpuMHz());
    Serial.println();
}

void sendPayload(const uint8_t* p, size_t n, const char* tag) {
    uint16_t syms[kMaxSyms];
    int ns = loraEncode(p, (unsigned)n, curSf(), g_cr, kCrc, kLdro, syms, kMaxSyms);
    if (ns < 0) {
        Serial.println("tx encode failed");
        return;
    }
    s_frameId++;
    if (s_verbose) {
        Serial.printf("dbg tx FRAME %lu up_ms=%lu tag=%s len=%u syms=%d exp_frame_ms=%.3f heap=%lu text=\"", (unsigned long)s_frameId,
                      (unsigned long)millis(), tag, (unsigned)n, ns, chirpFrameMs((size_t)ns), (unsigned long)ESP.getFreeHeap());
        for (size_t i = 0; i < n; i++) Serial.write((p[i] >= 32 && p[i] < 127) ? p[i] : '.');
        Serial.print("\" hex=");
        for (size_t i = 0; i < n; i++) Serial.printf("%02x", p[i]);
        Serial.printf(" crc=0x%04x\n", g_dbgCrc);
        Serial.print("dbg tx hdr_nibs:");
        for (unsigned i = 0; i < curSf() - 2u; i++) Serial.printf(" %x", g_dbgFirst[i]);
        Serial.printf("\ndbg tx data_nibs(%u, whitened+crc):", g_dbgCnt);
        for (unsigned i = 0; i < g_dbgCnt; i++) Serial.printf(" %x", g_dbgNibs[i]);
        Serial.println();
        Serial.print("dbg tx syms:");
        for (int i = 0; i < ns; i++) Serial.printf(" %u", (unsigned)syms[i]);
        Serial.println();
        Serial.flush();
    }
    uint32_t m0 = micros();
    bool ok = chirpSendFrame(syms, (size_t)ns);
    uint32_t m1 = micros();
    if (ok) s_sent++;
    else s_failed++;
    if (!ok) {
        Serial.printf("tx failed len=%u err=%s\n", (unsigned)n, chirpError());
        return;
    }
    double cycUs = (double)chirpFrameCycles() / (double)chirpCpuMHz();
    double expUs = (double)chirpFrameMs((size_t)ns) * 1000.0;
    double wallUs = (double)(m1 - m0);
    s_wallErrSum += cycUs - expUs;
    s_wallErrN++;
    const ChirpStats& st = chirpLastStats();
    if (st.maxLateUs > s_lateMaxAll) s_lateMaxAll = st.maxLateUs;
    if (s_verbose) {
        Serial.printf("tx sent len=%u syms=%d frame_ms=%.1f wall_us=%.0f cyc_minus_exp_us=%.1f\n", (unsigned)n, ns,
                      chirpFrameMs((size_t)ns), wallUs, cycUs - expUs);
        printStats("frame", st);
    }
}

void printTotals() {
    Serial.printf("tx st sent=%lu failed=%lu late_max_us=%.2f atten=%u beacon=%d rate_ms=%lu fixed=%d min_heap=%lu up_ms=%lu\n",
                  (unsigned long)s_sent, (unsigned long)s_failed, s_lateMaxAll, (unsigned)chirpAtten(), (int)s_beaconOn,
                  (unsigned long)s_beaconMs, (int)s_fixed, (unsigned long)ESP.getMinFreeHeap(), (unsigned long)millis());
}

void printAppInfo() {
    Serial.printf("dbg tx app sf=%u bw=%lu pre=%u sync=%u/%u cr=%u crc=%d ldro=%d max_syms=%d beacon_ms=%lu reset_reason=%d heap=%lu\n",
                  (unsigned)curSf(), (unsigned long)curBw(), (unsigned)kPreamble, (unsigned)kSync0, (unsigned)kSync1, (unsigned)g_cr,
                  (int)kCrc, (int)kLdro, kMaxSyms, (unsigned long)kBeaconMs, (int)esp_reset_reason(), (unsigned long)ESP.getFreeHeap());
}

unsigned maxLen(const Mode& m) {
    uint8_t data[255] = {};
    uint16_t syms[kMaxSyms];
    float symMs = (float)(1u << m.sf) * 1000.0f / (float)m.bwHz;
    for (unsigned n = 255; n > 0; n--) {
        int ns = loraEncode(data, n, m.sf, g_cr, kCrc, kLdro, syms, kMaxSyms);
        if (ns > 0 && ((float)kPreamble + 2.25f + (float)kSfdFull + (float)ns) * symMs <= (float)g_cfg.maxFrameMs) return n;
    }
    return 0;
}

void printModes() {
    for (size_t i = 0; i < kModeCount; i++)
        Serial.printf("%c%2u sf=%u bw=%lu max_len=%u\n", i == g_mode ? '*' : ' ', (unsigned)i, (unsigned)kModes[i].sf,
                      (unsigned long)kModes[i].bwHz, maxLen(kModes[i]));
}

void setMode(const char* arg) {
    char* end = nullptr;
    unsigned long i = strtoul(arg, &end, 10);
    while (*end == ' ') end++;
    if (end == arg || *end || i >= kModeCount) {
        Serial.println("tx bad mode");
        return;
    }
    if (!chirpSetMode(kModes[i].sf, kModes[i].bwHz)) {
        Serial.printf("tx mode failed: %s\n", chirpError());
        return;
    }
    g_mode = i;
    Serial.printf("tx mode=%lu sf=%u bw=%lu sym_us=%.1f steps=%lu\n", i, (unsigned)curSf(), (unsigned long)curBw(),
                  chirpSymbolUs(), (unsigned long)chirpStepsPerSymbol());
}

bool handleCmd(char* s) {
    char* sp = strchr(s, ' ');
    size_t cl = sp ? (size_t)(sp - s) : strlen(s);
    char* arg = sp ? sp + 1 : s + cl;
    auto is = [&](const char* w) { return cl == strlen(w) && !strncmp(s, w, cl); };
    if (is("i")) {
        printAppInfo();
        chirpPrintInfo();
    } else if (is("m")) {
        if (*arg) setMode(arg);
        else printModes();
        s_lastBeacon = millis();
    } else if (is("j")) {
        unsigned n = (unsigned)atoi(arg);
        if (n == 0) n = 20;
        ChirpStats st;
        if (chirpMeasureJitter(n, st)) {
            char lab[24];
            snprintf(lab, sizeof(lab), "jitter%u", n);
            printStats(lab, st);
        } else {
            Serial.printf("dbg tx jitter failed: %s\n", chirpError());
        }
    } else if (is("bench")) {
        bool was = s_beaconOn;
        s_beaconOn = false;
        chirpBench();
        s_beaconOn = was;
        s_lastBeacon = millis();
    } else if (is("b")) {
        s_beaconOn = !s_beaconOn;
        Serial.printf("tx beacon=%d\n", (int)s_beaconOn);
    } else if (is("rate") && *arg) {
        s_beaconMs = (uint32_t)atoi(arg);
        if (s_beaconMs < 150) s_beaconMs = 150;
        Serial.printf("tx rate_ms=%lu\n", (unsigned long)s_beaconMs);
    } else if (is("fix") && *arg) {
        strncpy(s_fixText, arg, sizeof(s_fixText) - 1);
        s_fixText[sizeof(s_fixText) - 1] = 0;
        s_fixed = true;
        Serial.printf("tx fixed=\"%s\"\n", s_fixText);
    } else if (is("nofix")) {
        s_fixed = false;
        Serial.println("tx fixed off");
    } else if (is("sym")) {
        uint16_t syms[kMaxSyms];
        int ns = 0;
        char* tok = strtok(arg, " ,");
        while (tok && ns < kMaxSyms) {
            syms[ns++] = (uint16_t)(atoi(tok) & ((1 << curSf()) - 1));
            tok = strtok(nullptr, " ,");
        }
        if (ns == 0) {
            Serial.println("tx sym needs values");
            return true;
        }
        uint32_t m0 = micros();
        bool ok = chirpSendFrame(syms, (size_t)ns);
        uint32_t m1 = micros();
        Serial.printf("tx raw %s syms=%d wall_us=%lu\n", ok ? "sent" : "failed", ns, (unsigned long)(m1 - m0));
        if (ok && s_verbose) printStats("raw", chirpLastStats());
    } else if (is("cr") && *arg) {
        int v = atoi(arg);
        if (v >= 1 && v <= 4) {
            g_cr = (uint8_t)v;
            Serial.printf("tx cr=4/%d\n", 4 + v);
        } else {
            Serial.println("tx cr needs 1..4");
        }
    } else if (is("cw") && *arg) {
        bool on = atoi(arg) != 0;
        if (on) s_beaconOn = false;
        bool ok = chirpCw(on);
        Serial.printf("tx cw=%d %s\n", (int)on, ok ? "ok" : "failed");
    } else if (is("att")) {
        if (*arg) {
            int v = atoi(arg);
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            bool ok = chirpSetAtten((uint8_t)v);
            Serial.printf("tx atten=%u %s\n", (unsigned)chirpAtten(), ok ? "ok" : "failed");
        } else {
            Serial.printf("tx atten=%u\n", (unsigned)chirpAtten());
        }
        s_lastBeacon = millis();
    } else if (is("v")) {
        s_verbose = !s_verbose;
        Serial.printf("tx verbose=%d\n", (int)s_verbose);
    } else if (is("st")) {
        printTotals();
    } else {
        return false;
    }
    return true;
}
}

void setup() {
    Serial.begin(115200);
    ChirpConfig cfg;
    cfg.sf = curSf();
    cfg.bwHz = curBw();
    cfg.preambleSyms = kPreamble;
    cfg.sync0 = kSync0;
    cfg.sync1 = kSync1;
    cfg.minStepUs = 2.0f;
    Serial.printf("tx boot reset_reason=%d\n", (int)esp_reset_reason());
    if (!chirpBegin(cfg)) {
        Serial.printf("begin failed: %s\n", chirpError());
        return;
    }
    Serial.println("tx cmds: i, m [index], bench, cw 0|1, j [n], b, rate ms, fix text, nofix, cr 1..4, att n, v, sym n n n, st; other line = payload");
    Serial.println("tx ready");
    s_ready = true;
    s_lastBeacon = millis();
}

void loop() {
    if (!s_ready) {
        delay(1000);
        return;
    }
    while (Serial.available()) {
        int c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (s_len) {
                s_line[s_len] = 0;
                if (!handleCmd(s_line)) sendPayload((const uint8_t*)s_line, s_len, "typed");
                s_len = 0;
                s_lastBeacon = millis();
            }
        } else if (s_len < sizeof(s_line) - 1) {
            s_line[s_len++] = (char)c;
        }
    }
    if (s_beaconOn && millis() - s_lastBeacon >= s_beaconMs) {
        s_lastBeacon = millis();
        if (s_fixed) {
            sendPayload((const uint8_t*)s_fixText, strlen(s_fixText), "fixed");
        } else {
            char buf[32];
            int n = snprintf(buf, sizeof(buf), "LORA %lu", (unsigned long)s_counter++);
            sendPayload((const uint8_t*)buf, (size_t)n, "beacon");
        }
        if (s_frameId % 50 == 0) printTotals();
    }
}