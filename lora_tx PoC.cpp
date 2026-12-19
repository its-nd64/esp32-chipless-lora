#include <Arduino.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_phy_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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
    return (uint16_t)(crc ^ p[n - 1] ^ ((uint16_t)p[n - 2] << 8));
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

struct ChirpConfig {
    uint8_t sf = 7;
    uint32_t bwHz = 62500;
    uint16_t preambleSyms = 8;
    uint16_t sync0 = 24;
    uint16_t sync1 = 32;
    int32_t centerOffsetLsb = 0;
    uint32_t baseWordOverride = 0;
    float minStepUs = 8.0f;
    uint8_t atten = 123;
    uint32_t maxFrameMs = 200;
    bool invert = false;
    bool allowCoarse = false;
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
void chirpEnd();
bool chirpSendFrame(const uint16_t* symbols, size_t count);
bool chirpMeasureJitter(uint32_t symbols, ChirpStats& out);
float chirpSymbolUs();
float chirpStepUs();
uint32_t chirpStepsPerSymbol();
float chirpFrameMs(size_t count);
const char* chirpError();

extern "C" {
void esp_phy_rftest_config(uint32_t mode);
void esp_phy_wifi_tx_tone(uint32_t start, uint32_t chan, uint32_t backoff);
void ram_start_tx_tone(uint32_t a, uint32_t b, uint32_t atten, uint32_t c, uint32_t d, uint32_t e);
void rom_i2c_writeReg(uint32_t block, uint32_t host, uint32_t reg, uint32_t data);
uint32_t rom_i2c_readReg(uint32_t block, uint32_t host, uint32_t reg);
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
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

bool fail(const char* msg) {
    g_err = msg;
    return false;
}

uint32_t readWord() {
    uint32_t a = rom_i2c_readReg(kBlock, kHost, 3) & 0xFF;
    uint32_t b = rom_i2c_readReg(kBlock, kHost, 4) & 0xFF;
    uint32_t c = rom_i2c_readReg(kBlock, kHost, 5) & 0xFF;
    return (a << 16) | (b << 8) | c;
}

inline __attribute__((always_inline)) void pllPut(uint32_t w) {
    uint32_t d = w ^ g_last;
    if (d & 0xFF0000u) rom_i2c_writeReg(kBlock, kHost, 3, (w >> 16) & 0xFF);
    if (d & 0x00FF00u) rom_i2c_writeReg(kBlock, kHost, 4, (w >> 8) & 0xFF);
    if (d & 0x0000FFu) rom_i2c_writeReg(kBlock, kHost, 5, w & 0xFF);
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
    for (uint32_t j = 0; j < count; j++) {
        uint32_t now;
        do {
            now = esp_cpu_get_cycle_count();
        } while ((int32_t)(now - next) < 0);
        if (stat) {
            uint32_t late = now - next;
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
}

IRAM_ATTR void playFrame(const uint16_t* sym, size_t count) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_next = esp_cpu_get_cycle_count() + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < g_cfg.preambleSyms; i++) playSteps(0, M, false);
    playSteps(shiftOf(g_cfg.sync0), M, false);
    playSteps(shiftOf(g_cfg.sync1), M, false);
    playSteps(0, M, true);
    playSteps(0, M, true);
    playSteps(0, M / 4, true);
    for (size_t i = 0; i < count; i++) playSteps(shiftOf(sym[i]), M, false);
    pllPut(g_base);
}

IRAM_ATTR void playRepeat(uint32_t symbols) {
    const uint32_t M = g_M;
    g_rem = 0;
    g_next = esp_cpu_get_cycle_count() + 50 * g_cpuMHz;
    for (uint32_t i = 0; i < symbols; i++) playSteps(0, M, false);
    pllPut(g_base);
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
    for (uint32_t j = 0; j < g_M; j++) {
        double u = ((double)j + 0.5) / (double)g_M;
        double f = (u - 0.5) * (double)g_cfg.bwHz;
        long off = lround(f / kLsbHz);
        if (g_cfg.invert) off = -off;
        g_tbl[j] = (uint32_t)((long)base + off);
    }
    return true;
}

}

bool chirpBegin(const ChirpConfig& cfg) {
    if (g_on) chirpEnd();
    if (cfg.sf < 5 || cfg.sf > 12) return fail("sf out of range");
    if (cfg.bwHz < 1000) return fail("bandwidth too small");
    if (cfg.minStepUs < 1.0f) return fail("min step too small");
    g_cfg = cfg;
    g_N = 1u << cfg.sf;
    g_cpuMHz = getCpuFrequencyMhz();
    double symUs = (double)g_N * 1e6 / (double)cfg.bwHz;
    uint32_t M = (uint32_t)(symUs / (double)cfg.minStepUs);
    if (M < 8) return fail("too few steps per symbol");
    if (M > kMaxSteps) return fail("too many steps per symbol");
    if (M < g_N && !cfg.allowCoarse) return fail("steps per symbol below symbol alphabet");
    g_M = M;
    g_symUs = (float)symUs;
    g_stepUs = (float)(symUs / (double)M);
    g_symCyc = (uint32_t)((uint64_t)g_N * g_cpuMHz * 1000000ull / cfg.bwHz);
    g_q = g_symCyc / M;
    g_r = g_symCyc % M;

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
    base = (uint32_t)((int64_t)base + cfg.centerOffsetLsb);
    g_last = hw;
    if (!buildTable(base)) return false;
    g_base = base;
    g_twoBase = 2 * base;
    pllPut(g_base);
    g_on = true;
    return true;
}

void chirpEnd() {
    if (!g_on) return;
    pllPut(g_base);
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
    g_stat = false;
    portENTER_CRITICAL(&g_mux);
    playFrame(symbols, count);
    portEXIT_CRITICAL(&g_mux);
    return true;
}

bool chirpMeasureJitter(uint32_t symbols, ChirpStats& out) {
    if (!g_on) return fail("not started");
    if (symbols == 0) return fail("zero symbols");
    if ((float)symbols * g_symUs / 1000.0f > (float)g_cfg.maxFrameMs) return fail("measurement longer than maxFrameMs");
    memset(&g_acc, 0, sizeof(g_acc));
    const float edgesUs[7] = {0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 50.0f};
    for (int i = 0; i < 7; i++) g_acc.edge[i] = (uint32_t)lroundf(edgesUs[i] * (float)g_cpuMHz);
    g_stat = true;
    portENTER_CRITICAL(&g_mux);
    playRepeat(symbols);
    portEXIT_CRITICAL(&g_mux);
    g_stat = false;
    double mhz = (double)g_cpuMHz;
    out.steps = g_acc.steps;
    out.stepUs = g_stepUs;
    out.meanLateUs = g_acc.steps ? (float)((double)g_acc.sum / g_acc.steps / mhz) : 0.0f;
    out.rmsLateUs = g_acc.steps ? (float)(sqrt((double)g_acc.sumSq / g_acc.steps) / mhz) : 0.0f;
    out.maxLateUs = (float)((double)g_acc.maxLate / mhz);
    for (int i = 0; i < 8; i++) out.hist[i] = g_acc.hist[i];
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
    return ((float)g_cfg.preambleSyms + 4.25f + (float)count) * g_symUs / 1000.0f;
}

const char* chirpError() {
    return g_err;
}

namespace {

constexpr uint8_t kSF = 7;
constexpr uint32_t kBwHz = 62500;
constexpr uint8_t kPreamble = 8;
constexpr uint16_t kSync0 = 8;
constexpr uint16_t kSync1 = 16;
constexpr uint8_t kCR = 4;
constexpr bool kCrc = true;
constexpr bool kLdro = true;
constexpr int kMaxSyms = 900;
constexpr uint32_t kBeaconMs = 1000;

static_assert(kSF >= 7 && kSF <= 12, "encoder needs sf 7..12");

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
        unsigned parity = 0;
        for (unsigned j = 0; j < rows; j++) {
            unsigned k = (i + rows * 2 - j - 1) % rows;
            unsigned b = lb::bitOf(c[k], 3 + cr - i);
            s = s * 2 + b;
            parity ^= b;
        }
        if (header) s = (s * 2 + parity) * 2;
        else if (rows == sf - 2) s = s * 4;
        out[i] = (uint16_t)grayOut(s, sf);
    }
}

int loraEncode(const uint8_t* payload, unsigned n, unsigned sf, unsigned cr, bool crc, bool ldro, uint16_t* syms, int maxSyms) {
    if (n < 1 || n > 255 || cr < 1 || cr > 4 || sf < 7 || sf > 12 || (crc && n < 2)) return -1;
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

char s_line[256];
size_t s_len = 0;
bool s_ready = false;
uint32_t s_counter = 0;
uint32_t s_lastBeacon = 0;

void sendPayload(const uint8_t* p, size_t n) {
    uint16_t syms[kMaxSyms];
    int ns = loraEncode(p, (unsigned)n, kSF, kCR, kCrc, kLdro, syms, kMaxSyms);
    if (ns < 0) {
        Serial.println("tx encode failed");
        return;
    }
    bool ok = chirpSendFrame(syms, (size_t)ns);
    Serial.printf("tx %s len=%u syms=%d frame_ms=%.1f", ok ? "sent" : "failed", (unsigned)n, ns, chirpFrameMs((size_t)ns));
    if (!ok) Serial.printf(" err=%s", chirpError());
    Serial.print(" first:");
    int show = ns < 24 ? ns : 24;
    for (int i = 0; i < show; i++) Serial.printf(" %u", (unsigned)syms[i]);
    Serial.println();
}

}

void setup() {
    Serial.begin(115200);
    delay(500);
    ChirpConfig cfg;
    cfg.sf = kSF;
    cfg.bwHz = kBwHz;
    cfg.preambleSyms = kPreamble;
    cfg.sync0 = kSync0;
    cfg.sync1 = kSync1;
    cfg.minStepUs = 8.0f;
    if (!chirpBegin(cfg)) {
        Serial.printf("begin failed: %s\n", chirpError());
        return;
    }
    Serial.printf("symbol_us=%.1f steps_per_symbol=%lu step_us=%.3f ldro=%d\n",
                  chirpSymbolUs(), (unsigned long)chirpStepsPerSymbol(), chirpStepUs(), (int)kLdro);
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
                sendPayload((const uint8_t*)s_line, s_len);
                s_len = 0;
                s_lastBeacon = millis();
            }
        } else if (s_len < sizeof(s_line)) {
            s_line[s_len++] = (char)c;
        }
    }
    if (millis() - s_lastBeacon >= kBeaconMs) {
        s_lastBeacon = millis();
        char buf[32];
        int n = snprintf(buf, sizeof(buf), "LORA %lu", (unsigned long)s_counter++);
        sendPayload((const uint8_t*)buf, (size_t)n);
    }
}
