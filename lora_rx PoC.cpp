#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <sys/lock.h>
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_private/phy.h"
#include "esp_rom_sys.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/dport_access.h"
#include "soc/dport_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace lb {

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
    uint16_t symbols[600];
    Header header;
    uint8_t payload[255];
};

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

inline bool hammingDec(unsigned cw, unsigned cr, uint8_t* nib, unsigned* corrected) {
    unsigned best = 99, count = 0, val = 0;
    for (unsigned j = 0; j < 16; j++) {
        unsigned d = __builtin_popcount(cw ^ hammingEnc(j, cr));
        if (d < best) {
            best = d;
            count = 1;
            val = j;
        } else if (d == best) {
            count++;
        }
    }
    if (count != 1 || best > (cr >= 3 ? 1u : 0u)) return false;
    *nib = (uint8_t)val;
    *corrected += best;
    return true;
}

inline unsigned grayIn(unsigned s, unsigned sf) {
    unsigned x = (s + (1u << sf) - 1u) & ((1u << sf) - 1u);
    return x ^ (x >> 1);
}

inline bool decodeBlock(const uint16_t* s, unsigned rows, unsigned cr, unsigned sf, uint8_t* nib, unsigned* corrected) {
    unsigned mapped[8];
    for (unsigned i = 0; i < 4 + cr; i++) mapped[i] = grayIn(s[i], sf);
    for (unsigned k = 0; k < rows; k++) {
        unsigned cw = 0;
        for (unsigned i = 0; i < 4 + cr; i++) {
            unsigned j = (i + 2 * rows - k - 1) % rows;
            cw = cw * 2 + bitOf(mapped[i], sf - 1 - j);
        }
        if (!hammingDec(cw, cr, nib + k, corrected)) return false;
    }
    return true;
}

inline bool decodeHeader(const uint16_t* s, int count, unsigned sf, Header* h, uint8_t* extra) {
    if (count < 8) return false;
    uint8_t nib[12];
    unsigned corrected = 0;
    if (!decodeBlock(s, sf - 2, 4, sf, nib, &corrected)) return false;
    unsigned length = nib[0] * 16u + nib[1], cr = nib[2] >> 1;
    bool crc = nib[2] & 1;
    if (!length || cr < 1 || cr > 4 || (crc && length < 2)) return false;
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

inline bool decodeCodec(const uint16_t* s, int count, unsigned sf, bool ldro, Header* h, uint8_t* out, bool* headerOk) {
    uint8_t nibs[560];
    uint8_t extra[8];
    *headerOk = false;
    if (!decodeHeader(s, count, sf, h, extra)) return false;
    *headerOk = true;
    unsigned rows = ldro ? sf - 2 : sf;
    unsigned have = sf - 7, need = h->length * 2u + (h->crc ? 4u : 0u);
    for (unsigned i = 0; i < have; i++) nibs[i] = extra[i];
    unsigned pos = 8;
    unsigned corrected = h->corrected;
    while (have < need) {
        if ((int)(pos + 4 + h->cr) > count) return false;
        if (have + rows > sizeof(nibs)) return false;
        if (!decodeBlock(s + pos, rows, h->cr, sf, nibs + have, &corrected)) return false;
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

inline float fracf(float x) { return x - floorf(x); }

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

inline SyncFit syncSearch(const Burst* b, int n, float centre, float lo, float hi, float step, float T, const Params& p, float* scratch) {
    SyncFit best = {1e30f, centre, 0};
    const float clip = 3000.0f * 3000.0f;
    for (float ts = centre + lo; ts < centre + hi; ts += step) {
        int m = 0;
        for (int i = 0; i < n; i++) {
            float tau = b[i].t - ts;
            if (tau < 0.1f * T || tau >= 12.2f * T) continue;
            scratch[m++] = b[i].f - frameModel(tau, T, p);
        }
        if (m < 20) continue;
        float tmp[1];
        (void)tmp;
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

inline bool decodeFrame(const Burst* b, int n, float powerThreshold, const Params& p, Result* res, float* scratch) {
    memset(res, 0, sizeof(*res));
    unsigned N = 1u << p.sf;
    float T = (float)N / p.bwHz * 1e6f;
    int first = -1;
    for (int i = 0; i < n; i++)
        if (b[i].p > powerThreshold) {
            first = i;
            break;
        }
    if (first < 0) return false;
    float td = b[first].t;
    SyncFit s = syncSearch(b, n, td, -300.0f, 60.0f, 1.0f, T, p, scratch);
    if (s.cost >= 1e29f) return false;
    s = syncSearch(b, n, s.ts, -2.0f, 2.0f, 0.25f, T, p, scratch);
    int m = 0;
    for (int i = 0; i < n; i++) {
        float tau = b[i].t - s.ts;
        if (tau < 0.1f * T || tau >= 12.2f * T) continue;
        scratch[m++] = b[i].f - frameModel(tau, T, p);
    }
    if (m < 20) return false;
    float c = quickSelect(scratch, m, m / 2);
    float acc = 0;
    int cnt = 0;
    for (int i = 0; i < m; i++)
        if (fabsf(scratch[i] - c) < 1500.0f) {
            acc += scratch[i];
            cnt++;
        }
    float fc = cnt ? acc / cnt : c;
    res->fcHz = fc;
    res->tsUs = s.ts;
    float tdat = s.ts + 12.25f * T;
    const float clip = 3000.0f * 3000.0f;
    int idx = 0;
    while (idx < n && b[idx].t < tdat) idx++;
    int sym = 0;
    int maxSym = (int)(sizeof(res->symbols) / sizeof(res->symbols[0]));
    while (sym < maxSym) {
        float w0 = tdat + sym * T, w1 = w0 + T;
        int a = idx;
        while (a < n && b[a].t < w0) a++;
        int e = a;
        float psum = 0;
        while (e < n && b[e].t < w1) {
            psum += b[e].p;
            e++;
        }
        int k = e - a;
        if (k < 4 || psum / k < powerThreshold * 0.5f) break;
        idx = a;
        float bestCost = 1e30f;
        unsigned bestS = 0;
        for (unsigned sv = 0; sv < N; sv++) {
            float cost = 0;
            float off = (float)sv / (float)N;
            for (int i = a; i < e; i++) {
                float u = (b[i].t - w0) / T + off;
                float r = b[i].f - fc - p.bwHz * (fracf(u) - 0.5f);
                float q = r * r;
                cost += q < clip ? q : clip;
            }
            if (cost < bestCost) {
                bestCost = cost;
                bestS = sv;
            }
        }
        res->symbols[sym++] = (uint16_t)bestS;
        res->symbolCount = sym;
        if (sym >= 8) {
            bool hok;
            if (decodeCodec(res->symbols, sym, p.sf, p.ldro, &res->header, res->payload, &hok)) {
                res->ok = true;
                res->headerOk = true;
                return true;
            }
            res->headerOk = hok;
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

namespace {

constexpr uint8_t kSF = 7;
constexpr float kBwHz = 62500.0f;
constexpr uint8_t kPreamble = 8;
constexpr uint8_t kSync0 = 8;
constexpr uint8_t kSync1 = 16;
constexpr bool kLdro = true;

constexpr float kFs = 80e6f;
constexpr uint32_t kBurstN = 1000;
constexpr uint32_t kDec = 40;
constexpr uint32_t kGroups = kBurstN / kDec;
constexpr float kDecRate = 2e6f;
constexpr uint32_t kLoMhz = 2435;
constexpr bool kInvert = false;
constexpr bool kNegQ = true;
constexpr int kManualGain = -1;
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

constexpr uint32_t kCap = 3000;
constexpr uint32_t kBootBursts = 24;
constexpr float kTrigDevHz = 8000.0f;
constexpr float kParkDevHz = 3000.0f;
constexpr float kEndDevHz = 2000.0f;
constexpr uint32_t kTrigRun = 3;
constexpr uint32_t kEndRun = 20;
constexpr uint32_t kMinBursts = 60;
constexpr uint32_t kStatusMs = 5000;

enum State { kBoot, kIdle, kRec };

struct Pending {
    double t;
    float f;
    float p;
};

struct LoPlan {
    unsigned mhz;
    int offsetKhz;
    bool alternate;
};

const volatile uint32_t* const kSamples = (const volatile uint32_t*)kSamplesAddr;

lb::Params g_prm = {kSF, kBwHz, kPreamble, kSync0, kSync1, kLdro};
lb::Burst* g_bursts = nullptr;
float* g_scratch = nullptr;
lb::Result* g_res = nullptr;

float g_ec[kDec];
float g_es[kDec];

State g_state = kBoot;
uint32_t g_bootN = 0;
float g_bootF[kBootBursts];
float g_bootP[kBootBursts];
float g_fc = 0;
float g_pp = 0;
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
    if (kManualGain < 0)
        REG_CLR_BIT(kRxGain, BIT(23));
    else
        REG_WRITE(kRxGain, (gain & 0x7fffffu) | ((uint32_t)kManualGain << 24) | BIT(23));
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
    REG_WRITE(kDumpCtrl, n | BIT(31));
    uint32_t t0 = esp_cpu_get_cycle_count();
    REG_SET_BIT(kDumpCtrl, BIT(19));
    REG_CLR_BIT(kDumpCtrl, BIT(19));
    uint32_t limit = kCapTimeoutUs * g_cpuMHz;
    while (!(REG_READ(kDumpCtrl) & BIT(18))) {
        if (esp_cpu_get_cycle_count() - t0 > limit) break;
    }
    uint32_t result = REG_READ(kDumpCtrl);
    uint32_t status = REG_READ(kDumpStatus);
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

void estimate(float* fe, float* pw) {
    float yr[kGroups];
    float yi[kGroups];
    for (uint32_t m = 0; m < kGroups; m++) {
        const volatile uint32_t* s = kSamples + kDec * m;
        float ar = 0;
        float ai = 0;
        for (uint32_t r = 0; r < kDec; r++) {
            uint32_t w = s[r];
            float xr = (float)((int32_t)(w << 22) >> 22);
            float q = (float)((int32_t)(w << 12) >> 22);
            float xi = kNegQ ? -q : q;
            ar += xr * g_ec[r] - xi * g_es[r];
            ai += xr * g_es[r] + xi * g_ec[r];
        }
        yr[m] = ar;
        yi[m] = ai;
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
    float f = atan2f(zi, zr) * kDecRate / (2.0f * (float)M_PI);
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

void finishFrame() {
    uint32_t n = g_recCount > g_quiet ? g_recCount - g_quiet : 0;
    g_state = kIdle;
    g_run = 0;
    if (n < kMinBursts) return;
    float thr = 0.4f * g_pp;
    uint32_t t0 = micros();
    bool ok = lb::decodeFrame(g_bursts, (int)n, thr, g_prm, g_res, g_scratch);
    uint32_t dt = micros() - t0;
    if (ok) {
        g_framesOk++;
        Serial.printf("rx ok len=%u cr=%u crc=%d corrected=%u fc=%.0f bursts=%lu syms=%d decode_ms=%.1f",
                      (unsigned)g_res->header.length, (unsigned)g_res->header.cr, (int)g_res->header.crc,
                      (unsigned)g_res->header.corrected, g_res->fcHz, (unsigned long)n, g_res->symbolCount, dt / 1000.0f);
        printPayload(g_res->payload, g_res->header.length);
        Serial.println();
    } else {
        g_framesBad++;
        Serial.printf("rx fail header=%d bursts=%lu syms=%d decode_ms=%.1f first:", (int)g_res->headerOk,
                      (unsigned long)n, g_res->symbolCount, dt / 1000.0f);
        int show = g_res->symbolCount < 24 ? g_res->symbolCount : 24;
        for (int i = 0; i < show; i++) Serial.printf(" %u", (unsigned)g_res->symbols[i]);
        Serial.println();
    }
}

void startRec() {
    g_baseUs = g_pend[0].t;
    for (uint32_t k = 0; k < kTrigRun; k++) g_bursts[k] = {(float)(g_pend[k].t - g_baseUs), g_pend[k].f, g_pend[k].p};
    g_recCount = kTrigRun;
    g_quiet = 0;
    g_state = kRec;
}

void onBurst(double tUs, float fe, float p) {
    float dev = fabsf(fe - g_fc);
    if (g_state == kBoot) {
        g_bootF[g_bootN] = fe;
        g_bootP[g_bootN] = p;
        g_bootN++;
        if (g_bootN >= kBootBursts) {
            g_fc = medianOf(g_bootF, kBootBursts);
            g_pp = medianOf(g_bootP, kBootBursts);
            g_bootN = 0;
            if (g_pp > 0.0f) {
                g_state = kIdle;
                g_run = 0;
            }
        }
        return;
    }
    if (g_state == kIdle) {
        bool strong = p > 0.5f * g_pp;
        if (strong && dev < kParkDevHz) {
            g_fc += 0.05f * (fe - g_fc);
            g_pp += 0.05f * (p - g_pp);
            g_run = 0;
        } else if (strong && dev > kTrigDevHz) {
            g_pend[g_run] = {tUs, fe, p};
            g_run++;
            if (g_run >= kTrigRun) startRec();
        } else {
            g_run = 0;
        }
        return;
    }
    if (g_recCount < kCap) g_bursts[g_recCount++] = {(float)(tUs - g_baseUs), fe, p};
    bool parked = p > 0.5f * g_pp && dev < kEndDevHz;
    g_quiet = parked ? g_quiet + 1 : 0;
    if (g_quiet >= kEndRun || g_recCount >= kCap) finishFrame();
}

}

void setup() {
    Serial.begin(115200);
    delay(500);
    g_cpuMHz = getCpuFrequencyMhz();
    for (uint32_t r = 0; r < kDec; r++) {
        float th = 2.0f * (float)M_PI * (float)r / (float)kDec;
        g_ec[r] = cosf(th);
        g_es[r] = -sinf(th);
    }
    g_bursts = (lb::Burst*)heap_caps_malloc(sizeof(lb::Burst) * kCap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    g_scratch = (float*)heap_caps_malloc(sizeof(float) * kCap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    g_res = (lb::Result*)heap_caps_malloc(sizeof(lb::Result), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_bursts || !g_scratch || !g_res) {
        Serial.println("alloc failed");
        return;
    }
    if (!rxInit()) {
        Serial.println("rx init failed");
        return;
    }
    Serial.printf("rx ready sf=%u bw=%.0f lo_mhz=%lu ldro=%d burst=%lu samples at %.0f MS/s\n",
                  (unsigned)kSF, kBwHz, (unsigned long)kLoMhz, (int)kLdro, (unsigned long)kBurstN, kFs / 1e6f);
    g_lastStatus = millis();
    g_ready = true;
}

void loop() {
    if (!g_ready) {
        delay(1000);
        return;
    }
    uint32_t cyc = 0;
    if (!captureBurst(kBurstN, &cyc)) {
        g_capFail++;
        if (millis() - g_lastFailMsg > 2000) {
            g_lastFailMsg = millis();
            Serial.printf("capture failures=%lu\n", (unsigned long)g_capFail);
        }
        return;
    }
    uint32_t c0 = esp_cpu_get_cycle_count();
    float fe;
    float pw;
    estimate(&fe, &pw);
    uint32_t c1 = esp_cpu_get_cycle_count();
    double tUs = unwrapUs(cyc) + 0.5 * (double)kBurstN / (double)kFs * 1e6;
    if (g_lastT > 0.0) {
        double dt = tUs - g_lastT;
        if (dt < 5000.0) {
            g_dtSum += dt;
            g_dtN++;
        }
    }
    g_lastT = tUs;
    g_procSum += (double)(c1 - c0) / (double)g_cpuMHz;
    g_procN++;
    onBurst(tUs, fe, pw);
    if (g_state != kRec && millis() - g_lastStatus >= kStatusMs) {
        g_lastStatus = millis();
        Serial.printf("status period_us=%.1f proc_us=%.1f fc=%.0f pp=%.3g ok=%lu bad=%lu\n",
                      g_dtN ? g_dtSum / g_dtN : 0.0, g_procN ? g_procSum / g_procN : 0.0, g_fc, g_pp,
                      (unsigned long)g_framesOk, (unsigned long)g_framesBad);
        g_dtSum = 0;
        g_dtN = 0;
        g_procSum = 0;
        g_procN = 0;
    }
}
