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

#include "tx/pll.h"
#include "tx/carrier.h"
#include "tx/player.h"
#include "tx/table.h"
#include "tx/chirp.h"
#include "tx/modes.h"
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

#include "tx/console.h"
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