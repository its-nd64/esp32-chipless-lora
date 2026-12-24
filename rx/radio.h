#pragma once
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

