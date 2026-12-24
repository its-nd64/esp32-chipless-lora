#pragma once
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

