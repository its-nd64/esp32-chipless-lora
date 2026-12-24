#include "xtensa/hal.h"
#include "atomic"
#include "Arduino.h"
#include "math.h"
#include "stdint.h"
#include "string.h"
#include "stdlib.h"
#include "stdio.h"
#include "ctype.h"
#include "errno.h"
#include "sys/lock.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_private/phy.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "soc/timer_group_reg.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/dport_access.h"
#include "soc/dport_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "math.h"
#include "stddef.h"
#include "stdint.h"
#include "string.h"
#include "rx/legacy_decoder.h"
#include "rx/config.h"
#include "rx/radio.h"
#include "rx/estimator.h"
#include "rx/dechirp.h"
#include "rx/fft32.h"
#include "rx/detect.h"
#include "rx/sync.h"
#include "rx/state.h"
#include "rx/continuous.h"

void printInfo() {
    Serial.printf("dbg info sf=%u bw=%.0f pre=%u sync=%u/%u ldro=%d fs=%.0f burstN=%lu dec=%lu groups=%lu decrate=%.0f lo_mhz=%lu\n",
                  (unsigned)kSF, (double)kBwHz, (unsigned)kPreamble, (unsigned)kSync0, (unsigned)kSync1, (int)kLdro, kFs, (unsigned long)kBurstN,
                  (unsigned long)kDec, (unsigned long)kGroups, kDecRate, (unsigned long)kLoMhz);
    Serial.printf("dbg info invert=%d negq=%d manual_gain=%d post_us=%lu cap_timeout_us=%lu cap=%lu boot_bursts=%lu trig_dev=%.0f park_dev=%.0f end_dev=%.0f trig_run=%lu end_run=%lu min_bursts=%lu track_gain=%.3f\n",
                  (int)kInvert, (int)kNegQ, g_manualGain, (unsigned long)kPostUs, (unsigned long)kCapTimeoutUs, (unsigned long)kCap,
                  (unsigned long)kBootBursts, kTrigDevHz, kParkDevHz, kEndDevHz, (unsigned long)kTrigRun, (unsigned long)kEndRun,
                  (unsigned long)kMinBursts, (double)lb::trackGain);
    Serial.printf("dbg info cpu_mhz=%lu xtal_mhz=%lu heap=%lu min_heap=%lu reset_reason=%d res_bytes=%lu exp_set=%d dump_all=%d sym_table=%d\n",
                  (unsigned long)g_cpuMHz, (unsigned long)rtc_clk_xtal_freq_get(), (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getMinFreeHeap(), (int)esp_reset_reason(), (unsigned long)sizeof(lb::Result), (int)g_expSet,
                  (int)g_dumpAll, (int)g_symTable);
    Serial.printf("dbg info dump_ctrl=0x%08lx dump_status=0x%08lx rx_gain_reg=0x%08lx\n", (unsigned long)regRead(kDumpCtrl),
                  (unsigned long)regRead(kDumpStatus), (unsigned long)regRead(kRxGain));
}

void printStatus(bool full) {
    Serial.printf("status period_us=%.1f proc_us=%.1f fc=%.0f pp=%.3g ok=%lu bad=%lu gain=%d agc=%d\n", g_dtN ? g_dtSum / g_dtN : 0.0,
                  g_procN ? g_procSum / g_procN : 0.0, g_fc, g_pp, (unsigned long)g_framesOk, (unsigned long)g_framesBad, g_manualGain, (int)g_agcOn);
#ifdef CONT_MODE
    if (g_capRunning) capPrint();
#endif
    if (full) {
        Serial.printf("dbg status2 dt_min=%.1f dt_max=%.1f proc_max=%.1f cap_cyc_mean=%.0f cap_cyc_max=%lu cap_fail=%lu park_n=%lu park_dev_mean=%.1f park_dev_rms=%.1f park_p_mean=%.3g short=%lu false_trig=%lu cap_ends=%lu hdr_ok=%lu heap=%lu state=%d drops=%lu\n",
                      g_dtMin < 1e8 ? g_dtMin : 0.0, g_dtMax, g_procMax, g_capN ? g_capSum / g_capN : 0.0, (unsigned long)g_capMax,
                      (unsigned long)g_capFail, (unsigned long)g_nN, g_nMean, g_nN > 1 ? sqrt(g_nM2 / (g_nN - 1)) : 0.0,
                      g_nN ? g_pSum / g_nN : 0.0, (unsigned long)g_shortFrames, (unsigned long)g_falseTrig, (unsigned long)g_capEnds,
                      (unsigned long)g_hdrOk, (unsigned long)ESP.getFreeHeap(), (int)g_state, (unsigned long)g_drops);
        Serial.printf("dbg long_gap n=%lu max_us=%.1f\n", (unsigned long)g_dtLongN, g_dtLongMax);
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
    g_dtLongMax = 0;
    g_dtLongN = 0;
    g_procMax = 0;
    g_capSum = 0;
    g_capMax = 0;
    g_capN = 0;
    g_nN = 0;
    g_nMean = 0;
    g_nM2 = 0;
    g_pSum = 0;
}

constexpr uint32_t kGuard = 0xA5C3F00Du;

struct FftBuf {
    uint32_t g0[4];
    float inR[32];
    uint32_t g1[4];
    float inI[32];
    uint32_t g2[4];
    float aR[32];
    uint32_t g3[4];
    float aI[32];
    uint32_t g4[4];
    float cR[32];
    uint32_t g5[4];
    float cI[32];
    uint32_t g6[4];
};

struct FftJob {
    uint32_t n;
    uint32_t seed;
    uint32_t cases;
    uint32_t mism;
    uint32_t guard;
    uint32_t inMod;
    uint32_t refN;
    float relAc;
    float relAref;
    float relCref;
    uint32_t cycAsm;
    uint32_t cycCpp;
    volatile bool done;
};

FftBuf g_fftBuf[2];
FftJob g_fftJob[2];
volatile bool g_fftBusy = false;
uint32_t g_fftTestN = 2000;

#include "rx/selftest.h"
#include "rx/console.h"
}

void serialInitTask(void* done) {
    Serial.begin(115200);
    xTaskNotifyGive((TaskHandle_t)done);
    vTaskDelete(nullptr);
}

void setup() {
    psramInit();
    xTaskCreatePinnedToCore(serialInitTask, "ser", 4096, xTaskGetCurrentTaskHandle(), 3, nullptr, 0);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    Serial.printf("psram size:%lu free:%lu largest:%lu\n", (unsigned long)ESP.getPsramSize(), (unsigned long)ESP.getFreePsram(), (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    g_cpuMHz = getCpuFrequencyMhz();
    Serial.printf("dbg boot reset_reason=%d cpu_mhz=%lu heap=%lu\n", (int)esp_reset_reason(), (unsigned long)g_cpuMHz,
                  (unsigned long)ESP.getFreeHeap());
#ifdef CONT_MODE
    contAlloc();
#endif
    if (!stageAlloc()) Serial.printf("dbg stage disabled free=%lu largest_internal=%lu\n", (unsigned long)ESP.getFreeHeap(),
                                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    else Serial.printf("dbg stage ready max=%lu\n", (unsigned long)g_stageCap);
    for (uint32_t r = 0; r < kDec; r++) {
        float th = 2.0f * (float)M_PI * (float)r / (float)kMixN;
        g_ec[r] = cosf(th);
        g_es[r] = -sinf(th);
    }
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
#ifdef CONT_MODE
    if (xTaskCreatePinnedToCore(blockTask, "blk", 6144, nullptr, 5, nullptr, kDecCore) != pdPASS) {
        Serial.println("block task failed");
        return;
    }
#endif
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
    parPoll();
    if (!g_ready) {
        delay(1000);
        return;
    }
    pollSerial();
#ifdef CONT_MODE
    if (g_capWant) {
        capRun();
        return;
    }
#endif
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
        } else {
            g_dtLongN++;
            if (dt > g_dtLongMax) g_dtLongMax = dt;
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