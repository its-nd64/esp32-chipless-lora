#pragma once

static inline __attribute__((always_inline)) uint32_t regRead(uint32_t r) { return *(volatile uint32_t*)r; }
static inline __attribute__((always_inline)) void regWrite(uint32_t r, uint32_t v) { *(volatile uint32_t*)r = v; }
static inline __attribute__((always_inline)) void regSetBit(uint32_t r, uint32_t b) { regWrite(r, regRead(r) | b); }
static inline __attribute__((always_inline)) void regClrBit(uint32_t r, uint32_t b) { regWrite(r, regRead(r) & ~b); }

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
constexpr uint32_t kStageMax = 720;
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
    uint32_t stride;
    float trigRel;
    float recMs;
    float lagMs;
    double baseUs;
    int64_t finishUs;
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

float g_ec[kDec];
float g_es[kDec];

State g_state = kBoot;
uint32_t g_bootN = 0;
uint32_t g_bootRej = 0;
uint32_t g_offCnt = 0;
uint32_t g_lastBootWait = 0;
uint32_t g_lastRejMsg = 0;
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
bool g_dumpRawNext = false;
bool g_dumpRawAll = false;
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
double g_dtLongMax = 0;
uint32_t g_dtLongN = 0;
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

