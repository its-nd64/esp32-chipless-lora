#pragma once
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

