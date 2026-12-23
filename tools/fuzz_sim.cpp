#define main sim_host_program_main
#include "../sim_host.cpp"
#undef main
#include <random>
#include <cstdio>

static std::mt19937 rng(0x51a7u);

static unsigned below(unsigned n) {
    return n ? rng() % n : 0;
}

int main() {
    iqAlloc();
    dcInit();
    detReset();
    unsigned codecCases = 0;
    for (unsigned iter = 0; iter < 50000; iter++) {
        unsigned sf = 7 + below(6);
        unsigned cr = 1 + below(4);
        bool ldro = below(2) != 0;
        int count = (int)below(100);
        uint16_t symbols[lb::kMaxSym];
        uint8_t bad[lb::kMaxSym];
        for (int i = 0; i < count; i++) {
            symbols[i] = (uint16_t)below(1u << sf);
            bad[i] = (uint8_t)(below(4) == 0);
        }
        lb::Header header = {};
        uint8_t output[255];
        bool headerOk = false;
        lb::decodeCodec(symbols, bad, count, sf, ldro, &header, output, &headerOk);
        codecCases++;
    }
    unsigned encodeCases = 0;
    for (unsigned iter = 0; iter < 10000; iter++) {
        uint8_t payload[255];
        unsigned length = 1 + below(255);
        for (unsigned i = 0; i < length; i++) payload[i] = (uint8_t)rng();
        unsigned sf = 7 + below(6);
        unsigned cr = 1 + below(4);
        bool crc = below(2) != 0;
        bool ldro = below(2) != 0;
        int maxSyms = (int)below(lb::kMaxSym + 1);
        uint16_t symbols[lb::kMaxSym];
        int result = loraEncode(payload, length, sf, cr, crc, ldro, symbols, maxSyms);
        if (result > maxSyms || result > lb::kMaxSym) {
            std::printf("ENCODE_OVERFLOW iter=%u result=%d max=%d\n", iter, result, maxSyms);
            return 2;
        }
        encodeCases++;
    }
    static lb::Burst bursts[kCap];
    unsigned dcCases = 0;
    for (unsigned iter = 0; iter < 2000; iter++) {
        unsigned count = 16 + below(kCap - 16);
        for (unsigned i = 0; i < count; i++) {
            bursts[i].t = (float)i * 256.0f + (float)below(128);
            bursts[i].f = (float)below(1000);
            bursts[i].p = (float)below(1000);
            g_iq[0][i].scale = (float)below(1000) / 1000.0f;
            for (unsigned j = 0; j < 2 * kGroups; j++) g_iq[0][i].v[j] = (int8_t)rng();
        }
        lb::Result result = {};
        result.fcM = 8 + below(100);
        result.tdatUs = 1000.0f + (float)below(100000);
        result.fcHz = (float)below(300000);
        result.tsUs = (float)below(100000);
        Job job = {};
        job.b = bursts;
        job.n = count;
        job.iqN = count;
        job.iqBank = 0;
        g_res = &result;
        g_stageN = 0;
        dcDecode(job, &result);
        dcCases++;
    }
    std::printf("FUZZ_OK codec=%u encode=%u dc=%u\n", codecCases, encodeCases, dcCases);
    return 0;
}
