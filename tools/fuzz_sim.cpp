#define main sim_host_program_main
#include "../sim_host.cpp"
#undef main
#include <random>
#include <cstdio>
#include <string>
#include <unistd.h>

static std::mt19937 rng(0x51a7u);

static unsigned below(unsigned n) {
    return n ? rng() % n : 0;
}

static bool replayRegression(const char* name, const std::string& data, bool valid) {
    char path[] = "/tmp/replay_regression_XXXXXX";
    int fd = mkstemp(path);
    if (fd < 0) return false;
    close(fd);
    FILE* f = fopen(path, "w");
    if (!f) {
        remove(path);
        return false;
    }
    bool written = fwrite(data.data(), 1, data.size(), f) == data.size();
    fclose(f);
    int rc = written ? replayMain(path) : -1;
    remove(path);
    bool ok = valid ? rc == 0 : rc != 0;
    if (!ok) std::printf("REPLAY_REGRESSION_FAIL %s rc=%d\n", name, rc);
    return ok;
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
    if (lb::payloadCrc(nullptr, 0) != 0 || lb::payloadCrc(nullptr, 1) != 0) {
        std::printf("CRC_REGRESSION_FAIL\n");
        return 2;
    }
    const std::string hex(4 * kGroups, '0');
    const std::string header = "RAW_BEGIN id=1 n=1 iqN=1 ok=0 header=0 pass=0 rssi=-100 snr=0 gain=60 fc=105000 stage=0 ts=0\n";
    const std::string header2 = "RAW_BEGIN id=2 n=2 iqN=2 ok=0 header=0 pass=0 rssi=-100 snr=0 gain=60 fc=105000 stage=0 ts=0\n";
    const std::string burst = "B,0,0,0,1\n";
    const std::string iq = std::string("Q,0,1,") + hex + "\n";
    const std::string end = "RAW_END\n";
    bool replayOk = replayRegression("valid", header + burst + iq + end, true);
    replayOk = replayRegression("reordered", header2 + "B,1,1,0,1\nB,0,0,0,1\n" + std::string("Q,1,1,") + hex + "\n" + iq + end, true) && replayOk;
    replayOk = replayRegression("short_hex", header + burst + "Q,0,1,00\n" + end, false) && replayOk;
    replayOk = replayRegression("nonhex", header + burst + std::string("Q,0,1,") + std::string(4 * kGroups, 'z') + "\n" + end, false) && replayOk;
    replayOk = replayRegression("duplicate", header2 + "B,0,0,0,1\nB,0,1,0,1\n" + iq + iq + end, false) && replayOk;
    replayOk = replayRegression("missing", header + iq + end, false) && replayOk;
    replayOk = replayRegression("oversized", std::string("RAW_BEGIN id=3 n=7000 iqN=7000 ok=0 header=0 pass=0 rssi=-100 snr=0 gain=60 fc=105000 stage=0 ts=0\n") + end, false) && replayOk;
    replayOk = replayRegression("header", std::string("RAW_BEGIN nonsense\n") + end, false) && replayOk;
    replayOk = replayRegression("empty", std::string("RAW_BEGIN id=4 n=0 iqN=0 ok=0 header=0 pass=0 rssi=-100 snr=0 gain=60 fc=105000 stage=0 ts=0\n") + end, false) && replayOk;
    replayOk = replayRegression("missing_end", header + burst + iq, false) && replayOk;
    replayOk = replayRegression("long_hex", header + burst + std::string("Q,0,1,") + hex + "00\n" + end, false) && replayOk;
    replayOk = replayRegression("trailing", header + burst + std::string("Q,0,1,") + hex + "junk\n" + end, false) && replayOk;
    replayOk = replayRegression("nan_burst", header + "B,0,nan,0,1\n" + iq + end, false) && replayOk;
    replayOk = replayRegression("nan_scale", header + burst + std::string("Q,0,nan,") + hex + "\n" + end, false) && replayOk;
    replayOk = replayRegression("duplicate_begin", header + header + burst + iq + end, false) && replayOk;
    if (!replayOk) return 3;
    std::printf("FUZZ_OK codec=%u encode=%u dc=%u\n", codecCases, encodeCases, dcCases);
    return 0;
}
