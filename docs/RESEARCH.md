# LoRa/CSS decoder research and validation

## Scope and source map

- `main.cpp` is the current classic-ESP32 RX firmware: SF7, BW 500 kHz, LDRO, 16 MS/s capture, 512-sample bursts.
- `lora_tx PoC.cpp` is the TX PoC, but its BW is 62500 Hz. It does not match the RX and must not be used unchanged.
- `lora_rx PoC.cpp` is an older RX PoC, also at BW 62500 Hz.
- `lora tx.cpp` is an alternate RX snapshot at BW 500 kHz, not the current `main.cpp`.
- `sim_host.cpp` and `sim_host_legacy.cpp` are host decoder/replay implementations. They do not include every firmware staging, parallel-RX, or instrumentation detail.
- This change adds `tools/fuzz_sim.cpp` and this document. It does not change decoder algorithms.

## Measured validation

### Host sanitizer and fuzz results

Built with AddressSanitizer and UndefinedBehaviorSanitizer.

- Codec fuzz: 50,000 randomized cases.
- Encoder fuzz: 10,000 randomized cases, including short output buffers.
- Randomized DC decoder: 2,000 cases.
- Actual `handleCmd` function with hardware stubs: 20,000 random strings plus 50,039 structured/malformed command cases.
- No memory error was reported in those fuzz runs.
- `lb::payloadCrc(nullptr, 0)` is a confirmed edge-case crash: ASan reports a read at `sim_host.cpp:114`. Current normal callers reject zero-length headers, so this is primarily an API-hardening issue.
- `sim_host.cpp` has a host-only warning that `main` reaches the end without returning a value.

### Host noise comparison

Five seeds, 2,000 trials per seed. Counts are decoded/detected over 10,000 trials.

| Noise | Current decoded | Legacy decoded | Legacy-sync variant decoded | Detected |
|---:|---:|---:|---:|---:|
| 0.70 | 9999 | 9999 | 9999 | 10000 |
| 1.41 | 10000 | 10000 | 10000 | 10000 |
| 2.00 | 9939 | 9939 | 9939 | 10000 |
| 2.40 | 8524 | 8525 | 8526 | 9976 |
| 2.60 | 5380 | 5377 | 5377 | 9773 |

At noise 2.6 over 20 seeds and 40,000 trials:

- Current: 21,363 decoded.
- Legacy: 21,360 decoded.
- Legacy-sync variant: 21,361 decoded.
- Current and legacy outcomes differed on 12 of 20 seeds.
- The legacy-sync variant still differed on 3 of 20 seeds, so synchronization is the main but not the only source of differences.

This is not evidence that the current decoder is uniformly worse. It is evidence that the new sync/search path is not bit-exact at high noise and needs a dedicated on-chip A/B before more optimization.

### Serial 1000-frame A/B

Conditions: gain 60, AGC off, four alternating 250-frame chunks per mode. Every chunk had 250 complete `prof` and `rx` records. Sequence gaps are summed only within chunks; inter-chunk gaps are excluded.

| Mode | Frames | OK | Failed (header/payload) | Failure rate | Mean decode | p95 decode | Max decode | Mean staging copy |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `dc 1` | 1000 | 930 | 70 (13/57) | 7.0% | 14.4366 ms | 22.1 ms | 25.7 ms | 606.347 us |
| `dc 2` | 1000 | 918 | 82 (25/57) | 8.2% | 14.5161 ms | 22.8 ms | 25.0 ms | 605.137 us |

`dc 1` had 12 more OK frames and 0.0795 ms lower mean decode in this sample. This is another limited sample, not proof of a universal ranking.

### Additional live mode samples

Each row is a separate 100-frame capture unless noted. Values are measured, not assumed.

| Case | Frames | OK | Failed (header/payload) | Mean decode | Max decode | Mean stage | Note |
|---|---:|---:|---:|---:|---:|---:|---|
| `par 0` | 100 | 94 | 6 (0/6) | 16.318 ms | 25.4 ms | 602.77 us | Slower in this sample |
| `par 1` | 100 | 92 | 8 (1/7) | 14.503 ms | 23.5 ms | 605.25 us | Parallel path retained |
| `asm 0` | 100 | 98 | 2 (0/2) | 16.654 ms | 28.4 ms | 611.29 us | C++ FFT |
| `asm 1` | 100 | 93 | 7 (3/4) | 14.199 ms | 23.0 ms | 608.54 us | Assembly FFT retained |
| `asm 2` | 100 | 95 | 5 (2/3) | 20.521 ms | 37.2 ms | 610.82 us | Shadow/diagnostic mode |
| `asm 3` | 100 | 95 | 5 (2/3) | 20.809 ms | 36.1 ms | 611.16 us | Shadow/diagnostic mode |
| `soft 0` | 100 | 68 | 32 (3/29) | 17.266 ms | 24.5 ms | 607.23 us | Soft decoding is important |
| `soft 1` | 100 | 94 | 6 (1/5) | 14.696 ms | 23.7 ms | 604.61 us | Keep enabled |
| `det 0` | 0 | 0 | 0 | n/a | n/a | n/a | No capture trigger; not a usable live mode |
| `det 1` | 100 | 91 | 9 (1/8) | 14.826 ms | 24.4 ms | 605.50 us | Detection restored |
| `dc 0` | 100 | 89 | 11 (2/9) | 14.608 ms | 24.0 ms | 604.58 us | Legacy decoder path |
| `dc 2` short | 100 | 91 | 9 (1/8) | 14.810 ms | 23.8 ms | 604.32 us | Fallback path |
| `cmp 1` | 100 | 96 | 4 (1/3) | 14.360 ms | 23.4 ms | 610.38 us | Comparison mode |
| `snap 0` | 100 | 90 | 10 (4/6) | 14.480 ms | 23.7 ms | 604.63 us | Symbol snapping disabled |
| `fast 0` | 100 | 92 | 8 (3/5) | 14.379 ms | 24.2 ms | 604.21 us | Fast search disabled |
| `bm 0` | 100 | 97 | 3 (1/2) | 14.288 ms | 23.5 ms | 604.27 us | Burst model disabled |
| `wrap 0` | 100 | 94 | 6 (0/6) | 14.661 ms | 23.6 ms | 606.25 us | Wrap erase disabled |
| `dn 0` | 100 | 96 | 4 (1/3) | 14.639 ms | 23.3 ms | 606.68 us | Down-limit disabled |
| `auto 0` | 100 | 93 | 7 (0/7) | 14.419 ms | 23.6 ms | 604.15 us | Automatic ERA disabled |
| `gate 0` | 100 | 93 | 7 (0/7) | 14.468 ms | 24.6 ms | 605.12 us | Gate attempts disabled |
| `era 1.0` | 100 | 94 | 6 (0/6) | 14.479 ms | 23.2 ms | 603.22 us | ERA ratio variant |
| `trk 0` | 100 | 87 | 13 (4/9) | 14.586 ms | 23.8 ms | 605.08 us | Tracking disabled |
| `est 1` | 27 | 1 | 26 (18/8) | 10.067 ms | 23.8 ms | 124.63 us | Incomplete and abnormal; excluded |
| Gain 50 | 36 | 3 | 33 (13/20) | 16.619 ms | 23.2 ms | 604.67 us | Incomplete weak-signal sample; excluded |
| Gain 70 | 50 | 49 | 1 (1/0) | 14.024 ms | 19.2 ms | 610.18 us | Complete short sample |
| AGC on, short | 20 | 20 | 0 | 14.000 ms | 18.5 ms | 607.90 us | Restored to fixed gain afterward |
| AGC off, short | 20 | 20 | 0 | 13.660 ms | 14.2 ms | 601.80 us | Fixed-gain control |
| Verbose `q 0`, short | 20 | 17 | 3 (0/3) | 15.225 ms | 23.3 ms | 1009.80 us | Verbose output inflates timing |

### FFT and replay checks

- `ffttest 200`: both cores reported `mism=0 guard=0 in_mod=0`.
- `asm 2`: `diff=0`, maximum relative error `2.79e-07` in the sampled shadow run.
- `asm 3`: `diff=0`, maximum relative error `2.79e-07` in the sampled shadow run.
- Existing good capture set: 30 frames, 0 chip/replay outcome mismatches.
- Existing degraded capture set: 30 frames, 0 chip/replay outcome mismatches.
- Fresh raw frame `id=26521`: chip and host both decoded successfully with identical `fc=107713.156` and `ts=681.703491`.

### Replay parser findings

Malformed replay tests showed:

- Short IQ hex strings are accepted instead of rejected.
- Non-hex IQ strings are accepted instead of rejected.
- Duplicate B/Q indices can satisfy the record-count check while leaving other records uninitialized.
- Missing records, oversized frame counts, and malformed headers are rejected.

The replay reader should validate exact record indices and exact IQ hex length before decoding.

## Open-source research

The following projects were inspected. All are GPL-3.0 licensed; the concepts below are borrowed at algorithm level, not copied as drop-in code.

| Project | Useful concepts | Compatibility notes |
|---|---|---|
| [rpp0/gr-lora](https://github.com/rpp0/gr-lora) | Decoder state machine, preamble autocorrelation, CFO estimation, fine synchronization and clock-drift correction | GNU Radio/liquid-dsp implementation; GPL-3.0; reference commit `90343d45a3c73c84d32d74b8603b6c01de025b08` |
| [tapparelj/gr-lora_sdr](https://github.com/tapparelj/gr-lora_sdr) | Fractional CFO/STO estimation, RCTSL/Bernier methods, FFT demodulation, max-log LLR and soft Hamming decoding | GPL-3.0; reference commit `862746dd1cf635c9c8a4bfbaa2c3a0ec3a5306c9`; paper [arXiv:2002.08208](https://arxiv.org/abs/2002.08208) |
| [BastilleResearch/gr-lora](https://github.com/BastilleResearch/gr-lora) | Kaiser windowing, oversized FFTs, overlap-based SFD synchronization | GPL-3.0; reference commit `d587169a9676ad0f9ebf85e6a840f3955b3976d7` |
| [offcats/esp32-bare-lora](https://github.com/offcats/esp32-bare-lora) | Bare-ESP32 CSS transceiver, LUT-accelerated DFT dechirping, short-frame memory organization | ESP32-S3, SF5/BW 2 MHz and different RF SRAM layout; not a drop-in for this classic ESP32 SF7/BW 500 kHz design; GPL-3.0 |
| [LoRa/CSS overview](https://gyulab.github.io/lora/) | Gray mapping, deinterleaving, dewhitening and Hamming decoding review | Reference overview, not firmware code |

Recommended algorithm borrow order:

1. Fractional CFO/STO correction and per-symbol drift tracking.
2. Windowed or oversized FFT demodulation and overlap SFD sync, after measuring RAM/CPU cost.
3. Max-log/noise-estimate LLR improvements while preserving the current soft decoder.

Do not copy GPL code into this repository without reviewing and complying with its license.

## Prioritized future changes

### P0: correctness and safety

1. Harden `sim_host.cpp` replay parsing:
   - Require exactly `2 * 2 * kGroups` hexadecimal IQ digits per record.
   - Reject non-hex input.
   - Require each B/Q index to be unique and cover `0..n-1` exactly.
   - Reject duplicate, missing, truncated, and oversized records before decoding.
2. Add a zero-length/null guard to `payloadCrc` and edge-case tests.
3. Validate serial numeric inputs:
   - Restrict `dc` to 0, 1, or 2.
   - Require finite positive values for `detk`, `detms`, and `era`.
   - Require finite values for AGC windows and tracking gain.
   - Validate `cap` rate bits and other hardware-affecting arguments.
4. Investigate the high-noise sync mismatch with a bit-exact host comparison and shielded on-chip A/B. Do not revert the sync rewrite solely from the aggregate host counts.

### P1: decoder research

5. Prototype fractional CFO/STO estimation and per-symbol drift tracking from `gr-lora_sdr`/`gr-lora`.
6. Evaluate Kaiser windowing, oversized FFTs, and overlap SFD sync from `BastilleResearch/gr-lora` on the host before considering ESP32 memory cost.
7. Evaluate max-log LLR and per-symbol noise estimation from `gr-lora_sdr`; retain `soft 1` unless a replacement proves better.
8. Keep `asm 1` and `par 1` as the current performance defaults. `asm 2`/`asm 3` are diagnostic modes, not production defaults.
9. Revisit zero-copy staging only after the larger sync/decode work. The measured copy is about 0.606 ms, roughly 4.2% of decode time.

### P2: tooling and repository hygiene

10. Keep `tools/fuzz_sim.cpp` as a reusable sanitizer test and add replay-parser regression cases for short hex, non-hex data, and duplicate indices.
11. Add an explicit return to the host simulator `main`.
12. Mark the authoritative RX/TX files and resolve or clearly warn about the PoC BW 62500 Hz versus RX BW 500000 Hz mismatch.
13. Add safe rate limiting or a separate offline mode for continuous raw dumps. Live continuous dumps, `coh`, and `cap` were not used in this test session.

## Limitations and assumptions

- RF tests were conducted/shielded only; no open-air testing was performed.
- The 1000-frame logs contain metric records, not raw IQ for every frame. A separate single raw-frame capture was replayed successfully.
- `det 0`, `est 1`, and gain-50 results are incomplete or abnormal and are excluded from performance conclusions.
- Sequence gaps include failed frames and are not a pure RF-loss measurement.
- Host simulation is useful for memory safety and algorithm comparison, but final validation must use the chip.
- Continuous raw dumps, `coh`, and `cap` were excluded from live testing because of known UART overflow and hardware-capture risks. Their command strings were covered by the host parser fuzz harness.

## Reproduction

```sh
g++ -std=c++17 -O2 -g -fsanitize=address,undefined sim_host.cpp -o /tmp/sim_current_asan
/tmp/sim_current_asan 2.6 2000
/tmp/sim_current_asan replay <capture.txt>

g++ -std=c++17 -O1 -g -fsanitize=address,undefined tools/fuzz_sim.cpp -o /tmp/fuzz_sim
ASAN_OPTIONS=detect_leaks=0 /tmp/fuzz_sim
```

Expected fuzz output:

```text
FUZZ_OK codec=50000 encode=10000 dc=2000
```
