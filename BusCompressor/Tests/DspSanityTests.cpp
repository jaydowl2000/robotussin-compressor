#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include "DSP/Detector.h"
#include "DSP/GainComputer.h"
#include "DSP/Ballistics.h"
#include "DSP/CompressorCore.h"
#include "DSP/ParallelMix.h"
#include "DSP/BusChain.h"
#include <string>
#include <thread>
#include "DSP/Meter.h"
#include "DSP/TripleBuffer.h"
#include "DSP/EnvelopeLane.h"
#include "DSP/EnvelopeSerialization.h"
#include "DSP/EnvelopeController.h"

static int gFailures = 0;

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (cond) {                                                          \
            std::cout << "[PASS] " << (msg) << "\n";                         \
        } else {                                                             \
            std::cout << "[FAIL] " << (msg) << " (" << #cond << ")\n";       \
            ++gFailures;                                                     \
        }                                                                    \
    } while (0)

static void runStabilityTest(double sr, const char* label) {
    dsp::Detector det;
    dsp::PeakFollowerDb peak;
    dsp::Ballistics bal;
    peak.prepare(sr, 20.0f);
    bal.prepare(sr);
    bal.updateCoefficients(0.1f, 0.3f, 9.0f);

    float appliedGrPrev = 0.0f;
    std::vector<float> grHistory;
    const int totalSamples = static_cast<int>(sr * 0.05);
    const int measureStart = static_cast<int>(sr * 0.035);

    for (int i = 0; i < totalSamples; ++i) {
        float x = 0.5f;
        float inputPeakDb = peak.processSample(det.processSample(x));
        float levelDb = std::max(dsp::Detector::kFloorDb, inputPeakDb - appliedGrPrev);
        float targetGr = dsp::GainComputer::computeGainReductionDb(levelDb, -20.0f, 10.0f, true);
        float gr = bal.processSample(targetGr, false);
        appliedGrPrev = gr;
        if (i >= measureStart) grHistory.push_back(gr);
    }
    float minGr = *std::min_element(grHistory.begin(), grHistory.end());
    float maxGr = *std::max_element(grHistory.begin(), grHistory.end());
    std::cout << label << " ripple: " << (maxGr - minGr) << " dB\n";
    CHECK((maxGr - minGr) < 0.01f, label);
}

int main() {
    const float ratios[] = { 2.0f, 4.0f, 10.0f };
    const float expectedFF[] = { 5.0f, 7.5f, 9.0f };

    std::cout << "=== 1. GainComputer GR at Input -10 dB, Threshold -20 dB ===\n";
    for (int idx = 0; idx < 3; ++idx) {
        float r = ratios[idx];
        float grFF = dsp::GainComputer::computeGainReductionDb(-10.0f, -20.0f, r, false);
        float grFB = dsp::GainComputer::computeGainReductionDb(-10.0f, -20.0f, r, true);
        std::cout << "Ratio " << r << ":1 | FF GR: " << grFF << " dB (expected " << expectedFF[idx]
                  << " dB) | FB GR: " << grFB << " dB\n";
        CHECK(std::abs(grFF - expectedFF[idx]) < 0.001f, "FF GR matches exact 5 / 7.5 / 9 dB");
    }

    std::cout << "\n=== 2. Knee Continuity, Non-Negativity & Monotonicity ===\n";
    const float allRatios[] = { 2.0f, 3.0f, 4.0f, 6.0f, 10.0f };
    const float thresh = -20.0f;
    for (float r : allRatios) {
        float W = dsp::GainComputer::getKneeWidthDb(r);
        float leftEdge  = thresh - 0.5f * W;
        float rightEdge = thresh + 0.5f * W;
        float eps = 1e-4f;

        float jumpLeft  = std::abs(dsp::GainComputer::computeGainReductionDb(leftEdge + eps, thresh, r, false)
                                 - dsp::GainComputer::computeGainReductionDb(leftEdge - eps, thresh, r, false));
        float jumpRight = std::abs(dsp::GainComputer::computeGainReductionDb(rightEdge + eps, thresh, r, false)
                                 - dsp::GainComputer::computeGainReductionDb(rightEdge - eps, thresh, r, false));

        bool nonNeg = true;
        bool monotonic = true;
        float prevGr = 0.0f;
        for (float inDb = -60.0f; inDb <= 0.0f; inDb += 0.25f) {
            float gr = dsp::GainComputer::computeGainReductionDb(inDb, thresh, r, false);
            if (gr < 0.0f) nonNeg = false;
            if (gr + 1e-6f < prevGr) monotonic = false;
            prevGr = gr;
        }
        CHECK(jumpLeft < 0.001f && jumpRight < 0.001f, "Knee edges continuous");
        CHECK(nonNeg && monotonic, "GR >= 0 and monotonic non-decreasing");
    }

    std::cout << "\n=== 3. Steady-State Sine (+10 dB over -20 dB Threshold) ===\n";
    const double sr = 44100.0;
    const float threshDb = -20.0f;
    const float inputDb = -10.0f;
    const float inputAmp = dsp::Detector::dbToGain(inputDb);

    for (float freqHz : { 1000.0f, 40.0f }) {
        std::cout << "--- Frequency: " << freqHz << " Hz ---\n";
        for (bool isFeedback : { true, false }) {
            for (float r : ratios) {
                dsp::Detector det;
                dsp::PeakFollowerDb peak;
                dsp::Ballistics bal;
                peak.prepare(sr, 20.0f);
                bal.prepare(sr);
                const float slope = isFeedback ? (r - 1.0f) : (1.0f - 1.0f / r);
                bal.updateCoefficients(10.0f, 0.3f, slope);

                float appliedGrPrev = 0.0f;
                float outPeak = 0.0f;
                const int totalSamples = static_cast<int>(sr * 1.5);
                const int measureStart = static_cast<int>(sr * 1.0);

                for (int i = 0; i < totalSamples; ++i) {
                    float x = inputAmp * std::sin(2.0 * 3.14159265358979323846 * freqHz * i / sr);
                    float inputPeakDb = peak.processSample(det.processSample(x));
                    float levelDb = isFeedback
                        ? std::max(dsp::Detector::kFloorDb, inputPeakDb - appliedGrPrev)
                        : inputPeakDb;
                    float targetGr = dsp::GainComputer::computeGainReductionDb(levelDb, threshDb, r, isFeedback);
                    float gr = bal.processSample(targetGr, false);
                    appliedGrPrev = gr;
                    float y = x * dsp::Detector::dbToGain(-gr);
                    if (i >= measureStart) outPeak = std::max(outPeak, std::abs(y));
                }
                // Exact 20*log10 for test measurement
                float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
                float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));

                float tol = 0.15f;
                if (freqHz < 100.0f) {
                    tol = (r >= 10.0f) ? 1.5f : (r >= 4.0f ? 0.4f : 0.2f);
                } else {
                    tol = (r >= 10.0f) ? 0.5f : 0.15f;
                }

                std::cout << (isFeedback ? "[FB] " : "[FF] ")
                          << "Labeled: " << r << ":1 | Measured: " << measuredRatio << ":1\n";
                CHECK(std::abs(measuredRatio - r) <= tol, "Measured ratio within tolerance");
            }
        }
    }

    std::cout << "\n=== 4. Block-Processing Test (CompressorCore) ===\n";
    {
        dsp::CompressorCore core;
        core.prepare(sr);
        dsp::CompressorParams p;
        p.thresholdDb = -20.0f;
        p.ratio = 4.0f;
        p.attackMs = 10.0f;
        p.releaseSec = 0.3f;

        const int blockSize = 512;
        std::vector<float> L(blockSize), R(blockSize);
        float outPeak = 0.0f;
        int sampleIdx = 0;
        for (int b = 0; b < 130; ++b) {
            for (int i = 0; i < blockSize; ++i) {
                float s = inputAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * sampleIdx++ / sr);
                L[i] = s;
                R[i] = s;
            }
            core.processBlock(L.data(), R.data(), blockSize, p);
            if (b >= 90) {
                for (float s : L) outPeak = std::max(outPeak, std::abs(s));
            }
        }
        float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
        float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));
        std::cout << "CompressorCore 4:1 block test | Measured: " << measuredRatio << ":1\n";
        CHECK(std::abs(measuredRatio - 4.0f) <= 0.15f, "CompressorCore block-processing ratio");
    }

    std::cout << "\n=== 5. Stability Tests (10:1, 0.1 ms Attack) ===\n";
    runStabilityTest(44100.0, "Stability 1x (44.1 kHz)");
    runStabilityTest(352800.0, "Stability 8x (352.8 kHz)");

    std::cout << "\n=== 6. Auto-Release: Short Burst vs Sustained Signal (CompressorCore) ===\n";
    {
        auto measureGrAt150ms = [&](int burstSamples) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.attackMs = 0.1f;
            p.autoRelease = true;

            const int probeOffset = burstSamples + static_cast<int>(sr * 0.15);
            const int total = probeOffset + 64;
            std::vector<float> L(total, 0.0f), R(total, 0.0f);

            const float loudAmp  = dsp::Detector::dbToGain(-5.0f);
            const float probeAmp = dsp::Detector::dbToGain(-35.0f); // Below -20 dB threshold
            for (int i = 0; i < burstSamples; ++i) {
                L[i] = R[i] = loudAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            for (int i = probeOffset; i < total; ++i) {
                L[i] = R[i] = probeAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            core.processBlock(L.data(), R.data(), total, p);
            float outPeak = 0.0f;
            for (int i = probeOffset; i < total; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            return -35.0f - outDb; // Applied GR in dB
        };

        float grShort = measureGrAt150ms(static_cast<int>(sr * 0.01)); // 10 ms burst
        float grLong  = measureGrAt150ms(static_cast<int>(sr * 0.60)); // 600 ms sustained
        std::cout << "GR 150 ms after 10 ms burst: " << grShort << " dB | after 600 ms: " << grLong << " dB\n";
        CHECK(grShort < 4.0f, "Short burst (10 ms) GR at 150 ms < 4 dB");
        float gr2s  = measureGrAt150ms(static_cast<int>(sr * 2.00));
        std::cout << "GR 150 ms after 2 s: " << gr2s << " dB\n";
        CHECK(grLong > 8.0f, "600 ms signal GR at 150 ms > 8 dB");
        CHECK(gr2s > 11.0f, "2 s signal GR at 150 ms > 11 dB");
    }

    std::cout << "\n=== 7. Auto-Makeup Verification (-12 dB Threshold) ===\n";
    for (float r : ratios) {
        for (bool autoMk : { false, true }) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -12.0f;
            p.ratio = r;
            p.autoMakeup = autoMk;

            const int N = static_cast<int>(sr * 1.0);
            std::vector<float> L(N), R(N);
            float inAmp = dsp::Detector::dbToGain(-6.0f);
            for (int i = 0; i < N; ++i) {
                L[i] = R[i] = inAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            core.processBlock(L.data(), R.data(), N, p);
            float outPeak = 0.0f;
            for (int i = N - 4096; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            std::cout << "Ratio " << r << ":1 | AutoMakeup=" << (autoMk ? "ON " : "OFF")
                      << " | In: -6.0 dB | Out: " << outDb << " dB\n";
        }
    }

    std::cout << "\n=== 8. Parallel Mix (Bit-Identical 0%/100% & Smoothed Step) ===\n";
    {
        dsp::ParallelMix pm;
        pm.prepare(sr, 64);
        pm.setLatency(4);
        pm.reset(0.0f);
        std::vector<float> dryL = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f };
        std::vector<float> dryR = dryL;
        std::vector<float> wetL(8, 0.99f), wetR(8, 0.99f);
        pm.processBlock(dryL.data(), dryR.data(), wetL.data(), wetR.data(), nullptr, nullptr, 8, 0.0f);
        CHECK(wetL[4] == dryL[0] && wetL[7] == dryL[3], "0% mix is bit-identical to latency-delayed dry");

        std::vector<float> wetL2(8, 0.99f), wetR2(8, 0.99f);
        pm.reset(1.0f);
        pm.processBlock(dryL.data(), dryR.data(), wetL2.data(), wetR2.data(), nullptr, nullptr, 8, 1.0f);
        CHECK(wetL2[0] == 0.99f && wetL2[7] == 0.99f, "100% mix is bit-identical to wet");

        // Mix step smoothing test: 0 -> 1 on constant dry=0.0, wet=1.0
        pm.reset(0.0f);
        std::vector<float> stepDry(64, 0.0f), stepWet(64, 1.0f);
        pm.processBlock(stepDry.data(), stepDry.data(), stepWet.data(), stepWet.data(), nullptr, nullptr, 64, 1.0f);
        float maxStep = 0.0f;
        for (size_t i = 1; i < stepWet.size(); ++i)
            maxStep = std::max(maxStep, std::abs(stepWet[i] - stepWet[i - 1]));
        std::cout << "ParallelMix 0->1 max sample-to-sample jump: " << maxStep << "\n";
        CHECK(maxStep < 0.005f, "ParallelMix step is smoothed without zipper jump");
    }

    std::cout << "\n=== 9. External Sidechain (Feed-Forward) ===\n";
    {
        auto runExtSc = [&](float mainDb, float scDb) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.extSc = true;
            const int N = static_cast<int>(sr * 0.5);
            std::vector<float> L(N), R(N), scL(N), scR(N);
            float mAmp = dsp::Detector::dbToGain(mainDb);
            float sAmp = dsp::Detector::dbToGain(scDb);
            for (int i = 0; i < N; ++i) {
                float s = std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
                L[i] = R[i] = mAmp * s;
                scL[i] = scR[i] = sAmp * s;
            }
            core.processBlock(L.data(), R.data(), N, p, scL.data(), scR.data());
            float outPeak = 0.0f;
            for (int i = N - 2048; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            return 20.0f * std::log10(std::max(1e-12f, outPeak));
        };
        float outLoudSc  = runExtSc(-30.0f, -5.0f); // Main quiet, SC loud -> compressed
        float outQuietSc = runExtSc(-5.0f, -40.0f); // Main loud, SC quiet -> uncompressed
        std::cout << "ExtSC Loud (-5 dB SC, -30 dB Main) Out: " << outLoudSc << " dB\n";
        std::cout << "ExtSC Quiet (-40 dB SC, -5 dB Main) Out: " << outQuietSc << " dB\n";
        CHECK(outLoudSc < -35.0f, "Loud external SC compresses quiet main input");
        CHECK(std::abs(outQuietSc - (-5.0f)) < 0.1f, "Quiet external SC leaves loud main uncompressed");
    }

    std::cout << "\n=== 10. Latency Measurement by Impulse (Off, 2x, 4x, 8x, 16x) ===\n";
    for (int stage = 0; stage < 5; ++stage) {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = stage;
        bp.comp.thresholdDb = 0.0f;

        // Prime with silent blocks
        juce::AudioBuffer<float> prime(2, 512);
        prime.clear();
        for (int k = 0; k < 4; ++k) chain.processBlock(prime, nullptr, nullptr, bp);

        juce::AudioBuffer<float> buf(2, 512);
        buf.clear();
        buf.setSample(0, 0, 1.0f);
        buf.setSample(1, 0, 1.0f);
        chain.processBlock(buf, nullptr, nullptr, bp);

        int peakIdx = 0;
        float peakVal = 0.0f;
        for (int i = 0; i < 512; ++i) {
            if (std::abs(buf.getSample(0, i)) > peakVal) {
                peakVal = std::abs(buf.getSample(0, i));
                peakIdx = i;
            }
        }
        int reported = chain.getLatencySamples(stage);
        std::cout << "Stage " << stage << " | Reported: " << reported << " | Measured: " << peakIdx
                  << " | Peak: " << peakVal << "\n";
        CHECK(std::abs(peakIdx - reported) <= 1 && peakVal > 0.5f, "Impulse latency within 1 sample and peak stable");
    }

    std::cout << "\n=== 11. Clipper Alias Test (15 kHz Sine, Amp 1.5, DFT) ===\n";
    {
        auto measureAliasDb = [&](int stage) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.osStage = stage;
            bp.clipperOn = true;
            bp.comp.thresholdDb = 0.0f;

            const int N = 4096;
            juce::AudioBuffer<float> buf(2, N);
            for (int i = 0; i < N; ++i) {
                float s = 1.5f * std::sin(2.0 * 3.14159265358979323846 * 15000.0 * i / sr);
                buf.setSample(0, i, s);
                buf.setSample(1, i, s);
            }
            chain.processBlock(buf, nullptr, nullptr, bp);

            // Hann-windowed DFT on last 2048 samples
            const int M = 2048;
            const int offset = N - M;
            double fundPower = 0.0, aliasPower = 0.0;
            for (int k = 1; k < M / 2; ++k) {
                double re = 0.0, im = 0.0;
                for (int n = 0; n < M; ++n) {
                    double w = 0.5 * (1.0 - std::cos(2.0 * 3.14159265358979323846 * n / (M - 1)));
                    double x = buf.getSample(0, offset + n) * w;
                    double ang = 2.0 * 3.14159265358979323846 * k * n / M;
                    re += x * std::cos(ang);
                    im -= x * std::sin(ang);
                }
                double pwr = re * re + im * im;
                double freq = k * sr / M;
                if (std::abs(freq - 15000.0) <= 1000.0) fundPower += pwr;
                else aliasPower += pwr;
            }
            return 10.0 * std::log10(std::max(1e-18, aliasPower / std::max(1e-18, fundPower)));
        };

        double aliasDb[5];
        for (int s = 0; s < 5; ++s) {
            aliasDb[s] = measureAliasDb(s);
            std::cout << "Stage " << s << " alias energy: " << aliasDb[s] << " dB\n";
        }
        CHECK(aliasDb[3] <= aliasDb[0] - 30.0, "8x alias >= 30 dB lower than Off");
        CHECK(aliasDb[4] <= aliasDb[3] + 2.0,  "16x alias no worse than 8x + 2 dB");
    }

    std::cout << "\n=== 12. Unity-Gain Test (Threshold 0 dB, Mix 100%, Primed) ===\n";
    {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = 2; // 4x
        bp.comp.thresholdDb = 0.0f;
        bp.mix01 = 1.0f;

        juce::AudioBuffer<float> prime(2, 512);
        prime.clear();
        for (int k = 0; k < 4; ++k) chain.processBlock(prime, nullptr, nullptr, bp);

        const int N = 512;
        const int lat = chain.getLatencySamples(2);
        juce::AudioBuffer<float> buf(2, N);
        std::vector<float> orig(N);
        for (int i = 0; i < N; ++i) {
            orig[i] = 0.25f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, orig[i]);
            buf.setSample(1, i, orig[i]);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        float maxErr = 0.0f;
        for (int i = lat + 64; i < N; ++i)
            maxErr = std::max(maxErr, std::abs(buf.getSample(0, i) - orig[i - lat]));
        std::cout << "Unity-gain max error (4x, half-sample offset): " << maxErr << "\n";
        CHECK(maxErr < 0.02f, "Unity-gain output matches delayed input within 0.02");
    }

    std::cout << "\n=== 13. Max Output Peak Test (Clipper On, 8x, Trim 0 dB & +6 dB) ===\n";
    {
        auto runClipPeak = [&](float trimDb) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.osStage = 3;
            bp.clipperOn = true;
            bp.outputTrimDb = trimDb;
            bp.comp.thresholdDb = 0.0f;

            juce::AudioBuffer<float> buf(2, 512);
            for (int i = 0; i < 512; ++i) {
                float s = 2.0f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
                buf.setSample(0, i, s);
                buf.setSample(1, i, s);
            }
            chain.processBlock(buf, nullptr, nullptr, bp);
            return 20.0f * std::log10(std::max(1e-12f, buf.getMagnitude(0, 0, 512)));
        };
        float peak0dB = runClipPeak(0.0f);
        float peak6dB = runClipPeak(6.0f);
        std::cout << "Clipper 8x peak | Trim 0 dB: " << peak0dB << " dBFS | Trim +6 dB: " << peak6dB << " dBFS\n";
        CHECK(peak0dB < 0.3f, "Clipper 8x Trim 0 dB peak < +0.3 dBFS");
        CHECK(peak6dB < 6.3f, "Clipper 8x Trim +6 dB peak < +6.3 dBFS");
    }

    std::cout << "\n=== 14. Oversampled Ratio & Stability (2x, 4x, 8x, 16x) ===\n";
    for (int factor : { 2, 4, 8, 16 }) {
        runStabilityTest(sr * factor, ("Stability " + std::to_string(factor) + "x").c_str());
        for (float freqHz : { 1000.0f, 40.0f }) {
            dsp::CompressorCore core;
            core.prepare(sr * factor);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.attackMs = 10.0f;
            p.releaseSec = 0.3f;
            const int N = static_cast<int>(sr * factor * 1.5);
            const int measStart = static_cast<int>(sr * factor * 1.0);
            std::vector<float> L(N), R(N);
            for (int i = 0; i < N; ++i)
                L[i] = R[i] = inputAmp * std::sin(2.0 * 3.14159265358979323846 * freqHz * i / (sr * factor));
            core.processBlock(L.data(), R.data(), N, p);
            float outPeak = 0.0f;
            for (int i = measStart; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));
            float tol = (freqHz < 100.0f) ? 1.5f : 0.5f;
            std::cout << factor << "x @ " << freqHz << " Hz | 10:1 Measured: " << measuredRatio << ":1\n";
            CHECK(std::abs(measuredRatio - 10.0f) <= tol, "Oversampled 10:1 ratio within tolerance");
        }
    }

    std::cout << "\n=== 15. Meter: 0 dBFS Sine Peak & RMS ===\n";
    {
        dsp::Meter m;
        m.prepare(sr);
        const int N = static_cast<int>(sr * 2.0);
        std::vector<float> s(N);
        for (int i = 0; i < N; ++i)
            s[i] = std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
        m.processBlock(s.data(), s.data(), N);
        std::cout << "0 dBFS sine | Peak: " << m.getPeakDb() << " dB | RMS: " << m.getRmsDb() << " dB\n";
        CHECK(std::abs(m.getPeakDb() - 0.0f) <= 0.05f, "Peak reads 0.0 dB (+/-0.05)");
        CHECK(std::abs(m.getRmsDb() - (-3.01f)) <= 0.1f, "RMS reads -3.01 dB (+/-0.1)");
    }

    std::cout << "\n=== 16. Meter: Peak-Hold & Decay ===\n";
    {
        dsp::Meter m;
        m.prepare(sr, 1.5f, 12.0f); // 1.5 s hold, 12 dB/s decay
        std::vector<float> one(512, 1.0f), zero(512, 0.0f);
        m.processBlock(one.data(), one.data(), 512);
        // Advance 1.5 s (hold) + 0.5 s (decay -> -6.0 dB)
        const int blocks = static_cast<int>((2.0 * sr) / 512.0);
        for (int b = 0; b < blocks; ++b)
            m.processBlock(zero.data(), zero.data(), 512);
        std::cout << "Peak-hold at hold+0.5 s: " << m.getPeakHoldDb() << " dB (expected ~-6.0 dB)\n";
        CHECK(std::abs(m.getPeakHoldDb() - (-6.0f)) <= 0.5f, "Peak-hold decays at 12 dB/s after 1.5 s hold");
    }

    std::cout << "\n=== 17. Meter: Sticky Clip Indicator (+0.1 dBFS) ===\n";
    {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = 3; // 8x
        bp.clipperOn = true;
        bp.comp.thresholdDb = 0.0f;

        juce::AudioBuffer<float> buf(2, 512);
        for (int i = 0; i < 512; ++i) {
            float s = 2.0f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, s);
            buf.setSample(1, i, s);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        CHECK(!chain.getOutputMeter().hasClipped(), "Clipper ON at 8x (amp 2.0) keeps clip LED OFF");

        bp.clipperOn = false;
        for (int i = 0; i < 512; ++i) {
            float s = 1.5f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, s);
            buf.setSample(1, i, s);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        CHECK(chain.getOutputMeter().hasClipped(), "Clipper OFF (amp 1.5) latches clip LED");
        chain.resetClipIndicators();
        CHECK(!chain.getOutputMeter().hasClipped(), "Clip LED clears on reset");
    }

    std::cout << "\n=== 18. GR Meter: 2:1 / 4:1 / 10:1 Steady-State ===\n";
    {
        const float expectedGr[] = { 5.0f, 7.5f, 9.0f };
        for (int idx = 0; idx < 3; ++idx) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.comp.thresholdDb = -20.0f;
            bp.comp.ratio = ratios[idx];
            bp.comp.attackMs = 10.0f;
            bp.comp.releaseSec = 0.3f;

            juce::AudioBuffer<float> buf(2, 512);
            int sampleIdx = 0;
            for (int b = 0; b < 130; ++b) {
                for (int i = 0; i < 512; ++i) {
                    float v = inputAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * sampleIdx++ / sr);
                    buf.setSample(0, i, v);
                    buf.setSample(1, i, v);
                }
                chain.processBlock(buf, nullptr, nullptr, bp);
            }
            float gr = chain.getGrMeter().getGrDb();
            std::cout << "Ratio " << ratios[idx] << ":1 | GR Meter: " << gr << " dB (expected ~" << expectedGr[idx] << " dB)\n";
            CHECK(std::abs(gr - expectedGr[idx]) <= 1.0f, "GR meter within +/-1 dB");
        }
    }

    std::cout << "\n=== 19. Meter: Two-Thread Lock-Free Safety (1M Reads) ===\n";
    {
        dsp::Meter m;
        m.prepare(sr);
        std::atomic<bool> done { false };
        std::thread writer([&]() {
            float buf[128];
            for (int i = 0; i < 128; ++i) buf[i] = 0.5f * std::sin(0.1f * i);
            while (!done.load(std::memory_order_relaxed))
                m.processBlock(buf, buf, 128);
        });

        bool anyBad = false;
        for (int i = 0; i < 1000000; ++i) {
            float p = m.getPeakDb();
            float r = m.getRmsDb();
            float h = m.getPeakHoldDb();
            if (std::isnan(p) || std::isnan(r) || std::isnan(h) ||
                p < dsp::Meter::kMinDb || p > dsp::Meter::kMaxDb) {
                anyBad = true;
                break;
            }
        }
        done.store(true, std::memory_order_relaxed);
        writer.join();
        CHECK(!anyBad, "1M concurrent meter reads without NaN or out-of-range values");
    }

    std::cout << "\n=== 20. TripleBuffer: 1M Snapshots Lock-Free & Monotonic ===\n";
    {
        struct SeqSnap { uint64_t seq = 0; uint64_t check = 0; };
        dsp::TripleBuffer<SeqSnap> tb;
        std::atomic<bool> done { false };
        std::thread writer([&]() {
            for (uint64_t s = 1; s <= 1000000; ++s) {
                auto& w = tb.getWriteBuffer();
                w.seq = s;
                w.check = s * 0x9E3779B97F4A7C15ULL;
                tb.publish();
            }
            done.store(true, std::memory_order_release);
        });
        bool torn = false, backwards = false;
        uint64_t lastSeq = 0;
        while (!done.load(std::memory_order_acquire)) {
            const auto& r = tb.acquire();
            if (r.check != r.seq * 0x9E3779B97F4A7C15ULL) { torn = true; break; }
            if (r.seq < lastSeq) { backwards = true; break; }
            lastSeq = r.seq;
        }
        writer.join();
        CHECK(!torn && !backwards, "1M TripleBuffer snapshots: zero tearing, monotonic seq");
    }

    std::cout << "\n=== 21. Envelope Curves (Linear & Exponential in fracPos 0..1) ===\n";
    {
        dsp::EnvelopeLaneData lin;
        lin.numPoints = 2;
        lin.points[0] = { 0.0f, 0.2f, dsp::CurveShape::Linear };
        lin.points[1] = { 1.0f, 0.8f, dsp::CurveShape::Linear };
        CHECK(std::abs(dsp::EnvelopeEngine::evaluateLane01(lin, 0.0f) - 0.2f) < 1e-5f, "Linear frac 0 = 0.2");
        CHECK(std::abs(dsp::EnvelopeEngine::evaluateLane01(lin, 0.5f) - 0.5f) < 1e-5f, "Linear frac 0.5 = 0.5");
        CHECK(std::abs(dsp::EnvelopeEngine::evaluateLane01(lin, 1.0f) - 0.8f) < 1e-5f, "Linear frac 1 = 0.8");

        dsp::EnvelopeLaneData expLane;
        expLane.numPoints = 2;
        expLane.points[0] = { 0.0f, 0.0f, dsp::CurveShape::Exponential };
        expLane.points[1] = { 1.0f, 1.0f, dsp::CurveShape::Linear };
        CHECK(std::abs(dsp::EnvelopeEngine::evaluateLane01(expLane, 0.5f) - 0.25f) < 1e-5f, "Exponential midpoint = 0.25");
    }

    std::cout << "\n=== 22. Loop Wrap (1/2/4/8/16 bars @ PPQ 17.5, 4/4) ===\n";
    {
        const int bars[] = { 1, 2, 4, 8, 16 };
        const float expected[] = { 1.5f, 1.5f, 1.5f, 17.5f, 17.5f };
        for (int i = 0; i < 5; ++i) {
            dsp::EnvelopeEngine env;
            env.prepare(sr);
            env.advanceClock(32, true, true, 17.5, 120.0, 4, 4, bars[i]);
            CHECK(std::abs(env.getPlayheadBeat() - expected[i]) < 1e-4f, "Loop wrap matches expected beat");
        }
    }

    std::cout << "\n=== 23. PPQ Jump Smoothing (< 2.5 dB per 32-sample sub-block) ===\n";
    {
        dsp::EnvelopeEngine env;
        env.prepare(sr);
        dsp::EnvelopeSnapshot snap;
        snap.lanes[dsp::kEnvMakeup].enabled = true;
        snap.lanes[dsp::kEnvMakeup].numPoints = 2;
        snap.lanes[dsp::kEnvMakeup].points[0] = { 0.0f, 0.0f, dsp::CurveShape::Linear };
        snap.lanes[dsp::kEnvMakeup].points[1] = { 1.0f, 1.0f, dsp::CurveShape::Linear };
        env.advanceClock(32, true, true, 0.0, 120.0, 4, 4, 4);
        env.updateSmoothed(snap);
        float prev = env.getMakeupDb();
        env.advanceClock(32, true, true, 14.5, 120.0, 4, 4, 4);
        env.updateSmoothed(snap);
        float step = std::abs(env.getMakeupDb() - prev);
        std::cout << "PPQ jump 0->14.5 sub-block step: " << step << " dB\n";
        CHECK(step < 2.5f, "Smoothed step < 2.5 dB");
    }

    std::cout << "\n=== 24. Log-Mapping Endpoints & Midpoints ===\n";
    {
        dsp::EnvelopeEngine env;
        env.prepare(sr);
        dsp::EnvelopeSnapshot snap;
        for (int l : { dsp::kEnvAttack, dsp::kEnvRelease, dsp::kEnvRatio }) {
            snap.lanes[l].enabled = true;
            snap.lanes[l].numPoints = 2;
            snap.lanes[l].points[0] = { 0.0f, 0.0f, dsp::CurveShape::Linear };
            snap.lanes[l].points[1] = { 1.0f, 1.0f, dsp::CurveShape::Linear };
        }
        env.advanceClock(32, true, true, 8.0, 120.0, 4, 4, 4);
        env.updateSmoothed(snap);
        CHECK(std::abs(env.getAttackMs() - 1.732f) < 0.05f, "Attack midpoint ~1.73 ms");
        CHECK(std::abs(env.getReleaseSec() - 0.346f) < 0.02f, "Release midpoint ~0.346 s");
        CHECK(std::abs(env.getRatio() - 4.472f) < 0.05f, "Ratio midpoint ~4.47:1");
    }

    std::cout << "\n=== 25. Internal Clock (120 BPM for 1 s = 2.0 beats) ===\n";
    {
        dsp::EnvelopeEngine env;
        env.prepare(sr);
        env.advanceClock(static_cast<int>(sr), false, false, 0.0, 120.0, 4, 4, 4, false);
        CHECK(std::abs(env.getPlayheadBeat() - 2.0f) < 0.01f, "Internal clock 120 BPM 1 s = 2.0 beats");
    }

    std::cout << "\n=== 26. Ratio Sweep (2->10 over 1 s, Held 2 s, DC & 1 kHz Ripple < 0.05 dB) ===\n";
    {
        for (bool isSine : { false, true }) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            auto& wb = chain.getEnvelopeTripleBuffer().getWriteBuffer();
            wb.loopBars = 4;
            wb.lanes[dsp::kEnvAttack].enabled = true;
            wb.lanes[dsp::kEnvAttack].numPoints = 2;
            wb.lanes[dsp::kEnvAttack].points[0] = { 0.0f, 0.0f, dsp::CurveShape::Linear };
            wb.lanes[dsp::kEnvAttack].points[1] = { 1.0f, 0.0f, dsp::CurveShape::Linear };
            wb.lanes[dsp::kEnvRatio].enabled = true;
            wb.lanes[dsp::kEnvRatio].numPoints = 2;
            wb.lanes[dsp::kEnvRatio].points[0] = { 0.0f, 0.0f, dsp::CurveShape::Linear };
            wb.lanes[dsp::kEnvRatio].points[1] = { 0.125f, 1.0f, dsp::CurveShape::Linear };
            chain.getEnvelopeTripleBuffer().publish();

            dsp::BusChainParams bp;
            bp.comp.thresholdDb = -20.0f;
            bp.hostPlaying = true;
            bp.hasHostPpq = true;
            bp.hostBpm = 120.0;

            float minY = 10.0f, maxY = -10.0f;
            float prevSweepPeak = 10.0f;
            bool anyReversal = false;
            int sampleIdx = 0;
            const int totalBlocks = static_cast<int>(3.0 * sr / 512.0);
            const int measStartBlock = static_cast<int>(2.0 * sr / 512.0);
            const int sweepEndBlock = static_cast<int>(1.0 * sr / 512.0);

            for (int b = 0; b < totalBlocks; ++b) {
                juce::AudioBuffer<float> buf(2, 512);
                for (int i = 0; i < 512; ++i) {
                    float s = isSine ? 0.5f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * sampleIdx / sr) : 0.5f;
                    buf.setSample(0, i, s);
                    buf.setSample(1, i, s);
                    ++sampleIdx;
                }
                bp.hostPpq = (sampleIdx - 512) * 120.0 / (60.0 * sr);
                chain.processBlock(buf, nullptr, nullptr, bp);
                float pk = buf.getMagnitude(0, 0, 512);
                if (b > 4 && b < sweepEndBlock) {
                    if (pk > prevSweepPeak + 1e-4f) anyReversal = true;
                    prevSweepPeak = pk;
                }
                if (b >= measStartBlock) {
                    minY = std::min(minY, pk);
                    maxY = std::max(maxY, pk);
                }
            }
            float rippleDb = 20.0f * std::log10(std::max(1e-6f, maxY / std::max(1e-6f, minY)));
            std::cout << (isSine ? "1 kHz" : "DC") << " held ripple: " << rippleDb << " dB\n";
            CHECK(!anyReversal, "No direction reversals during ratio sweep");
            CHECK(rippleDb < 0.05f, "Held ratio sweep ripple < 0.05 dB");
        }
    }

    std::cout << "\n=== 27. ValueTree Serialization Round-Trip ===\n";
    {
        dsp::EnvelopeSnapshot orig;
        orig.loopBars = 8;
        orig.lanes[0].enabled = true;
        orig.lanes[0].numPoints = 2;
        orig.lanes[0].points[0] = { 0.0f, 0.1f, dsp::CurveShape::Exponential };
        orig.lanes[0].points[1] = { 0.25f, 0.9f, dsp::CurveShape::Linear };
        orig.lanes[2].enabled = true;
        orig.lanes[4].enabled = true;

        auto tree = dsp::envelopeToValueTree(orig);
        dsp::EnvelopeSnapshot restored;
        dsp::envelopeFromValueTree(tree, restored);
        CHECK(restored.loopBars == 8 && restored.lanes[0].enabled && restored.lanes[2].enabled && restored.lanes[4].enabled,
              "ValueTree round-trip preserves loopBars and enables");
        CHECK(std::abs(restored.lanes[0].points[0].value01 - 0.1f) < 1e-5f &&
              restored.lanes[0].points[0].curve == dsp::CurveShape::Exponential,
              "ValueTree round-trip preserves points and curve");
    }

    std::cout << "\n=== 22b. Time Signatures (3/4, 6/8, 7/8) Reach ~1.0 at Loop End ===\n";
    {
        const std::pair<int, int> sigs[] = { {3, 4}, {6, 8}, {7, 8} };
        for (auto [num, den] : sigs) {
            dsp::EnvelopeEngine env;
            env.prepare(sr);
            dsp::EnvelopeSnapshot snap;
            snap.loopBars = 4;
            snap.lanes[dsp::kEnvMakeup].enabled = true;
            snap.lanes[dsp::kEnvMakeup].numPoints = 2;
            snap.lanes[dsp::kEnvMakeup].points[0] = { 0.0f, 0.0f, dsp::CurveShape::Linear };
            snap.lanes[dsp::kEnvMakeup].points[1] = { 1.0f, 1.0f, dsp::CurveShape::Linear };

            const double beatsPerBar = static_cast<double>(num) * (4.0 / static_cast<double>(den));
            const double endPpq = beatsPerBar * 4.0 - 0.001;
            for (int k = 0; k < 200; ++k) {
                env.advanceClock(32, true, true, endPpq, 120.0, num, den, 4);
                env.updateSmoothed(snap);
            }
            float val = env.getMakeupDb() / 40.0f;
            std::cout << num << "/" << den << " loop end normalised: " << val << "\n";
            CHECK(val > 0.99f, "Reaches ~1.0 at end of loop in non-4/4 time signatures");
        }
    }

    std::cout << "\n=== 28. EnvelopeController: Sorting, Clamping, 64-Point Limit & setLoopBars ===\n";
    {
        dsp::TripleBuffer<dsp::EnvelopeSnapshot> tb;
        dsp::EnvelopeController ctrl(tb);
        ctrl.setLoopBars(2);
        for (int i = 0; i < 70; ++i)
            ctrl.addPoint(dsp::kEnvThreshold, { 1.5f - 0.03f * i, 1.5f, dsp::CurveShape::Linear });
        ctrl.setLoopBars(8);
        const auto copy = ctrl.getMasterCopy();
        const auto& lane = copy.lanes[dsp::kEnvThreshold];
        CHECK(lane.numPoints == 64, "Enforces 64-point limit");
        CHECK(lane.points[0].fracPos >= 0.0f && lane.points[63].fracPos <= 1.0f, "Points remain in [0, 1] after setLoopBars");
        bool sorted = true;
        for (int i = 1; i < lane.numPoints; ++i)
            if (lane.points[i].fracPos < lane.points[i - 1].fracPos) sorted = false;
        CHECK(sorted, "Points sorted by fracPos");
    }

    std::cout << "\n=== 29. Headless State Round-Trip & Missing Envelopes Reset ===\n";
    {
        dsp::TripleBuffer<dsp::EnvelopeSnapshot> tb;
        dsp::EnvelopeController ctrl(tb);
        ctrl.setLoopBars(8);
        ctrl.setLaneEnabled(dsp::kEnvRatio, true);
        ctrl.setPoint(dsp::kEnvRatio, 1, { 0.75f, 0.9f, dsp::CurveShape::Exponential });

        juce::ValueTree state("Parameters");
        state.addChild(dsp::envelopeToValueTree(ctrl.getMasterCopy()), -1, nullptr);

        // Simulate restore
        auto envTree = state.getChildWithName("Envelopes");
        dsp::EnvelopeSnapshot restored;
        dsp::envelopeFromValueTree(envTree, restored);
        ctrl.restoreMaster(restored);
        CHECK(ctrl.getMasterCopy().loopBars == 8 && ctrl.getMasterCopy().lanes[dsp::kEnvRatio].enabled,
              "State round-trip preserves loopBars and enables");

        // Simulate older state without Envelopes child -> resets to defaults
        juce::ValueTree oldState("Parameters");
        if (!oldState.getChildWithName("Envelopes").isValid())
            ctrl.resetToDefaults();
        CHECK(ctrl.getMasterCopy().loopBars == 4 && !ctrl.getMasterCopy().lanes[dsp::kEnvRatio].enabled,
              "Missing Envelopes child resets envelopes to defaults");
    }

    std::cout << "\nTotal failures: " << gFailures << "\n";
    return (gFailures == 0) ? 0 : 1;
}
