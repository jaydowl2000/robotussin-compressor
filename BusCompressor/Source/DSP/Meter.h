#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>

namespace dsp {

class Meter {
public:
    static constexpr float kMinDb = -60.0f;
    static constexpr float kMaxDb = 6.0f;
    static constexpr float kClipThresholdAmp = 1.0116f; // +0.1 dBFS

    void prepare(double baseSampleRate, float holdTimeSec = 1.5f, float decayRateDbPerSec = 12.0f) noexcept {
        sampleRate = std::max(1.0, baseSampleRate);
        holdSamplesTotal = static_cast<int>(std::round(holdTimeSec * sampleRate));
        decayPerSampleDb = decayRateDbPerSec / static_cast<float>(sampleRate);
        alphaRms = 1.0f - static_cast<float>(std::exp(-1.0 / (0.300 * sampleRate))); // 300 ms RMS window
        alphaPeak = 1.0f - static_cast<float>(std::exp(-1.0 / (0.050 * sampleRate))); // 50 ms peak release
        reset();
    }

    void reset() noexcept {
        peakStateDb = kMinDb;
        rmsSqState  = 0.0f;
        holdStateDb = kMinDb;
        holdCounter = 0;
        peakDbAtomic.store(kMinDb, std::memory_order_relaxed);
        rmsDbAtomic.store(kMinDb, std::memory_order_relaxed);
        peakHoldDbAtomic.store(kMinDb, std::memory_order_relaxed);
        clippedAtomic.store(false, std::memory_order_relaxed);
    }

    void resetClip() noexcept {
        clippedAtomic.store(false, std::memory_order_relaxed);
    }

    void processBlock(const float* left, const float* right, int numSamples) noexcept {
        float blockPeak = 0.0f;
        for (int i = 0; i < numSamples; ++i) {
            const float l = left[i];
            const float r = right ? right[i] : l;
            const float absMax = std::max(std::abs(l), std::abs(r));
            if (absMax > kClipThresholdAmp)
                clippedAtomic.store(true, std::memory_order_relaxed);
            blockPeak = std::max(blockPeak, absMax);

            const float sq = 0.5f * (l * l + r * r);
            rmsSqState += alphaRms * (sq - rmsSqState);
        }

        const float instPeakDb = std::clamp(
            (blockPeak > 1e-6f) ? 20.0f * std::log10(blockPeak) : kMinDb, kMinDb, kMaxDb);

        if (instPeakDb >= peakStateDb) {
            peakStateDb = instPeakDb;
        } else {
            const float rel = 1.0f - std::pow(1.0f - alphaPeak, static_cast<float>(numSamples));
            peakStateDb += rel * (instPeakDb - peakStateDb);
        }

        if (instPeakDb >= holdStateDb) {
            holdStateDb = instPeakDb;
            holdCounter = holdSamplesTotal;
        } else if (holdCounter > numSamples) {
            holdCounter -= numSamples;
        } else {
            const int decaySamples = numSamples - holdCounter;
            holdCounter = 0;
            holdStateDb = std::max(kMinDb, holdStateDb - decayPerSampleDb * static_cast<float>(decaySamples));
        }

        const float rmsDb = std::clamp(
            (rmsSqState > 1e-12f) ? 10.0f * std::log10(rmsSqState) : kMinDb, kMinDb, kMaxDb);

        peakDbAtomic.store(peakStateDb, std::memory_order_relaxed);
        rmsDbAtomic.store(rmsDb, std::memory_order_relaxed);
        peakHoldDbAtomic.store(holdStateDb, std::memory_order_relaxed);
    }

    float getPeakDb() const noexcept     { return peakDbAtomic.load(std::memory_order_relaxed); }
    float getRmsDb() const noexcept      { return rmsDbAtomic.load(std::memory_order_relaxed); }
    float getPeakHoldDb() const noexcept { return peakHoldDbAtomic.load(std::memory_order_relaxed); }
    bool  hasClipped() const noexcept    { return clippedAtomic.load(std::memory_order_relaxed); }

private:
    double sampleRate = 44100.0;
    int holdSamplesTotal = 66150;
    float decayPerSampleDb = 0.0f;
    float alphaRms = 0.01f;
    float alphaPeak = 0.01f;

    float peakStateDb = kMinDb;
    float rmsSqState  = 0.0f;
    float holdStateDb = kMinDb;
    int   holdCounter = 0;

    std::atomic<float> peakDbAtomic     { kMinDb };
    std::atomic<float> rmsDbAtomic      { kMinDb };
    std::atomic<float> peakHoldDbAtomic { kMinDb };
    std::atomic<bool>  clippedAtomic    { false };
};

class GainReductionMeter {
public:
    static constexpr float kMaxGrDb = 24.0f;

    void prepare(double baseSampleRate) noexcept {
        alphaRel = 1.0f - static_cast<float>(std::exp(-1.0 / (0.100 * std::max(1.0, baseSampleRate))));
        reset();
    }

    void reset() noexcept {
        stateDb = 0.0f;
        grDbAtomic.store(0.0f, std::memory_order_relaxed);
    }

    void processBlock(float maxAppliedGrDb, int numBaseSamples) noexcept {
        const float clamped = std::clamp(maxAppliedGrDb, 0.0f, kMaxGrDb);
        if (clamped >= stateDb) {
            stateDb = clamped;
        } else {
            const float rel = 1.0f - std::pow(1.0f - alphaRel, static_cast<float>(numBaseSamples));
            stateDb += rel * (clamped - stateDb);
        }
        grDbAtomic.store(stateDb, std::memory_order_relaxed);
    }

    float getGrDb() const noexcept { return grDbAtomic.load(std::memory_order_relaxed); }

private:
    float alphaRel = 0.01f;
    float stateDb = 0.0f;
    std::atomic<float> grDbAtomic { 0.0f };
};

} // namespace dsp
