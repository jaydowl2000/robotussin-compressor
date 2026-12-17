#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace dsp {

class ParallelMix {
public:
    void prepare(double sampleRate, int maxLatencySamples) noexcept {
        const int size = std::max(1, maxLatencySamples + 1);
        for (int ch = 0; ch < 2; ++ch)
            delayBuffer[ch].assign(static_cast<size_t>(size), 0.0f);
        alphaMix = 1.0f - static_cast<float>(std::exp(-1.0 / (0.020 * std::max(1.0, sampleRate))));
        writeIdx = 0;
        latencySamples = 0;
        smoothedMix = 1.0f;
    }

    void setLatency(int newLatencySamples) noexcept {
        latencySamples = std::clamp(newLatencySamples, 0, static_cast<int>(delayBuffer[0].size()) - 1);
    }

    void reset(float initialMix01 = 1.0f) noexcept {
        for (int ch = 0; ch < 2; ++ch)
            std::fill(delayBuffer[ch].begin(), delayBuffer[ch].end(), 0.0f);
        writeIdx = 0;
        smoothedMix = std::clamp(initialMix01, 0.0f, 1.0f);
    }

    void processBlock(const float* dryL, const float* dryR,
                      float* wetOutL, float* wetOutR,
                      float* delayedDryL, float* delayedDryR,
                      int numSamples, float targetMix01) noexcept {
        const int bufSize = static_cast<int>(delayBuffer[0].size());
        const float target = std::clamp(targetMix01, 0.0f, 1.0f);

        for (int i = 0; i < numSamples; ++i) {
            smoothedMix += alphaMix * (target - smoothedMix);

            delayBuffer[0][static_cast<size_t>(writeIdx)] = dryL[i];
            delayBuffer[1][static_cast<size_t>(writeIdx)] = dryR[i];

            int readIdx = writeIdx - latencySamples;
            if (readIdx < 0)
                readIdx += bufSize;

            const float dL = delayBuffer[0][static_cast<size_t>(readIdx)];
            const float dR = delayBuffer[1][static_cast<size_t>(readIdx)];

            if (delayedDryL != nullptr) delayedDryL[i] = dL;
            if (delayedDryR != nullptr) delayedDryR[i] = dR;

            if (smoothedMix <= 1e-6f && target <= 0.0f) {
                wetOutL[i] = dL;
                wetOutR[i] = dR;
            } else if (smoothedMix < 1.0f - 1e-6f || target < 1.0f) {
                wetOutL[i] = dL + smoothedMix * (wetOutL[i] - dL);
                wetOutR[i] = dR + smoothedMix * (wetOutR[i] - dR);
            }

            if (++writeIdx >= bufSize)
                writeIdx = 0;
        }
    }

private:
    std::vector<float> delayBuffer[2];
    int writeIdx = 0;
    int latencySamples = 0;
    float alphaMix = 0.01f;
    float smoothedMix = 1.0f;
};

} // namespace dsp
