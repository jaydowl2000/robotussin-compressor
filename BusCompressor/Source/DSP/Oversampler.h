#pragma once
#include <array>
#include <cmath>
#include <memory>
#include <juce_dsp/juce_dsp.h>

namespace dsp {

class Oversampler {
public:
    static constexpr int kNumFactors = 5; // 0=Off(1x), 1=2x, 2=4x, 3=8x, 4=16x

    void prepare(double baseSampleRate, int maxBlockSize) {
        sampleRate = baseSampleRate;
        for (int stage = 0; stage < kNumFactors; ++stage) {
            if (stage == 0) {
                stages[0].reset();
                latencies[0] = 0;
            } else {
                stages[stage] = std::make_unique<juce::dsp::Oversampling<float>>(
                    2, stage, juce::dsp::Oversampling<float>::filterHalfBandFIREquiripple, true);
                stages[stage]->initProcessing(static_cast<size_t>(maxBlockSize));
                latencies[stage] = static_cast<int>(std::ceil(stages[stage]->getLatencyInSamples()));
            }
        }
    }

    void reset(int stage) noexcept {
        if (stage > 0 && stage < kNumFactors && stages[stage])
            stages[stage]->reset();
    }

    int getFactor(int stage) const noexcept {
        return 1 << std::clamp(stage, 0, kNumFactors - 1);
    }

    int getLatencySamples(int stage) const noexcept {
        return latencies[std::clamp(stage, 0, kNumFactors - 1)];
    }

    juce::dsp::AudioBlock<float> processSamplesUp(int stage, juce::dsp::AudioBlock<float>& inputBlock) noexcept {
        if (stage <= 0 || stage >= kNumFactors || !stages[stage])
            return inputBlock;
        return stages[stage]->processSamplesUp(inputBlock);
    }

    void processSamplesDown(int stage, juce::dsp::AudioBlock<float>& outputBlock) noexcept {
        if (stage > 0 && stage < kNumFactors && stages[stage])
            stages[stage]->processSamplesDown(outputBlock);
    }

private:
    double sampleRate = 44100.0;
    std::array<std::unique_ptr<juce::dsp::Oversampling<float>>, kNumFactors> stages;
    std::array<int, kNumFactors> latencies { 0, 0, 0, 0, 0 };
};

} // namespace dsp
