#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "CompressorCore.h"
#include "Oversampler.h"
#include "Clipper.h"
#include "ParallelMix.h"
#include "Meter.h"
#include "TripleBuffer.h"
#include "EnvelopeLane.h"

namespace dsp {

struct BusChainParams {
    CompressorParams comp;
    int    osStage           = 0;     // 0..4 (1x..16x)
    bool   clipperOn         = false;
    float  mix01             = 1.0f;
    float  outputTrimDb      = 0.0f;
    bool   bypass            = false;
    bool   hostPlaying       = false;
    bool   hasHostPpq        = false;
    double hostPpq           = 0.0;
    double hostBpm           = 120.0;
    int    timeSigNum        = 4;
    int    timeSigDen        = 4;
    bool   freezeWhenStopped = true;
};

class BusChain {
public:
    void prepare(double baseRate, int maxBlockSize) {
        baseSampleRate = baseRate;
        maxBlock = std::max(1, maxBlockSize);

        mainOversampler.prepare(baseRate, maxBlock);
        scOversampler.prepare(baseRate, maxBlock);
        parallelMix.prepare(baseRate, 4096);
        inputMeter.prepare(baseRate);
        outputMeter.prepare(baseRate);
        grMeter.prepare(baseRate);
        envelopeEngine.prepare(baseRate);

        for (int s = 0; s < Oversampler::kNumFactors; ++s)
            cores[s].prepare(baseRate * mainOversampler.getFactor(s));

        dryBuffer.setSize(2, maxBlock);
        delayedDryBuffer.setSize(2, maxBlock);
        crossfadeBuffer.setSize(2, maxBlock);
        scTempBuffer.setSize(2, maxBlock);

        alphaBypass = 1.0f - static_cast<float>(std::exp(-1.0 / (0.010 * std::max(1.0, baseRate))));
        bypassGain = 1.0f;
        activeStage = -1;
        prevStage = -1;
        switchFadeSamples = 0;
        switchFadeTotal = std::max(1, static_cast<int>(baseRate * 0.010));
    }

    int getLatencySamples(int stage) const noexcept {
        return mainOversampler.getLatencySamples(stage);
    }

    void processBlock(juce::AudioBuffer<float>& mainBuffer,
                      const float* extScL, const float* extScR,
                      const BusChainParams& p) noexcept {
        const int totalSamples = mainBuffer.getNumSamples();
        const int stage = std::clamp(p.osStage, 0, Oversampler::kNumFactors - 1);

        if (activeStage < 0) {
            activeStage = stage;
            parallelMix.setLatency(mainOversampler.getLatencySamples(stage));
        } else if (stage != activeStage) {
            prevStage = activeStage;
            activeStage = stage;
            mainOversampler.reset(stage);
            scOversampler.reset(stage);
            cores[stage].reset();
            parallelMix.setLatency(mainOversampler.getLatencySamples(stage));
            switchFadeSamples = switchFadeTotal;
        }

        const EnvelopeSnapshot& envSnap = envelopeBuffer.acquire();
        const double beatsPerSample = ((p.hostBpm > 10.0 && p.hostBpm < 400.0) ? p.hostBpm : 120.0)
                                      / (60.0 * baseSampleRate);
        const float targetBypass = p.bypass ? 0.0f : 1.0f;
        const float trimLin = Detector::dbToGain(p.outputTrimDb);
        static constexpr int kSubBlock = 32;

        for (int offset = 0; offset < totalSamples; offset += maxBlock) {
            const int n = std::min(maxBlock, totalSamples - offset);
            auto* chunkL = mainBuffer.getWritePointer(0, offset);
            auto* chunkR = mainBuffer.getWritePointer(1, offset);

            inputMeter.processBlock(chunkL, chunkR, n);
            float chunkMaxGr = 0.0f;

            for (int subOff = 0; subOff < n; subOff += kSubBlock) {
                const int subN = std::min(kSubBlock, n - subOff);
                const double subPpq = p.hostPpq + static_cast<double>(offset + subOff) * beatsPerSample;

                envelopeEngine.advanceClock(subN, p.hostPlaying, p.hasHostPpq, subPpq,
                                            p.hostBpm, p.timeSigNum, p.timeSigDen,
                                            envSnap.loopBars, p.freezeWhenStopped);
                envelopeEngine.updateSmoothed(envSnap);

                BusChainParams subP = p;
                if (envSnap.lanes[kEnvAttack].enabled)    subP.comp.attackMs    = envelopeEngine.getAttackMs();
                if (envSnap.lanes[kEnvThreshold].enabled) subP.comp.thresholdDb = envelopeEngine.getThresholdDb();
                if (envSnap.lanes[kEnvRatio].enabled)     subP.comp.ratio       = envelopeEngine.getRatio();
                if (envSnap.lanes[kEnvRelease].enabled)   subP.comp.releaseSec  = envelopeEngine.getReleaseSec();
                if (envSnap.lanes[kEnvMakeup].enabled)    subP.comp.makeupDb    = envelopeEngine.getMakeupDb();

                auto* left  = chunkL + subOff;
                auto* right = chunkR + subOff;

                dryBuffer.copyFrom(0, 0, left, subN);
                dryBuffer.copyFrom(1, 0, right, subN);

                if (switchFadeSamples > 0 && prevStage >= 0) {
                    crossfadeBuffer.copyFrom(0, 0, left, subN);
                    crossfadeBuffer.copyFrom(1, 0, right, subN);
                    runStage(crossfadeBuffer.getWritePointer(0), crossfadeBuffer.getWritePointer(1),
                             subN, prevStage, subP,
                             extScL ? extScL + offset + subOff : nullptr,
                             extScR ? extScR + offset + subOff : nullptr);
                }

                const float subGr = runStage(left, right, subN, activeStage, subP,
                                             extScL ? extScL + offset + subOff : nullptr,
                                             extScR ? extScR + offset + subOff : nullptr);
                chunkMaxGr = std::max(chunkMaxGr, subGr);

                parallelMix.processBlock(dryBuffer.getReadPointer(0), dryBuffer.getReadPointer(1),
                                         left, right,
                                         delayedDryBuffer.getWritePointer(0), delayedDryBuffer.getWritePointer(1),
                                         subN, subP.mix01);

                for (int i = 0; i < subN; ++i) {
                    if (switchFadeSamples > 0 && prevStage >= 0) {
                        const float w = 1.0f - static_cast<float>(switchFadeSamples) / static_cast<float>(switchFadeTotal);
                        const float oldL = crossfadeBuffer.getSample(0, i);
                        const float oldR = crossfadeBuffer.getSample(1, i);
                        left[i]  = oldL + w * (left[i]  - oldL);
                        right[i] = oldR + w * (right[i] - oldR);
                        --switchFadeSamples;
                    }

                    left[i]  *= trimLin;
                    right[i] *= trimLin;

                    bypassGain += alphaBypass * (targetBypass - bypassGain);
                    const float dDryL = delayedDryBuffer.getSample(0, i);
                    const float dDryR = delayedDryBuffer.getSample(1, i);
                    left[i]  = dDryL + bypassGain * (left[i]  - dDryL);
                    right[i] = dDryR + bypassGain * (right[i] - dDryR);
                }
            }

            outputMeter.processBlock(chunkL, chunkR, n);
            grMeter.processBlock(chunkMaxGr, n);
        }
    }

    const Meter& getInputMeter() const noexcept  { return inputMeter; }
    const Meter& getOutputMeter() const noexcept { return outputMeter; }
    const GainReductionMeter& getGrMeter() const noexcept { return grMeter; }
    void resetClipIndicators() noexcept { inputMeter.resetClip(); outputMeter.resetClip(); }

    TripleBuffer<EnvelopeSnapshot>& getEnvelopeTripleBuffer() noexcept { return envelopeBuffer; }
    const EnvelopeEngine& getEnvelopeEngine() const noexcept { return envelopeEngine; }

private:
    float runStage(float* left, float* right, int n, int stage, const BusChainParams& p,
                   const float* extScL, const float* extScR) noexcept {
        float* mainPtrs[2] = { left, right };
        juce::AudioBuffer<float> chunkBuf(mainPtrs, 2, n);
        juce::dsp::AudioBlock<float> mainBlock(chunkBuf);
        auto osMain = mainOversampler.processSamplesUp(stage, mainBlock);

        const float* osScL = nullptr;
        const float* osScR = nullptr;
        if (p.comp.extSc && extScL != nullptr && extScR != nullptr) {
            scTempBuffer.copyFrom(0, 0, extScL, n);
            scTempBuffer.copyFrom(1, 0, extScR, n);
            float* scPtrs[2] = { scTempBuffer.getWritePointer(0), scTempBuffer.getWritePointer(1) };
            juce::AudioBuffer<float> scChunk(scPtrs, 2, n);
            juce::dsp::AudioBlock<float> scBlock(scChunk);
            auto osSc = scOversampler.processSamplesUp(stage, scBlock);
            osScL = osSc.getChannelPointer(0);
            osScR = osSc.getChannelPointer(1);
        }

        const int osSamples = static_cast<int>(osMain.getNumSamples());
        auto* osL = osMain.getChannelPointer(0);
        auto* osR = osMain.getChannelPointer(1);

        const float maxGr = cores[stage].processBlock(osL, osR, osSamples, p.comp, osScL, osScR);
        Clipper::processBlock(osL, osR, osSamples, p.clipperOn);

        mainOversampler.processSamplesDown(stage, mainBlock);
        return maxGr;
    }

    double baseSampleRate = 44100.0;
    int maxBlock = 512;
    Oversampler mainOversampler;
    Oversampler scOversampler;
    CompressorCore cores[Oversampler::kNumFactors];
    ParallelMix parallelMix;
    Meter inputMeter;
    Meter outputMeter;
    GainReductionMeter grMeter;
    TripleBuffer<EnvelopeSnapshot> envelopeBuffer;
    EnvelopeEngine envelopeEngine;

    juce::AudioBuffer<float> dryBuffer;
    juce::AudioBuffer<float> delayedDryBuffer;
    juce::AudioBuffer<float> crossfadeBuffer;
    juce::AudioBuffer<float> scTempBuffer;

    float alphaBypass = 0.01f;
    float bypassGain = 1.0f;
    int activeStage = -1;
    int prevStage = -1;
    int switchFadeSamples = 0;
    int switchFadeTotal = 441;
};

} // namespace dsp
