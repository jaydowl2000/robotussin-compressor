#pragma once
#include <algorithm>
#include "Detector.h"
#include "GainComputer.h"
#include "Ballistics.h"
#include "SidechainHpf.h"

namespace dsp {

struct CompressorParams {
    float thresholdDb = -12.0f;
    float ratio       = 4.0f;
    float attackMs    = 10.0f;
    float releaseSec  = 0.3f;
    bool  autoRelease = false;
    float makeupDb    = 0.0f;
    bool  autoMakeup  = false;
    float rangeDb     = 40.0f;
    float stereoLink  = 1.0f;   // 0.0 .. 1.0
    float scHpfHz     = 20.0f;  // <= 20.0f = true bypass
    bool  extSc       = false;  // true = feed-forward on external SC
};

class CompressorCore {
public:
    void prepare(double oversampledRate) noexcept {
        for (int ch = 0; ch < 2; ++ch) {
            peakFollower[ch].prepare(oversampledRate, 20.0f);
            ballistics[ch].prepare(oversampledRate);
            scHpf[ch].prepare(oversampledRate);
            appliedGrDbPrev[ch] = 0.0f;
        }
    }

    void reset() noexcept {
        for (int ch = 0; ch < 2; ++ch) {
            peakFollower[ch].reset();
            ballistics[ch].reset();
            scHpf[ch].reset();
            appliedGrDbPrev[ch] = 0.0f;
        }
    }

    float processBlock(float* left, float* right, int numSamples, const CompressorParams& p,
                      const float* extScL = nullptr, const float* extScR = nullptr) noexcept {
        const bool useExtSc = p.extSc && (extScL != nullptr) && (extScR != nullptr);
        const bool isFeedback = !useExtSc;
        const float slope = isFeedback ? (p.ratio - 1.0f) : (1.0f - 1.0f / std::max(1.0f, p.ratio));

        for (int ch = 0; ch < 2; ++ch) {
            ballistics[ch].updateCoefficients(p.attackMs, p.releaseSec, slope);
            scHpf[ch].updateCutoff(p.scHpfHz);
        }

        const float totalMakeupDb = p.autoMakeup
            ? GainComputer::computeAutoMakeupDb(p.thresholdDb, p.ratio)
            : p.makeupDb;
        const float makeupLin = Detector::dbToGain(totalMakeupDb);

        float maxAppliedGr = 0.0f;
        for (int i = 0; i < numSamples; ++i) {
            const float inSamples[2] = { left[i], right[i] };
            const float scRaw[2]     = { useExtSc ? extScL[i] : left[i],
                                         useExtSc ? extScR[i] : right[i] };
            float gr[2] = { 0.0f, 0.0f };

            for (int ch = 0; ch < 2; ++ch) {
                const float scFiltered  = scHpf[ch].processSample(scRaw[ch]);
                const float inputPeakDb = peakFollower[ch].processSample(detector.processSample(scFiltered));
                const float levelDb     = isFeedback
                    ? std::max(Detector::kFloorDb, inputPeakDb - appliedGrDbPrev[ch])
                    : inputPeakDb;
                const float targetGr    = GainComputer::computeGainReductionDb(levelDb, p.thresholdDb, p.ratio, isFeedback);
                gr[ch] = ballistics[ch].processSample(targetGr, p.autoRelease);
            }

            const float maxGr = std::max(gr[0], gr[1]);
            const float linkedGr0 = std::min(p.rangeDb, gr[0] + p.stereoLink * (maxGr - gr[0]));
            const float linkedGr1 = std::min(p.rangeDb, gr[1] + p.stereoLink * (maxGr - gr[1]));

            maxAppliedGr = std::max({ maxAppliedGr, linkedGr0, linkedGr1 });
            appliedGrDbPrev[0] = linkedGr0;
            appliedGrDbPrev[1] = linkedGr1;

            left[i]  = inSamples[0] * Detector::dbToGain(-linkedGr0) * makeupLin;
            right[i] = inSamples[1] * Detector::dbToGain(-linkedGr1) * makeupLin;
        }
        return maxAppliedGr;
    }

private:
    Detector detector;
    PeakFollowerDb peakFollower[2];
    Ballistics ballistics[2];
    SidechainHpf scHpf[2];
    float appliedGrDbPrev[2] = { 0.0f, 0.0f };
};

} // namespace dsp
