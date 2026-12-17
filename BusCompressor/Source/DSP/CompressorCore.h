#pragma once
#include <algorithm>
#include "Detector.h"
#include "GainComputer.h"
#include "Ballistics.h"
#include "SidechainHpf.h"
#include "EnvelopeLane.h"
#include "QuietControl.h"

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

    // Shape mode: a drawn curve (triggered when the input crosses the threshold) sets the volume change.
    bool  shapeMode   = false;
    float envTimeMs   = 200.0f; // length of the drawn curve
    float depthDb     = 12.0f;  // how many dB the bottom of the curve means
    // Quiet-sounds control: raises/lowers everything below floorDb by quietDb (works in both modes).
    float floorDb     = -50.0f;
    float quietDb     = 0.0f;
};

class CompressorCore {
public:
    void prepare(double oversampledRate) noexcept {
        for (int ch = 0; ch < 2; ++ch) {
            peakFollower[ch].prepare(oversampledRate, 20.0f);
            ballistics[ch].prepare(oversampledRate);
            scHpf[ch].prepare(oversampledRate);
            mainFollower[ch].prepare(oversampledRate, 20.0f);
            quiet[ch].prepare(oversampledRate);
            appliedGrDbPrev[ch] = 0.0f;
        }
        quietCommon.prepare(oversampledRate);
        shape.prepare(oversampledRate);
        wasShape = false;
    }

    void reset() noexcept {
        for (int ch = 0; ch < 2; ++ch) {
            peakFollower[ch].reset();
            ballistics[ch].reset();
            scHpf[ch].reset();
            mainFollower[ch].reset();
            quiet[ch].reset();
            appliedGrDbPrev[ch] = 0.0f;
        }
        quietCommon.reset();
        shape.reset();
        wasShape = false;
    }

    float processBlock(float* left, float* right, int numSamples, const CompressorParams& p,
                      const float* extScL = nullptr, const float* extScR = nullptr,
                      const EnvelopeLaneData* lane = nullptr, float holdY = 1.0f) noexcept {
        const bool useExtSc = p.extSc && (extScL != nullptr) && (extScR != nullptr);
        const bool isFeedback = !useExtSc;
        const bool useShape = p.shapeMode && lane != nullptr;
        if (useShape && !wasShape) shape.reset();
        wasShape = useShape;
        const float slope = isFeedback ? (p.ratio - 1.0f) : (1.0f - 1.0f / std::max(1.0f, p.ratio));

        for (int ch = 0; ch < 2; ++ch) {
            ballistics[ch].updateCoefficients(p.attackMs, p.releaseSec, slope);
            scHpf[ch].updateCutoff(p.scHpfHz);
        }

        // Auto makeup is based on the ratio, so it is off in Shape mode.
        const float totalMakeupDb = (p.autoMakeup && !useShape)
            ? GainComputer::computeAutoMakeupDb(p.thresholdDb, p.ratio)
            : p.makeupDb;
        const float makeupLin = Detector::dbToGain(totalMakeupDb);

        float maxAppliedGr = 0.0f;
        for (int i = 0; i < numSamples; ++i) {
            const float inSamples[2] = { left[i], right[i] };
            const float scRaw[2]     = { useExtSc ? extScL[i] : left[i],
                                         useExtSc ? extScR[i] : right[i] };
            float gr[2] = { 0.0f, 0.0f };
            float inDb[2] = { Detector::kFloorDb, Detector::kFloorDb };

            for (int ch = 0; ch < 2; ++ch) {
                const float scFiltered  = scHpf[ch].processSample(scRaw[ch]);
                const float inputPeakDb = peakFollower[ch].processSample(detector.processSample(scFiltered));
                inDb[ch] = inputPeakDb;
                if (!useShape) {
                    const float levelDb = isFeedback
                        ? std::max(Detector::kFloorDb, inputPeakDb - appliedGrDbPrev[ch])
                        : inputPeakDb;
                    const float targetGr = GainComputer::computeGainReductionDb(levelDb, p.thresholdDb, p.ratio, isFeedback);
                    gr[ch] = ballistics[ch].processSample(targetGr, p.autoRelease);
                }
            }

            float linkedGr0, linkedGr1;
            if (useShape) {
                // The trigger listens to the INPUT level only (never the output), so the volume
                // change can not retrigger itself. The engine applies the stereo link itself.
                float gDbL = 0.0f, gDbR = 0.0f;
                shape.processSample(*lane, holdY, inDb[0], inDb[1], p.thresholdDb, p.envTimeMs,
                                    p.depthDb, p.stereoLink, gDbL, gDbR);
                linkedGr0 = std::clamp(-gDbL, 0.0f, p.rangeDb);
                linkedGr1 = std::clamp(-gDbR, 0.0f, p.rangeDb);
            } else {
                const float maxGr = std::max(gr[0], gr[1]);
                linkedGr0 = std::min(p.rangeDb, gr[0] + p.stereoLink * (maxGr - gr[0]));
                linkedGr1 = std::min(p.rangeDb, gr[1] + p.stereoLink * (maxGr - gr[1]));
            }

            // Quiet-sounds control: level of the main signal itself, outside the feedback loop.
            const float mainDb0 = mainFollower[0].processSample(detector.processSample(inSamples[0]));
            const float mainDb1 = mainFollower[1].processSample(detector.processSample(inSamples[1]));
            const float qOwn0 = quiet[0].processSample(mainDb0, p.floorDb, p.quietDb);
            const float qOwn1 = quiet[1].processSample(mainDb1, p.floorDb, p.quietDb);
            const float qCom  = quietCommon.processSample(std::max(mainDb0, mainDb1), p.floorDb, p.quietDb);
            const float q0 = qOwn0 + p.stereoLink * (qCom - qOwn0);
            const float q1 = qOwn1 + p.stereoLink * (qCom - qOwn1);

            maxAppliedGr = std::max({ maxAppliedGr, linkedGr0, linkedGr1 });
            appliedGrDbPrev[0] = linkedGr0;
            appliedGrDbPrev[1] = linkedGr1;

            left[i]  = inSamples[0] * Detector::dbToGain(-linkedGr0 + q0) * makeupLin;
            right[i] = inSamples[1] * Detector::dbToGain(-linkedGr1 + q1) * makeupLin;
        }
        return maxAppliedGr;
    }

    const ShapeEnvelopeEngine& getShapeEngine() const noexcept { return shape; }

private:
    Detector detector;
    PeakFollowerDb peakFollower[2];
    Ballistics ballistics[2];
    SidechainHpf scHpf[2];
    PeakFollowerDb mainFollower[2];
    QuietControl quiet[2];
    QuietControl quietCommon;
    ShapeEnvelopeEngine shape;
    bool wasShape = false;
    float appliedGrDbPrev[2] = { 0.0f, 0.0f };
};

} // namespace dsp
