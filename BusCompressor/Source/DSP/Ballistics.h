#pragma once
#include <algorithm>
#include <cmath>

namespace dsp {

class Ballistics {
public:
    static constexpr float kAutoFastSec = 0.08f;
    static constexpr float kAutoSlowSec = 1.20f;
    static constexpr float kAutoAvgSec  = 0.40f;

    void prepare(double oversampledRate) noexcept {
        sampleRate = oversampledRate;
        lastAttackMs = -1.0f;
        lastReleaseSec = -1.0f;
        lastSlope = -1.0f;
        alphaRelFast = 1.0f - static_cast<float>(std::exp(-1.0 / (kAutoFastSec * sampleRate)));
        alphaRelSlow = 1.0f - static_cast<float>(std::exp(-1.0 / (kAutoSlowSec * sampleRate)));
        alphaAvg     = 1.0f - static_cast<float>(std::exp(-1.0 / (kAutoAvgSec  * sampleRate)));
        reset();
    }

    void reset() noexcept {
        stateDb = 0.0f;
        avgDb   = 0.0f;
    }

    // Stability derivation:
    // With a 1-sample-delayed feedback loop, GR[n+1] = GR[n] - a*GR[n] - a*slope*GR[n-1],
    // giving characteristic polynomial z^2 - (1 - a)z + a*slope = 0.
    // Jury/Schur stability requires a*slope < 1. Clamping alphaAtt <= 0.5 / max(slope, 1.0)
    // guarantees a*slope <= 0.5 across all ratios and sample rates with no oscillation.
    void updateCoefficients(float attackMs, float releaseSec, float slope) noexcept {
        if (attackMs == lastAttackMs && releaseSec == lastReleaseSec && slope == lastSlope)
            return;

        lastAttackMs = attackMs;
        lastReleaseSec = releaseSec;
        lastSlope = slope;

        const double attSec = std::max(0.0001, static_cast<double>(attackMs) * 0.001);
        const double relSec = std::max(0.001, static_cast<double>(releaseSec));

        float aAtt = 1.0f - static_cast<float>(std::exp(-1.0 / (attSec * sampleRate)));
        const float maxAlpha = 0.5f / std::max(slope, 1.0f);
        alphaAtt = std::min(aAtt, maxAlpha);

        alphaRel = 1.0f - static_cast<float>(std::exp(-1.0 / (relSec * sampleRate)));
    }

    inline float processSample(float targetGrDb, bool autoRelease) noexcept {
        float relCoeff = alphaRel;
        if (autoRelease) {
            avgDb += alphaAvg * (stateDb - avgDb);
            const float w = std::clamp(avgDb / 12.0f, 0.0f, 1.0f);
            relCoeff = alphaRelFast + w * (alphaRelSlow - alphaRelFast);
        } else {
            avgDb = stateDb;
        }

        const float coeff = (targetGrDb > stateDb) ? alphaAtt : relCoeff;
        stateDb += coeff * (targetGrDb - stateDb);
        return stateDb;
    }

private:
    double sampleRate = 44100.0;
    float stateDb = 0.0f;
    float avgDb = 0.0f;
    float alphaAtt = 0.0f;
    float alphaRel = 0.0f;
    float alphaRelFast = 0.0f;
    float alphaRelSlow = 0.0f;
    float alphaAvg = 0.0f;
    float lastAttackMs = -1.0f;
    float lastReleaseSec = -1.0f;
    float lastSlope = -1.0f;
};

} // namespace dsp
