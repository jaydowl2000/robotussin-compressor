#pragma once
#include <algorithm>
#include <cmath>
namespace dsp {
struct KneeConstants { static constexpr float kWidth2to1=12.0f, kWidth4to1=6.0f, kWidth10to1=2.0f; };
class GainComputer {
public:
    static inline float getKneeWidthDb(float ratio) noexcept {
        const float r = std::clamp(ratio, 2.0f, 10.0f);
        if (r <= 4.0f) { const float t = (std::log2(r) - 1.0f);
            return KneeConstants::kWidth2to1 + t * (KneeConstants::kWidth4to1 - KneeConstants::kWidth2to1); }
        const float t = (std::log2(r) - 2.0f) / (std::log2(10.0f) - 2.0f);
        return KneeConstants::kWidth4to1 + t * (KneeConstants::kWidth10to1 - KneeConstants::kWidth4to1);
    }
    static inline float computeGainReductionDb(float inputDb, float thresholdDb, float ratio, bool isFeedback) noexcept {
        const float R = std::max(1.0f, ratio);
        const float slope = isFeedback ? (R - 1.0f) : (1.0f - 1.0f / R);
        const float W = getKneeWidthDb(R); const float halfW = 0.5f * W; const float diff = inputDb - thresholdDb;
        if (2.0f * diff < -W) return 0.0f;
        if (std::abs(2.0f * diff) <= W) { const float x = diff + halfW; return slope * (x * x) / (2.0f * W); }
        return slope * diff;
    }
    static inline float computeAutoMakeupDb(float thresholdDb, float ratio) noexcept {
        const float R = std::max(1.0f, ratio);
        return std::max(0.0f, -0.5f * thresholdDb * (1.0f - 1.0f / R));
    }
};
}
