#pragma once
#include <algorithm>
#include <cmath>

namespace dsp {

class Clipper {
public:
    static inline float processSample(float x, bool enabled) noexcept {
        if (!enabled)
            return x;
        // Hard peak clip at 0 dBFS (1.0f); oversampling suppresses aliasing.
        return std::clamp(x, -1.0f, 1.0f);
    }

    static void processBlock(float* left, float* right, int numSamples, bool enabled) noexcept {
        if (!enabled)
            return;
        for (int i = 0; i < numSamples; ++i) {
            left[i]  = std::clamp(left[i],  -1.0f, 1.0f);
            right[i] = std::clamp(right[i], -1.0f, 1.0f);
        }
    }
};

} // namespace dsp
