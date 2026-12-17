#pragma once
#include <algorithm>
#include <cmath>

namespace dsp {

class QuietControl {
public:
    void prepare(double sampleRate) noexcept {
        const double sr = std::max(1.0, sampleRate);
        atkCoeff = static_cast<float>(std::exp(-1.0 / (0.005 * sr)));
        relCoeff = static_cast<float>(std::exp(-1.0 / (0.050 * sr)));
        reset();
    }

    void reset() noexcept { smoothedDb = 0.0f; }

    float processSample(float inDb, float floorDb, float quietDb) noexcept {
        if (quietDb == 0.0f && std::abs(smoothedDb) < 1e-5f) {
            smoothedDb = 0.0f;
            return 0.0f;
        }
        const float t = std::clamp((inDb - (floorDb - 3.0f)) / 6.0f, 0.0f, 1.0f);
        const float smoothstep = t * t * (3.0f - 2.0f * t);
        const float targetDb = std::clamp(quietDb, -24.0f, 24.0f) * (1.0f - smoothstep);

        const float coeff = (std::abs(targetDb) > std::abs(smoothedDb)) ? atkCoeff : relCoeff;
        smoothedDb = coeff * smoothedDb + (1.0f - coeff) * targetDb;
        return smoothedDb;
    }

private:
    float atkCoeff = 0.0f;
    float relCoeff = 0.0f;
    float smoothedDb = 0.0f;
};

} // namespace dsp
