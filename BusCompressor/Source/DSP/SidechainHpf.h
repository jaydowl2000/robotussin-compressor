#pragma once
#include <algorithm>
#include <cmath>

namespace dsp {

class SidechainHpf {
public:
    void prepare(double oversampledRate) noexcept {
        sampleRate = oversampledRate;
        lastCutoffHz = -1.0f;
        reset();
    }

    void reset() noexcept {
        z1 = 0.0f;
        z2 = 0.0f;
    }

    void updateCutoff(float cutoffHz) noexcept {
        if (cutoffHz == lastCutoffHz)
            return;
        lastCutoffHz = cutoffHz;

        if (cutoffHz <= 20.0f) {
            bypassed = true;
            return;
        }
        bypassed = false;

        const double fc = std::clamp(static_cast<double>(cutoffHz), 20.0, 250.0);
        const double w0 = 2.0 * 3.14159265358979323846 * fc / sampleRate;
        const double cosw0 = std::cos(w0);
        const double alpha = std::sin(w0) / std::sqrt(2.0); // Butterworth Q = 1/sqrt(2)
        const double a0Inv = 1.0 / (1.0 + alpha);

        b0 = static_cast<float>(((1.0 + cosw0) * 0.5) * a0Inv);
        b1 = static_cast<float>(-(1.0 + cosw0) * a0Inv);
        b2 = b0;
        a1 = static_cast<float>((-2.0 * cosw0) * a0Inv);
        a2 = static_cast<float>((1.0 - alpha) * a0Inv);
    }

    inline float processSample(float x) noexcept {
        if (bypassed)
            return x;
        const float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }

private:
    double sampleRate = 44100.0;
    float lastCutoffHz = -1.0f;
    bool bypassed = true;
    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f;
    float z1 = 0.0f, z2 = 0.0f;
};

} // namespace dsp
