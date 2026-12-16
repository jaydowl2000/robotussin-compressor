#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace dsp {

class Detector {
public:
    static constexpr float kFloorDb = -120.0f;
    static constexpr float kFloorLin = 1e-6f; // 10^(-120/20)

    // Fast log2 approximation using IEEE-754 bit manipulation + 2nd-order polynomial.
    // Measured max error: ~0.030 dB across [1e-6, 10.0].
    static inline float fastLog2(float x) noexcept {
        uint32_t bits = 0;
        std::memcpy(&bits, &x, sizeof(bits));
        const float exp = static_cast<float>(static_cast<int32_t>(bits >> 23) - 127);
        bits = (bits & 0x007FFFFFu) | 0x3F800000u;
        float m = 0.0f;
        std::memcpy(&m, &bits, sizeof(m));
        const float log2m = -0.34484843f * m * m + 2.02466578f * m - 1.67487759f;
        return exp + log2m;
    }

    // Fast exp2 approximation using IEEE-754 bit manipulation + 2nd-order polynomial.
    // Max error: ~0.03 dB across [-120, +40] dB.
    static inline float fastExp2(float x) noexcept {
        const float clamped = std::clamp(x, -126.0f, 126.0f);
        const float fi = std::floor(clamped);
        const float f = clamped - fi;
        const int32_t i = static_cast<int32_t>(fi);
        const float p = 1.0f + f * (0.656384f + f * 0.343616f);
        uint32_t bits = static_cast<uint32_t>((i + 127) << 23);
        float pow2i = 0.0f;
        std::memcpy(&pow2i, &bits, sizeof(pow2i));
        return pow2i * p;
    }

    static inline float fastGainToDb(float linearAbs) noexcept {
        if (linearAbs <= kFloorLin)
            return kFloorDb;
        return std::max(kFloorDb, 6.02059991f * fastLog2(linearAbs));
    }

    static inline float dbToGain(float db) noexcept {
        return fastExp2(db * 0.1660964047f);
    }

    inline float processSample(float sample) const noexcept {
        return fastGainToDb(std::abs(sample));
    }
};

// dB-domain peak follower: instant attack, 20 ms release, precomputed at oversampled rate.
class PeakFollowerDb {
public:
    void prepare(double oversampledRate, float releaseMs = 20.0f) noexcept {
        const double relSec = std::max(0.0005, static_cast<double>(releaseMs) * 0.001);
        releaseCoeff = 1.0f - static_cast<float>(std::exp(-1.0 / (relSec * oversampledRate)));
        reset();
    }

    void reset() noexcept {
        peakDb = Detector::kFloorDb;
    }

    inline float processSample(float levelDb) noexcept {
        if (levelDb >= peakDb) {
            peakDb = levelDb;
        } else {
            peakDb += releaseCoeff * (levelDb - peakDb);
        }
        return peakDb;
    }

private:
    float releaseCoeff = 0.0f;
    float peakDb = Detector::kFloorDb;
};

} // namespace dsp
