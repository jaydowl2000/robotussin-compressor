#pragma once
#include <algorithm>
#include <cstdio>
#include <string>

namespace dsp {

class EnvelopeMapping {
public:
    static float toGainDb(float value01, float depthDb) noexcept {
        const float y = std::clamp(value01, 0.0f, 1.0f);
        return -std::clamp(depthDb, 0.0f, 40.0f) * (1.0f - y);
    }

    static std::string formatGainDb(float gainDb) {
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%.1f dB", gainDb);
        return std::string(buf);
    }
};

} // namespace dsp
