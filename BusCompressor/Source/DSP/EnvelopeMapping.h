#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace dsp {

class EnvelopeMapping {
public:
    static float toReal(int laneIdx, float value01) noexcept {
        const float v = std::clamp(value01, 0.0f, 1.0f);
        switch (laneIdx) {
            case 0: return 0.1f * std::pow(300.0f, v);  // Attack: 0.1 .. 30 ms
            case 1: return -40.0f + 40.0f * v;          // Threshold: -40 .. 0 dB
            case 2: return 2.0f * std::pow(5.0f, v);    // Ratio: 2 .. 10
            case 3: return 0.1f * std::pow(12.0f, v);   // Release: 0.1 .. 1.2 s
            case 4: return 40.0f * v;                   // Makeup: 0 .. 40 dB
            default: return v;
        }
    }

    static std::string formatReal(int laneIdx, float realVal) {
        char buf[32];
        switch (laneIdx) {
            case 0: std::snprintf(buf, sizeof(buf), "%.2f ms", realVal); break;
            case 1: std::snprintf(buf, sizeof(buf), "%.1f dB", realVal); break;
            case 2: std::snprintf(buf, sizeof(buf), "%.2f:1",  realVal); break;
            case 3: std::snprintf(buf, sizeof(buf), "%.2f s",  realVal); break;
            case 4: std::snprintf(buf, sizeof(buf), "%.1f dB", realVal); break;
            default: std::snprintf(buf, sizeof(buf), "%.2f",   realVal); break;
        }
        return std::string(buf);
    }
};

} // namespace dsp
