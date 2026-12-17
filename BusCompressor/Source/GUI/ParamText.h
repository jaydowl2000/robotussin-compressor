#pragma once
#include <algorithm>
#include <cstdio>
#include <string>

namespace gui {

class ParamText {
public:
    static std::string ratio(int idx) {
        const char* labels[] = { "2:1", "4:1", "10:1" };
        return labels[std::clamp(idx, 0, 2)];
    }

    static std::string attack(int idx) {
        const char* labels[] = { "0.1 ms", "0.3 ms", "1 ms", "3 ms", "10 ms", "30 ms" };
        return labels[std::clamp(idx, 0, 5)];
    }

    static std::string release(int idx, bool isAuto = false) {
        if (isAuto) return "Auto";
        const char* labels[] = { "0.1 s", "0.3 s", "0.6 s", "1.2 s" };
        return labels[std::clamp(idx, 0, 3)];
    }

    static std::string db(float val, bool isAuto = false) {
        if (isAuto) return "Auto";
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%.1f dB", val);
        return std::string(buf);
    }

    static std::string percent(float val) {
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%.0f %%", val);
        return std::string(buf);
    }

    static std::string scHpf(float hz) {
        if (hz <= 20.5f) return "Off";
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%.0f Hz", hz);
        return std::string(buf);
    }
};

} // namespace gui
