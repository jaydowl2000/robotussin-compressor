#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace gui {

class MeterScale {
public:
    enum class Mode { LevelDb, GainReductionDb };

    struct Tick {
        float db = 0.0f;
        float norm01 = 0.0f; // 0 = bottom, 1 = top
        std::string label;
    };

    explicit MeterScale(Mode m = Mode::LevelDb) noexcept : mode(m) {}

    float minDb() const noexcept { return (mode == Mode::LevelDb) ? -60.0f : -24.0f; }
    float maxDb() const noexcept { return (mode == Mode::LevelDb) ?   6.0f :   0.0f; }

    // Normalised 0..1 (0 = minDb/bottom, 1 = maxDb/top)
    float dbToNorm(float db) const noexcept {
        const float lo = minDb();
        const float hi = maxDb();
        return std::clamp((db - lo) / (hi - lo), 0.0f, 1.0f);
    }

    float normToDb(float norm01) const noexcept {
        const float lo = minDb();
        const float hi = maxDb();
        return lo + std::clamp(norm01, 0.0f, 1.0f) * (hi - lo);
    }

    std::vector<Tick> getTicks() const {
        std::vector<Tick> ticks;
        if (mode == Mode::LevelDb) {
            for (float d : { 6.0f, 0.0f, -6.0f, -12.0f, -24.0f, -36.0f, -48.0f, -60.0f }) {
                ticks.push_back({ d, dbToNorm(d), std::to_string(static_cast<int>(d)) });
            }
        } else {
            for (float d : { 0.0f, -3.0f, -6.0f, -12.0f, -18.0f, -24.0f }) {
                ticks.push_back({ d, dbToNorm(d), std::to_string(static_cast<int>(d)) });
            }
        }
        return ticks;
    }

private:
    Mode mode;
};

} // namespace gui
