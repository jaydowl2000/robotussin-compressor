#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace gui {

struct RectF {
    float x = 0.0f, y = 0.0f, w = 100.0f, h = 100.0f;
};

struct PointF {
    float x = 0.0f, y = 0.0f;
};

struct AxisTick {
    float norm01 = 0.0f;
    std::string label;
};

class EnvelopeGeometry {
public:
    static PointF toPixel(float fracPos, float value01, const RectF& r) noexcept {
        const float px = r.x + std::clamp(fracPos, 0.0f, 1.0f) * r.w;
        const float py = r.y + (1.0f - std::clamp(value01, 0.0f, 1.0f)) * r.h;
        return { px, py };
    }

    static void fromPixel(PointF p, const RectF& r, float& outFracPos, float& outValue01) noexcept {
        outFracPos = (r.w > 0.0f) ? std::clamp((p.x - r.x) / r.w, 0.0f, 1.0f) : 0.0f;
        outValue01 = (r.h > 0.0f) ? std::clamp(1.0f - (p.y - r.y) / r.h, 0.0f, 1.0f) : 1.0f;
    }

    static int hitTestPoint(PointF cursor, const std::vector<PointF>& pts, float radiusPx) noexcept {
        const float r2 = radiusPx * radiusPx;
        int bestIdx = -1;
        float bestD2 = r2;
        for (int i = 0; i < static_cast<int>(pts.size()); ++i) {
            const float dx = cursor.x - pts[i].x;
            const float dy = cursor.y - pts[i].y;
            const float d2 = dx * dx + dy * dy;
            if (d2 <= bestD2) {
                bestD2 = d2;
                bestIdx = i;
            }
        }
        return bestIdx;
    }

    // Ticks are placed at "nice" multiples; the axis END is always labelled with its true value.
    // A multiple closer to the end than 35% of a step is skipped so labels never crowd.
    static std::vector<AxisTick> makeTimeTicks(float envTimeMs) {
        const float total = std::max(10.0f, envTimeMs);
        const float step = niceStep(total / 4.0f);
        std::vector<AxisTick> ticks;
        for (int i = 0; i == 0 || static_cast<float>(i) * step < total - 0.35f * step; ++i) {
            const float t = static_cast<float>(i) * step;
            char buf[24];
            std::snprintf(buf, sizeof(buf), "%.0f ms", t);
            ticks.push_back({ t / total, std::string(buf) });
        }
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%.0f ms", total);
        ticks.push_back({ 1.0f, std::string(buf) });
        return ticks;
    }

    // norm01: 1 = 0 dB (top), 0 = -depth (bottom)
    static std::vector<AxisTick> makeDbTicks(float depthDb) {
        const float d = std::max(0.1f, depthDb);
        const float step = niceStep(std::max(1.0f, d) / 4.0f);
        std::vector<AxisTick> ticks;
        for (int i = 0; i == 0 || static_cast<float>(i) * step < d - 0.35f * step; ++i) { // the 0 dB tick is always present
            const float v = static_cast<float>(i) * step;
            ticks.push_back({ std::clamp(1.0f - v / d, 0.0f, 1.0f), dbLabel(v) });
        }
        ticks.push_back({ 0.0f, dbLabel(d) });
        return ticks;
    }

private:
    static float niceStep(float rawStep) noexcept {
        const float mag = std::pow(10.0f, std::floor(std::log10(std::max(rawStep, 1e-3f))));
        const float norm = rawStep / mag;
        if (norm > 5.0f) return 10.0f * mag;
        if (norm > 2.0f) return 5.0f * mag;
        if (norm > 1.0f) return 2.0f * mag;
        return mag;
    }

    static std::string dbLabel(float v) {
        char buf[24];
        if (v < 0.05f)                                   std::snprintf(buf, sizeof(buf), "0 dB");
        else if (std::fabs(v - std::round(v)) < 0.05f)   std::snprintf(buf, sizeof(buf), "-%.0f dB", v);
        else                                             std::snprintf(buf, sizeof(buf), "-%.1f dB", v);
        return std::string(buf);
    }
};

} // namespace gui
