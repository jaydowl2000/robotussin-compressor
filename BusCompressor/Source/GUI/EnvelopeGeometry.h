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

enum class GridSnap { Off = 0, Bar = 1, Quarter = 2, Eighth = 3, Sixteenth = 4 };

class EnvelopeGeometry {
public:
    static PointF toPixel(float fracPos, float value01, const RectF& r) noexcept {
        const float px = r.x + std::clamp(fracPos, 0.0f, 1.0f) * r.w;
        const float py = r.y + (1.0f - std::clamp(value01, 0.0f, 1.0f)) * r.h;
        return { px, py };
    }

    static void fromPixel(PointF p, const RectF& r, float& outFracPos, float& outValue01) noexcept {
        outFracPos = (r.w > 0.0f) ? std::clamp((p.x - r.x) / r.w, 0.0f, 1.0f) : 0.0f;
        outValue01 = (r.h > 0.0f) ? std::clamp(1.0f - (p.y - r.y) / r.h, 0.0f, 1.0f) : 0.5f;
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

    static int findNearestSegment(PointF cursor, const std::vector<PointF>& pts, float maxDistPx) noexcept {
        int bestSeg = -1;
        float bestDist = maxDistPx;
        for (int i = 0; i + 1 < static_cast<int>(pts.size()); ++i) {
            const float d = distToSegment(cursor, pts[i], pts[i + 1]);
            if (d <= bestDist) {
                bestDist = d;
                bestSeg = i;
            }
        }
        return bestSeg;
    }

    static float snapFrac(float fracPos, int loopBars, int timeSigNum, int timeSigDen, GridSnap snap) noexcept {
        if (snap == GridSnap::Off || loopBars <= 0)
            return std::clamp(fracPos, 0.0f, 1.0f);

        const float beatsPerBar = (timeSigNum > 0 && timeSigDen > 0)
            ? static_cast<float>(timeSigNum) * (4.0f / static_cast<float>(timeSigDen))
            : 4.0f;
        const float loopBeats = static_cast<float>(loopBars) * beatsPerBar;

        float totalSteps = static_cast<float>(loopBars);
        if (snap == GridSnap::Quarter)        totalSteps = loopBeats * 1.0f;
        else if (snap == GridSnap::Eighth)    totalSteps = loopBeats * 2.0f;
        else if (snap == GridSnap::Sixteenth) totalSteps = loopBeats * 4.0f;

        const float snapped = std::round(std::clamp(fracPos, 0.0f, 1.0f) * totalSteps) / totalSteps;
        return std::clamp(snapped, 0.0f, 1.0f);
    }

    static std::string formatBarBeat(float fracPos, int loopBars, int timeSigNum, int timeSigDen) {
        if (fracPos >= 1.0f - 1e-4f)
            return "end";

        const float beatsPerBar = (timeSigNum > 0 && timeSigDen > 0)
            ? static_cast<float>(timeSigNum) * (4.0f / static_cast<float>(timeSigDen))
            : 4.0f;
        const float rawBeats = std::clamp(fracPos, 0.0f, 1.0f) * static_cast<float>(loopBars) * beatsPerBar;
        const float roundedBeats = std::round(rawBeats * 10.0f) / 10.0f;

        int bar = static_cast<int>(std::floor(roundedBeats / beatsPerBar)) + 1;
        float beatInBar = std::fmod(roundedBeats, beatsPerBar) + 1.0f;
        if (beatInBar >= beatsPerBar + 1.0f - 0.05f) {
            ++bar;
            beatInBar = 1.0f;
        }
        if (bar > loopBars)
            return "end";

        char buf[32];
        const float fracPart = std::abs(beatInBar - std::round(beatInBar));
        if (fracPart < 0.05f)
            std::snprintf(buf, sizeof(buf), "%d|%d", bar, static_cast<int>(std::round(beatInBar)));
        else
            std::snprintf(buf, sizeof(buf), "%d|%.1f", bar, beatInBar);
        return std::string(buf);
    }

private:
    static float distToSegment(PointF p, PointF a, PointF b) noexcept {
        const float vx = b.x - a.x, vy = b.y - a.y;
        const float wx = p.x - a.x, wy = p.y - a.y;
        const float len2 = vx * vx + vy * vy;
        const float t = (len2 > 1e-6f) ? std::clamp((wx * vx + wy * vy) / len2, 0.0f, 1.0f) : 0.0f;
        const float dx = p.x - (a.x + t * vx);
        const float dy = p.y - (a.y + t * vy);
        return std::sqrt(dx * dx + dy * dy);
    }
};

} // namespace gui
