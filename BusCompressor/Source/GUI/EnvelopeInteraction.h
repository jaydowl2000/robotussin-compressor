#pragma once
#include <algorithm>
#include <vector>
#include "../DSP/EnvelopeLane.h"
#include "EnvelopeGeometry.h"

namespace gui {

class EnvelopeInteraction {
public:
    static constexpr float kMinGapFrac = 0.002f;
    static constexpr float kHitRadiusPx = 6.0f;

    static std::vector<PointF> toPixels(const dsp::EnvelopeLaneData& lane, const RectF& r) {
        std::vector<PointF> pts;
        pts.reserve(static_cast<size_t>(lane.numPoints));
        for (int i = 0; i < lane.numPoints; ++i)
            pts.push_back(EnvelopeGeometry::toPixel(lane.points[i].fracPos, lane.points[i].value01, r));
        return pts;
    }

    static int mouseDownSelect(const dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) {
        return EnvelopeGeometry::hitTestPoint(cursor, toPixels(lane, r), kHitRadiusPx);
    }

    static void dragPoint(dsp::EnvelopeLaneData& lane, int pointIdx, PointF cursor, const RectF& r) noexcept {
        if (pointIdx < 0 || pointIdx >= lane.numPoints)
            return;

        float frac = 0.0f, val = 1.0f;
        EnvelopeGeometry::fromPixel(cursor, r, frac, val);

        if (pointIdx == 0) {
            frac = 0.0f;
        } else if (pointIdx == lane.numPoints - 1) {
            frac = 1.0f;
        } else {
            const float lo = lane.points[pointIdx - 1].fracPos + kMinGapFrac;
            const float hi = lane.points[pointIdx + 1].fracPos - kMinGapFrac;
            frac = std::clamp(frac, lo, hi);
        }

        lane.points[pointIdx].fracPos = frac;
        lane.points[pointIdx].value01 = std::clamp(val, 0.0f, 1.0f);
    }

    static int doubleClickAdd(dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) noexcept {
        if (lane.numPoints >= dsp::EnvelopeLaneData::kMaxPoints)
            return -1;
        float frac = 0.0f, val = 1.0f;
        EnvelopeGeometry::fromPixel(cursor, r, frac, val);
        frac = std::clamp(frac, kMinGapFrac, 1.0f - kMinGapFrac);

        int ins = lane.numPoints - 1;
        for (int i = 1; i < lane.numPoints; ++i) {
            if (frac < lane.points[i].fracPos) { ins = i; break; }
        }
        const float lo = lane.points[ins - 1].fracPos + kMinGapFrac;
        const float hi = lane.points[ins].fracPos - kMinGapFrac;
        if (lo > hi)
            return -1;
        frac = std::clamp(frac, lo, hi);

        for (int i = lane.numPoints; i > ins; --i)
            lane.points[i] = lane.points[i - 1];
        lane.points[ins] = { frac, std::clamp(val, 0.0f, 1.0f), dsp::CurveShape::Linear };
        ++lane.numPoints;
        return ins;
    }

    static bool removePointAt(dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) {
        if (lane.numPoints <= 2)
            return false;
        const int hit = EnvelopeGeometry::hitTestPoint(cursor, toPixels(lane, r), kHitRadiusPx);
        if (hit <= 0 || hit >= lane.numPoints - 1)
            return false;
        for (int i = hit; i < lane.numPoints - 1; ++i)
            lane.points[i] = lane.points[i + 1];
        --lane.numPoints;
        return true;
    }
};

} // namespace gui
