#pragma once
#include <algorithm>
#include <cmath>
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

    static int findNearestCurveSegment(const dsp::EnvelopeLaneData& lane, PointF cursor,
                                       const RectF& r, float maxDistPx) noexcept {
        constexpr int kSamples = 16;
        int bestSeg = -1;
        float bestDist = maxDistPx;

        for (int i = 0; i + 1 < lane.numPoints; ++i) {
            const auto& p0 = lane.points[i];
            const auto& p1 = lane.points[i + 1];
            PointF prev = EnvelopeGeometry::toPixel(p0.fracPos, p0.value01, r);

            for (int s = 1; s <= kSamples; ++s) {
                const float tRaw = static_cast<float>(s) / static_cast<float>(kSamples);
                const float t = (p0.curve == dsp::CurveShape::Exponential) ? (tRaw * tRaw) : tRaw;
                const float f = p0.fracPos + tRaw * (p1.fracPos - p0.fracPos);
                const float v = p0.value01 + t * (p1.value01 - p0.value01);
                const PointF curr = EnvelopeGeometry::toPixel(f, v, r);

                const float d = distToSegment(cursor, prev, curr);
                if (d <= bestDist) {
                    bestDist = d;
                    bestSeg = i;
                }
                prev = curr;
            }
        }
        return bestSeg;
    }

    static int mouseDown(dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) noexcept {
        const auto pts = toPixels(lane, r);
        const int hit = EnvelopeGeometry::hitTestPoint(cursor, pts, kHitRadiusPx);
        if (hit >= 0)
            return hit;

        const int seg = findNearestCurveSegment(lane, cursor, r, kHitRadiusPx);
        if (seg >= 0 && lane.numPoints < dsp::EnvelopeLaneData::kMaxPoints) {
            float frac = 0.0f, val = 0.5f;
            EnvelopeGeometry::fromPixel(cursor, r, frac, val);
            const float lo = lane.points[seg].fracPos + kMinGapFrac;
            const float hi = lane.points[seg + 1].fracPos - kMinGapFrac;
            if (lo <= hi) {
                frac = std::clamp(frac, lo, hi);
                for (int i = lane.numPoints; i > seg + 1; --i)
                    lane.points[i] = lane.points[i - 1];
                lane.points[seg + 1] = { frac, val, dsp::CurveShape::Linear };
                ++lane.numPoints;
                return seg + 1;
            }
        }
        return -1;
    }

    static void dragPoint(dsp::EnvelopeLaneData& lane, int pointIdx, PointF cursor, const RectF& r,
                          int loopBars, int tsNum, int tsDen, GridSnap snap,
                          bool altNoSnap, bool shiftLockX) noexcept {
        if (pointIdx < 0 || pointIdx >= lane.numPoints)
            return;

        float frac = 0.0f, val = 0.5f;
        EnvelopeGeometry::fromPixel(cursor, r, frac, val);

        // Pin endpoints horizontally: first at 0.0, last at 1.0
        if (pointIdx == 0) {
            frac = 0.0f;
        } else if (pointIdx == lane.numPoints - 1) {
            frac = 1.0f;
        } else if (shiftLockX) {
            frac = lane.points[pointIdx].fracPos;
        } else {
            if (!altNoSnap && snap != GridSnap::Off)
                frac = EnvelopeGeometry::snapFrac(frac, loopBars, tsNum, tsDen, snap);

            const float lo = lane.points[pointIdx - 1].fracPos + kMinGapFrac;
            const float hi = lane.points[pointIdx + 1].fracPos - kMinGapFrac;
            frac = std::clamp(frac, lo, hi);
        }

        lane.points[pointIdx].fracPos = frac;
        lane.points[pointIdx].value01 = std::clamp(val, 0.0f, 1.0f);
    }

    static bool doubleClickRemove(dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) noexcept {
        if (lane.numPoints <= 2)
            return false;
        const auto pts = toPixels(lane, r);
        const int hit = EnvelopeGeometry::hitTestPoint(cursor, pts, kHitRadiusPx);
        // Refuse to remove pinned endpoints
        if (hit <= 0 || hit >= lane.numPoints - 1)
            return false;
        for (int i = hit; i < lane.numPoints - 1; ++i)
            lane.points[i] = lane.points[i + 1];
        --lane.numPoints;
        return true;
    }

    static bool rightClickToggleCurve(dsp::EnvelopeLaneData& lane, PointF cursor, const RectF& r) noexcept {
        const int seg = findNearestCurveSegment(lane, cursor, r, kHitRadiusPx);
        if (seg < 0)
            return false;
        lane.points[seg].curve = (lane.points[seg].curve == dsp::CurveShape::Linear)
            ? dsp::CurveShape::Exponential
            : dsp::CurveShape::Linear;
        return true;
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
