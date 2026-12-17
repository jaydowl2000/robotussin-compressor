#include <cmath>
#include <iostream>
#include "../Source/GUI/EnvelopeGeometry.h"
#include "../Source/GUI/EnvelopeInteraction.h"
#include "../Source/GUI/LayoutMath.h"
#include "../Source/GUI/ParamText.h"

static int gFailures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::cerr << "[FAIL] " << msg << "\n"; ++gFailures; } \
    else         { std::cout << "[PASS] " << msg << "\n"; } \
} while (0)

int main() {
    // 1. Nice ms/dB ticks
    {
        auto tMs = gui::EnvelopeGeometry::makeTimeTicks(200.0f);
        CHECK(!tMs.empty() && tMs.front().label == "0 ms" && tMs.back().label == "200 ms", "Nice ms ticks");
        auto tDb = gui::EnvelopeGeometry::makeDbTicks(12.0f);
        CHECK(!tDb.empty() && tDb.front().label == "0 dB" && tDb.back().label == "-12 dB", "Nice dB ticks");
    }

    // 1b. Tick properties over the whole parameter ranges: ends labelled, increasing, no crowding
    {
        bool ok = true;
        for (float t = 10.0f; t <= 2000.0f; t += 7.3f) {
            auto k = gui::EnvelopeGeometry::makeTimeTicks(t);
            if (k.size() < 2 || k.front().norm01 != 0.0f || k.back().norm01 != 1.0f) ok = false;
            for (size_t i = 1; i < k.size(); ++i) if (k[i].norm01 - k[i-1].norm01 < 0.08f) ok = false;
        }
        CHECK(ok, "Time ticks: start 0, end labelled, increasing, no crowding (10..2000 ms)");
        bool ok2 = true;
        for (float d = 0.0f; d <= 40.0f; d += 0.37f) {
            auto k = gui::EnvelopeGeometry::makeDbTicks(d);
            if (k.size() < 2 || k.front().norm01 != 1.0f || k.back().norm01 != 0.0f) ok2 = false;
            for (size_t i = 1; i < k.size(); ++i) if (k[i-1].norm01 - k[i].norm01 < 0.08f) ok2 = false;
        }
        CHECK(ok2, "dB ticks: 0 dB at top, depth labelled at bottom, decreasing, no crowding (0..40 dB)");
        CHECK(gui::EnvelopeGeometry::makeDbTicks(0.0f).size() == 2, "dB ticks with depth 0 do not invent a -1 dB tick");
    }

    // 2. EnvelopeInteraction: add, drag, remove, pinned endpoints, 0.002 gap
    {
        dsp::EnvelopeLaneData lane;
        gui::RectF r { 0.0f, 0.0f, 400.0f, 200.0f };
        int idx = gui::EnvelopeInteraction::doubleClickAdd(lane, gui::EnvelopeGeometry::toPixel(0.5f, 0.5f, r), r);
        CHECK(idx == 2 && lane.numPoints == 4, "doubleClickAdd inserts sorted point");

        gui::EnvelopeInteraction::dragPoint(lane, 0, { 200.0f, 100.0f }, r);
        CHECK(lane.points[0].fracPos == 0.0f, "First endpoint pinned at 0.0");

        CHECK(gui::EnvelopeInteraction::removePointAt(lane, gui::EnvelopeGeometry::toPixel(0.5f, 0.5f, r), r) && lane.numPoints == 3,
              "removePointAt removes interior point");
        CHECK(!gui::EnvelopeInteraction::removePointAt(lane, gui::EnvelopeGeometry::toPixel(0.0f, 1.0f, r), r),
              "Cannot remove pinned endpoint");
    }

    // 3. LayoutMath 7x2 at 4 window sizes
    {
        float prevCellW = 0.0f;
        for (auto [w, h] : std::vector<std::pair<int,int>>{{600,400}, {900,560}, {1200,800}, {1800,1120}}) {
            auto l = gui::LayoutMath::compute(w, h);
            const float effW = static_cast<float>(std::max(w, gui::LayoutMath::kMinWidth));
            const float effH = static_cast<float>(std::max(h, gui::LayoutMath::kMinHeight));
            bool ok = (l.knobCells.size() == 14) && (l.knobCells[0].w >= prevCellW);
            prevCellW = l.knobCells[0].w;
            for (const auto& c : l.knobCells) {
                if (c.x < 0 || c.y < 0 || c.x + c.w > effW || c.y + c.h > effH) ok = false;
                if (gui::LayoutMath::overlaps(c, l.header) || gui::LayoutMath::overlaps(c, l.envelopePanel)) ok = false;
            }
            CHECK(ok, "LayoutMath 7x2 valid & non-overlapping");
        }
    }

    std::cout << "Total failures: " << gFailures << "\n";
    return gFailures == 0 ? 0 : 1;
}
