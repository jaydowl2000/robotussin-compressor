#include <cmath>
#include <iostream>
#include <random>
#include <set>
#include "../Source/GUI/MeterScale.h"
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
    gui::RectF r { 0.0f, 0.0f, 400.0f, 200.0f };

    // 1. Fresh-lane EnvelopeInteraction tests
    {
        dsp::EnvelopeLaneData lane;
        int idx = gui::EnvelopeInteraction::mouseDown(lane, gui::EnvelopeGeometry::toPixel(0.5f, 0.5f, r), r);
        CHECK(idx == 1 && lane.numPoints == 3, "Fresh lane: add point on segment");
    }
    {
        dsp::EnvelopeLaneData lane;
        int idx = gui::EnvelopeInteraction::mouseDown(lane, gui::EnvelopeGeometry::toPixel(0.5f, 0.5f, r), r);
        gui::EnvelopeInteraction::dragPoint(lane, idx, gui::EnvelopeGeometry::toPixel(0.17f, 0.5f, r), r, 4, 3, 4, gui::GridSnap::Quarter, false, false);
        CHECK(std::abs(lane.points[1].fracPos - (2.0f / 12.0f)) < 1e-4f, "Fresh lane: snap on drag in 3/4");
        gui::EnvelopeInteraction::dragPoint(lane, idx, gui::EnvelopeGeometry::toPixel(0.17f, 0.5f, r), r, 4, 3, 4, gui::GridSnap::Quarter, true, false);
        CHECK(std::abs(lane.points[1].fracPos - 0.17f) < 1e-3f, "Fresh lane: Alt disables snap");
    }
    {
        // 64-point limit: 64 points in 0..0.5, click empty segment between 0.75 and 1.0
        dsp::EnvelopeLaneData lane;
        lane.numPoints = dsp::EnvelopeLaneData::kMaxPoints;
        for (int i = 0; i < 63; ++i)
            lane.points[i] = { 0.5f * (static_cast<float>(i) / 62.0f), 0.5f, dsp::CurveShape::Linear };
        lane.points[63] = { 1.0f, 0.5f, dsp::CurveShape::Linear };
        int over = gui::EnvelopeInteraction::mouseDown(lane, gui::EnvelopeGeometry::toPixel(0.75f, 0.5f, r), r);
        CHECK(over == -1 && lane.numPoints == 64, "64-point limit enforced on empty segment");
    }
    {
        // 200 random operations: strict sorting, pinned endpoints, 2 <= numPoints <= 64
        std::mt19937 rng(42);
        std::uniform_real_distribution<float> u(0.0f, 1.0f);
        dsp::EnvelopeLaneData randLane;
        bool ok = true;
        for (int step = 0; step < 200; ++step) {
            gui::PointF cur = gui::EnvelopeGeometry::toPixel(u(rng), u(rng), r);
            int op = step % 4;
            if (op == 0) gui::EnvelopeInteraction::mouseDown(randLane, cur, r);
            else if (op == 1 && randLane.numPoints > 2) {
                int idx = 1 + (step % (randLane.numPoints - 2));
                gui::EnvelopeInteraction::dragPoint(randLane, idx, cur, r, 4, 4, 4, gui::GridSnap::Sixteenth, false, false);
            }
            else if (op == 2) gui::EnvelopeInteraction::doubleClickRemove(randLane, cur, r);
            else gui::EnvelopeInteraction::rightClickToggleCurve(randLane, cur, r);

            if (randLane.numPoints < 2 || randLane.numPoints > 64) ok = false;
            if (randLane.points[0].fracPos != 0.0f || randLane.points[randLane.numPoints - 1].fracPos != 1.0f) ok = false;
            for (int i = 1; i < randLane.numPoints; ++i)
                if (randLane.points[i].fracPos <= randLane.points[i - 1].fracPos) ok = false;
        }
        CHECK(ok, "200 random ops: strictly sorted, pinned endpoints, 2..64 points");
    }

    // 2. LayoutMath tests
    {
        auto l = gui::LayoutMath::compute(900, 560);
        CHECK(!gui::LayoutMath::overlaps(l.header, l.envelopePanel), "Header and envelope do not overlap");
        CHECK(!gui::LayoutMath::overlaps(l.meterIn, l.meterGr) && !gui::LayoutMath::overlaps(l.meterGr, l.meterOut), "Meters do not overlap");
        CHECK(l.envelopePanel.y + l.envelopePanel.h <= 560.0f, "Envelope panel fits inside 900x560");
    }

    // 3. ParamText tests
    {
        CHECK(gui::ParamText::ratio(0) == "2:1" && gui::ParamText::ratio(2) == "10:1", "ParamText ratio");
        CHECK(gui::ParamText::attack(0) == "0.1 ms" && gui::ParamText::release(0, true) == "Auto", "ParamText attack/release");
        CHECK(gui::ParamText::scHpf(20.0f) == "Off" && gui::ParamText::scHpf(100.0f) == "100 Hz", "ParamText SC HPF");
    }

    std::cout << "Total failures: " << gFailures << "\n";
    return gFailures == 0 ? 0 : 1;
}
