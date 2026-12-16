#pragma once
#include <juce_data_structures/juce_data_structures.h>
#include "EnvelopeLane.h"
#include "EnvelopeController.h"

namespace dsp {

inline juce::ValueTree envelopeToValueTree(const EnvelopeSnapshot& snap) {
    juce::ValueTree root("Envelopes");
    root.setProperty("version", 1, nullptr);
    root.setProperty("loopBars", snap.loopBars, nullptr);

    for (int i = 0; i < kNumEnvLanes; ++i) {
        const auto& lane = snap.lanes[i];
        juce::ValueTree laneTree("Lane");
        laneTree.setProperty("id", i, nullptr);
        laneTree.setProperty("enabled", lane.enabled, nullptr);
        const int count = std::clamp(lane.numPoints, 0, EnvelopeLaneData::kMaxPoints);
        for (int p = 0; p < count; ++p) {
            juce::ValueTree pt("Point");
            pt.setProperty("frac", lane.points[p].fracPos, nullptr);
            pt.setProperty("val", lane.points[p].value01, nullptr);
            pt.setProperty("curve", static_cast<int>(lane.points[p].curve), nullptr);
            laneTree.addChild(pt, -1, nullptr);
        }
        root.addChild(laneTree, -1, nullptr);
    }
    return root;
}

inline void envelopeFromValueTree(const juce::ValueTree& root, EnvelopeSnapshot& snap) {
    if (!root.isValid() || !root.hasType("Envelopes"))
        return;

    snap.loopBars = std::clamp(static_cast<int>(root.getProperty("loopBars", 4)), 1, 16);
    const float legacyLoopBeats = static_cast<float>(snap.loopBars * 4);

    for (int i = 0; i < root.getNumChildren(); ++i) {
        const auto laneTree = root.getChild(i);
        if (!laneTree.hasType("Lane"))
            continue;
        const int id = static_cast<int>(laneTree.getProperty("id", -1));
        if (id < 0 || id >= kNumEnvLanes)
            continue;

        auto& lane = snap.lanes[id];
        lane.enabled = static_cast<bool>(laneTree.getProperty("enabled", false));
        int count = 0;
        for (int p = 0; p < laneTree.getNumChildren() && count < EnvelopeLaneData::kMaxPoints; ++p) {
            const auto pt = laneTree.getChild(p);
            if (!pt.hasType("Point"))
                continue;
            if (pt.hasProperty("frac")) {
                lane.points[count].fracPos = std::clamp(static_cast<float>(pt.getProperty("frac", 0.0f)), 0.0f, 1.0f);
            } else {
                const float legacyBeat = static_cast<float>(pt.getProperty("beat", 0.0f));
                lane.points[count].fracPos = std::clamp(legacyBeat / legacyLoopBeats, 0.0f, 1.0f);
            }
            lane.points[count].value01 = std::clamp(static_cast<float>(pt.getProperty("val", 0.5f)), 0.0f, 1.0f);
            const int c = static_cast<int>(pt.getProperty("curve", 0));
            lane.points[count].curve = (c == 1) ? CurveShape::Exponential : CurveShape::Linear;
            ++count;
        }
        lane.numPoints = count;
    }
}

inline void restoreEnvelopesFromStateTree(juce::ValueTree& stateTree, EnvelopeController& ctrl) {
    auto envTree = stateTree.getChildWithName("Envelopes");
    if (envTree.isValid()) {
        EnvelopeSnapshot restored;
        envelopeFromValueTree(envTree, restored);
        ctrl.restoreMaster(restored);
        stateTree.removeChild(envTree, nullptr);
    } else {
        ctrl.resetToDefaults();
    }
}

} // namespace dsp
