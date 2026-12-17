#pragma once
#include <juce_data_structures/juce_data_structures.h>
#include "EnvelopeLane.h"
#include "EnvelopeController.h"

namespace dsp {

inline juce::ValueTree envelopeToValueTree(const EnvelopeLaneData& lane) {
    juce::ValueTree root("Envelopes");
    root.setProperty("version", 2, nullptr);
    const int count = std::clamp(lane.numPoints, 2, EnvelopeLaneData::kMaxPoints);
    for (int p = 0; p < count; ++p) {
        juce::ValueTree pt("Point");
        pt.setProperty("frac", lane.points[p].fracPos, nullptr);
        pt.setProperty("val", lane.points[p].value01, nullptr);
        pt.setProperty("curve", static_cast<int>(lane.points[p].curve), nullptr);
        root.addChild(pt, -1, nullptr);
    }
    return root;
}

inline void envelopeFromValueTree(const juce::ValueTree& root, EnvelopeLaneData& lane) {
    lane = EnvelopeLaneData{};
    if (!root.isValid() || !root.hasType("Envelopes"))
        return;
    if (static_cast<int>(root.getProperty("version", 1)) != 2)
        return; // Ignore v1 states, keep default curve

    int count = 0;
    for (int p = 0; p < root.getNumChildren() && count < EnvelopeLaneData::kMaxPoints; ++p) {
        const auto pt = root.getChild(p);
        if (!pt.hasType("Point")) continue;
        lane.points[count].fracPos = std::clamp(static_cast<float>(pt.getProperty("frac", 0.0f)), 0.0f, 1.0f);
        lane.points[count].value01 = std::clamp(static_cast<float>(pt.getProperty("val", 1.0f)), 0.0f, 1.0f);
        const int c = static_cast<int>(pt.getProperty("curve", 0));
        lane.points[count].curve = (c == 1) ? CurveShape::Exponential : CurveShape::Linear;
        ++count;
    }
    if (count >= 2) lane.numPoints = count;
}

inline void restoreEnvelopesFromStateTree(juce::ValueTree& stateTree, EnvelopeController& ctrl) {
    auto envTree = stateTree.getChildWithName("Envelopes");
    if (envTree.isValid()) {
        EnvelopeLaneData restored;
        envelopeFromValueTree(envTree, restored);
        ctrl.restoreMaster(restored);
        stateTree.removeChild(envTree, nullptr);
    } else {
        ctrl.resetToDefaults();
    }
}

} // namespace dsp
