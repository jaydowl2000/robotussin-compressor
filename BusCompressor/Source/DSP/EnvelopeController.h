#pragma once
#include <algorithm>
#include <juce_core/juce_core.h>
#include "EnvelopeLane.h"
#include "TripleBuffer.h"

namespace dsp {

// Message-thread & state-thread controller owning the master EnvelopeSnapshot.
// Protected by juce::SpinLock (never acquired by the audio thread).
class EnvelopeController {
public:
    explicit EnvelopeController(TripleBuffer<EnvelopeSnapshot>& targetBuffer) noexcept
        : buffer(targetBuffer) {}

    void setLoopBars(int bars) noexcept {
        const juce::SpinLock::ScopedLockType sl(lock);
        master.loopBars = std::clamp(bars, 1, 16);
        publishLocked();
    }

    void setLaneEnabled(int laneIdx, bool enabled) noexcept {
        if (laneIdx < 0 || laneIdx >= kNumEnvLanes) return;
        const juce::SpinLock::ScopedLockType sl(lock);
        master.lanes[laneIdx].enabled = enabled;
        publishLocked();
    }

    void setLane(int laneIdx, const EnvelopeLaneData& data) noexcept {
        if (laneIdx < 0 || laneIdx >= kNumEnvLanes) return;
        const juce::SpinLock::ScopedLockType sl(lock);
        master.lanes[laneIdx] = data;
        clampAndSortLane(master.lanes[laneIdx]);
        publishLocked();
    }

    bool addPoint(int laneIdx, Breakpoint pt) noexcept {
        if (laneIdx < 0 || laneIdx >= kNumEnvLanes) return false;
        const juce::SpinLock::ScopedLockType sl(lock);
        auto& lane = master.lanes[laneIdx];
        if (lane.numPoints >= EnvelopeLaneData::kMaxPoints)
            return false;
        pt.fracPos = std::clamp(pt.fracPos, 0.0f, 1.0f);
        pt.value01 = std::clamp(pt.value01, 0.0f, 1.0f);
        lane.points[lane.numPoints++] = pt;
        clampAndSortLane(lane);
        publishLocked();
        return true;
    }

    void setPoint(int laneIdx, int pointIdx, Breakpoint pt) noexcept {
        if (laneIdx < 0 || laneIdx >= kNumEnvLanes) return;
        const juce::SpinLock::ScopedLockType sl(lock);
        auto& lane = master.lanes[laneIdx];
        if (pointIdx < 0 || pointIdx >= lane.numPoints) return;
        pt.fracPos = std::clamp(pt.fracPos, 0.0f, 1.0f);
        pt.value01 = std::clamp(pt.value01, 0.0f, 1.0f);
        lane.points[pointIdx] = pt;
        clampAndSortLane(lane);
        publishLocked();
    }

    void removePoint(int laneIdx, int pointIdx) noexcept {
        if (laneIdx < 0 || laneIdx >= kNumEnvLanes) return;
        const juce::SpinLock::ScopedLockType sl(lock);
        auto& lane = master.lanes[laneIdx];
        if (pointIdx < 0 || pointIdx >= lane.numPoints) return;
        for (int i = pointIdx; i < lane.numPoints - 1; ++i)
            lane.points[i] = lane.points[i + 1];
        --lane.numPoints;
        publishLocked();
    }

    EnvelopeSnapshot getMasterCopy() const noexcept {
        const juce::SpinLock::ScopedLockType sl(lock);
        return master;
    }

    void restoreMaster(const EnvelopeSnapshot& snap) noexcept {
        const juce::SpinLock::ScopedLockType sl(lock);
        master = snap;
        master.loopBars = std::clamp(master.loopBars, 1, 16);
        for (auto& lane : master.lanes)
            clampAndSortLane(lane);
        publishLocked();
    }

    void resetToDefaults() noexcept {
        restoreMaster(EnvelopeSnapshot{});
    }

private:
    void publishLocked() noexcept {
        buffer.getWriteBuffer() = master;
        buffer.publish();
    }

    static void clampAndSortLane(EnvelopeLaneData& lane) noexcept {
        lane.numPoints = std::clamp(lane.numPoints, 0, EnvelopeLaneData::kMaxPoints);
        for (int i = 0; i < lane.numPoints; ++i) {
            lane.points[i].fracPos = std::clamp(lane.points[i].fracPos, 0.0f, 1.0f);
            lane.points[i].value01 = std::clamp(lane.points[i].value01, 0.0f, 1.0f);
        }
        std::sort(lane.points.begin(), lane.points.begin() + lane.numPoints,
                  [](const Breakpoint& a, const Breakpoint& b) { return a.fracPos < b.fracPos; });
    }

    mutable juce::SpinLock lock;
    TripleBuffer<EnvelopeSnapshot>& buffer;
    EnvelopeSnapshot master {};
};

} // namespace dsp
