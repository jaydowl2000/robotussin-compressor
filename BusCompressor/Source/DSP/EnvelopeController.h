#pragma once
#include <algorithm>
#include <juce_core/juce_core.h>
#include "EnvelopeLane.h"
#include "TripleBuffer.h"

namespace dsp {

class EnvelopeController {
public:
    static constexpr float kMinGap = 0.002f;

    explicit EnvelopeController(TripleBuffer<EnvelopeLaneData>& tb) : tripleBuffer(tb) {
        resetToDefaults();
    }

    void setPoint(int idx, float fracPos, float value01, CurveShape curve) {
        const juce::SpinLock::ScopedLockType sl(lock);
        if (idx < 0 || idx >= master.numPoints) return;
        if (idx == 0) fracPos = 0.0f;
        else if (idx == master.numPoints - 1) fracPos = 1.0f;
        else {
            const float lo = master.points[idx - 1].fracPos + kMinGap;
            const float hi = master.points[idx + 1].fracPos - kMinGap;
            fracPos = std::clamp(fracPos, lo, hi);
        }
        master.points[idx] = { fracPos, std::clamp(value01, 0.0f, 1.0f), curve };
        publishMaster();
    }

    int addPoint(float fracPos, float value01, CurveShape curve = CurveShape::Linear) {
        const juce::SpinLock::ScopedLockType sl(lock);
        if (master.numPoints >= EnvelopeLaneData::kMaxPoints) return -1;
        fracPos = std::clamp(fracPos, kMinGap, 1.0f - kMinGap);
        int ins = master.numPoints - 1;
        for (int i = 1; i < master.numPoints; ++i) {
            if (fracPos < master.points[i].fracPos) { ins = i; break; }
        }
        const float lo = master.points[ins - 1].fracPos + kMinGap;
        const float hi = master.points[ins].fracPos - kMinGap;
        if (lo > hi) return -1;
        fracPos = std::clamp(fracPos, lo, hi);

        for (int i = master.numPoints; i > ins; --i)
            master.points[i] = master.points[i - 1];
        master.points[ins] = { fracPos, std::clamp(value01, 0.0f, 1.0f), curve };
        ++master.numPoints;
        publishMaster();
        return ins;
    }

    bool removePoint(int idx) {
        const juce::SpinLock::ScopedLockType sl(lock);
        if (master.numPoints <= 2 || idx <= 0 || idx >= master.numPoints - 1) return false;
        for (int i = idx; i < master.numPoints - 1; ++i)
            master.points[i] = master.points[i + 1];
        --master.numPoints;
        publishMaster();
        return true;
    }

    void setLane(const EnvelopeLaneData& lane) {
        const juce::SpinLock::ScopedLockType sl(lock);
        master = lane;
        master.numPoints = std::clamp(master.numPoints, 2, EnvelopeLaneData::kMaxPoints);
        master.points[0].fracPos = 0.0f;
        master.points[master.numPoints - 1].fracPos = 1.0f;
        publishMaster();
    }

    void restoreMaster(const EnvelopeLaneData& lane) { setLane(lane); }

    void resetToDefaults() {
        const juce::SpinLock::ScopedLockType sl(lock);
        master = EnvelopeLaneData{};
        publishMaster();
    }

    EnvelopeLaneData getMasterCopy() const {
        const juce::SpinLock::ScopedLockType sl(lock);
        return master;
    }

private:
    void publishMaster() {
        tripleBuffer.getWriteBuffer() = master;
        tripleBuffer.publish();
    }

    TripleBuffer<EnvelopeLaneData>& tripleBuffer;
    juce::SpinLock lock;
    EnvelopeLaneData master;
};

} // namespace dsp
