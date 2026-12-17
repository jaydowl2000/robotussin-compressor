#pragma once
#include "EnvelopeMapping.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace dsp {

enum class CurveShape : uint8_t { Linear = 0, Exponential = 1 };

// Note: A segment's curve type belongs to its STARTING point (p0.curve).
// fracPos is normalised 0..1 across the loop length (independent of time signature).
struct Breakpoint {
    float fracPos = 0.0f;       // 0 .. 1
    float value01 = 0.5f;       // 0 .. 1 normalised
    CurveShape curve = CurveShape::Linear;
};

struct EnvelopeLaneData {
    static constexpr int kMaxPoints = 64;
    bool enabled = false;
    int numPoints = 2;
    std::array<Breakpoint, kMaxPoints> points {{
        { 0.0f, 0.5f, CurveShape::Linear },
        { 1.0f, 0.5f, CurveShape::Linear }
    }};
};

enum EnvLaneId : int {
    kEnvAttack = 0,
    kEnvThreshold,
    kEnvRatio,
    kEnvRelease,
    kEnvMakeup,
    kNumEnvLanes
};

struct EnvelopeSnapshot {
    int loopBars = 4; // 1, 2, 4, 8, 16
    std::array<EnvelopeLaneData, kNumEnvLanes> lanes {};
};

class EnvelopeEngine {
public:
    void prepare(double baseSampleRate) noexcept {
        sampleRate = std::max(1.0, baseSampleRate);
        alphaSmooth = 1.0f - static_cast<float>(std::exp(-32.0 / (0.015 * sampleRate)));
        internalBeatPos = 0.0;
        currentBeatPos = 0.0;
        currentFracPos = 0.0;
        for (int i = 0; i < kNumEnvLanes; ++i) {
            smoothed01[i] = 0.5f;
            wasEnabled[i] = false;
        }
    }

    // When host supplies a PPQ position (even while stopped), use it.
    // Use internal clock ONLY when no host PPQ is available, freezing when stopped if freezeWhenStopped is true.
    void advanceClock(int numSamples,
                      bool hostPlaying,
                      bool hasHostPpq,
                      double hostPpq,
                      double hostBpm,
                      int timeSigNum,
                      int timeSigDen,
                      int loopBars,
                      bool freezeWhenStopped = true) noexcept {
        const double bpm = (hostBpm > 10.0 && hostBpm < 400.0) ? hostBpm : lastBpm;
        lastBpm = bpm;
        const double beatsPerBar = (timeSigNum > 0 && timeSigDen > 0)
            ? static_cast<double>(timeSigNum) * (4.0 / static_cast<double>(timeSigDen))
            : 4.0;
        const double loopBeats = std::max(1.0, beatsPerBar * static_cast<double>(loopBars));

        if (hasHostPpq) {
            usingInternalClock.store(false, std::memory_order_relaxed);
            double wrapped = std::fmod(hostPpq, loopBeats);
            if (wrapped < 0.0) wrapped += loopBeats;
            currentBeatPos = wrapped;
            internalBeatPos = wrapped;
        } else {
            usingInternalClock.store(true, std::memory_order_relaxed);
            if (hostPlaying || !freezeWhenStopped) {
                const double beatsPerSample = bpm / (60.0 * sampleRate);
                internalBeatPos += beatsPerSample * static_cast<double>(numSamples);
                internalBeatPos = std::fmod(internalBeatPos, loopBeats);
                if (internalBeatPos < 0.0) internalBeatPos += loopBeats;
                currentBeatPos = internalBeatPos;
            }
        }
        currentFracPos = std::clamp(currentBeatPos / loopBeats, 0.0, 1.0);
        playheadBeatAtomic.store(static_cast<float>(currentBeatPos), std::memory_order_relaxed);
        playheadFracAtomic.store(static_cast<float>(currentFracPos), std::memory_order_relaxed);
        timeSigNumAtomic.store(timeSigNum > 0 ? timeSigNum : 4, std::memory_order_relaxed);
        timeSigDenAtomic.store(timeSigDen > 0 ? timeSigDen : 4, std::memory_order_relaxed);
    }

    static float evaluateLane01(const EnvelopeLaneData& lane, float fracPos) noexcept {
        const int n = std::clamp(lane.numPoints, 0, EnvelopeLaneData::kMaxPoints);
        if (n == 0) return 0.5f;
        if (n == 1 || fracPos <= lane.points[0].fracPos) return lane.points[0].value01;
        if (fracPos >= lane.points[n - 1].fracPos) return lane.points[n - 1].value01;

        for (int i = 0; i < n - 1; ++i) {
            const auto& p0 = lane.points[i];
            const auto& p1 = lane.points[i + 1];
            if (fracPos >= p0.fracPos && fracPos <= p1.fracPos) {
                const float span = std::max(1e-6f, p1.fracPos - p0.fracPos);
                float t = std::clamp((fracPos - p0.fracPos) / span, 0.0f, 1.0f);
                if (p0.curve == CurveShape::Exponential)
                    t = t * t;
                return p0.value01 + t * (p1.value01 - p0.value01);
            }
        }
        return lane.points[n - 1].value01;
    }

    void updateSmoothed(const EnvelopeSnapshot& snap) noexcept {
        const float frac = static_cast<float>(currentFracPos);
        for (int i = 0; i < kNumEnvLanes; ++i) {
            const bool en = snap.lanes[i].enabled;
            const float target = evaluateLane01(snap.lanes[i], frac);
            if (en && !wasEnabled[i]) {
                smoothed01[i] = target;
            } else {
                smoothed01[i] += alphaSmooth * (target - smoothed01[i]);
            }
            wasEnabled[i] = en;
        }
        effectiveAtomic[kEnvAttack].store(getAttackMs(), std::memory_order_relaxed);
        effectiveAtomic[kEnvThreshold].store(getThresholdDb(), std::memory_order_relaxed);
        effectiveAtomic[kEnvRatio].store(getRatio(), std::memory_order_relaxed);
        effectiveAtomic[kEnvRelease].store(getReleaseSec(), std::memory_order_relaxed);
        effectiveAtomic[kEnvMakeup].store(getMakeupDb(), std::memory_order_relaxed);
    }

    float getAttackMs() const noexcept    { return EnvelopeMapping::toReal(kEnvAttack, smoothed01[kEnvAttack]); }
    float getThresholdDb() const noexcept { return EnvelopeMapping::toReal(kEnvThreshold, smoothed01[kEnvThreshold]); }
    float getRatio() const noexcept       { return EnvelopeMapping::toReal(kEnvRatio, smoothed01[kEnvRatio]); }
    float getReleaseSec() const noexcept  { return EnvelopeMapping::toReal(kEnvRelease, smoothed01[kEnvRelease]); }
    float getMakeupDb() const noexcept    { return EnvelopeMapping::toReal(kEnvMakeup, smoothed01[kEnvMakeup]); }
    float getEffectiveValue(int i) const noexcept { return (i>=0&&i<kNumEnvLanes)? effectiveAtomic[i].load(std::memory_order_relaxed):0.0f; }

    int getTimeSigNum() const noexcept { return timeSigNumAtomic.load(std::memory_order_relaxed); }
    int getTimeSigDen() const noexcept { return timeSigDenAtomic.load(std::memory_order_relaxed); }
    float getPlayheadFrac() const noexcept { return playheadFracAtomic.load(std::memory_order_relaxed); }
    bool  isUsingInternalClock() const noexcept { return usingInternalClock.load(std::memory_order_relaxed); }
    float getPlayheadBeat() const noexcept      { return playheadBeatAtomic.load(std::memory_order_relaxed); }

private:
    double sampleRate = 44100.0;
    double lastBpm = 120.0;
    double internalBeatPos = 0.0;
    double currentBeatPos = 0.0;
    double currentFracPos = 0.0;
    std::atomic<float> playheadFracAtomic { 0.0f };
    std::atomic<int> timeSigNumAtomic { 4 };
    std::atomic<int> timeSigDenAtomic { 4 };
    float alphaSmooth = 0.05f;
    std::array<std::atomic<float>, kNumEnvLanes> effectiveAtomic {};
    std::array<float, kNumEnvLanes> smoothed01 { 0.5f, 0.5f, 0.5f, 0.5f, 0.5f };
    std::array<bool, kNumEnvLanes>  wasEnabled { false, false, false, false, false };

    std::atomic<bool>  usingInternalClock { true };
    std::atomic<float> playheadBeatAtomic { 0.0f };
};

} // namespace dsp
