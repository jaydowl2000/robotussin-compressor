#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include "EnvelopeMapping.h"

namespace dsp {

enum class CurveShape : int { Linear = 0, Exponential = 1 };

struct EnvelopePoint {
    float fracPos = 0.0f;
    float value01 = 1.0f;
    CurveShape curve = CurveShape::Linear;
};

struct EnvelopeLaneData {
    static constexpr int kMaxPoints = 64;
    std::array<EnvelopePoint, kMaxPoints> points {{
        { 0.0f, 1.0f, CurveShape::Linear },
        { 0.3f, 0.35f, CurveShape::Linear },
        { 1.0f, 1.0f, CurveShape::Linear }
    }};
    int numPoints = 3;
};

class ShapeEnvelopeEngine {
public:
    void prepare(double sampleRate) noexcept {
        sr = std::max(1.0, sampleRate);
        smoothCoeff1ms   = std::exp(-1.0 / (0.001 * sr));
        releaseCoeff20ms = std::exp(-1.0 / (0.020 * sr));
        minRetriggerSamples = static_cast<int>(0.005 * sr);
        reset();
    }

    void reset() noexcept {
        for (int ch = 0; ch < 2; ++ch) {
            state[ch] = State::Idle;
            armed[ch] = true;
            samplePos[ch] = 0;
            samplesSinceTrigger[ch] = minRetriggerSamples;
            smoothedGainDb[ch] = 0.0f;
        }
        curvePosAtomic.store(-1.0f, std::memory_order_relaxed);
        gainDbAtomic.store(0.0f, std::memory_order_relaxed);
    }

    static float evaluate01(const EnvelopeLaneData& lane, float frac) noexcept {
        const int n = std::clamp(lane.numPoints, 2, EnvelopeLaneData::kMaxPoints);
        const float x = std::clamp(frac, 0.0f, 1.0f);
        if (x <= lane.points[0].fracPos) return lane.points[0].value01;
        if (x >= lane.points[n - 1].fracPos) return lane.points[n - 1].value01;

        for (int i = 0; i < n - 1; ++i) {
            const auto& p0 = lane.points[i];
            const auto& p1 = lane.points[i + 1];
            if (x >= p0.fracPos && x <= p1.fracPos) {
                const float span = std::max(1e-6f, p1.fracPos - p0.fracPos);
                float t = (x - p0.fracPos) / span;
                if (p0.curve == CurveShape::Exponential) t = t * t;
                return p0.value01 + t * (p1.value01 - p0.value01);
            }
        }
        return 1.0f;
    }

    static float highestY(const EnvelopeLaneData& lane) noexcept {
        const int n = std::clamp(lane.numPoints, 2, EnvelopeLaneData::kMaxPoints);
        float hi = 0.0f;
        for (int i = 0; i < n; ++i)
            hi = std::max(hi, lane.points[i].value01);
        return hi;
    }

    void processSample(const EnvelopeLaneData& lane, float cachedHoldY, float inDbL, float inDbR,
                       float thresholdDb, float envTimeMs, float depthDb, float stereoLink01,
                       float& outGainDbL, float& outGainDbR) noexcept {
        const float inDb[2] = { inDbL, inDbR };
        const int totalSamples = std::max(1, static_cast<int>((std::clamp(envTimeMs, 10.0f, 2000.0f) * 0.001) * sr));

        float targetDb[2] = { 0.0f, 0.0f };
        for (int ch = 0; ch < 2; ++ch) {
            ++samplesSinceTrigger[ch];

            if (inDb[ch] < thresholdDb - 1.0f)
                armed[ch] = true;

            if (armed[ch] && inDb[ch] > thresholdDb && samplesSinceTrigger[ch] >= minRetriggerSamples) {
                state[ch] = State::Running;
                armed[ch] = false;
                samplePos[ch] = 0;
                samplesSinceTrigger[ch] = 0;
            }

            if (state[ch] == State::Running) {
                const float frac = static_cast<float>(samplePos[ch]) / static_cast<float>(totalSamples);
                targetDb[ch] = EnvelopeMapping::toGainDb(evaluate01(lane, frac), depthDb);
                ++samplePos[ch];
                if (samplePos[ch] >= totalSamples)
                    state[ch] = (inDb[ch] > thresholdDb) ? State::Holding : State::Releasing;
            } else if (state[ch] == State::Holding) {
                targetDb[ch] = EnvelopeMapping::toGainDb(cachedHoldY, depthDb);
                if (inDb[ch] < thresholdDb - 1.0f)
                    state[ch] = State::Releasing;
            } else if (state[ch] == State::Releasing) {
                targetDb[ch] = 0.0f;
            }

            const float coeff = static_cast<float>((state[ch] == State::Releasing) ? releaseCoeff20ms : smoothCoeff1ms);
            smoothedGainDb[ch] = coeff * smoothedGainDb[ch] + (1.0f - coeff) * targetDb[ch];
            if (state[ch] == State::Releasing && std::abs(smoothedGainDb[ch]) < 1e-3f) {
                smoothedGainDb[ch] = 0.0f;
                state[ch] = State::Idle;
            }
        }

        const float linked = std::min(smoothedGainDb[0], smoothedGainDb[1]);
        outGainDbL = smoothedGainDb[0] + stereoLink01 * (linked - smoothedGainDb[0]);
        outGainDbR = smoothedGainDb[1] + stereoLink01 * (linked - smoothedGainDb[1]);

        const int posCh = (smoothedGainDb[1] < smoothedGainDb[0]) ? 1 : 0;
        const float pos = (state[posCh] == State::Running)
            ? std::clamp(static_cast<float>(samplePos[posCh]) / static_cast<float>(totalSamples), 0.0f, 1.0f)
            : (state[posCh] == State::Holding ? 1.0f : -1.0f);
        curvePosAtomic.store(pos, std::memory_order_relaxed);
        gainDbAtomic.store(std::min(outGainDbL, outGainDbR), std::memory_order_relaxed);
    }

    float getCurvePos() const noexcept { return curvePosAtomic.load(std::memory_order_relaxed); }
    float getCurrentGainDb() const noexcept { return gainDbAtomic.load(std::memory_order_relaxed); }

private:
    enum class State { Idle, Running, Holding, Releasing };
    double sr = 44100.0;
    double smoothCoeff1ms = 0.0;
    double releaseCoeff20ms = 0.0;
    int minRetriggerSamples = 220;

    State state[2] { State::Idle, State::Idle };
    bool armed[2] { true, true };
    int samplePos[2] { 0, 0 };
    int samplesSinceTrigger[2] { 0, 0 };
    float smoothedGainDb[2] { 0.0f, 0.0f };

    std::atomic<float> curvePosAtomic { -1.0f };
    std::atomic<float> gainDbAtomic { 0.0f };
};

} // namespace dsp
