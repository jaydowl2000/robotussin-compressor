// Source/PluginProcessor.h
#pragma once
#include <juce_audio_processors/juce_audio_processors.h>
#include "DSP/BusChain.h"
#include "DSP/EnvelopeController.h"
#include "DSP/EnvelopeSerialization.h"

class BusCompressorProcessor : public juce::AudioProcessor,
                               private juce::AsyncUpdater {
public:
    BusCompressorProcessor();
    ~BusCompressorProcessor() override = default;

    void prepareToPlay(double sampleRate, int samplesPerBlock) override;
    void releaseResources() override {}
    bool isBusesLayoutSupported(const BusesLayout& layouts) const override;
    void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return "BusCompressor"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0.0; }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return {}; }
    void changeProgramName(int, const juce::String&) override {}

    void getStateInformation(juce::MemoryBlock& destData) override;
    void setStateInformation(const void* data, int sizeInBytes) override;

    static juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout();
    juce::AudioProcessorValueTreeState apvts;

    dsp::EnvelopeController& getEnvelopeController() noexcept { return envelopeController; }
    const dsp::ShapeEnvelopeEngine& getShapeEngine() const noexcept { return busChain.getShapeEngine(); }
    const dsp::Meter& getInputMeter() const noexcept { return busChain.getInputMeter(); }
    const dsp::Meter& getOutputMeter() const noexcept { return busChain.getOutputMeter(); }
    const dsp::GainReductionMeter& getGrMeter() const noexcept { return busChain.getGrMeter(); }
    void resetClipIndicators() noexcept { busChain.resetClipIndicators(); }
    int getReportedLatencySamples() const noexcept { return reportedLatencyAtomic.load(std::memory_order_relaxed); }

private:
    void handleAsyncUpdate() override;

    dsp::BusChain busChain;
    dsp::EnvelopeController envelopeController;
    std::atomic<int> pendingLatencySamples { 0 };
    std::atomic<int> reportedLatencyAtomic { 0 };
    int lastReportedLatency = 0;

    std::atomic<float>* bypassParam      = nullptr;
    std::atomic<float>* thresholdParam   = nullptr;
    std::atomic<float>* ratioParam       = nullptr;
    std::atomic<float>* attackParam      = nullptr;
    std::atomic<float>* releaseParam     = nullptr;
    std::atomic<float>* autoReleaseParam = nullptr;
    std::atomic<float>* makeupParam      = nullptr;
    std::atomic<float>* autoMakeupParam  = nullptr;
    std::atomic<float>* rangeParam       = nullptr;
    std::atomic<float>* stereoLinkParam  = nullptr;
    std::atomic<float>* scHpfParam       = nullptr;
    std::atomic<float>* extScParam       = nullptr;
    std::atomic<float>* mixParam         = nullptr;
    std::atomic<float>* clipperParam     = nullptr;
    std::atomic<float>* outputTrimParam  = nullptr;
    std::atomic<float>* osRealtimeParam  = nullptr;
    std::atomic<float>* osRenderParam    = nullptr;
    std::atomic<float>* shapeModeParam   = nullptr;
    std::atomic<float>* envTimeParam     = nullptr;
    std::atomic<float>* depthParam       = nullptr;
    std::atomic<float>* floorParam       = nullptr;
    std::atomic<float>* quietParam       = nullptr;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(BusCompressorProcessor)
};
