// Source/PluginProcessor.cpp
#include "PluginProcessor.h"
#include "GUI/PluginEditor.h"
#include "GUI/ParamText.h"

namespace {
constexpr float kRatios[]   = { 2.0f, 4.0f, 10.0f };
constexpr float kAttacks[]  = { 0.1f, 0.3f, 1.0f, 3.0f, 10.0f, 30.0f };
constexpr float kReleases[] = { 0.1f, 0.3f, 0.6f, 1.2f };
}

BusCompressorProcessor::BusCompressorProcessor()
    : AudioProcessor(BusesProperties()
                         .withInput("Input", juce::AudioChannelSet::stereo(), true)
                         .withOutput("Output", juce::AudioChannelSet::stereo(), true)
                         .withInput("Sidechain", juce::AudioChannelSet::stereo(), false)),
      apvts(*this, nullptr, "Parameters", createParameterLayout()),
      envelopeController(busChain.getEnvelopeTripleBuffer()) {
    bypassParam      = apvts.getRawParameterValue("bypass");
    thresholdParam   = apvts.getRawParameterValue("threshold");
    ratioParam       = apvts.getRawParameterValue("ratio");
    attackParam      = apvts.getRawParameterValue("attack");
    releaseParam     = apvts.getRawParameterValue("release");
    autoReleaseParam = apvts.getRawParameterValue("autoRelease");
    makeupParam      = apvts.getRawParameterValue("makeup");
    autoMakeupParam  = apvts.getRawParameterValue("autoMakeup");
    rangeParam       = apvts.getRawParameterValue("range");
    stereoLinkParam  = apvts.getRawParameterValue("stereoLink");
    scHpfParam       = apvts.getRawParameterValue("scHpf");
    extScParam       = apvts.getRawParameterValue("extSc");
    mixParam         = apvts.getRawParameterValue("mix");
    clipperParam     = apvts.getRawParameterValue("clipper");
    outputTrimParam  = apvts.getRawParameterValue("outputTrim");
    osRealtimeParam  = apvts.getRawParameterValue("osRealtime");
    osRenderParam    = apvts.getRawParameterValue("osRender");
    shapeModeParam   = apvts.getRawParameterValue("shapeMode");
    envTimeParam     = apvts.getRawParameterValue("envTime");
    depthParam       = apvts.getRawParameterValue("depth");
    floorParam       = apvts.getRawParameterValue("floor");
    quietParam       = apvts.getRawParameterValue("quiet");
}

juce::AudioProcessorValueTreeState::ParameterLayout BusCompressorProcessor::createParameterLayout() {
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> params;

    params.push_back(std::make_unique<juce::AudioParameterBool>("bypass", "Bypass", false));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("threshold", "Threshold", -40.0f, 0.0f, -12.0f));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("ratio", "Ratio",
        juce::StringArray{ gui::ParamText::ratio(0), gui::ParamText::ratio(1), gui::ParamText::ratio(2) }, 1));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("attack", "Attack",
        juce::StringArray{ gui::ParamText::attack(0), gui::ParamText::attack(1), gui::ParamText::attack(2),
                           gui::ParamText::attack(3), gui::ParamText::attack(4), gui::ParamText::attack(5) }, 4));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("release", "Release",
        juce::StringArray{ gui::ParamText::release(0), gui::ParamText::release(1),
                           gui::ParamText::release(2), gui::ParamText::release(3) }, 1));
    params.push_back(std::make_unique<juce::AudioParameterBool>("autoRelease", "Auto Release", false));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("makeup", "Makeup", 0.0f, 40.0f, 0.0f));
    params.push_back(std::make_unique<juce::AudioParameterBool>("autoMakeup", "Auto Makeup", false));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("range", "Range", 0.0f, 40.0f, 40.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("stereoLink", "Stereo Link", 0.0f, 100.0f, 100.0f));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("scHpf", "Sidechain HPF",
        juce::NormalisableRange<float>(20.0f, 250.0f, 1.0f), 20.0f,
        juce::AudioParameterFloatAttributes().withStringFromValueFunction([](float v, int) {
            return juce::String(gui::ParamText::scHpf(v));
        })));
    params.push_back(std::make_unique<juce::AudioParameterBool>("extSc", "External SC", false));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("mix", "Parallel Mix", 0.0f, 100.0f, 100.0f));
    params.push_back(std::make_unique<juce::AudioParameterBool>("clipper", "Output Clip", false));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("outputTrim", "Output Trim", -12.0f, 12.0f, 0.0f));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("osRealtime", "Quality (RT)", juce::StringArray{"Off", "2x", "4x", "8x", "16x"}, 1));
    params.push_back(std::make_unique<juce::AudioParameterChoice>("osRender", "Quality (Render)", juce::StringArray{"Off", "2x", "4x", "8x", "16x"}, 3));

    params.push_back(std::make_unique<juce::AudioParameterChoice>("shapeMode", "Mode", juce::StringArray{"Normal", "Shape"}, 0));
    juce::NormalisableRange<float> envTimeRange(10.0f, 2000.0f, 0.1f);
    envTimeRange.setSkewForCentre(200.0f);
    params.push_back(std::make_unique<juce::AudioParameterFloat>("envTime", "Envelope Time", envTimeRange, 200.0f,
        juce::AudioParameterFloatAttributes().withStringFromValueFunction([](float v, int) {
            return juce::String(static_cast<int>(std::round(v))) + " ms";
        })));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("depth", "Depth",
        juce::NormalisableRange<float>(0.0f, 40.0f, 0.1f), 12.0f,
        juce::AudioParameterFloatAttributes().withStringFromValueFunction([](float v, int) {
            return juce::String(gui::ParamText::db(v));
        })));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("floor", "Floor",
        juce::NormalisableRange<float>(-80.0f, -10.0f, 1.0f), -50.0f,
        juce::AudioParameterFloatAttributes().withStringFromValueFunction([](float v, int) {
            return juce::String(static_cast<int>(std::round(v))) + " dB";
        })));
    params.push_back(std::make_unique<juce::AudioParameterFloat>("quiet", "Quiet",
        juce::NormalisableRange<float>(-24.0f, 24.0f, 0.1f), 0.0f,
        juce::AudioParameterFloatAttributes().withStringFromValueFunction([](float v, int) {
            return (v > 0.05f ? "+" : "") + juce::String(gui::ParamText::db(v));
        })));

    return { params.begin(), params.end() };
}

bool BusCompressorProcessor::isBusesLayoutSupported(const BusesLayout& layouts) const {
    return layouts.getMainOutputChannelSet() == juce::AudioChannelSet::stereo()
        && layouts.getMainInputChannelSet() == juce::AudioChannelSet::stereo();
}

void BusCompressorProcessor::prepareToPlay(double sampleRate, int samplesPerBlock) {
    busChain.prepare(sampleRate, std::max(1, samplesPerBlock));
    const int stage = static_cast<int>((isNonRealtime() ? osRenderParam : osRealtimeParam)->load(std::memory_order_relaxed));
    lastReportedLatency = busChain.getLatencySamples(stage);
    reportedLatencyAtomic.store(lastReportedLatency, std::memory_order_relaxed);
    setLatencySamples(lastReportedLatency);
}

void BusCompressorProcessor::handleAsyncUpdate() {
    const int lat = pendingLatencySamples.load(std::memory_order_relaxed);
    reportedLatencyAtomic.store(lat, std::memory_order_relaxed);
    setLatencySamples(lat);
}

void BusCompressorProcessor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
    juce::ScopedNoDenormals noDenormals;

    const int stage = static_cast<int>((isNonRealtime() ? osRenderParam : osRealtimeParam)->load(std::memory_order_relaxed));
    const int lat = busChain.getLatencySamples(stage);
    if (lat != lastReportedLatency) {
        lastReportedLatency = lat;
        pendingLatencySamples.store(lat, std::memory_order_relaxed);
        triggerAsyncUpdate();
    }

    const bool useExtSc = extScParam->load(std::memory_order_relaxed) > 0.5f && getBusCount(true) > 1;
    auto scBus = useExtSc ? getBusBuffer(buffer, true, 1) : juce::AudioBuffer<float>();
    const bool hasExtSc = useExtSc && scBus.getNumChannels() >= 2;

    dsp::BusChainParams bp;
    bp.comp.thresholdDb = thresholdParam->load(std::memory_order_relaxed);
    bp.comp.ratio       = kRatios[std::clamp(static_cast<int>(ratioParam->load(std::memory_order_relaxed)), 0, 2)];
    bp.comp.attackMs    = kAttacks[std::clamp(static_cast<int>(attackParam->load(std::memory_order_relaxed)), 0, 5)];
    bp.comp.releaseSec  = kReleases[std::clamp(static_cast<int>(releaseParam->load(std::memory_order_relaxed)), 0, 3)];
    bp.comp.autoRelease = autoReleaseParam->load(std::memory_order_relaxed) > 0.5f;
    bp.comp.makeupDb    = makeupParam->load(std::memory_order_relaxed);
    bp.comp.autoMakeup  = autoMakeupParam->load(std::memory_order_relaxed) > 0.5f;
    bp.comp.rangeDb     = rangeParam->load(std::memory_order_relaxed);
    bp.comp.stereoLink  = stereoLinkParam->load(std::memory_order_relaxed) * 0.01f;
    bp.comp.scHpfHz     = scHpfParam->load(std::memory_order_relaxed);
    bp.comp.extSc       = hasExtSc;
    bp.osStage          = stage;
    bp.clipperOn        = clipperParam->load(std::memory_order_relaxed) > 0.5f;
    bp.mix01            = mixParam->load(std::memory_order_relaxed) * 0.01f;
    bp.outputTrimDb     = outputTrimParam->load(std::memory_order_relaxed);
    bp.bypass           = bypassParam->load(std::memory_order_relaxed) > 0.5f;
    bp.shapeMode        = shapeModeParam->load(std::memory_order_relaxed) > 0.5f;
    bp.envTimeMs        = envTimeParam->load(std::memory_order_relaxed);
    bp.depthDb          = depthParam->load(std::memory_order_relaxed);
    bp.floorDb          = floorParam->load(std::memory_order_relaxed);
    bp.quietDb          = quietParam->load(std::memory_order_relaxed);

    auto mainBus = getBusBuffer(buffer, true, 0);
    busChain.processBlock(mainBus,
                          hasExtSc ? scBus.getReadPointer(0) : nullptr,
                          hasExtSc ? scBus.getReadPointer(1) : nullptr,
                          bp);

    for (int ch = 0; ch < mainBus.getNumChannels(); ++ch) {
        auto* ptr = mainBus.getWritePointer(ch);
        for (int i = 0; i < mainBus.getNumSamples(); ++i)
            if (!std::isfinite(ptr[i])) ptr[i] = 0.0f;
    }
}

void BusCompressorProcessor::getStateInformation(juce::MemoryBlock& destData) {
    auto state = apvts.copyState();
    state.addChild(dsp::envelopeToValueTree(envelopeController.getMasterCopy()), -1, nullptr);
    std::unique_ptr<juce::XmlElement> xml(state.createXml());
    copyXmlToBinary(*xml, destData);
}

void BusCompressorProcessor::setStateInformation(const void* data, int sizeInBytes) {
    std::unique_ptr<juce::XmlElement> xml(getXmlFromBinary(data, sizeInBytes));
    if (xml && xml->hasTagName(apvts.state.getType())) {
        auto tree = juce::ValueTree::fromXml(*xml);
        dsp::restoreEnvelopesFromStateTree(tree, envelopeController);
        apvts.replaceState(tree);
    }
}

juce::AudioProcessorEditor* BusCompressorProcessor::createEditor() {
    return new BusCompressorEditor(*this);
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() {
    return new BusCompressorProcessor();
}
