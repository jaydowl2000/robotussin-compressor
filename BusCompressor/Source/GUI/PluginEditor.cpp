// Source/GUI/PluginEditor.cpp
#include "PluginEditor.h"

BusCompressorEditor::BusCompressorEditor(BusCompressorProcessor& p)
    : AudioProcessorEditor(&p),
      processor(p),
      meterIn(&p.getInputMeter(), nullptr, gui::MeterScale::Mode::LevelDb),
      meterGr(nullptr, &p.getGrMeter(), gui::MeterScale::Mode::GainReductionDb),
      meterOut(&p.getOutputMeter(), nullptr, gui::MeterScale::Mode::LevelDb),
      envelopeEditor(p.getEnvelopeController(), p.getShapeEngine()) {
    setLookAndFeel(&lnf);
    setResizable(true, true);
    setResizeLimits(gui::LayoutMath::kMinWidth, gui::LayoutMath::kMinHeight, 1800, 1120);
    setSize(gui::LayoutMath::kMinWidth, gui::LayoutMath::kMinHeight);

    addAndMakeVisible(titleLbl);
    addAndMakeVisible(qualityLatLbl);

    for (auto* b : { &bypassBtn, &extScBtn, &clipperBtn, &autoRelBtn, &autoMkpBtn, &shapeModeBtn }) {
        b->setClickingTogglesState(true);
        addAndMakeVisible(b);
    }
    osRtBox.addItemList({ "RT: Off", "RT: 2x", "RT: 4x", "RT: 8x", "RT: 16x" }, 1);
    osRenderBox.addItemList({ "Render: Off", "Render: 2x", "Render: 4x", "Render: 8x", "Render: 16x" }, 1);
    addAndMakeVisible(osRtBox);
    addAndMakeVisible(osRenderBox);

    setupKnob(thrSlider,     thrLbl,     "THRESHOLD");
    setupKnob(ratioSlider,   ratioLbl,   "RATIO");
    setupKnob(atkSlider,     atkLbl,     "ATTACK");
    setupKnob(relSlider,     relLbl,     "RELEASE");
    setupKnob(mkpSlider,     mkpLbl,     "MAKEUP");
    setupKnob(rngSlider,     rngLbl,     "RANGE");
    setupKnob(linkSlider,    linkLbl,    "STEREO LINK");
    setupKnob(hpfSlider,     hpfLbl,     "SC HPF");
    setupKnob(mixSlider,     mixLbl,     "MIX");
    setupKnob(trimSlider,    trimLbl,    "OUT TRIM");
    setupKnob(envTimeSlider, envTimeLbl, "ENV TIME");
    setupKnob(depthSlider,   depthLbl,   "DEPTH");
    setupKnob(floorSlider,   floorLbl,   "FLOOR");
    setupKnob(quietSlider,   quietLbl,   "QUIET");

    bypassAtt    = std::make_unique<ButtonAtt>(p.apvts, "bypass", bypassBtn);
    extScAtt     = std::make_unique<ButtonAtt>(p.apvts, "extSc", extScBtn);
    clipperAtt   = std::make_unique<ButtonAtt>(p.apvts, "clipper", clipperBtn);
    autoRelAtt   = std::make_unique<ButtonAtt>(p.apvts, "autoRelease", autoRelBtn);
    autoMkpAtt   = std::make_unique<ButtonAtt>(p.apvts, "autoMakeup", autoMkpBtn);
    shapeModeAtt = std::make_unique<ButtonAtt>(p.apvts, "shapeMode", shapeModeBtn);
    osRtAtt      = std::make_unique<ComboAtt>(p.apvts, "osRealtime", osRtBox);
    osRenderAtt  = std::make_unique<ComboAtt>(p.apvts, "osRender", osRenderBox);

    thrAtt     = std::make_unique<SliderAtt>(p.apvts, "threshold", thrSlider);
    ratioAtt   = std::make_unique<SliderAtt>(p.apvts, "ratio", ratioSlider);
    atkAtt     = std::make_unique<SliderAtt>(p.apvts, "attack", atkSlider);
    relAtt     = std::make_unique<SliderAtt>(p.apvts, "release", relSlider);
    mkpAtt     = std::make_unique<SliderAtt>(p.apvts, "makeup", mkpSlider);
    rngAtt     = std::make_unique<SliderAtt>(p.apvts, "range", rngSlider);
    linkAtt    = std::make_unique<SliderAtt>(p.apvts, "stereoLink", linkSlider);
    hpfAtt     = std::make_unique<SliderAtt>(p.apvts, "scHpf", hpfSlider);
    mixAtt     = std::make_unique<SliderAtt>(p.apvts, "mix", mixSlider);
    trimAtt    = std::make_unique<SliderAtt>(p.apvts, "outputTrim", trimSlider);
    envTimeAtt = std::make_unique<SliderAtt>(p.apvts, "envTime", envTimeSlider);
    depthAtt   = std::make_unique<SliderAtt>(p.apvts, "depth", depthSlider);
    floorAtt   = std::make_unique<SliderAtt>(p.apvts, "floor", floorSlider);
    quietAtt   = std::make_unique<SliderAtt>(p.apvts, "quiet", quietSlider);

    meterIn.onClipReset  = [this] { processor.resetClipIndicators(); };
    meterOut.onClipReset = [this] { processor.resetClipIndicators(); };
    addAndMakeVisible(meterIn);
    addAndMakeVisible(meterGr);
    addAndMakeVisible(meterOut);
    for (auto* ml : { &inMeterLbl, &grMeterLbl, &outMeterLbl }) {
        ml->setJustificationType(juce::Justification::centred);
        addAndMakeVisible(ml);
    }
    addAndMakeVisible(envelopeEditor);
    startTimerHz(30);
}

BusCompressorEditor::~BusCompressorEditor() { setLookAndFeel(nullptr); }

void BusCompressorEditor::setupKnob(juce::Slider& s, juce::Label& l, const juce::String& name) {
    s.setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
    s.setTextBoxStyle(juce::Slider::TextBoxBelow, false, 68, 16);
    addAndMakeVisible(s);
    l.setText(name, juce::dontSendNotification);
    l.setJustificationType(juce::Justification::centred);
    addAndMakeVisible(l);
}

void BusCompressorEditor::paint(juce::Graphics& g) { g.fillAll(gui::Palette::bgDark); }

void BusCompressorEditor::resized() {
    const auto layout = gui::LayoutMath::compute(getWidth(), getHeight());
    auto hdr = juce::Rectangle<int>(static_cast<int>(layout.header.x), static_cast<int>(layout.header.y),
                                    static_cast<int>(layout.header.w), static_cast<int>(layout.header.h));
    titleLbl.setBounds(hdr.removeFromLeft(124));
    shapeModeBtn.setBounds(hdr.removeFromLeft(66).reduced(2));
    bypassBtn.setBounds(hdr.removeFromLeft(66).reduced(2));
    extScBtn.setBounds(hdr.removeFromLeft(64).reduced(2));
    clipperBtn.setBounds(hdr.removeFromLeft(54).reduced(2));
    autoRelBtn.setBounds(hdr.removeFromLeft(74).reduced(2));
    autoMkpBtn.setBounds(hdr.removeFromLeft(74).reduced(2));
    osRenderBox.setBounds(hdr.removeFromRight(102).reduced(2));
    osRtBox.setBounds(hdr.removeFromRight(92).reduced(2));
    qualityLatLbl.setBounds(hdr);

    auto placeKnob = [&](int cellIdx, juce::Slider& s, juce::Label& l) {
        const auto& c = layout.knobCells[static_cast<size_t>(cellIdx)];
        auto r = juce::Rectangle<int>(static_cast<int>(c.x), static_cast<int>(c.y),
                                      static_cast<int>(c.w), static_cast<int>(c.h));
        l.setBounds(r.removeFromTop(16));
        s.setBounds(r);
    };
    placeKnob(0,  thrSlider,     thrLbl);
    placeKnob(1,  ratioSlider,   ratioLbl);
    placeKnob(2,  atkSlider,     atkLbl);
    placeKnob(3,  relSlider,     relLbl);
    placeKnob(4,  mkpSlider,     mkpLbl);
    placeKnob(5,  rngSlider,     rngLbl);
    placeKnob(6,  linkSlider,    linkLbl);
    placeKnob(7,  hpfSlider,     hpfLbl);
    placeKnob(8,  mixSlider,     mixLbl);
    placeKnob(9,  trimSlider,    trimLbl);
    placeKnob(10, envTimeSlider, envTimeLbl);
    placeKnob(11, depthSlider,   depthLbl);
    placeKnob(12, floorSlider,   floorLbl);
    placeKnob(13, quietSlider,   quietLbl);

    auto placeMeter = [](const gui::RectF& m, juce::Label& lbl, gui::MeterComponent& comp) {
        auto r = juce::Rectangle<int>(static_cast<int>(m.x), static_cast<int>(m.y),
                                      static_cast<int>(m.w), static_cast<int>(m.h));
        lbl.setBounds(r.removeFromTop(14));
        comp.setBounds(r);
    };
    placeMeter(layout.meterIn,  inMeterLbl,  meterIn);
    placeMeter(layout.meterGr,  grMeterLbl,  meterGr);
    placeMeter(layout.meterOut, outMeterLbl, meterOut);

    envelopeEditor.setBounds(static_cast<int>(layout.envelopePanel.x), static_cast<int>(layout.envelopePanel.y),
                             static_cast<int>(layout.envelopePanel.w), static_cast<int>(layout.envelopePanel.h));
}

void BusCompressorEditor::timerCallback() {
    qualityLatLbl.setText(osRtBox.getText() + " | " + juce::String(processor.getReportedLatencySamples()) + " smp",
                          juce::dontSendNotification);

    const bool shape = shapeModeBtn.getToggleState();
    auto setDim = [](juce::Component& c, bool dim) {
        c.setAlpha(dim ? 0.40f : 1.0f);
        c.setEnabled(!dim);
    };
    setDim(ratioSlider, shape);
    setDim(atkSlider,   shape);
    setDim(relSlider,   shape || autoRelBtn.getToggleState());
    setDim(autoRelBtn,  shape);
    setDim(mkpSlider,   autoMkpBtn.getToggleState() && !shape); // auto makeup is off in Shape mode

    envelopeEditor.setDisplayParams(shape,
                                    static_cast<float>(envTimeSlider.getValue()),
                                    static_cast<float>(depthSlider.getValue()));
}
