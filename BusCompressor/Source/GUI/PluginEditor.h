#pragma once
#include <juce_gui_basics/juce_gui_basics.h>
#include "../PluginProcessor.h"
#include "LookAndFeel.h"
#include "LayoutMath.h"
#include "MeterComponent.h"
#include "EnvelopeEditor.h"

class BusCompressorEditor : public juce::AudioProcessorEditor, private juce::Timer {
public:
    explicit BusCompressorEditor(BusCompressorProcessor& p);
    ~BusCompressorEditor() override;

    void paint(juce::Graphics&) override;
    void resized() override;

private:
    void timerCallback() override;
    void setupKnob(juce::Slider& s, juce::Label& l, const juce::String& name);

    BusCompressorProcessor& processor;
    gui::UtilitarianLookAndFeel lnf;

    juce::Label titleLbl { {}, "BUS COMPRESSOR" }, qualityLatLbl;
    juce::TextButton bypassBtn { "BYPASS" }, extScBtn { "EXT SC" }, clipperBtn { "CLIP" };
    juce::TextButton autoRelBtn { "AUTO REL" }, autoMkpBtn { "AUTO MKP" }, shapeModeBtn { "SHAPE" };
    juce::ComboBox osRtBox, osRenderBox;

    juce::Slider thrSlider, ratioSlider, atkSlider, relSlider, mkpSlider, rngSlider;
    juce::Slider linkSlider, hpfSlider, mixSlider, trimSlider;
    juce::Slider envTimeSlider, depthSlider, floorSlider, quietSlider;

    juce::Label thrLbl, ratioLbl, atkLbl, relLbl, mkpLbl, rngLbl;
    juce::Label linkLbl, hpfLbl, mixLbl, trimLbl;
    juce::Label envTimeLbl, depthLbl, floorLbl, quietLbl;
    juce::Label inMeterLbl { {}, "IN" }, grMeterLbl { {}, "GR" }, outMeterLbl { {}, "OUT" };

    using SliderAtt = juce::AudioProcessorValueTreeState::SliderAttachment;
    using ButtonAtt = juce::AudioProcessorValueTreeState::ButtonAttachment;
    using ComboAtt  = juce::AudioProcessorValueTreeState::ComboBoxAttachment;

    std::unique_ptr<ButtonAtt> bypassAtt, extScAtt, clipperAtt, autoRelAtt, autoMkpAtt, shapeModeAtt;
    std::unique_ptr<ComboAtt>  osRtAtt, osRenderAtt;
    std::unique_ptr<SliderAtt> thrAtt, ratioAtt, atkAtt, relAtt, mkpAtt, rngAtt;
    std::unique_ptr<SliderAtt> linkAtt, hpfAtt, mixAtt, trimAtt;
    std::unique_ptr<SliderAtt> envTimeAtt, depthAtt, floorAtt, quietAtt;

    gui::MeterComponent meterIn, meterGr, meterOut;
    gui::EnvelopeEditor envelopeEditor;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(BusCompressorEditor)
};
