#pragma once
#include <juce_gui_basics/juce_gui_basics.h>

namespace gui {

struct Palette {
    static inline const juce::Colour bgDark       { 0xff161616 };
    static inline const juce::Colour panelBg      { 0xff202020 };
    static inline const juce::Colour surface      { 0xff2a2a2a };
    static inline const juce::Colour border       { 0xff3c3c3c };
    static inline const juce::Colour textPrimary  { 0xffe4e4e4 };
    static inline const juce::Colour textMuted    { 0xff8e8e8e };
    static inline const juce::Colour meterRms     { 0xff9a9a9a };
    static inline const juce::Colour meterPeak    { 0xffd0d0d0 };
    static inline const juce::Colour meterHold    { 0xffffffff };
    static inline const juce::Colour meterGr      { 0xffb8b8b8 };
    static inline const juce::Colour clipLit      { 0xffffffff };
    static inline const juce::Colour clipDim      { 0xff333333 };
};

class UtilitarianLookAndFeel : public juce::LookAndFeel_V4 {
public:
    UtilitarianLookAndFeel() {
        setColour(juce::ResizableWindow::backgroundColourId, Palette::bgDark);
        setColour(juce::Label::textColourId, Palette::textPrimary);
        setColour(juce::TextButton::buttonColourId, Palette::surface);
        setColour(juce::TextButton::textColourOffId, Palette::textPrimary);
        setColour(juce::TextButton::buttonOnColourId, Palette::textPrimary);
        setColour(juce::TextButton::textColourOnId, Palette::bgDark);
    }

    juce::Font getLabelFont(juce::Label&) override {
        return juce::Font(juce::FontOptions(12.0f));
    }

    void drawRotarySlider(juce::Graphics& g, int x, int y, int w, int h,
                          float sliderPos, float startAngle, float endAngle,
                          juce::Slider&) override {
        const float radius = static_cast<float>(juce::jmin(w, h)) * 0.42f;
        const float cx = static_cast<float>(x) + static_cast<float>(w) * 0.5f;
        const float cy = static_cast<float>(y) + static_cast<float>(h) * 0.5f;
        const float angle = startAngle + sliderPos * (endAngle - startAngle);

        g.setColour(Palette::surface);
        g.fillEllipse(cx - radius, cy - radius, radius * 2.0f, radius * 2.0f);
        g.setColour(Palette::border);
        g.drawEllipse(cx - radius, cy - radius, radius * 2.0f, radius * 2.0f, 1.2f);

        juce::Path p;
        p.addRectangle(-1.2f, -radius * 0.85f, 2.4f, radius * 0.45f);
        p.applyTransform(juce::AffineTransform::rotation(angle).translated(cx, cy));
        g.setColour(Palette::textPrimary);
        g.fillPath(p);
    }
};

} // namespace gui
