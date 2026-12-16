#pragma once
#include <juce_gui_basics/juce_gui_basics.h>
#include "../DSP/Meter.h"
#include "MeterScale.h"
#include "LookAndFeel.h"

namespace gui {

class MeterComponent : public juce::Component, private juce::Timer {
public:
    MeterComponent(const dsp::Meter* levelMeter,
                   const dsp::GainReductionMeter* grMeter,
                   MeterScale::Mode m)
        : levelSrc(levelMeter), grSrc(grMeter), scale(m), mode(m) {
        startTimerHz(30);
    }

    std::function<void()> onClipReset;

    void resized() override {
        tickPath.clear();
        cachedLabels.clear();

        const auto bounds = getLocalBounds().toFloat();
        const float clipH = (mode == MeterScale::Mode::LevelDb) ? 10.0f : 0.0f;
        const auto barArea = bounds.withTrimmedTop(clipH + 2.0f).withTrimmedRight(24.0f).reduced(2.0f);

        for (const auto& t : scale.getTicks()) {
            const float y = barArea.getBottom() - barArea.getHeight() * t.norm01;
            tickPath.startNewSubPath(barArea.getRight() + 1.0f, y);
            tickPath.lineTo(barArea.getRight() + 4.0f, y);
            cachedLabels.push_back({ y, juce::String(t.label) });
        }
    }

    void paint(juce::Graphics& g) override {
        const auto bounds = getLocalBounds().toFloat();
        g.setColour(Palette::panelBg);
        g.fillRect(bounds);

        const float clipH = (mode == MeterScale::Mode::LevelDb) ? 10.0f : 0.0f;
        const auto barArea = bounds.withTrimmedTop(clipH + 2.0f).withTrimmedRight(24.0f).reduced(2.0f);

        if (mode == MeterScale::Mode::LevelDb) {
            g.setColour(clipped ? Palette::clipLit : Palette::clipDim);
            g.fillRect(barArea.withY(bounds.getY() + 1.0f).withHeight(clipH));

            const float rmsH  = barArea.getHeight() * scale.dbToNorm(rmsDb);
            const float peakH = barArea.getHeight() * scale.dbToNorm(peakDb);
            const float holdY = barArea.getBottom() - barArea.getHeight() * scale.dbToNorm(holdDb);

            g.setColour(Palette::meterPeak);
            g.fillRect(barArea.withTop(barArea.getBottom() - peakH));
            g.setColour(Palette::meterRms);
            g.fillRect(barArea.withTop(barArea.getBottom() - rmsH));
            g.setColour(Palette::meterHold);
            g.fillRect(barArea.getX(), holdY, barArea.getWidth(), 1.5f);
        } else {
            const float grNorm = 1.0f - scale.dbToNorm(-grDb);
            const float grH = barArea.getHeight() * grNorm;
            g.setColour(Palette::meterGr);
            g.fillRect(barArea.withHeight(grH));
        }

        g.setColour(Palette::border);
        g.drawRect(barArea, 1.0f);
        g.strokePath(tickPath, juce::PathStrokeType(1.0f));

        g.setColour(Palette::textMuted);
        g.setFont(10.0f);
        for (const auto& lbl : cachedLabels) {
            g.drawText(lbl.text,
                       static_cast<int>(barArea.getRight() + 5.0f),
                       static_cast<int>(lbl.y - 6.0f),
                       20, 12, juce::Justification::centredLeft, false);
        }
    }

    void mouseDown(const juce::MouseEvent& e) override {
        if (mode == MeterScale::Mode::LevelDb && e.position.y <= 12.0f && onClipReset) {
            onClipReset();
            clipped = false;
            repaint();
        }
    }

private:
    struct CachedLabel {
        float y = 0.0f;
        juce::String text;
    };

    void timerCallback() override {
        if (mode == MeterScale::Mode::LevelDb && levelSrc != nullptr) {
            peakDb  = levelSrc->getPeakDb();
            rmsDb   = levelSrc->getRmsDb();
            holdDb  = levelSrc->getPeakHoldDb();
            clipped = levelSrc->hasClipped();
        } else if (mode == MeterScale::Mode::GainReductionDb && grSrc != nullptr) {
            grDb = grSrc->getGrDb();
        }
        repaint();
    }

    const dsp::Meter* levelSrc = nullptr;
    const dsp::GainReductionMeter* grSrc = nullptr;
    MeterScale scale;
    MeterScale::Mode mode;
    juce::Path tickPath;
    std::vector<CachedLabel> cachedLabels;
    float peakDb = -60.0f, rmsDb = -60.0f, holdDb = -60.0f, grDb = 0.0f;
    bool clipped = false;
};

} // namespace gui
