#pragma once
#include <cmath>
#include <juce_gui_basics/juce_gui_basics.h>
#include "../DSP/EnvelopeController.h"
#include "../DSP/EnvelopeLane.h"
#include "EnvelopeGeometry.h"
#include "EnvelopeInteraction.h"
#include "LookAndFeel.h"

namespace gui {

class EnvelopeEditor : public juce::Component, private juce::Timer {
public:
    EnvelopeEditor(dsp::EnvelopeController& ctrl, const dsp::EnvelopeEngine& eng)
        : controller(ctrl), engine(eng) {
        const char* names[dsp::kNumEnvLanes] = { "ATK", "THR", "RAT", "REL", "MKP" };
        for (int i = 0; i < dsp::kNumEnvLanes; ++i) {
            laneTabs[i].setButtonText(names[i]);
            laneTabs[i].setClickingTogglesState(true);
            laneTabs[i].setRadioGroupId(101);
            laneTabs[i].onClick = [this, i] { activeLane = i; repaint(); };
            addAndMakeVisible(laneTabs[i]);

            enableToggles[i].setButtonText("ON");
            enableToggles[i].setClickingTogglesState(true);
            enableToggles[i].onClick = [this, i] {
                controller.setLaneEnabled(i, enableToggles[i].getToggleState());
                repaint();
            };
            addAndMakeVisible(enableToggles[i]);
        }
        laneTabs[0].setToggleState(true, juce::dontSendNotification);

        loopBox.addItemList({ "1 Bar", "2 Bars", "4 Bars", "8 Bars", "16 Bars" }, 1);
        loopBox.setSelectedId(3, juce::dontSendNotification);
        loopBox.onChange = [this] {
            const int bars[] = { 1, 2, 4, 8, 16 };
            controller.setLoopBars(bars[juce::jlimit(0, 4, loopBox.getSelectedId() - 1)]);
            repaint();
        };
        addAndMakeVisible(loopBox);

        gridBox.addItemList({ "Off", "Bar", "1/4", "1/8", "1/16" }, 1);
        gridBox.setSelectedId(3, juce::dontSendNotification);
        gridBox.onChange = [this] {
            const GridSnap snaps[] = { GridSnap::Off, GridSnap::Bar, GridSnap::Quarter, GridSnap::Eighth, GridSnap::Sixteenth };
            activeSnap = snaps[juce::jlimit(0, 4, gridBox.getSelectedId() - 1)];
        };
        addAndMakeVisible(gridBox);

        startTimerHz(30);
    }

    void resized() override {
        auto area = getLocalBounds().reduced(4);
        auto topBar = area.removeFromTop(24);
        for (int i = 0; i < dsp::kNumEnvLanes; ++i) {
            laneTabs[i].setBounds(topBar.removeFromLeft(44));
            enableToggles[i].setBounds(topBar.removeFromLeft(30));
            topBar.removeFromLeft(4);
        }
        gridBox.setBounds(topBar.removeFromRight(64));
        topBar.removeFromRight(4);
        loopBox.setBounds(topBar.removeFromRight(72));
        plotArea = area.withTrimmedTop(18).toFloat();
    }

    void paint(juce::Graphics& g) override {
        g.setColour(Palette::panelBg);
        g.fillRect(getLocalBounds());

        const auto snap = controller.getMasterCopy();
        const auto& lane = snap.lanes[activeLane];
        const int tsNum = engine.getTimeSigNum();
        const int tsDen = engine.getTimeSigDen();
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };

        // Bar/beat grid lines
        g.setColour(Palette::surface);
        for (int b = 1; b < snap.loopBars; ++b) {
            const float x = plotArea.getX() + (static_cast<float>(b) / static_cast<float>(snap.loopBars)) * plotArea.getWidth();
            g.drawVerticalLine(static_cast<int>(x), plotArea.getY(), plotArea.getBottom());
        }

        // Ruler
        g.setColour(Palette::textMuted);
        g.setFont(10.0f);
        for (int i = 0; i <= 4; ++i) {
            const float f = static_cast<float>(i) / 4.0f;
            const float x = plotArea.getX() + f * plotArea.getWidth();
            g.drawText(EnvelopeGeometry::formatBarBeat(f, snap.loopBars, tsNum, tsDen),
                       static_cast<int>(x - 16), static_cast<int>(plotArea.getY() - 16), 32, 14,
                       juce::Justification::centred, false);
        }

        // Live unit readout + clock indicator
        const float val01 = dsp::EnvelopeEngine::evaluateLane01(lane, playheadFrac);
        g.setColour(lane.enabled ? Palette::textPrimary : Palette::textMuted);
        g.drawText(formatLaneValue(activeLane, val01),
                   static_cast<int>(plotArea.getX() + 4), static_cast<int>(plotArea.getY() + 2), 90, 14,
                   juce::Justification::centredLeft, false);

        g.setColour(Palette::textMuted);
        g.drawText(engine.isUsingInternalClock() ? "INT CLOCK" : "HOST SYNC",
                   static_cast<int>(plotArea.getRight() - 80), static_cast<int>(plotArea.getY() - 16), 80, 14,
                   juce::Justification::centredRight, false);

        g.setColour(Palette::border);
        g.drawRect(plotArea, 1.0f);

        // Curve using EnvelopeEngine::evaluateLane01 (zero alloc: reuse curvePath)
        curvePath.clear();
        constexpr int kSteps = 128;
        for (int s = 0; s <= kSteps; ++s) {
            const float f = static_cast<float>(s) / static_cast<float>(kSteps);
            const float v = dsp::EnvelopeEngine::evaluateLane01(lane, f);
            const auto pt = EnvelopeGeometry::toPixel(f, v, r);
            if (s == 0) curvePath.startNewSubPath(pt.x, pt.y);
            else        curvePath.lineTo(pt.x, pt.y);
        }
        g.setColour(lane.enabled ? Palette::textPrimary : Palette::textMuted.withAlpha(0.45f));
        g.strokePath(curvePath, juce::PathStrokeType(1.5f));

        // Breakpoints (dimmed when disabled)
        for (int i = 0; i < lane.numPoints; ++i) {
            const auto pt = EnvelopeGeometry::toPixel(lane.points[i].fracPos, lane.points[i].value01, r);
            g.fillEllipse(pt.x - 3.5f, pt.y - 3.5f, 7.0f, 7.0f);
        }

        // Playhead
        const float px = plotArea.getX() + playheadFrac * plotArea.getWidth();
        g.setColour(Palette::meterHold);
        g.drawLine(px, plotArea.getY(), px, plotArea.getBottom(), 1.0f);
    }

    void mouseDown(const juce::MouseEvent& e) override {
        dragPointIdx = -1;
        auto snap = controller.getMasterCopy();
        auto& lane = snap.lanes[activeLane];
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        const PointF cur { e.position.x, e.position.y };

        if (e.mods.isRightButtonDown()) {
            if (EnvelopeInteraction::rightClickToggleCurve(lane, cur, r))
                controller.setLane(activeLane, lane);
            return;
        }
        dragPointIdx = EnvelopeInteraction::mouseDown(lane, cur, r);
        if (dragPointIdx >= 0)
            controller.setLane(activeLane, lane);
    }

    void mouseDrag(const juce::MouseEvent& e) override {
        if (dragPointIdx < 0) return;
        auto snap = controller.getMasterCopy();
        auto& lane = snap.lanes[activeLane];
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        EnvelopeInteraction::dragPoint(lane, dragPointIdx, { e.position.x, e.position.y }, r,
                                       snap.loopBars, engine.getTimeSigNum(), engine.getTimeSigDen(),
                                       activeSnap, e.mods.isAltDown(), e.mods.isShiftDown());
        controller.setLane(activeLane, lane);
    }

    void mouseUp(const juce::MouseEvent&) override {
        dragPointIdx = -1;
    }

    void mouseDoubleClick(const juce::MouseEvent& e) override {
        auto snap = controller.getMasterCopy();
        auto& lane = snap.lanes[activeLane];
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        if (EnvelopeInteraction::doubleClickRemove(lane, { e.position.x, e.position.y }, r))
            controller.setLane(activeLane, lane);
    }

private:
    static juce::String formatLaneValue(int laneIdx, float v01) {
        switch (laneIdx) {
            case dsp::kEnvAttack:    return juce::String(0.1f * std::pow(300.0f, v01), 2) + " ms";
            case dsp::kEnvThreshold: return juce::String(-40.0f + 40.0f * v01, 1) + " dB";
            case dsp::kEnvRatio:     return juce::String(2.0f * std::pow(5.0f, v01), 2) + ":1";
            case dsp::kEnvRelease:   return juce::String(0.1f * std::pow(12.0f, v01), 2) + " s";
            case dsp::kEnvMakeup:    return juce::String(40.0f * v01, 1) + " dB";
            default:                 return {};
        }
    }

    void timerCallback() override {
        playheadFrac = engine.getPlayheadFrac();
        const auto snap = controller.getMasterCopy();
        for (int i = 0; i < dsp::kNumEnvLanes; ++i) {
            if (enableToggles[i].getToggleState() != snap.lanes[i].enabled)
                enableToggles[i].setToggleState(snap.lanes[i].enabled, juce::dontSendNotification);
        }
        const int bars[] = { 1, 2, 4, 8, 16 };
        for (int idx = 0; idx < 5; ++idx) {
            if (bars[idx] == snap.loopBars && loopBox.getSelectedId() != idx + 1)
                loopBox.setSelectedId(idx + 1, juce::dontSendNotification);
        }
        repaint();
    }

    dsp::EnvelopeController& controller;
    const dsp::EnvelopeEngine& engine;
    juce::TextButton laneTabs[dsp::kNumEnvLanes];
    juce::TextButton enableToggles[dsp::kNumEnvLanes];
    juce::ComboBox loopBox, gridBox;
    juce::Rectangle<float> plotArea;
    juce::Path curvePath;
    int activeLane = 0;
    int dragPointIdx = -1;
    float playheadFrac = 0.0f;
    GridSnap activeSnap = GridSnap::Quarter;
};

} // namespace gui
