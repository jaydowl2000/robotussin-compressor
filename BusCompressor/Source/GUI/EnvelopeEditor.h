#pragma once
#include <cmath>
#include <juce_gui_basics/juce_gui_basics.h>
#include "../DSP/EnvelopeController.h"
#include "../DSP/EnvelopeLane.h"
#include "../DSP/EnvelopeMapping.h"
#include "EnvelopeGeometry.h"
#include "EnvelopeInteraction.h"
#include "LookAndFeel.h"

namespace gui {

class EnvelopeEditor : public juce::Component, private juce::Timer {
public:
    EnvelopeEditor(dsp::EnvelopeController& ctrl, const dsp::ShapeEnvelopeEngine& eng)
        : controller(ctrl), engine(eng) {
        startTimerHz(30);
    }

    void setDisplayParams(bool isShapeMode, float envTimeMs, float depthDb) {
        if (shapeMode != isShapeMode || std::abs(currentEnvTimeMs - envTimeMs) > 0.05f || std::abs(currentDepthDb - depthDb) > 0.05f) {
            shapeMode = isShapeMode;
            currentEnvTimeMs = envTimeMs;
            currentDepthDb = depthDb;
            repaint();
        }
    }

    void resized() override {
        plotArea = getLocalBounds().toFloat().reduced(8.0f).withTrimmedLeft(44.0f).withTrimmedBottom(20.0f).withTrimmedTop(18.0f);
    }

    void paint(juce::Graphics& g) override {
        g.setColour(Palette::panelBg);
        g.fillRect(getLocalBounds());

        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        const auto lane = controller.getMasterCopy();

        // Axes ticks
        g.setFont(10.0f);
        g.setColour(Palette::textMuted);
        for (const auto& t : EnvelopeGeometry::makeTimeTicks(currentEnvTimeMs)) {
            const float x = plotArea.getX() + t.norm01 * plotArea.getWidth();
            g.drawVerticalLine(static_cast<int>(x), plotArea.getY(), plotArea.getBottom());
            g.drawText(t.label, static_cast<int>(x - 24), static_cast<int>(plotArea.getBottom() + 2), 48, 14, juce::Justification::centred, false);
        }
        for (const auto& t : EnvelopeGeometry::makeDbTicks(currentDepthDb)) {
            const float y = plotArea.getBottom() - t.norm01 * plotArea.getHeight();
            g.drawHorizontalLine(static_cast<int>(y), plotArea.getX(), plotArea.getRight());
            g.drawText(t.label, 2, static_cast<int>(y - 7), 44, 14, juce::Justification::centredRight, false);
        }

        // Live gain readout
        g.setColour(shapeMode ? Palette::textPrimary : Palette::textMuted);
        g.drawText(dsp::EnvelopeMapping::formatGainDb(lastGainDb),
                   static_cast<int>(plotArea.getRight() - 80), 2, 78, 14, juce::Justification::centredRight, false);

        g.setColour(Palette::border);
        g.drawRect(plotArea, 1.0f);

        // Curve
        curvePath.clear();
        constexpr int kSteps = 128;
        for (int s = 0; s <= kSteps; ++s) {
            const float f = static_cast<float>(s) / static_cast<float>(kSteps);
            const float v = dsp::ShapeEnvelopeEngine::evaluate01(lane, f);
            const auto pt = EnvelopeGeometry::toPixel(f, v, r);
            if (s == 0) curvePath.startNewSubPath(pt.x, pt.y);
            else        curvePath.lineTo(pt.x, pt.y);
        }
        g.setColour(shapeMode ? Palette::textPrimary : Palette::textMuted.withAlpha(0.35f));
        g.strokePath(curvePath, juce::PathStrokeType(1.5f));

        for (int i = 0; i < lane.numPoints; ++i) {
            const auto pt = EnvelopeGeometry::toPixel(lane.points[i].fracPos, lane.points[i].value01, r);
            g.fillEllipse(pt.x - 3.5f, pt.y - 3.5f, 7.0f, 7.0f);
        }

        if (lastCurvePos >= 0.0f) {
            const float mx = plotArea.getX() + std::clamp(lastCurvePos, 0.0f, 1.0f) * plotArea.getWidth();
            g.setColour(Palette::meterHold);
            g.drawLine(mx, plotArea.getY(), mx, plotArea.getBottom(), 1.2f);
        }

        if (!shapeMode) {
            g.setColour(Palette::textMuted);
            g.setFont(12.0f);
            g.drawText("Switch to Shape mode to draw the volume curve", plotArea.toNearestInt(), juce::Justification::centred, false);
        }
    }

    void mouseDown(const juce::MouseEvent& e) override {
        dragIdx = -1;
        if (!shapeMode) return;
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        const PointF cur { e.position.x, e.position.y };
        auto lane = controller.getMasterCopy();

        if (e.mods.isRightButtonDown() || e.mods.isAltDown()) {
            if (EnvelopeInteraction::removePointAt(lane, cur, r)) {
                controller.setLane(lane);
                repaint();
            }
            return;
        }
        dragIdx = EnvelopeInteraction::mouseDownSelect(lane, cur, r);
    }

    void mouseDrag(const juce::MouseEvent& e) override {
        if (!shapeMode || dragIdx < 0) return;
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        auto lane = controller.getMasterCopy();
        EnvelopeInteraction::dragPoint(lane, dragIdx, { e.position.x, e.position.y }, r);
        controller.setLane(lane);
        repaint();
    }

    void mouseUp(const juce::MouseEvent&) override { dragIdx = -1; }

    void mouseDoubleClick(const juce::MouseEvent& e) override {
        if (!shapeMode) return;
        const RectF r { plotArea.getX(), plotArea.getY(), plotArea.getWidth(), plotArea.getHeight() };
        auto lane = controller.getMasterCopy();
        if (EnvelopeInteraction::doubleClickAdd(lane, { e.position.x, e.position.y }, r) >= 0) {
            controller.setLane(lane);
            repaint();
        }
    }

private:
    void timerCallback() override {
        const float pos = engine.getCurvePos();
        const float gdb = engine.getCurrentGainDb();
        if (std::abs(pos - lastCurvePos) > 1e-4f || std::abs(gdb - lastGainDb) > 0.02f) {
            lastCurvePos = pos;
            lastGainDb = gdb;
            repaint();
        }
    }

    dsp::EnvelopeController& controller;
    const dsp::ShapeEnvelopeEngine& engine;
    juce::Rectangle<float> plotArea;
    juce::Path curvePath;
    bool shapeMode = false;
    float currentEnvTimeMs = 200.0f;
    float currentDepthDb = 12.0f;
    float lastCurvePos = -1.0f;
    float lastGainDb = 0.0f;
    int dragIdx = -1;
};

} // namespace gui
