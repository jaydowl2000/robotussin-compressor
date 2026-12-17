#pragma once
#include <algorithm>
#include <vector>
#include "EnvelopeGeometry.h"

namespace gui {

struct EditorLayout {
    RectF header;
    RectF meterIn;
    RectF meterGr;
    RectF meterOut;
    std::vector<RectF> knobCells; // 12 cells (6x2)
    RectF envelopePanel;
};

class LayoutMath {
public:
    static constexpr int kMinWidth  = 900;
    static constexpr int kMinHeight = 560;

    static EditorLayout compute(int width, int height) {
        const float w = static_cast<float>(std::max(kMinWidth, width));
        const float h = static_cast<float>(std::max(kMinHeight, height));
        const float pad = 8.0f;

        EditorLayout l;
        const float headerH = 36.0f;
        l.header = { pad, pad, w - 2.0f * pad, headerH };

        const float envH = std::max(180.0f, (h - headerH - 4.0f * pad) * 0.42f);
        const float midY = l.header.y + l.header.h + pad;
        const float midH = h - midY - envH - 2.0f * pad;

        const float meterW = 44.0f;
        const float metersTotalW = 3.0f * meterW + 2.0f * pad;
        const float gridW = w - metersTotalW - 3.0f * pad;

        // 6x2 knob grid
        const int cols = 5, rows = 2;
        const float cellW = gridW / static_cast<float>(cols);
        const float cellH = midH / static_cast<float>(rows);
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                l.knobCells.push_back({
                    pad + static_cast<float>(c) * cellW,
                    midY + static_cast<float>(r) * cellH,
                    cellW - 4.0f,
                    cellH - 4.0f
                });
            }
        }

        const float mx = pad + gridW + pad;
        l.meterIn  = { mx, midY, meterW, midH };
        l.meterGr  = { mx + meterW + pad, midY, meterW, midH };
        l.meterOut = { mx + 2.0f * (meterW + pad), midY, meterW, midH };

        l.envelopePanel = { pad, midY + midH + pad, w - 2.0f * pad, envH };
        return l;
    }

    static bool overlaps(const RectF& a, const RectF& b) noexcept {
        return a.x < b.x + b.w && a.x + a.w > b.x &&
               a.y < b.y + b.h && a.y + a.h > b.y;
    }
};

} // namespace gui
