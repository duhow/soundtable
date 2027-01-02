#include "MainComponent_ModulePanelSequencer.h"

#include <algorithm>

namespace {

using soundtable::SequencerModule;

constexpr float kBarSpacing = 1.0F;

// The bars have no track background: only the value column is
// coloured, white when the step is selected on the module's outer
// circle and grey otherwise.
const juce::Colour kSelectedValue = juce::Colours::white.withAlpha(0.85F);
const juce::Colour kUnselectedValue =
    juce::Colour::fromRGB(0x6E, 0x6E, 0x6E).withAlpha(0.85F);

}  // namespace

SequencerBarsGeometry computeSequencerBarsGeometry(
    const juce::Rectangle<float>& panelBounds)
{
    SequencerBarsGeometry geom{};

    const float barW =
        (panelBounds.getWidth() -
             kBarSpacing *
                 static_cast<float>(kSequencerPanelBars - 1)) /
        static_cast<float>(kSequencerPanelBars);

    for (int i = 0; i < kSequencerPanelBars; ++i) {
        geom.bars[static_cast<std::size_t>(i)] = juce::Rectangle<float>(
            panelBounds.getX() +
                (barW + kBarSpacing) * static_cast<float>(i),
            panelBounds.getY(), barW, panelBounds.getHeight());
    }
    return geom;
}

int hitTestSequencerBars(const SequencerBarsGeometry& geom,
                         const juce::Point<float> localPos)
{
    for (int i = 0; i < kSequencerPanelBars; ++i) {
        if (geom.bars[static_cast<std::size_t>(i)].contains(localPos)) {
            return i;
        }
    }
    return -1;
}

void applySequencerBarDrag(SequencerModule& module,
                           const SequencerPanelKind kind,
                           const int stepIndex,
                           const juce::Point<float> localPos,
                           const juce::Rectangle<float>& bar)
{
    if (stepIndex < 0 || stepIndex >= kSequencerPanelBars) {
        return;
    }

    if (kind == SequencerPanelKind::kPitch) {
        // Bipolar slide: the value runs from the centre to the top
        // (+12) or to the bottom (-12), snapped to whole semitones.
        const float halfH = bar.getHeight() * 0.5F;
        if (halfH <= 0.0F) {
            return;
        }
        const float delta =
            (bar.getCentreY() - localPos.y) / halfH;
        const int semitones =
            std::clamp(juce::roundToInt(delta * 12.0F), -12, 12);
        module.set_step_pitch_offset(stepIndex, semitones);
        return;
    }

    // Volume fills from the bottom edge.
    const float v = juce::jlimit(
        0.0F, 1.0F,
        (bar.getBottom() - localPos.y) /
            std::max(1.0F, bar.getHeight()));
    module.set_step_velocity(stepIndex, v);
}

void paintSequencerBarsView(juce::Graphics& g,
                            const juce::Rectangle<float>& panelBounds,
                            const soundtable::SequencerModule& module,
                            const SequencerPanelKind kind)
{
    const auto geom = computeSequencerBarsGeometry(panelBounds);

    if (kind == SequencerPanelKind::kPitch) {
        // Bipolar slide from the centre: up for positive offsets,
        // down for negative. A flat 0 would draw nothing, so the
        // zero position renders as a +0.5 stub to stay visible.
        for (int i = 0; i < kSequencerPanelBars; ++i) {
            const auto& bar =
                geom.bars[static_cast<std::size_t>(i)];
            const int offset = module.step_pitch_offset(i);
            const float drawnOffset =
                offset == 0 ? 0.5F : static_cast<float>(offset);
            const float y =
                bar.getCentreY() -
                (drawnOffset / 12.0F) * bar.getHeight() * 0.5F;
            const juce::Rectangle<float> fill(
                bar.getX(), std::min(bar.getCentreY(), y),
                bar.getWidth(), std::fabs(y - bar.getCentreY()));
            if (fill.getHeight() > 0.5F) {
                g.setColour(module.step_enabled(i) ? kSelectedValue
                                                   : kUnselectedValue);
                g.fillRoundedRectangle(fill, 1.0F);
            }
        }
        return;
    }

    for (int i = 0; i < kSequencerPanelBars; ++i) {
        const auto& bar = geom.bars[static_cast<std::size_t>(i)];
        const float v = module.step_velocity(i);
        const float y = bar.getBottom() -
                        v * bar.getHeight();
        const juce::Rectangle<float> fill(
            bar.getX(), y, bar.getWidth(),
            bar.getHeight() - (y - bar.getY()));
        if (fill.getHeight() > 0.5F) {
            g.setColour(module.step_enabled(i) ? kSelectedValue
                                               : kUnselectedValue);
            g.fillRoundedRectangle(fill, 1.0F);
        }
    }
}