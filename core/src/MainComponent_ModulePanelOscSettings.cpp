#include "MainComponent_ModulePanelOscSettings.h"

#include <algorithm>

#include "MainComponent_PanelWidgets.h"

namespace {

using soundtable::OscillatorModule;

// The panel divides into five equal parts; the two sliders sit in
// parts 2 and 4 so they stay centred with equal spacing between
// them (parts 1, 3 and 5 remain empty).
constexpr int kRowCount = 5;
constexpr float kRowSpacing = 1.0F;
// Horizontal inset keeps the value marker (drawn centred on the
// value position, so half of it sticks out at 0.0 and 1.0) clear of
// the panel border instead of touching it.
constexpr float kRowInset = 4.0F;

}  // namespace

ModuleOscSettingsGeometry computeModuleOscSettingsGeometry(
    const juce::Rectangle<float>& panelBounds)
{
    ModuleOscSettingsGeometry geom{};

    const float totalSpacing = kRowSpacing *
                               static_cast<float>(kRowCount - 1);
    const float rowHeight =
        (panelBounds.getHeight() - totalSpacing) /
        static_cast<float>(kRowCount);

    auto rowAt = [&](const int index) {
        const float y = panelBounds.getY() +
                        (rowHeight + kRowSpacing) *
                            static_cast<float>(index);
        return juce::Rectangle<float>(
            panelBounds.getX() + kRowInset, y,
            panelBounds.getWidth() - 2.0F * kRowInset, rowHeight);
    };

    geom.biteRow = rowAt(1);
    geom.sweepRow = rowAt(3);
    return geom;
}

ModuleOscSettingsHitResult hitTestModuleOscSettings(
    const juce::Rectangle<float>& panelBounds,
    const juce::Point<float> localPos)
{
    ModuleOscSettingsHitResult result{};
    const auto geom = computeModuleOscSettingsGeometry(panelBounds);

    auto sliderHit = [&](const juce::Rectangle<float>& row,
                         const ModuleOscSettingsHitKind kind) {
        if (!row.contains(localPos)) {
            return false;
        }
        result.kind = kind;
        result.value01 = juce::jlimit(
            0.0F, 1.0F,
            juce::jmap(localPos.x, row.getX(), row.getRight(), 0.0F,
                       1.0F));
        return true;
    };

    if (sliderHit(geom.biteRow, ModuleOscSettingsHitKind::kBite)) {
        return result;
    }
    if (sliderHit(geom.sweepRow, ModuleOscSettingsHitKind::kSweep)) {
        return result;
    }
    return result;
}

void applyModuleOscSettingsSliderValue(
    soundtable::OscillatorModule& module, const int sliderIndex,
    const float value01)
{
    const float clamped01 = juce::jlimit(0.0F, 1.0F, value01);
    // Snap to one decimal so the readout matches the audible value.
    const float snapped = std::round(clamped01 * 10.0F) / 10.0F;

    switch (sliderIndex) {
        case 0:
            module.set_bite(snapped);
            break;
        case 1:
            module.set_sweep(snapped);
            break;
        default:
            break;
    }
}

void paintModuleOscSettingsView(
    juce::Graphics& g,
    const juce::Rectangle<float>& panelBounds,
    const soundtable::OscillatorModule& module)
{
    const auto geom = computeModuleOscSettingsGeometry(panelBounds);

    const float bite = module.bite();
    soundtable::ui::drawPanelSliderRow(g, geom.biteRow, bite, false,
                                       "Bite",
                                       juce::String(bite, 1));

    const float sweep = module.sweep();
    soundtable::ui::drawPanelSliderRow(g, geom.sweepRow, sweep, false,
                                       "Sweep",
                                       juce::String(sweep, 1));
}