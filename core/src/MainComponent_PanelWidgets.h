#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <juce_graphics/juce_graphics.h>

#include "MainComponent_TextScroll.h"

namespace soundtable::ui {

template <typename Map, typename Configure>
auto* getOrCreatePanelWidget(Map& widgets, const std::string& moduleId,
                             Configure configure)
{
    const auto existing = widgets.find(moduleId);
    if (existing != widgets.end() && existing->second != nullptr) {
        return existing->second.get();
    }

    using Widget = typename Map::mapped_type::element_type;
    auto widget = std::make_unique<Widget>();
    configure(*widget);
    return widgets.insert_or_assign(moduleId, std::move(widget)).first->second.get();
}

inline void configurePanelList(TextScrollList& list, std::function<void(int)> callback)
{
    list.setMaxVisibleItems(6);
    list.setRowHeight(18.0F);
    list.setOnSelectionChanged(std::move(callback));
}

inline TextScrollList::Item panelListItem(
    juce::String text, std::optional<juce::Colour> colour = {}, bool bold = false)
{
    return {std::move(text), {bold, colour.has_value(), colour.value_or(juce::Colour{})}};
}

// Draws one slider row as a full-width rectangle: subtle track, value
// fill starting from the left edge (or from the centre for centred
// sliders), a marker line at the current value, the row title inside
// on the left and the numeric readout inside on the right. The whole
// row acts as the slider rectangle.
inline void drawPanelSliderRow(juce::Graphics& g,
                               const juce::Rectangle<float>& row,
                               const float value01, const bool centreBased,
                               const juce::String& title,
                               const juce::String& valueText)
{
    constexpr float kSliderTextPadding = 5.0F;
    constexpr float kSliderMarkerWidth = 1.5F;

    const float clamped01 = juce::jlimit(0.0F, 1.0F, value01);

    g.setColour(juce::Colours::white.withAlpha(0.10F));
    g.fillRoundedRectangle(row, 2.0F);

    const float centreX = row.getCentreX();
    const float markerX = row.getX() + clamped01 * row.getWidth();

    juce::Rectangle<float> fill;
    if (centreBased) {
        fill = juce::Rectangle<float>(
            std::min(centreX, markerX), row.getY(),
            std::fabs(markerX - centreX), row.getHeight());
    } else {
        fill = juce::Rectangle<float>(row.getX(), row.getY(),
                                      markerX - row.getX(),
                                      row.getHeight());
    }
    if (fill.getWidth() > 0.5F) {
        g.setColour(juce::Colours::white.withAlpha(0.30F));
        g.fillRoundedRectangle(fill, 2.0F);
    }

    if (centreBased) {
        g.setColour(juce::Colours::white.withAlpha(0.30F));
        g.fillRect(centreX - 0.5F, row.getY(), 1.0F,
                   row.getHeight());
    }

    g.setColour(juce::Colours::white.withAlpha(0.85F));
    g.fillRect(markerX - kSliderMarkerWidth * 0.5F, row.getY(),
               kSliderMarkerWidth, row.getHeight());

    g.setColour(juce::Colours::white.withAlpha(0.9F));
    g.setFont(juce::Font(12.0F));

    const juce::Rectangle<float> titleBounds(
        row.getX() + kSliderTextPadding, row.getY(),
        row.getWidth() * 0.55F, row.getHeight());
    g.drawFittedText(title, titleBounds.toNearestInt(),
                     juce::Justification::centredLeft, 1);

    const float valueZone = row.getWidth() * 0.35F;
    const juce::Rectangle<float> valueBounds(
        row.getRight() - kSliderTextPadding - valueZone, row.getY(),
        valueZone, row.getHeight());
    g.drawFittedText(valueText, valueBounds.toNearestInt(),
                     juce::Justification::centredRight, 1);
}

}  // namespace soundtable::ui
