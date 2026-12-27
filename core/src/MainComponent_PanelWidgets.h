#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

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

}  // namespace soundtable::ui
