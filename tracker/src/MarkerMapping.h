#pragma once

#include <optional>
#include <vector>

#include "TrackerTypes.h"

namespace soundtable::tracker {

// Map camera marker IDs to the logical IDs in the default table patch.
// The table owns Master. An unmapped detection must never claim its ID.
[[nodiscard]] inline std::optional<int> mappedSymbolId(int markerId)
{
    switch (markerId) {
    case 51:
    case 54: return 2;  // Tempo
    case 53: return 0;  // Tonalizer
    case 56: return 1;  // Volume
    case 44: return 5;  // Sequencer A
    case 45: return 6;  // Sequencer B
    case 24:
    case 46: return 24; // Sample A
    case 47: return 29; // Sample B
    case 29: return 8;  // Filter
    case 30: return 10; // Delay A
    case 31: return 11; // Delay B
    case 48: return 12; // Modulator (Flanger)
    case 26: return 46; // Oscillator A
    case 27: return 47; // Oscillator B
    default: return std::nullopt;
    }
}

inline void retainMappedDetections(TrackedObjectList& objects)
{
    std::erase_if(objects, [](const TrackedObject& object) {
        return !mappedSymbolId(object.id).has_value();
    });
}

} // namespace soundtable::tracker
