#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "TrackerTypes.h"

namespace soundtable::tracker {

class TrackerState {
public:
    // Keep a session alive across one missed detection. A second consecutive
    // miss confirms removal without waiting through a longer grace period.
    explicit TrackerState(int removalFrameCount = 2)
        : removalFrameCount_(removalFrameCount) {}

    [[nodiscard]] std::vector<int> update(const TrackedObjectList& objects);
    [[nodiscard]] std::vector<std::int32_t> aliveSessionIds() const;

private:
    int removalFrameCount_;
    std::unordered_map<int, int> missingFramesById_;
};

} // namespace soundtable::tracker
