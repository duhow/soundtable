#include "TrackerState.h"

namespace soundtable::tracker {

std::vector<int> TrackerState::update(const TrackedObjectList& objects)
{
    for (auto& entry : missingFramesById_) {
        ++entry.second;
    }

    for (const auto& obj : objects) {
        missingFramesById_[obj.id] = 0;
    }

    std::vector<int> removed;
    for (auto it = missingFramesById_.begin(); it != missingFramesById_.end();) {
        if (it->second >= removalFrameCount_) {
            removed.push_back(it->first);
            it = missingFramesById_.erase(it);
        } else {
            ++it;
        }
    }
    return removed;
}

std::vector<std::int32_t> TrackerState::aliveSessionIds() const
{
    std::vector<std::int32_t> ids;
    ids.reserve(missingFramesById_.size());
    for (const auto& entry : missingFramesById_) {
        ids.push_back(entry.first);
    }
    return ids;
}

} // namespace soundtable::tracker
