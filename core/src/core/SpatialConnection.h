#pragma once

#include <span>
#include <string>
#include <unordered_set>

#include "core/AudioGraph.h"

namespace soundtable {

// Identifies a route independently of whether it is automatic or hardlinked.
std::string makeConnectionKey(const Connection& connection);
std::string makeConnectionMuteKey(const Connection& connection, PortSignalKind signalKind);

// Automatic routes already share one mute key per output. Transfer across an
// explicit hardlink toggle only when one outgoing route replaces another.
void carrySpatialConnectionMutes(
    std::span<const AudioGraph::Edge> previous, std::span<const AudioGraph::Edge> current,
    const std::unordered_set<std::string>& toggledHardlinks,
    const std::unordered_set<std::string>& removedModules,
    std::unordered_set<std::string>& mutedConnections);

void resetAutomaticConnectionMute(const std::string& moduleId,
                                  std::unordered_set<std::string>& mutedConnections);

}  // namespace soundtable
