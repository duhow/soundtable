#include "core/SpatialConnection.h"

#include <string_view>
#include <unordered_map>

namespace soundtable {

namespace {
std::string automaticMutePrefix(const std::string& moduleId)
{
    return ">" + moduleId + ":";
}
}  // namespace

std::string makeConnectionKey(const Connection& c)
{
    std::string key;
    key.reserve(c.from_module_id.size() + c.from_port_name.size() +
                c.to_module_id.size() + c.to_port_name.size() + 3U);
    key.append(c.from_module_id)
        .append(1U, ':')
        .append(c.from_port_name)
        .append(1U, '>')
        .append(c.to_module_id)
        .append(1U, ':')
        .append(c.to_port_name);
    return key;
}

std::string makeConnectionMuteKey(const Connection& connection, const PortSignalKind signalKind)
{
    if (!connection.is_hardlink && signalKind == PortSignalKind::kAudio) {
        return automaticMutePrefix(connection.from_module_id) + connection.from_port_name;
    }
    return makeConnectionKey(connection);
}

void carrySpatialConnectionMutes(
    std::span<const AudioGraph::Edge> previous, std::span<const AudioGraph::Edge> current,
    const std::unordered_set<std::string>& toggledHardlinks,
    const std::unordered_set<std::string>& removedModules,
    std::unordered_set<std::string>& mutedConnections)
{
    if (toggledHardlinks.empty()) {
        return;
    }
    const auto singleOutputs = [](std::span<const AudioGraph::Edge> edges) {
        std::unordered_map<std::string_view, const AudioGraph::Edge*> outputs;
        for (const auto& edge : edges) {
            const auto [it, inserted] = outputs.try_emplace(edge.from_module_id, &edge);
            if (!inserted) {
                it->second = nullptr;
            }
        }
        return outputs;
    };

    const auto oldOutputs = singleOutputs(previous);
    for (const auto& [source, next] : singleOutputs(current)) {
        if (next == nullptr || removedModules.contains(next->from_module_id)) {
            continue;
        }
        const auto old = oldOutputs.find(source);
        if (old == oldOutputs.end() || old->second == nullptr) {
            continue;
        }
        const auto& prior = *old->second;
        if (prior.from_port_name != next->from_port_name ||
            prior.is_hardlink == next->is_hardlink) {
            continue;
        }

        const auto& hardlink = prior.is_hardlink ? prior : *next;
        if (!toggledHardlinks.contains(makeConnectionKey(hardlink.as_connection()))) {
            continue;
        }

        const auto priorKey = makeConnectionMuteKey(prior.as_connection(), prior.signal_kind);
        const auto nextKey = makeConnectionMuteKey(next->as_connection(), next->signal_kind);
        const bool wasMuted = mutedConnections.erase(priorKey) != 0U;
        if (wasMuted) {
            mutedConnections.insert(nextKey);
        } else {
            mutedConnections.erase(nextKey);
        }
    }
}

void resetAutomaticConnectionMute(const std::string& moduleId,
                                  std::unordered_set<std::string>& mutedConnections)
{
    const auto prefix = automaticMutePrefix(moduleId);
    std::erase_if(mutedConnections, [&](const std::string& key) {
        return key.starts_with(prefix);
    });
}

}  // namespace soundtable
