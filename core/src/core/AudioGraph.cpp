#include "core/AudioGraph.h"

#include <algorithm>
#include <unordered_set>

#include "core/AudioModules.h"

namespace soundtable {

void AudioGraph::RebuildFromScene(const Scene& scene)
{
    RebuildFromScene(scene, nullptr);
}

void AudioGraph::RebuildFromScene(const Scene& scene,
                                   const std::unordered_set<std::string>* activeAudioModules)
{
    nodes_.clear();
    edges_.clear();
    audioEdges_.clear();

    const auto& modules = scene.modules();

    for (const auto& [id, modulePtr] : modules) {
        if (modulePtr == nullptr) {
            continue;
        }

        Node node;
        node.id = id;
        node.type = modulePtr->type();
        node.produces_audio = modulePtr->produces_audio();
        node.consumes_audio = modulePtr->consumes_audio();
        node.produces_midi = modulePtr->produces_midi();
        node.consumes_midi = modulePtr->consumes_midi();
        node.is_global_controller = modulePtr->is_global_controller();

        nodes_.emplace(id, std::move(node));
    }

    std::unordered_set<std::string> routedAudioOutputs;
    std::unordered_set<std::string> hardlinkedMasterOutputs;
    const auto audioActive = [&](const std::string& id) {
        return activeAudioModules == nullptr || activeAudioModules->contains(id);
    };
    for (const auto& conn : scene.connections()) {
        Edge edge;
        edge.from_module_id = conn.from_module_id;
        edge.from_port_name = conn.from_port_name;
        edge.to_module_id = conn.to_module_id;
        edge.to_port_name = conn.to_port_name;
        edge.is_hardlink = conn.is_hardlink;
        edge.muted = conn.muted;
        edge.signal_kind = scene.connection_signal_kind(conn);

        if (edge.signal_kind == PortSignalKind::kAudio &&
            (!audioActive(edge.from_module_id) ||
             (edge.to_module_id != MASTER_OUTPUT_ID && !audioActive(edge.to_module_id)))) {
            continue;
        }

        if (edge.signal_kind == PortSignalKind::kAudio &&
            edge.to_module_id != MASTER_OUTPUT_ID) {
            routedAudioOutputs.insert(edge.from_module_id);
        } else if (edge.signal_kind == PortSignalKind::kAudio && edge.is_hardlink) {
            hardlinkedMasterOutputs.insert(edge.from_module_id);
        }
        edges_.push_back(std::move(edge));
    }

    // Only the automatic Master route is terminal-only. An explicit
    // Master hardlink can coexist with other explicit destinations.
    std::erase_if(edges_, [&](const Edge& edge) {
        return edge.to_module_id == MASTER_OUTPUT_ID && !edge.is_hardlink &&
               (routedAudioOutputs.contains(edge.from_module_id) ||
                hardlinkedMasterOutputs.contains(edge.from_module_id));
    });

    std::unordered_set<std::string> directMasterOutputs;
    for (const auto& edge : edges_) {
        if (edge.signal_kind == PortSignalKind::kAudio &&
            edge.to_module_id == MASTER_OUTPUT_ID) {
            directMasterOutputs.insert(edge.from_module_id);
        }
    }

    for (const auto& [id, node] : nodes_) {
        if (id != MASTER_OUTPUT_ID && audioActive(id) && node.produces_audio &&
            !node.is_global_controller && !routedAudioOutputs.contains(id) &&
            !directMasterOutputs.contains(id)) {
            edges_.push_back({id, "out", MASTER_OUTPUT_ID, "in"});
        }
    }

    for (const auto& edge : edges_) {
        if (edge.signal_kind == PortSignalKind::kAudio) {
            audioEdges_.push_back(edge);
        }
    }
}

bool AudioGraph::routes_directly_to_master(const std::string& moduleId) const
{
    return std::any_of(audioEdges_.begin(), audioEdges_.end(),
        [&](const Edge& edge) {
            return edge.from_module_id == moduleId &&
                   edge.to_module_id == MASTER_OUTPUT_ID;
        });
}

std::vector<AudioGraph::Edge> AudioGraph::audio_edges() const
{
    return audioEdges_;
}

}  // namespace soundtable
