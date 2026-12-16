#pragma once

#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "core/Scene.h"

namespace soundtable {

// Logical audio graph derived from a Scene: nodes are AudioModules and
// edges are typed Scene connections plus effective terminal-to-master routes.
//
// Phase 2 of the "buffers per connection" plan: this graph does not
// run DSP yet, but serves as a stable representation of audio routing
// on top of which the engine will be able to attach per-connection
// taps in later phases.
class AudioGraph {
public:
    struct Node {
        std::string id;
        ModuleType type{ModuleType::kAudio};
        bool produces_audio{false};
        bool consumes_audio{false};
        bool produces_midi{false};
        bool consumes_midi{false};
        bool is_global_controller{false};
    };

    struct Edge {
        std::string from_module_id;
        std::string from_port_name;
        std::string to_module_id;
        std::string to_port_name;
        bool is_hardlink{false};
        bool muted{false};
        PortSignalKind signal_kind{PortSignalKind::kAudio};

        [[nodiscard]] Connection as_connection() const {
            return {from_module_id, from_port_name, to_module_id, to_port_name,
                    is_hardlink, muted};
        }
    };

    AudioGraph() = default;

    // Rebuilds the complete graph from a current Scene snapshot. The
    // caller is responsible for any synchronization with the audio
    // thread (for now this is only used for logic and visualisation,
    // not for real-time processing).
    void RebuildFromScene(const Scene& scene);

    // When supplied, active audio endpoints project the playable surface
    // without removing any of the Scene's stored connections.
    void RebuildFromScene(const Scene& scene,
                          const std::unordered_set<std::string>* activeAudioModules);

    [[nodiscard]] const std::unordered_map<std::string, Node>& nodes() const noexcept
    {
        return nodes_;
    }

    [[nodiscard]] const std::vector<Edge>& edges() const noexcept
    {
        return edges_;
    }

    // Convenience: returns only edges that carry audio.
    [[nodiscard]] std::vector<Edge> audio_edges() const;

    [[nodiscard]] bool routes_directly_to_master(const std::string& moduleId) const;

    // View remains valid until the next rebuild on the control thread.
    [[nodiscard]] const std::vector<Edge>& audio_edges_view() const noexcept
    {
        return audioEdges_;
    }

private:
    std::unordered_map<std::string, Node> nodes_;
    std::vector<Edge> edges_;
    std::vector<Edge> audioEdges_;
};

}  // namespace soundtable
