#include "core/AudioRenderPlan.h"

#include <unordered_map>

#include "core/AudioModules.h"

namespace soundtable {

AudioRenderPlan AudioRenderPlan::Build(const AudioGraph& graph, const EdgeGate& isOpen)
{
    return Build(graph, isOpen, {});
}

AudioRenderPlan AudioRenderPlan::Build(const AudioGraph& graph,
                                        const EdgeGate& isOpen,
                                        const NodeGate& isActive)
{
    AudioRenderPlan plan;
    for (const auto& [id, node] : graph.nodes()) {
        if (id == MASTER_OUTPUT_ID || node.is_global_controller ||
            !(node.produces_audio || node.consumes_audio) ||
            (isActive && !isActive(node))) {
            continue;
        }
        if (plan.nodes_.size() == kMaxNodes) {
            plan.nodes_.clear();
            plan.overCapacity_ = true;
            return plan;
        }
        plan.nodes_.push_back({id});
    }
    std::sort(plan.nodes_.begin(), plan.nodes_.end(),
              [](const auto& a, const auto& b) { return a.id < b.id; });

    std::unordered_map<std::string, std::size_t> indices;
    const auto count = plan.nodes_.size();
    const auto bit = [](const std::size_t i) { return std::uint64_t{1} << i; };
    for (std::size_t i = 0; i < count; ++i) {
        plan.nodes_[i].index = i;
        indices.emplace(plan.nodes_[i].id, i);
    }

    std::array<std::uint64_t, kMaxNodes> reachable{};
    for (const auto& edge : graph.audio_edges_view()) {
        const auto src = indices.find(edge.from_module_id);
        if (src == indices.end()) {
            continue;
        }
        auto& node = plan.nodes_[src->second];
        if (edge.to_module_id == MASTER_OUTPUT_ID) {
            node.hasMasterHardlink |= edge.is_hardlink;
            node.toMaster |= isOpen(edge);
        } else if (isOpen(edge)) {
            if (const auto dest = indices.find(edge.to_module_id); dest != indices.end()) {
                node.destinations |= bit(dest->second);
            }
        }
        reachable[src->second] = node.destinations;
    }

    // Cut unsupported instantaneous feedback without suppressing unrelated
    // routes, and without inventing master edges for the affected nodes.
    for (std::size_t via = 0; via < count; ++via) {
        for (std::size_t src = 0; src < count; ++src) {
            if ((reachable[src] & bit(via)) != 0) {
                reachable[src] |= reachable[via];
            }
        }
    }
    for (std::size_t i = 0; i < count; ++i) {
        if ((reachable[i] & bit(i)) != 0) {
            plan.cyclicNodes_ |= bit(i);
        }
    }

    std::array<std::size_t, kMaxNodes> inDegree{};
    for (std::size_t i = 0; i < count; ++i) {
        auto& node = plan.nodes_[i];
        node.destinations &= ~plan.cyclicNodes_;
        if ((plan.cyclicNodes_ & bit(i)) != 0) {
            node.destinations = 0;
            node.toMaster = false;
        }
        auto remaining = node.destinations;
        while (remaining != 0) {
            ++inDegree[static_cast<std::size_t>(std::countr_zero(remaining))];
            remaining &= remaining - 1;
        }
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (inDegree[i] == 0) {
            plan.order_.push_back(i);
        }
    }
    for (std::size_t queued = 0; queued < plan.order_.size(); ++queued) {
        auto remaining = plan.nodes_[plan.order_[queued]].destinations;
        while (remaining != 0) {
            const auto dest = static_cast<std::size_t>(std::countr_zero(remaining));
            if (--inDegree[dest] == 0) {
                plan.order_.push_back(dest);
            }
            remaining &= remaining - 1;
        }
    }
    return plan;
}

} // namespace soundtable
