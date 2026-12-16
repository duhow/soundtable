#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "core/AudioGraph.h"

namespace soundtable {

struct StereoSample {
    float left{};
    float right{};

    StereoSample& operator+=(const StereoSample& other) noexcept
    {
        left += other.left;
        right += other.right;
        return *this;
    }
};

// Immutable routing for the audio thread. Build on the control thread;
// input mute/activity gates change delivery, not master eligibility.
class AudioRenderPlan {
public:
    static constexpr std::size_t kMaxNodes = 64;

    struct Node {
        std::string id;
        std::size_t index{};
        std::uint64_t destinations{};
        bool toMaster{false};
        bool hasMasterHardlink{false};

        bool operator==(const Node&) const = default;
    };

    using EdgeGate = std::function<bool(const AudioGraph::Edge&)>;
    using NodeGate = std::function<bool(const AudioGraph::Node&)>;
    using FrameScratch = std::array<StereoSample, kMaxNodes>;

    [[nodiscard]] static AudioRenderPlan Build(const AudioGraph& graph,
                                                const EdgeGate& isOpen,
                                                const NodeGate& isActive);
    [[nodiscard]] static AudioRenderPlan Build(const AudioGraph& graph,
                                                const EdgeGate& isOpen);
    [[nodiscard]] bool exceeds_capacity() const noexcept { return overCapacity_; }
    [[nodiscard]] bool has_cycles() const noexcept { return cyclicNodes_ != 0; }
    [[nodiscard]] const std::vector<Node>& nodes() const noexcept { return nodes_; }
    bool operator==(const AudioRenderPlan&) const = default;

    // Process and tap receive each node once, after its input is summed.
    // The dry input excludes sources that own a separate direct Master
    // copy, even while that direct route is muted. A Delay uses both
    // sums; other processors use the complete input.
    template <typename Process, typename Tap>
    [[nodiscard]] StereoSample render_frame(FrameScratch& inputs, FrameScratch& dryInputs,
                                            Process process, Tap tap) const
    {
        std::fill_n(inputs.begin(), nodes_.size(), StereoSample{});
        std::fill_n(dryInputs.begin(), nodes_.size(), StereoSample{});
        StereoSample master;
        for (const auto i : order_) {
            const auto& node = nodes_[i];
            const auto output = process(node, inputs[i], dryInputs[i]);
            tap(node, output);
            if (node.toMaster) {
                master += output;
            }
            auto remaining = node.destinations;
            while (remaining != 0) {
                const auto dest = static_cast<std::size_t>(std::countr_zero(remaining));
                inputs[dest] += output;
                if (!node.hasMasterHardlink) {
                    dryInputs[dest] += output;
                }
                remaining &= remaining - 1;
            }
        }
        return master;
    }

private:
    std::vector<Node> nodes_;
    std::vector<std::size_t> order_;
    std::uint64_t cyclicNodes_{};
    bool overCapacity_{false};
};

} // namespace soundtable
