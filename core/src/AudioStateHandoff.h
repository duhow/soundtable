#pragma once

#include <atomic>
#include <memory>

namespace soundtable {

// Latest-wins state handoff from one control thread to one render thread.
// The control thread builds state ahead of time and periodically reclaims
// retired state. Destroy the handoff only after rendering and publication stop.
template <typename State>
class AudioStateHandoff {
public:
    AudioStateHandoff() = default;

    ~AudioStateHandoff()
    {
        collectRetired();
        delete pending_.load(std::memory_order_relaxed);
    }

    void publish(std::unique_ptr<State> state) noexcept
    {
        collectRetired();
        // An unclaimed publication can be replaced without involving audio.
        delete pending_.exchange(state.release(), std::memory_order_acq_rel);
    }

    void collectRetired() noexcept
    {
        delete retired_.exchange(nullptr, std::memory_order_acquire);
    }

    [[nodiscard]] bool hasPending() const noexcept
    {
        return pending_.load(std::memory_order_relaxed) != nullptr;
    }

    template <typename Transfer>
    State* adoptLatest(Transfer transfer) noexcept
    {
        return adoptLatest(transfer,
                           [](const State&, const State*) noexcept { return true; });
    }

    template <typename Transfer, typename Accept>
    State* adoptLatest(Transfer transfer, Accept accept) noexcept
    {
        // Keep rendering the old state until there is room to retire it.
        // The producer can clear this slot but never puts a pointer into it.
        if (retired_.load(std::memory_order_acquire) != nullptr ||
            pending_.load(std::memory_order_relaxed) == nullptr) {
            return active_.get();
        }

        if (auto* next = pending_.exchange(nullptr, std::memory_order_acquire)) {
            if (!accept(*next, active_.get())) {
                retired_.store(next, std::memory_order_release);
                return active_.get();
            }
            if (active_ != nullptr) {
                transfer(*next, *active_);
                retired_.store(active_.release(), std::memory_order_release);
            }
            active_.reset(next);
        }
        return active_.get();
    }

private:
    static_assert(std::atomic<State*>::is_always_lock_free);
    std::atomic<State*> pending_{nullptr};
    std::atomic<State*> retired_{nullptr};
    std::unique_ptr<State> active_;
};

}  // namespace soundtable
