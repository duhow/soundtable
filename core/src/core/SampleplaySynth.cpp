#include "core/SampleplaySynth.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <utility>

#include <fluidsynth.h>

#include "AudioStateHandoff.h"

namespace soundtable {
namespace {

constexpr int kSampleplayChannel = 0;
constexpr unsigned int kNoteCapacity = 128;
constexpr auto kReloadRetryInterval = std::chrono::seconds(2);
static_assert(std::atomic<unsigned int>::is_always_lock_free);
static_assert(std::atomic<double>::is_always_lock_free);
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

struct PreparedSynth {
  PreparedSynth(double rate, std::uint64_t generation)
      : sampleRate(rate), generation(generation) {}

  ~PreparedSynth()
  {
    if (fontId >= 0) {
      (void)fluid_synth_sfunload(synth.get(), fontId, 0);
    }
  }

  std::unique_ptr<fluid_settings_t, decltype(&delete_fluid_settings)>
      settings{nullptr, delete_fluid_settings};
  std::unique_ptr<fluid_synth_t, decltype(&delete_fluid_synth)>
      synth{nullptr, delete_fluid_synth};
  const double sampleRate;
  const std::uint64_t generation;
  int fontId{-1};
  bool hasPlayedNote{false};  // Render thread only.
};

std::unique_ptr<PreparedSynth> prepareSynth(const std::string& path, double rate,
                                           std::uint64_t generation,
                                           std::string* error)
{
  if (error != nullptr) {
    error->clear();
  }
  auto state = std::make_unique<PreparedSynth>(rate, generation);
  state->settings.reset(new_fluid_settings());
  if (state->settings != nullptr) {
    (void)fluid_settings_setnum(state->settings.get(), "synth.sample-rate", rate);
    // The device callback pulls audio directly; no FluidSynth driver is used.
    (void)fluid_settings_setstr(state->settings.get(), "audio.driver", "null");
    state->synth.reset(new_fluid_synth(state->settings.get()));
  }
  if (state->synth == nullptr) {
    if (error != nullptr) {
      *error = "Failed to create FluidSynth synthesiser";
    }
    return nullptr;
  }
  state->fontId = fluid_synth_sfload(state->synth.get(), path.c_str(), 1);
  if (state->fontId < 0) {
    if (error != nullptr) {
      *error = "FluidSynth could not load soundfont";
    }
    return nullptr;
  }
  return state;
}

struct Note {
  int bank{};
  int program{};
  int key{};
  int velocity{};  // Zero denotes an explicit note-off.
  std::uint64_t generation{};
};

Note makeNoteOn(const int bank, const int program, const int midiKey,
                const float velocity01) noexcept
{
  const auto velocity = static_cast<int>(
      std::clamp(velocity01, 0.0F, 1.0F) * 127.0F);
  return {bank, program, std::clamp(midiKey, 0, 127), std::max(1, velocity)};
}

void applyNote(PreparedSynth& state, const Note& note)
{
  auto* synth = state.synth.get();
  if (note.velocity == 0) {
    (void)fluid_synth_noteoff(synth, kSampleplayChannel, note.key);
    return;
  }
  (void)fluid_synth_all_notes_off(synth, kSampleplayChannel);
  (void)fluid_synth_program_select(synth, kSampleplayChannel,
                                    state.fontId, note.bank, note.program);
  (void)fluid_synth_noteon(synth, kSampleplayChannel, note.key, note.velocity);
  state.hasPlayedNote = true;
}

}  // namespace

struct SampleplaySynth::Impl {
  void pushNote(Note note) noexcept
  {
    if (preferredPath.empty()) {
      return;
    }
    const auto write = writeIndex.load(std::memory_order_relaxed);
    if (write - readIndex.load(std::memory_order_acquire) >= kNoteCapacity) {
      if (droppedNotes != std::numeric_limits<unsigned int>::max()) {
        ++droppedNotes;
      }
      if (note.velocity == 0) {
        // A dropped note-off must not leave the single channel stuck.
        releaseFence.store(static_cast<std::uint64_t>(write) + 1,
                           std::memory_order_release);
      }
      return;
    }
    note.generation = preferredGeneration;
    notes[write % kNoteCapacity] = note;
    writeIndex.store(write + 1, std::memory_order_release);
  }

  void renderNotes(PreparedSynth& state)
  {
    if (releaseFence.load(std::memory_order_relaxed) != 0) {
      if (const auto fence = releaseFence.exchange(0, std::memory_order_acquire)) {
        pendingRelease = fence;
      }
    }
    auto read = readIndex.load(std::memory_order_relaxed);
    // Drain the captured queue, not newly arriving events. The capacity
    // bounds the work while keeping same-block note batches in order.
    const auto end = writeIndex.load(std::memory_order_acquire);
    const auto releaseAt = pendingRelease != 0
        ? static_cast<unsigned int>(pendingRelease - 1) : read;
    const auto release = [&]() {
      (void)fluid_synth_all_notes_off(state.synth.get(), kSampleplayChannel);
      pendingRelease = 0;
    };
    if (pendingRelease != 0 && releaseAt - read > end - read) {
      // The fenced entries were already consumed before the request arrived.
      release();
    }
    while (read != end) {
      const auto& note = notes[read % kNoteCapacity];
      if (note.generation > state.generation) {
        // A new font was published mid-block. Wait for its adoption.
        break;
      }
      if (pendingRelease != 0 && read == releaseAt) {
        release();
      }
      if (note.generation == state.generation) {
        applyNote(state, note);
      }
      ++read;
    }
    if (pendingRelease != 0 && read == releaseAt) {
      release();
    }
    readIndex.store(read, std::memory_order_release);
  }

  AudioStateHandoff<PreparedSynth> synths;
  PreparedSynth* renderState{nullptr};  // Borrowed for the current render block.
  std::atomic<double> deviceRate{44100.0};
  std::atomic<double> activeRate{0.0};
  std::atomic<std::uint64_t> activeGeneration{0};
  std::array<Note, kNoteCapacity> notes{};
  std::atomic<unsigned int> readIndex{0};
  std::atomic<unsigned int> writeIndex{0};
  // Zero means no overflow recovery; otherwise FIFO index plus one.
  std::atomic<std::uint64_t> releaseFence{0};
  std::uint64_t pendingRelease{0};  // Render thread only.

  // Control-thread state; never read by render.
  std::string preferredPath;
  std::uint64_t preferredGeneration{0};
  double retryRate{0.0};
  static constexpr auto kImmediateRetry =
      std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point nextRetry{kImmediateRetry};
  bool reloadFailureReported{false};
  unsigned int droppedNotes{0};
};

SampleplaySynth::SampleplaySynth() : impl_(std::make_unique<Impl>()) {}
SampleplaySynth::~SampleplaySynth() = default;

void SampleplaySynth::setSampleRate(const double sampleRate) noexcept
{
  if (sampleRate > 0.0) {
    impl_->deviceRate.store(sampleRate, std::memory_order_relaxed);
  }
}

bool SampleplaySynth::loadSoundfont(const std::string& path,
                                   std::string* const error_message)
{
  const auto rate = impl_->deviceRate.load(std::memory_order_relaxed);
  const auto generation = impl_->preferredGeneration + 1;
  auto state = prepareSynth(path, rate, generation, error_message);
  if (state == nullptr) {
    return false;
  }
  impl_->preferredPath = path;
  impl_->preferredGeneration = generation;
  impl_->retryRate = 0.0;
  impl_->synths.publish(std::move(state));
  return true;
}

unsigned int SampleplaySynth::serviceControlThread(std::string* error_message)
{
  impl_->synths.collectRetired();
  if (error_message != nullptr) {
    error_message->clear();
  }

  const auto rate = impl_->deviceRate.load(std::memory_order_relaxed);
  const auto generation = impl_->activeGeneration.load(std::memory_order_acquire);
  if (impl_->preferredPath.empty() || impl_->synths.hasPending() ||
      (generation == impl_->preferredGeneration &&
       impl_->activeRate.load(std::memory_order_relaxed) == rate)) {
    return std::exchange(impl_->droppedNotes, 0);
  }
  if (impl_->retryRate != rate) {
    impl_->retryRate = rate;
    impl_->nextRetry = Impl::kImmediateRetry;
    impl_->reloadFailureReported = false;
  }
  if (std::chrono::steady_clock::now() >= impl_->nextRetry) {
    std::string error;
    if (auto state = prepareSynth(impl_->preferredPath, rate,
                                  impl_->preferredGeneration, &error)) {
      impl_->synths.publish(std::move(state));
    } else {
      // Keep playing the previous synth while the file is unavailable.
      impl_->nextRetry = std::chrono::steady_clock::now() + kReloadRetryInterval;
      if (!impl_->reloadFailureReported && error_message != nullptr) {
        *error_message = std::move(error);
      }
      impl_->reloadFailureReported = true;
    }
  }
  return std::exchange(impl_->droppedNotes, 0);
}

void SampleplaySynth::noteOn(const int bank, const int program,
                            const int midiKey, const float velocity01)
{
  impl_->pushNote(makeNoteOn(bank, program, midiKey, velocity01));
}

void SampleplaySynth::noteOff(const int midiKey)
{
  impl_->pushNote({0, 0, std::clamp(midiKey, 0, 127), 0});
}

std::uint64_t SampleplaySynth::controlFontGeneration() const noexcept
{
  return impl_->preferredGeneration;
}

bool SampleplaySynth::prepareBlock() noexcept
{
  const auto rate = impl_->deviceRate.load(std::memory_order_relaxed);
  auto* state = impl_->synths.adoptLatest(
      [](PreparedSynth&, const PreparedSynth&) noexcept {},
      [rate](const PreparedSynth& next, const PreparedSynth* active) noexcept {
        if (active == nullptr || next.generation > active->generation) {
          return true;
        }
        return next.generation == active->generation &&
               next.sampleRate == rate && next.sampleRate != active->sampleRate;
      });
  impl_->renderState = state;
  if (state == nullptr) {
    return false;
  }

  if (impl_->activeGeneration.load(std::memory_order_relaxed) != state->generation ||
      impl_->activeRate.load(std::memory_order_relaxed) != state->sampleRate) {
    impl_->activeRate.store(state->sampleRate, std::memory_order_relaxed);
    impl_->activeGeneration.store(state->generation, std::memory_order_release);
  }

  return state->hasPlayedNote || impl_->pendingRelease != 0 ||
         impl_->releaseFence.load(std::memory_order_relaxed) != 0 ||
         impl_->writeIndex.load(std::memory_order_acquire) !=
             impl_->readIndex.load(std::memory_order_relaxed);
}

std::uint64_t SampleplaySynth::preparedFontGeneration() const noexcept
{
  return impl_->renderState != nullptr ? impl_->renderState->generation : 0;
}

void SampleplaySynth::renderPreparedBlock(
    float* const left, float* const right, const int numSamples,
    const std::span<const TimedNoteOn> notes)
{
  auto* state = impl_->renderState;
  if (state == nullptr || left == nullptr || right == nullptr || numSamples <= 0) {
    return;
  }

  // Keep the FIFO and captured presets across device-rate rebuilds. An
  // explicitly superseded font must not trigger its notes on a new font.
  impl_->renderNotes(*state);
  int cursor = 0;
  const auto renderTo = [&](const int next) {
    if (next > cursor) {
      (void)fluid_synth_write_float(state->synth.get(), next - cursor,
                                    left, cursor, 1, right, cursor, 1);
      cursor = next;
    }
  };
  for (const auto& note : notes.first(std::min(notes.size(), kMaxTimedNotes))) {
    if (note.fontGeneration != state->generation ||
        note.frameOffset < cursor || note.frameOffset >= numSamples) {
      continue;
    }
    renderTo(note.frameOffset);
    applyNote(*state, makeNoteOn(note.bank, note.program, note.midiKey,
                                note.velocity01));
  }
  renderTo(numSamples);
}

}  // namespace soundtable
