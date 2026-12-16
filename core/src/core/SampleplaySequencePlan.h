#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace soundtable {

// Fully resolved on the control thread: no scene lookup or parameter
// evaluation is needed when a note is reached by the audio clock.
struct SampleplaySequenceNote {
  std::string targetId;
  int bank{};
  int program{};
  int midiKey{};
  float velocity01{};

  bool operator==(const SampleplaySequenceNote&) const = default;
};

inline constexpr std::size_t kSequencerStepsPerBar = 16;

// What one sequencer step does to an oscillator voice.
struct OscillatorStepAction {
  bool trigger{};        // Restart the voice envelope.
  double frequencyHz{};  // > 0 replaces the voice pitch.
  float gain{-1.0F};     // >= 0 replaces the sequencer gain factor.

  bool operator==(const OscillatorStepAction&) const = default;
};

// Resolved per voice slot so the callback can apply a step without
// waiting for the UI to rebuild the voice level.
struct OscillatorVoiceSequence {
  int voice{-1};
  std::uint64_t binding{};  // Identifies the module bound to `voice`.
  bool controlsGain{};
  float baseLevel{};
  float levelRange{};
  float userGain{};
  float outputScale{};      // Mute, hold and master volume.
  std::array<OscillatorStepAction, kSequencerStepsPerBar> steps{};

  [[nodiscard]] float levelForGain(const float sequencerGain) const noexcept {
    const auto gain = userGain < sequencerGain ? userGain : sequencerGain;
    return gain <= 0.0F ? 0.0F : (baseLevel + levelRange * gain) * outputScale;
  }

  bool operator==(const OscillatorVoiceSequence&) const = default;
};

struct SampleplaySequencePlan {
  static constexpr std::size_t kStepsPerBar = kSequencerStepsPerBar;
  std::array<std::vector<SampleplaySequenceNote>, kStepsPerBar> steps;
  std::vector<SampleplaySequenceNote> beat;
  std::vector<SampleplaySequenceNote> strongBeat;
  std::vector<OscillatorVoiceSequence> oscillators;

  bool operator==(const SampleplaySequencePlan&) const = default;
};

}  // namespace soundtable
