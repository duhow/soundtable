#pragma once

#include <array>
#include <cstddef>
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

struct SampleplaySequencePlan {
  static constexpr std::size_t kStepsPerBar = 16;
  std::array<std::vector<SampleplaySequenceNote>, kStepsPerBar> steps;
  std::vector<SampleplaySequenceNote> beat;
  std::vector<SampleplaySequenceNote> strongBeat;

  bool operator==(const SampleplaySequencePlan&) const = default;
};

}  // namespace soundtable
