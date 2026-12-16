#pragma once

#include <cmath>

namespace soundtable {

// Beat interval represented by one audio block. A boundary mapped to
// numFrames belongs to the next block, including exact block-end ties.
struct TransportRenderBlock {
  double startBeat;
  double beatDelta;
  int numFrames;

  [[nodiscard]] double endBeat() const noexcept
  {
    return startBeat + beatDelta;
  }

  [[nodiscard]] int frameForBeat(const double beat) const noexcept
  {
    if (!(beatDelta > 0.0) || numFrames <= 0) {
      return numFrames;
    }
    if (beat <= startBeat) {
      return 0;
    }
    const auto frame = std::ceil((beat - startBeat) / beatDelta * numFrames);
    if (!(frame < numFrames)) {
      return numFrames;
    }
    return static_cast<int>(frame);
  }
};

}  // namespace soundtable
