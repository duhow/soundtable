#pragma once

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
    const auto frame = (beat - startBeat) / beatDelta * numFrames;
    if (!(frame < numFrames)) {
      return numFrames;
    }
    const auto lower = static_cast<int>(frame);
    // Compare in beat space: subtraction and division can move a
    // representable frame tie just above its integral frame.
    const auto lowerBeat = startBeat + beatDelta * lower / numFrames;
    return lowerBeat >= beat ? lower : lower + 1;
  }
};

}  // namespace soundtable
