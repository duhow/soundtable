#pragma once

#include <memory>
#include <string>

namespace soundtable {

// One control thread loads fonts and submits notes; one render thread
// owns the active synth. Stop both before destroying this object.
class SampleplaySynth {
 public:
  SampleplaySynth();
  ~SampleplaySynth();

  // Device preparation: announce the rate without loading a font.
  void setSampleRate(double sampleRate) noexcept;

  // Control thread: prepare a replacement for the next eligible block.
  // Failure leaves the previous successful font in place.
  bool loadSoundfont(const std::string& path,
                     std::string* error_message = nullptr);

  // Control thread: reclaim retired state and prepare a replacement if the
  // device rate changed. Returns the number of note events dropped since
  // the last service call. Failed rate reloads are throttled and reported once.
  unsigned int serviceControlThread(std::string* error_message);

  // Control thread: enqueue a note for the next eligible render block.
  void noteOn(int bank, int program, int midiKey, float velocity01);

  // Control thread: enqueue a note-off on the default channel.
  void noteOff(int midiKey);

  // Render thread: adopt any ready synth, even if the mixer is idle.
  // A synth that has played a note stays active for voices and FX tails.
  [[nodiscard]] bool prepareBlock() noexcept;

  // Render thread: render a block for which prepareBlock returned true.
  void renderPreparedBlock(float* left, float* right, int numSamples);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace soundtable
