#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

namespace soundtable {

// One control thread loads fonts and submits notes; one render thread
// owns the active synth. Stop both before destroying this object.
class SampleplaySynth {
 public:
  static constexpr std::size_t kMaxTimedNotes = 128;

  struct TimedNoteOn {
    int frameOffset;
    int bank;
    int program;
    int midiKey;
    float velocity01;
    std::uint64_t fontGeneration;
  };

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

  // Control thread: use this generation when compiling timed notes.
  [[nodiscard]] std::uint64_t controlFontGeneration() const noexcept;

  // Render thread: adopt any ready synth, even if the mixer is idle.
  // A synth that has played a note stays active for voices and FX tails.
  [[nodiscard]] bool prepareBlock() noexcept;

  // Render thread: report the generation adopted by the last prepareBlock.
  [[nodiscard]] std::uint64_t preparedFontGeneration() const noexcept;

  // Render thread: after prepareBlock, render at most kMaxTimedNotes
  // with ascending offsets in [0, numSamples). Same-offset notes keep
  // their published order. A scheduled note can wake a prepared synth.
  void renderPreparedBlock(float* left, float* right, int numSamples,
                           std::span<const TimedNoteOn> notes = {});

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace soundtable
