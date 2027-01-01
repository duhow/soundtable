#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <juce_audio_devices/juce_audio_devices.h>
#include <juce_audio_basics/juce_audio_basics.h>
#include <juce_audio_formats/juce_audio_formats.h>
#include <juce_dsp/juce_dsp.h>

#include "AudioStateHandoff.h"
#include "core/AudioRenderPlan.h"
#include "core/SampleplaySequencePlan.h"
#include "core/Voices.h"

namespace soundtable {
class SampleplaySynth;
class Scene;
class AudioGraph;

[[nodiscard]] inline std::uint64_t HashModuleId(const std::string& id)
{
    return static_cast<std::uint64_t>(std::hash<std::string>{}(id));
}
}  // namespace soundtable

// Minimal audio engine for the Soundtable core.
//
// Responsibilities (for now):
//   - Own a JUCE AudioDeviceManager.
//   - Produce a simple sine tone so that the audio pipeline is live.
//
// Future extensions:
//   - Map soundtable::Scene / AudioModule metadata to an AudioProcessorGraph.
//   - Control parameters from the UI and tracking state.
class AudioEngine : public juce::AudioIODeviceCallback {
public:
    struct DelayTargetConfig {
        static constexpr int kMaxLoopTargets = 12;

        bool applyToGlobalMix{false};
        bool includeSampleplayBus{false};
        bool includeFilteredLoopBus{false};
        bool keepFxAlive{false};
        std::uint32_t voiceMask{0};
        int loopTargetCount{0};
        std::array<std::uint64_t, kMaxLoopTargets> loopHashes{};
    };

    // Sub-oscillator controls for one generator voice, published by
    // the UI thread from the OscillatorModule state and snapshotted
    // once per audio block. Each sub-oscillator layers an additional
    // waveform on top of the main oscillator at
    //   frequency * 2^(transpose/12) * 2^(detune/1200),
    // optionally snapped to the global tonality before detuning.
    struct SubOscillatorControls {
        static constexpr int kMaxSubOscillators = 2;

        // Waveform shape: 0 = sine, 1 = triangle, 2 = square,
        // 3 = random (noise).
        std::array<int, kMaxSubOscillators> waveform{};
        // Amplitude in [0, 1]; zero silences the sub-oscillator.
        std::array<float, kMaxSubOscillators> amplitude{};
        // Fine detune in cents, [-20, 20].
        std::array<float, kMaxSubOscillators> detune{};
        // Pitch offset in semitones, [-24, 24].
        std::array<int, kMaxSubOscillators> transpose{};
        // When true, the sub-oscillator pitch snaps to the nearest
        // note of the global Tonalizer scale before detuning.
        bool tonality{false};

        [[nodiscard]] bool operator==(
            const SubOscillatorControls&) const = default;
    };

    AudioEngine();
    ~AudioEngine() override;

    // Explicitly shuts down the underlying audio device and detaches
    // this instance from the JUCE AudioDeviceManager. This can be
    // called from the main (UI) thread during application shutdown
    // to ensure that the ALSA audio thread is stopped and the device
    // handle is closed in a well-defined order before other
    // resources are torn down. The method is idempotent and safe to
    // call multiple times.
    void shutdown();

    // Maximum number of independent generator voices mixed by the engine.
    static constexpr int kMaxVoices = 16;

    // Number of mono samples kept in the rolling buffer used for
    // waveform visualisation. At 44.1 kHz, 4096 samples correspond
    // to ~93 ms of audio, enough to extract a ~50 ms window.
    static constexpr int kWaveformHistorySize = 4096;

    // Maximum number of independent LoopModule instances that expose
    // their own waveform history for visualisation. Typical patches
    // usan 4 loops; mantenemos un margen prudente.
    static constexpr int kMaxLoopWaveforms = 16;

    // juce::AudioIODeviceCallback
    void audioDeviceAboutToStart(juce::AudioIODevice* device) override;
    void audioDeviceStopped() override;
    void audioDeviceIOCallbackWithContext(
        const float* const* inputChannelData,
        int numInputChannels,
        float* const* outputChannelData,
        int numOutputChannels,
        int numSamples,
        const juce::AudioIODeviceCallbackContext& context) override;

    // Returns true when the audio device could not provide any
    // output channels during initialisation (for example when the
    // system has no active audio device). The UI can use this to
    // reflect a degraded audio state.
    [[nodiscard]] bool hasNoOutputChannels() const noexcept
    {
        return noOutputChannels_;
    }

    // Returns true when there was any error while initialising the
    // audio device manager. This includes the "no channels" case but
    // also other failures (invalid device configuration, missing
    // backend, etc.).
    [[nodiscard]] bool hasInitialisationError() const noexcept
    {
        return initError_;
    }

    // Control API (voice 0 convenience wrappers)
    void setFrequency(double frequency);
    void setLevel(float level);

    // Multi-voice control: index in [0, kMaxVoices).
    void setVoice(int index, double frequency, float level, bool mixToMaster = true);

    // Selects the waveform shape for a given voice. The waveform
    // index is clamped to the supported range [0, 3].
    void setVoiceWaveform(int index, int waveformIndex);

    // Publishes the sub-oscillator controls for a generator voice.
    // Values are clamped to the supported ranges and stored in the
    // voice atomics; the audio thread snapshots them per block.
    void setVoiceSubOscillators(int index,
                                const SubOscillatorControls& controls);

    // Publishes the Bite/Sweep settings for a generator voice. Bite
    // in [0, 1] mixes a flanger-like modulated comb into the voice;
    // sweep in [0, 1] glides the voice pitch between notes. Values
    // are clamped and snapshotted per block like the others.
    void setVoiceBiteSweep(int index, float bite, float sweep);

    // Publishes the global tonality used by sub-oscillators whose
    // `tonality` flag is enabled: `scale` holds semitone offsets
    // relative to `key` (e.g. a major scale 0,2,4,5,7,9,11). A
    // count of zero disables the snap, leaving pitches untouched.
    void setTonalizerScale(int key, const std::array<float, 12>& scale,
                           int count);

    // Copies a downsampled snapshot of the recent mono output for a
    // specific voice into `dst`, representing approximately
    // `windowSeconds` of audio. If the voice index is out of range, or
    // there is not enough history yet, the destination is cleared.
    //
    // `getVoiceWaveformSnapshot` returns the pre-filter oscillator
    // signal for that voice, suitable for visualising generator output
    // (e.g. Osc → Filter connections).
    void getVoiceWaveformSnapshot(int voiceIndex, float* dst,
                                  int numPoints, double windowSeconds);

    // Returns a snapshot of the post-filter signal for the given
    // voice, i.e. after the per-voice StateVariableTPTFilter has been
    // applied. This is used to visualise the audio leaving modules
    // such as Filter/FX or reaching the master.
    void getVoiceFilteredWaveformSnapshot(int voiceIndex, float* dst,
                                          int numPoints,
                                          double windowSeconds);

    // Configure filter parameters for a given voice. This can be
    // called from the UI thread; the audio thread will consume the
    // updated coefficients on the next callback.
    void setVoiceFilter(int index, int mode, double cutoffHz, float q);

    // Explicitly retriggers the amplitude envelope for a given
    // voice. This is used by Sequencer-driven Oscillator chains so
    // that each active step can start a fresh envelope cycle even
    // when the underlying voice level does not toggle between 0 and
    // a non-zero value.
    void triggerVoiceEnvelope(int index);

    // SoundFont / Sampleplay integration ---------------------------------

    // Control thread: prepare a SoundFont for block-boundary adoption.
    // Keep the previous font if the replacement cannot be loaded.
    void setSampleplaySoundfont(const std::string& path);

    // Control thread: service a device-rate change and reclaim old fonts.
    void serviceSampleplay();

    // Control thread: publish resolved musical events at block boundaries.
    void publishSampleplaySequencePlan(const soundtable::SampleplaySequencePlan& plan);

    // Control thread: call after setVoice() once the UI has applied
    // every sequencer step up to `step` to its voice parameters.
    void setMirroredSequencerStep(std::int64_t step) noexcept;

    // Queues a single Sampleplay note using the given bank/program
    // preset, MIDI key (0-127) and normalised velocity in [0,1]. The
    // note is rendered by FluidSynth and mixed with the procedural
    // oscillators.
    void triggerSampleplayNote(int bank, int program, int midiKey,
                               float velocity01);

    // Sets a global linear gain for the Sampleplay (SoundFont)
    // output. Values are clamped to [0,1]. A value of 0.0 silences
    // all Sampleplay audio immediately (used e.g. when the
    // Sampleplay module line to the master bus is muted).
    void setSampleplayOutputGain(float gain, bool mixToMaster = true);

    // Configures an optional filter applied to the global
    // Sampleplay (SoundFont) path before it is mixed with the
    // oscillator voices. The API mirrors the per-voice filter
    // configuration used for generators: mode 0 = bypass, 1 =
    // low-pass, 2 = band-pass, 3 = high-pass.
    void setSampleplayFilter(int mode, double cutoffHz, float q);

    // Per-voice amplitude envelope configuration. Times are
    // specified in milliseconds as loaded from the Reactable .rtp
    // envelopes associated with Oscillator modules. `sustainLevel`
    // is a normalised amplitude in [0,1] typically derived from the
    // envelope's `points_y` control points.
    void setVoiceEnvelope(int index, float attackMs, float decayMs,
                          float durationMs, float releaseMs,
                          float sustainLevel);

    // Copies a downsampled snapshot of the recent mono waveform for
    // the global Sampleplay bus (mono pre-filter path) into `dst`.
    // This is backed by the dedicated visual voice representing the
    // Sampleplay mono signal so that Sampleplay-related visuals rely
    // on the unified Voices container instead of per-connection taps.
    void getSampleplayBusWaveformSnapshot(float* dst, int numPoints,
                                          double windowSeconds);

    // Copies a downsampled snapshot of the recent mono waveform for
    // a specific Loop module into `dst`. The snapshot is driven by a
    // per-module voice in the unified visual Voices container, which
    // is updated on the audio thread with the dry mono loop signal
    // after applying gain/envelope. If the module has no assigned
    // visual slot or the window is too short, the destination is
    // cleared.
    void getLoopModuleWaveformSnapshot(const std::string& moduleId,
                                       float* dst, int numPoints,
                                       double windowSeconds);

    // Copies a downsampled snapshot of the recent mono waveform for
    // the summed Loop bus output (post Loop bus filter) into `dst`.
    // This is backed by the dedicated visual voice representing the
    // Loop bus and is primarily used by FX visuals when loops are
    // upstream of a Filter/FX module.
    void getLoopBusWaveformSnapshot(float* dst, int numPoints,
                                    double windowSeconds);

    // Audio graph integration -------------------------------------------

    // Rebuilds the internal logical audio graph from the current
    // Scene snapshot. This keeps the engine aware of modules and
    // typed connections (audio/MIDI/control) even though the DSP
    // backend is still voice-based for now.
    void rebuildAudioGraphFromScene(const soundtable::Scene& scene,
                                    const std::unordered_set<std::string>& activeAudioModules);

    // Exposes the current logical audio graph so that higher layers
    // (e.g. MainComponent) can reason about audio edges without
    // reparsing the Scene.
    [[nodiscard]] const soundtable::AudioGraph& audioGraph() const noexcept
    {
        return *audioGraph_;
    }

    struct SerialStage {
        enum class Kind { kSource, kSampleplay, kFilter, kDelay, kReverb };
        Kind kind{Kind::kSource};
        int mode{};
        float frequency{};
        float resonance{};
        float time{};
        float feedback{};
        float gain{1.0F};
        std::string soundfont;

        bool operator==(const SerialStage&) const = default;
    };

    using SerialStages = std::unordered_map<std::string, SerialStage>;
    using SerialVoices = std::array<std::string, kMaxVoices>;

    void publishSerialRouting(soundtable::AudioRenderPlan plan,
                              SerialStages stages, SerialVoices voices);
    [[nodiscard]] bool serialRoutingEnabled() const noexcept;
    [[nodiscard]] bool serialConnectionOpen(const std::string& from,
                                            const std::string& to) const noexcept;
    [[nodiscard]] bool readSerialWaveform(const std::string& moduleId,
                                          float* dst, int count) const;

    // Loop module integration --------------------------------------------

    // Loads a loop sample for the given logical module id and slot index
    // from an absolute file path. The audio is decoded via JUCE
    // AudioFormatManager and stored as interleaved stereo float buffers.
    //
    // Supported formats depend on the compiled-in JUCE formats but are
    // expected to include at least WAV/AIFF/FLAC/Ogg/Opus on desktop.
    //
    // On success, returns true. On failure, returns false and optionally
    // writes a human-readable error message into `outError`.
    bool loadLoopSampleFromFile(const std::string& moduleId,
                                int slotIndex,
                                const std::string& absolutePath,
                                int beats,
                                std::string* outError);

    // Clears a slot on the control thread without reindexing other slots.
    void clearLoopSample(const std::string& moduleId, int slotIndex);

    // Stages control-thread parameters for a loop module:
    //   - `selectedIndex` selects which of the loaded slots [0,3] is
    //     currently audible.
    //   - `linearGain` is a per-module gain in [0,1] applied to the
    //     loop output before mixing with the rest of the engine.
    //
    // The selected slot advances even when its output is muted.
    void setLoopModuleParams(const std::string& moduleId,
                             int selectedIndex,
                             float linearGain,
                             float attackMs,
                             float decayMs,
                             float durationMs,
                             float releaseMs,
                             bool routeThroughFilter, bool mixToMaster);

    // Control thread: publish staged loop changes together and reclaim
    // state previously retired by the callback.
    void publishLoopChanges();

    // Sets the global tempo in beats per minute used to time-align
    // loop playback. Loops with a valid `beats` value will adjust
    // their playback rate so that their length corresponds to the
    // given number of beats at the current BPM. The mapping is
    // intentionally simple and pitch-shifts the audio.
    void setLoopGlobalTempo(float bpm);

    // Updates the fractional beat phase [0,1) for the loop transport
    // so that Loop modules can derive a continuous beat position when
    // combined with the integer beat counter. This is typically
    // driven from the UI timer using the same `beatPhase_` that
    // powers visual pulses.
    void setLoopBeatPhase(double beatPhase01);

    // Optional stereo filter applied to the mixed LoopModule
    // output. Parameters are derived from the Scene in the same
    // spirit as the Sampleplay filter, using Loop → Filter
    // connections. This keeps the DSP backend simple while still
    // allowing filters to shape loop audio even though the Loop
    // engine does not occupy individual generator voices.
    void setLoopFilter(int mode, double cutoffHz, float q, bool mixToMaster);

    // Loop transport: global beat counter used to align the playback
    // phase of LoopModule samples when switching between slots. This
    // counter is advanced once per tempo beat from the UI thread and
    // read on the audio thread.
    void resetLoopBeatCounter(unsigned int startBeat = 0U);
    void advanceLoopBeatCounter();
    [[nodiscard]] unsigned int loopBeatCounter() const noexcept;

    // Configures the Delay (mode=1) or Reverb (mode=2) FX bus driven
    // by DelayModule instances in the Scene. Passing mode=0 bypasses
    // both buses immediately. `delayNormalised` is the normalised
    // delay parameter in [0,1] (mapped to musical beat lengths on the
    // audio thread), `feedback` controls the feedback amount in [0,1]
    // for the delay bus, `reverbAmount` controls the wetness of the
    // reverb bus in [0,1], and `wetGain` applies an additional linear
    // gain to the delayed/reverberated signal before mixing it with
    // the dry input.
    void setDelayFxParams(int mode, float delayNormalised,
                          float feedback, float reverbAmount,
                          float wetGain,
                          DelayTargetConfig target);

    // Returns the current global transport position in beats as
    // driven by the audio callback using the configured BPM and
    // sample rate. This serves as the master clock for Sequencer
    // timing and beat-synchronised visuals.
    [[nodiscard]] double transportBeats() const noexcept
    {
        return transportBeatsAudio_.load(std::memory_order_relaxed);
    }

    // Returns the effective beat count associated with the given
    // Loop module id and slot index. This reflects the value
    // currently used by the audio engine for tempo sync, taking into
    // account any .rtp metadata, cached beat counts and automatic
    // detection performed when loading the sample. If the module or
    // slot is missing, or the sample has no valid beat metadata,
    // returns 0.
    int getLoopSampleBeats(const std::string& moduleId,
                           int slotIndex) const;

    // Internal helper shared by `setSampleplayFilter` and
    // `setLoopFilter` to configure one of the generic stereo filter
    // buses. Exposed here so it can be defined in the implementation
    // file without duplicating the filter setup logic per bus.
    void setBusFilter(int busIndex, int mode, double cutoffHz,
                      float q);

    // Exposes the internal visual Voices container so that higher
    // layers can start consuming per-module waveforms once the
    // routing and mapping are ready. For now this is only used as a
    // sink from the audio thread; the UI still relies on the legacy
    // waveform buffers.
    [[nodiscard]] soundtable::Voices* visualVoices() noexcept
    {
        return &visualVoices_;
    }

    [[nodiscard]] const soundtable::Voices* visualVoices() const noexcept
    {
        return &visualVoices_;
    }

private:
    using DspFilter = juce::dsp::StateVariableTPTFilter<float>;

    struct FilterControl {
        static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

        void publish(int mode, double cutoffHz, float q) noexcept;
        [[nodiscard]] bool apply(double sampleRate, DspFilter& left,
                                 DspFilter* right = nullptr);

        std::atomic<std::uint64_t> requested{0};
        std::uint64_t applied{0};  // Device preparation and render thread only.
    };

    struct SerialNodeState;
    struct SerialRouting {
        soundtable::AudioRenderPlan plan;
        SerialStages stages;
        SerialVoices voices;
        std::unordered_map<std::string, std::size_t> indices;
        std::array<int, kMaxVoices> voiceNodes{};
        std::vector<std::shared_ptr<SerialNodeState>> nodes;
        std::uint64_t deviceGeneration{};
    };
    soundtable::AudioStateHandoff<SerialRouting> renderSerialRouting_;
    SerialRouting publishedSerialRouting_; // Control thread only.
    std::atomic<double> serialSampleRate_{44100.0};
    std::atomic<std::size_t> serialBlockSize_{};
    std::atomic<std::uint64_t> serialDeviceGeneration_{};
    [[nodiscard]] soundtable::StereoSample renderSerialFrame(
        SerialRouting& state, soundtable::AudioRenderPlan::FrameScratch& scratch,
        soundtable::AudioRenderPlan::FrameScratch& dryScratch,
        soundtable::AudioRenderPlan::FrameScratch& sources,
        const std::array<float, kMaxVoices>& voiceSamples, int sample) noexcept;
    void prepareSerialBlock(SerialRouting& state, double bpm) noexcept;
    static constexpr std::array<double, 8> kDelayBeatMultipliers{
        1.0 / 32.0, 1.0 / 16.0, 1.0 / 8.0, 1.0 / 4.0,
        3.0 / 8.0, 2.0 / 4.0, 1.0, 2.0};
    static juce::Reverb::Parameters wetReverbParameters(float amount) noexcept;
    void queueSerialNote(SerialRouting& state, const soundtable::SampleplaySequenceNote& note,
                         int offset) noexcept;
    void renderSerialSampleplay(SerialRouting& state, int numSamples) noexcept;

    juce::AudioDeviceManager deviceManager_;

    // Guards the one-time shutdown path so that both an explicit
    // call from SoundtableApplication::shutdown and the AudioEngine
    // destructor can safely trigger the cleanup sequence without
    // double-closing the underlying device.
    bool isShutdown_{false};

    double sampleRate_{44100.0};

    // Visual voice layout:
    //   [0, kMaxVoices)                  → Oscillator voices
    //   [kMaxVoices, kMaxVoices +
    //    kMaxLoopWaveforms)             → LoopModule dry mono voices
    //   kVisualVoiceIdSampleplayRaw      → Global Sampleplay mono path
    //                                      (pre-bus-filter), shared by
    //                                      all SampleplayModule visuals.
    //   kVisualVoiceIdLoopBus            → Summed Loop bus output
    //                                      (post Loop bus filter),
    //                                      used by Filter/FX visuals
    //                                      when loops are upstream.
    static constexpr int kVisualVoiceIdSampleplayRaw =
        kMaxVoices + kMaxLoopWaveforms;
    static constexpr int kVisualVoiceIdLoopBus =
        kVisualVoiceIdSampleplayRaw + 1;
    static constexpr int kNumVisualVoices =
        kVisualVoiceIdLoopBus + 1;

    // Visual voices container used to keep per-module (and bus-level)
    // waveform history in a unified structure. The UI samples these
    // histories via lightweight wrappers that expose per-voice and
    // per-bus snapshots.
    soundtable::Voices visualVoices_{kNumVisualVoices, kWaveformHistorySize};

    // Separate pre-filter visual history for generator voices. This
    // mirrors the per-voice signal after envelope/level but before the
    // per-voice filter, allowing connections such as Oscillator →
    // Filter to display the original generator waveform while
    // downstream segments (Filter → Master) use the post-filter
    // history stored in `visualVoices_`.
    soundtable::Voices oscPreVoices_{kMaxVoices, kWaveformHistorySize};

    // Maximum delay time supported by the global Delay FX bus, in
    // seconds. This is intentionally conservative to keep memory
    // usage bounded while still covering typical musical delay
    // lengths (up to ~4 bars at moderate tempos).
    static constexpr double kMaxDelaySeconds = 4.0;

    // Corresponding maximum number of samples in the delay ring
    // buffers. We size the buffers for the worst-case combination of
    // sample rate and maximum delay time we expect to support (for
    // example, 48 kHz * 4 seconds).
    static constexpr int kMaxDelaySamples = 192000;
    static constexpr int kDelayTailHoldSamples = kMaxDelaySamples * 4;

    struct Voice {
        std::atomic<double> frequency{0.0};
        std::atomic<float> level{0.0F};
        std::atomic<bool> mixToMaster{true};
        // Waveform shape selector: 0 = sine, 1 = saw, 2 = square,
        // 3 = noise. The audio callback interprets these indices per
        // voice to generate different oscillator shapes.
        std::atomic<int> waveform{0};
        FilterControl filter;
        // Envelope times configured from the Scene/UI. Units are
        // milliseconds as loaded from the Reactable .rtp envelope
        // attributes. The audio thread converts them to seconds and
        // sample counts on the fly.
        std::atomic<float> attackMs{0.0F};
        std::atomic<float> decayMs{0.0F};
        std::atomic<float> durationMs{0.0F};
        std::atomic<float> releaseMs{0.0F};
        // Sustain level in [0,1] used by the ADSR-style envelope
        // runtime. Typically derived from Envelope::points_y when
        // available; defaults to 1.0 (full sustain) for legacy AR
        // behaviour.
        std::atomic<float> sustainLevel{1.0F};
        // Sub-oscillator controls published by the UI thread. They
        // follow the same relaxed-atomic pattern as the fields above
        // and are read once per block into VoiceBlockControls.
        std::array<std::atomic<int>, SubOscillatorControls::kMaxSubOscillators>
            subWaveform{};
        std::array<std::atomic<float>, SubOscillatorControls::kMaxSubOscillators>
            subAmplitude{};
        std::array<std::atomic<float>, SubOscillatorControls::kMaxSubOscillators>
            subDetune{};
        std::array<std::atomic<int>, SubOscillatorControls::kMaxSubOscillators>
            subTranspose{};
        std::atomic<bool> subTonality{false};
        // Bite/Sweep settings published by the UI thread from the
        // Oscillator cog tab. Both default to 0 (neutral).
        std::atomic<float> bite{0.0F};
        std::atomic<float> sweep{0.0F};
    };

    Voice voices_[kMaxVoices];
    std::atomic<int> numVoices_{0};

    // Phase per voice, only touched on the audio thread.
    double phases_[kMaxVoices]{};

    // Phase and noise RNG state per voice sub-oscillator, audio
    // thread only.
    double subPhases_[kMaxVoices][SubOscillatorControls::kMaxSubOscillators]{};
    std::uint32_t subNoiseStates_[kMaxVoices][SubOscillatorControls::kMaxSubOscillators]{};

    // Per-voice glide frequency used by the sweep (portamento)
    // control, audio thread only. 0 means "not initialised yet".
    double glideFreq_[kMaxVoices]{};

    // Per-voice flanger state for the bite control, audio thread
    // only: short delay ring buffer, write cursor and LFO phase.
    static constexpr int kFlangerBufferSamples = 1024;
    float flangerBuffers_[kMaxVoices][kFlangerBufferSamples]{};
    int flangerWrite_[kMaxVoices]{};
    double flangerLfoPhase_[kMaxVoices]{};

    // Simple per-voice amplitude envelope used to apply ADSR-style
    // shaping to generator output. The envelope is driven entirely
    // on the audio thread based on transitions of the target voice
    // level (0 → >0 = note-on, >0 → 0 = note-off).
    enum class EnvelopePhase { kIdle = 0, kAttack, kDecay, kSustain, kRelease };

    EnvelopePhase voiceEnvPhase_[kMaxVoices]{};
    double voiceEnvValue_[kMaxVoices]{};        // [0,1] envelope amplitude
    double voiceEnvTimeInPhase_[kMaxVoices]{};  // seconds elapsed in phase
    double voicePrevTargetLevel_[kMaxVoices]{}; // last seen target level
    // Base level captured at note-on for each voice so that the
    // release/decay tail can fade out smoothly even when the
    // instantaneous target level later falls to zero.
    double voiceEnvBaseLevel_[kMaxVoices]{};
    // Envelope value at the moment a note-off is detected, used as
    // the starting point for the linear release segment so that
    // releases can start from the current sustain/decay level.
    double voiceEnvReleaseStart_[kMaxVoices]{};
    // Pending envelope retrigger flags per voice, set from the UI
    // thread and consumed on the audio thread. When true, the next
    // audio callback iteration will restart the envelope in the
    // attack phase regardless of level transitions.
    std::atomic<bool> voiceEnvRetrigger_[kMaxVoices]{};

    // Per-voice state-variable filters implemented using JUCE's DSP
    // module for improved stability and sound quality.
    DspFilter filters_[kMaxVoices]{};

    // Global Delay / Reverb FX bus state. A single instance is
    // applied to the final stereo mix when a DelayModule tangible is
    // active and connected to the master Output. Parameters are
    // driven from the UI thread via `setDelayFxParams` and consumed
    // atomically on the audio thread.
    struct FxBusTargets {
        bool applyGlobal{false};
        bool includeSampleplay{false};
        bool includeFilteredLoops{false};
        std::uint32_t voiceMask{0};
        int loopTargetCount{0};
        std::array<std::uint64_t, DelayTargetConfig::kMaxLoopTargets> loopHashes{};
    };

    struct FxBusState {
        std::atomic<int> active{0};
        std::atomic<float> wetGain{1.0F};
        std::atomic<int> applyGlobal{0};
        std::atomic<int> includeSampleplay{0};
        std::atomic<bool> includeFilteredLoops{false};
        std::atomic<std::uint32_t> voiceMask{0};
        std::atomic<int> loopTargetCount{0};
        std::array<std::atomic<std::uint64_t>, DelayTargetConfig::kMaxLoopTargets>
            loopTargetHashes{};

        [[nodiscard]] FxBusTargets snapshotTargets(bool enabled) const noexcept;
    };

    struct DelayBusState : FxBusState {
        std::atomic<float> delayNormalised{0.66F};
        std::atomic<float> feedback{0.5F};
    };

    struct ReverbBusState : FxBusState {
        std::atomic<float> reverbAmount{0.5F};
    };

    DelayBusState delayBus_{};
    ReverbBusState reverbBus_{};
    std::atomic<int> delayTailSamplesRemaining_{0};
    std::atomic<int> reverbTailSamplesRemaining_{0};

    // Simple stereo ring buffers used to implement the feedback
    // delay line for the Delay FX mode. Accessed exclusively on the
    // audio thread.
    std::vector<float> delayBufferL_;
    std::vector<float> delayBufferR_;
    int delayWriteIndex_{0};

    // Lightweight JUCE reverb instance used for the DelayModule
    // "reverb" mode when the FX bus is active.
    juce::Reverb reverb_{};

    // Global gain applied to the Sampleplay (SoundFont) path before it
    // is mixed with the procedural oscillators. This allows the UI to
    // implement an immediate "stop" or mute of all Sampleplay audio
    // (for example, when the Sampleplay module line to the master is
    // muted) without affecting oscillator voices.
    std::atomic<float> sampleplayOutputGain_{1.0F};
    std::atomic<bool> sampleplayMixToMaster_{true};
    std::atomic<bool> filteredLoopsMixToMaster_{false};

    // Simple per-voice RNG state used for noise waveforms.
    std::uint32_t noiseState_[kMaxVoices]{};

    // Global tonality published by the UI thread from the Tonalizer
    // controller. Sub-oscillators with the `tonality` flag enabled
    // snap their pitch to the nearest note of this scale. A count of
    // zero disables the snap.
    std::atomic<int> tonalizerKey_{0};
    std::array<std::atomic<float>, 12> tonalizerScale_{};
    std::atomic<int> tonalizerScaleCount_{0};

    // Audio-thread budget to age out waveform history before sleeping.
    int waveformDrainSamples_{0};

    // Optional FluidSynth-based synthesiser used by Sampleplay
    // modules. Owned by the audio engine and rendered alongside the
    // procedural oscillators.
    std::unique_ptr<soundtable::SampleplaySynth> sampleplaySynth_;

    struct SampleplaySchedule {
        soundtable::SampleplaySequencePlan plan;
        std::uint64_t fontGeneration{};
    };
    SampleplaySchedule publishedSampleplaySchedule_;  // Control thread.
    soundtable::AudioStateHandoff<SampleplaySchedule> sampleplaySchedule_;
    std::int64_t nextSampleplayGridStep_{1};  // Render thread.
    // Oscillator step overrides applied on the audio clock. Each lasts
    // until the UI reports it has mirrored that step into voices_.
    struct SequencedVoiceState {
        std::uint64_t binding{};
        std::int64_t step{};
        double frequencyHz{};
        float gain{-1.0F};
    };
    std::array<SequencedVoiceState, kMaxVoices> sequencedVoices_{};  // Render thread.
    std::atomic<std::int64_t> mirroredSequencerStep_{0};
    std::atomic<bool> sampleplayScheduleOverflow_{false};

    // Scratch buffers used to pull stereo audio from SampleplaySynth
    // before mixing it with the oscillator voices.
    std::vector<float> sampleplayLeft_;
    std::vector<float> sampleplayRight_;

    // Generic stereo filter buses used to apply processing to
    // sound-producing paths that do not map 1:1 to oscillator
    // voices (for example, the global Sampleplay path and the mixed
    // output of all LoopModule instances). Each bus holds a simple
    // StateVariableTPTFilter pair (L/R) plus the current mode,
    // cutoff and resonance. Higher-level routing code maps Filter
    // modules onto these buses so that the AudioEngine does not
    // need to know about specific module types.
    static constexpr int kBusFilterSampleplay = 0;
    static constexpr int kBusFilterLoop = 1;
    static constexpr int kNumBusFilters = 2;

    struct BusFilterState {
        FilterControl control;
        DspFilter filterL{};
        DspFilter filterR{};
    };

    BusFilterState busFilters_[kNumBusFilters]{};

    // Per-LoopModule waveform history ---------------------------------

    // Each active Loop module that needs a dedicated waveform curve in
    // the UI is assigned a small integer slot. The audio thread writes
    // the dry mono loop signal (pre-mix gain) into the unified
    // `visualVoices_` container using a per-module voice id, and the
    // GUI thread samples snapshots via `getLoopModuleWaveformSnapshot`.
    std::unordered_map<std::string, int> loopModuleToWaveformIndex_;
    int numLoopWaveformSlots_{0};

    // Logical audio graph snapshot owned by the engine. Built from
    // the Scene and used as the canonical representation of modules
    // and typed connections on the audio side.
    std::unique_ptr<soundtable::AudioGraph> audioGraph_;

    // ------------------------------------------------------------------
    // Loop modules

    struct LoopSharedBuffer {
        std::vector<float> interleavedData;  // [L,R,L,R,...]
        int numFrames{0};
        double sourceSampleRate{0.0};
    };

    struct LoopSample {
        std::shared_ptr<const LoopSharedBuffer> buffer;
        int beats{0};
    };

    struct LoopParams {
        int selectedIndex{0};
        float gain{0.0F};
        // The current envelope uses attack/release; preserve all controls
        // from the scene for future ADSR use.
        float attackMs{0.0F};
        float decayMs{0.0F};
        float durationMs{0.0F};
        float releaseMs{0.0F};
        int visualWaveformIndex{-1};
        bool routeThroughFilter{false};
        bool mixToMaster{false};

        bool operator==(const LoopParams&) const = default;
    };

    struct LoopConfig {
        std::vector<LoopSample> slots;
        LoopParams params;
    };

    struct LoopPlayback {
        // Source frame positions, pre-sized by the publisher. After
        // adoption all playback fields belong to the render thread.
        std::vector<double> readPositions;
        int lastSelectedIndexForPlayback{-1};
        EnvelopePhase envPhase{EnvelopePhase::kIdle};
        double envValue{0.0};
        double envTimeInPhase{0.0};
        double prevTargetGain{0.0};
    };

    struct RenderLoop {
        LoopConfig config;
        LoopPlayback playback;
        double attackSeconds{0.0};
        double releaseSeconds{0.0};
        std::uint64_t moduleHash{0};
        // Recomputed from the adopted routing and bus targets each block.
        std::optional<std::size_t> serialNodeIndex;
        bool sendsToDelay{false};
        bool sendsToReverb{false};
    };

    using RenderLoops = std::unordered_map<std::string, RenderLoop>;
    static void transferLoopPlayback(RenderLoops& next,
                                     const RenderLoops& previous) noexcept;
    std::unordered_map<std::string, LoopConfig> loopModules_; // Control thread.
    bool loopChangesPending_{false};
    soundtable::AudioStateHandoff<RenderLoops> renderLoops_;

    // Global tempo in BPM used for approximate loop sync.
    std::atomic<float> loopGlobalBpm_{120.0F};

    // Global transport position in beats driven from the audio
    // thread. This is derived from the current BPM and sample
    // rate and exposed to the UI as a high-precision master
    // clock so that Sequencer timing and visual beat pulses can
    // stay phase-locked to the actual audio stream.
    std::atomic<double> transportBeatsAudio_{0.0};

    // Internal non-atomic accumulator for `transportBeatsAudio_`,
    // only touched on the audio thread.
    double transportBeatsInternal_{0.0};

    // Global integer beat counter for Loop modules. Incremented once
    // per tempo beat so that individual loop slots can derive a
    // consistent playback phase when switching between samples.
    std::atomic<unsigned int> loopGlobalBeatCounter_{0U};

    // Fractional beat phase in [0,1) used together with
    // `loopGlobalBeatCounter_` to obtain a continuous global beat
    // position for LoopModule playback alignment.
    std::atomic<double> loopBeatPhase_{0.0};

    // Non-copyable helper to access the AudioFormatManager without
    // reinitialising it on every load.
    juce::AudioFormatManager loopFormatManager_;

    // Cache of decoded loop buffers keyed by absolute path so that
    // multiple LoopModule instances or slots referencing the same
    // audio file can share storage instead of re-decoding the file
    // into separate buffers.
    std::unordered_map<std::string, std::shared_ptr<LoopSharedBuffer>>
        loopSampleCache_;

    // Optional cache of canonical beat counts per decoded loop
    // sample, keyed by the same absolute path used in
    // `loopSampleCache_`. When a Loop sample is first loaded from a
    // .rtp session, the explicit `beats` metadata from Reactable is
    // stored here so that subsequent selections of the same audio
    // file from the Loop File Browser can reuse that value even if
    // the caller passes `beats <= 0` to request auto-detection. When
    // no prior metadata exists, auto-detected beat counts derived
    // from the file duration and current loop BPM are also cached so
    // that repeated loads remain stable.
    std::unordered_map<std::string, int> loopSampleBeatsCache_;

    // Set to true when the audio device initialisation succeeded but
    // reported zero output channels (e.g. "no channels"). Used by
    // the UI layer to change the table colour when audio is
    // unavailable.
    bool noOutputChannels_{false};

    // Set to true when any error is reported by
    // initialiseWithDefaultDevices during construction. This is a
    // coarse indicator that audio is not in a healthy state and is
    // used primarily for visual feedback in the UI.
    bool initError_{false};
};
