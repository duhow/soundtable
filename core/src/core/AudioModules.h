#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "core/Scene.h"

namespace soundtable {

// Canonical id used for the invisible master Output module.
inline constexpr const char* MASTER_OUTPUT_ID = "-1";

// --- Shared data structures derived from the Reactable .rtp schema ---

// Generic envelope used by multiple module types (Filter, Delay, Loop, etc.).
struct Envelope {
        float attack{0.0F};
        float decay{0.0F};
        float duration{0.0F};
        float release{0.0F};
        std::vector<float> points_x;
        std::vector<float> points_y;
};

// Sustain level and plateau classification derived from a
// Reactable-style envelope. The widest internal flat segment is
// interpreted as the sustain level; zero-level segments count as well,
// so a sustain dragged down to 0 reads as silence instead of being
// lifted back up to the envelope peak. Without any flat segment the
// envelope is treated as one-shot: the largest y before the last point
// is the reference level and `duration` governs the decay.
struct EnvelopeSustainAnalysis {
        float sustainLevel{1.0F};
        bool hasSustainPlateau{false};
};

[[nodiscard]] inline EnvelopeSustainAnalysis analyseEnvelopeSustain(
        const Envelope& e)
{
        EnvelopeSustainAnalysis result{};

        const auto& xs = e.points_x;
        const auto& ys = e.points_y;
        const std::size_t n = ys.size();
        if (n == 0 || xs.size() != n) {
                return result;
        }

        constexpr float kMinPlateauWidth = 0.15F;

        float bestLevel = 1.0F;
        float bestWidth = 0.0F;

        for (std::size_t i = 1; i + 1 < n;) {
                const float y = ys[i];

                std::size_t j = i + 1;
                while (j + 1 < n && std::abs(ys[j] - y) < 1.0e-3F) {
                        ++j;
                }

                const float width = static_cast<float>(xs[j - 1] - xs[i]);
                if (width > bestWidth) {
                        bestWidth = width;
                        bestLevel = y;
                }

                i = j;
        }

        if (bestWidth >= kMinPlateauWidth && bestLevel >= 0.0F) {
                result.sustainLevel = bestLevel;
                result.hasSustainPlateau = true;
                return result;
        }

        // No clear plateau: use the maximum y>0 before the last point
        // as the reference level and mark the envelope as one-shot.
        float maxY = 0.0F;
        for (std::size_t i = 0; i + 1 < n; ++i) {
                maxY = std::max(maxY, ys[i]);
        }
        result.sustainLevel = (maxY > 0.0F) ? maxY : 1.0F;
        return result;
}

// Base AudioModule variant that exposes a shared Envelope instance and
// convenience accessors. Modules that carry an ADSR-like envelope should
// derive from this class instead of AudioModule directly.
class AudioModuleWithEnvelope : public AudioModule {
 public:
        using AudioModule::AudioModule;
        using SettingsTabDescriptor = AudioModule::SettingsTabDescriptor;
        using SettingsTabs = AudioModule::SettingsTabs;

        [[nodiscard]] const Envelope& envelope() const { return envelope_; }
        Envelope& mutable_envelope() { return envelope_; }

        // Provide default values for standard ADSR parameter names when
        // present. Modules that expose "attack"/"decay"/"duration"/"release"
        // as parameters can rely on this to supply sensible defaults.
        [[nodiscard]] float default_parameter_value(
                const std::string& name) const override
        {
                if (name == "attack") {
                        return envelope_.attack;
                }
                if (name == "decay") {
                        return envelope_.decay;
                }
                if (name == "duration") {
                        return envelope_.duration;
                }
                if (name == "release") {
                        return envelope_.release;
                }

                return AudioModule::default_parameter_value(name);
        }

         // Envelope configuration methods.
        [[nodiscard]] void set_envelope_attack(const float attack_ms) {
                envelope_.attack = attack_ms;
                SetParameter("attack", attack_ms);
        }

        [[nodiscard]] void set_envelope_decay(const float decay_ms) {
                envelope_.decay = decay_ms;
                SetParameter("decay", decay_ms);
        }

        [[nodiscard]] void set_envelope_duration(const float duration_ms) {
                envelope_.duration = duration_ms;
                SetParameter("duration", duration_ms);
        }

        [[nodiscard]] void set_envelope_release(const float release_ms) {
                envelope_.release = release_ms;
                SetParameter("release", release_ms);
        }

        // Envelope-capable modules expose a dedicated Envelope tab in
        // addition to the generic Settings tab so that the UI can render
        // ADSR controls in a consistent place across module types.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override
        {
                static const SettingsTabs kTabs = {
                        SettingsTabDescriptor{SettingsTabKind::kEnvelope,
                                              "tab_envelope"},
                        SettingsTabDescriptor{SettingsTabKind::kSettings,
                                              "tab_settings"},
                };
                return kTabs;
        }

 protected:
        // Helper used by envelope-capable modules to initialise both the
        // internal Envelope and the corresponding AudioModule parameters.
        void initialise_envelope_parameters(float attack_ms,
                                            float decay_ms,
                                            float duration_ms,
                                            float release_ms)
        {
                envelope_.attack = attack_ms;
                envelope_.decay = decay_ms;
                envelope_.duration = duration_ms;
                envelope_.release = release_ms;

                // Store envelope values as parameters for user configurability.
                SetParameter("attack", envelope_.attack);
                SetParameter("decay", envelope_.decay);
                SetParameter("duration", envelope_.duration);
                SetParameter("release", envelope_.release);
        }

        Envelope envelope_{};
};

// Loop definition used by Loop tangibles.
struct LoopDefinition {
        int beats{0};
        std::string filename;
        int order{0};
};

// Tone / scale definition used by Tonalizer.
struct ToneDefinition {
        int key{0};
        std::vector<float> scale;  // Typically 12 values, but kept generic.
};

// Sequence track as described by <sequence> in Sequencer.
struct SequenceTrack {
        std::vector<int> rows;
        int speed{0};
        std::string speed_type;
        std::vector<float> step_frequencies;
        std::vector<int> steps;

        // tenori0..tenori12 layers. Index 0 corresponds to tenori0, etc.
        static constexpr int kTenoriLayerCount = 13;
        std::array<std::vector<int>, kTenoriLayerCount> tenori_layers{};

        std::vector<float> volumes;
};

// Step representation used by the internal sequencer.
//
// The current runtime is monophonic and primarily uses the single
// `pitch` field, but `pitches` is already present so that future
// polyphonic modes can attach multiple notes to a single step
// without changing the data model.
struct SequencerStep {
                bool enabled{true};
                float velocity01{1.0F};
                int pitch{60};  // Primary MIDI note, C4 by default.
                // Monophonic pitch panel: semitone offset relative
                // to the controlled generator's base note, [-12,12].
                // 0 (centre) is the base note itself.
                int pitchOffset{0};
                std::vector<int> pitches;  // Optional polyphonic pitches.
};

// Fixed-size preset bank for the Sequencer.
struct SequencerPreset {
        static constexpr int kNumSteps = 16;
        std::array<SequencerStep, kNumSteps> steps{};
};

// Instrument entry for Sampleplay tangibles.
struct SampleInstrument {
        std::string name;
        int bank{0};
        int program{0};
};

// --- Concrete audio module implementations that leverage AudioModule ---

class OscillatorModule : public AudioModuleWithEnvelope {
 public:
         enum class Waveform {
                  kSine = 0,
                  kSaw,
                  kSquare,
                  kNoise,
         };

         // Waveform shapes available to the sub-oscillators. The
         // sub-oscillator set deliberately differs from the main
         // waveform modes: triangle replaces saw and the noise shape
         // is exposed as "random".
         enum class SubWaveform {
                  kSine = 0,
                  kTriangle,
                  kSquare,
                  kRandom,
         };

         // Number of sub-oscillators layered on top of the main
         // waveform. The Suboscillators panel divides its selector
         // row into this many cells.
         static constexpr int kMaxSubOscillators = 2;

         explicit OscillatorModule(const std::string& id,
                                float default_freq = 0.5F,
                                float default_gain = 0.5F);

         [[nodiscard]] const char* module_type() const override
         {
                 return "Oscillator";
         }

         [[nodiscard]] float default_parameter_value(const std::string& name) const override;

         // UI-level waveform modes (sine / saw / square / noise).
         [[nodiscard]] const AudioModuleModes& supported_modes() const override;

         // Oscillator tangibles expose the Suboscillators tab between
         // Envelope and Settings; the Envelope tab stays first so a
         // double-click keeps landing on the ADSR view.
         [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

         // ------------------------------------------------------------------
         // Sub-oscillator controls
         //
         // The state lives in the generic parameter store (names
         // "sub<index>_wave", "sub<index>_amp", "sub<index>_detune",
         // "sub<index>_transpose" plus "sub_tonalizer") so table
         // saving and .rtp loading round-trip it without extra
         // serialisation code. Indices are clamped to
         // [0, kMaxSubOscillators).
         // ------------------------------------------------------------------

         // Waveform shape index in [0, 3]; see SubWaveform.
         [[nodiscard]] int sub_waveform(int index) const;
         void set_sub_waveform(int index, int waveform);

         // Amplitude in [0, 1]. A sub-oscillator is audible only when
         // its amplitude is greater than zero.
         [[nodiscard]] float sub_amplitude(int index) const;
         void set_sub_amplitude(int index, float amplitude01);

         // Detune in cents, [-20, 20], used to fine-tune the
         // sub-oscillator frequency around its transposed pitch.
         [[nodiscard]] float sub_detune(int index) const;
         void set_sub_detune(int index, float cents);

         // Transpose offset in semitones, [-24, 24] (integer), relative
         // to the main oscillator pitch.
         [[nodiscard]] int sub_transpose(int index) const;
         void set_sub_transpose(int index, int semitones);

         // When enabled, the sub-oscillator pitches follow the global
         // tonality defined by the Tonalizer controller instead of the
         // raw transposed frequency.
         [[nodiscard]] bool sub_tonalizer() const;
         void set_sub_tonalizer(bool enabled);

         // True when `name` addresses one of the sub-oscillator
         // parameters above (including "sub_tonalizer").
         [[nodiscard]] static bool is_sub_parameter(const std::string& name);

         // ------------------------------------------------------------------
         // Bite / Sweep settings (cog tab, Oscillator only)
         //
         // Both live in the generic parameter store ("bite", "sweep")
         // so table saving and .rtp loading round-trip them. Bite in
         // [0, 1] mixes a flanger-like modulated comb into the voice;
         // sweep in [0, 1] glides the voice pitch between notes. Both
         // default to 0 (neutral).
         // ------------------------------------------------------------------

         [[nodiscard]] float bite() const;
         void set_bite(float value01);

         [[nodiscard]] float sweep() const;
         void set_sweep(float value01);

         // When enabled, rotation-driven pitch changes for this
         // Oscillator are quantised to exact MIDI notes using the
         // same semitone grid as the pitch UI, rather than mapping
         // rotation directly to continuous Hz. The default is
         // disabled so that rotation produces a smooth frequency
         // sweep.
         [[nodiscard]] bool play_midi_note_from_rotation() const
         {
                 return play_midi_note_from_rotation_;
         }

         void set_play_midi_note_from_rotation(const bool enabled)
         {
                 play_midi_note_from_rotation_ = enabled;
         }

 protected:
         void on_mode_changed(int newIndex, const AudioModuleMode& mode) override;

 private:
         bool play_midi_note_from_rotation_{true};
};

// Output / Master module.
class OutputModule : public AudioModule {
 public:
         explicit OutputModule(const std::string& id);

         [[nodiscard]] const char* module_type() const override
         {
                 return "Output";
         }
};

// Tonalizer module (scales/keys).
class TonalizerModule : public AudioModule {
 public:
         explicit TonalizerModule(const std::string& id);

         [[nodiscard]] const char* module_type() const override
         {
                 return "Tonalizer";
         }

         [[nodiscard]] bool is_global_controller() const override
         {
                  return true;
         }

         [[nodiscard]] const std::vector<ToneDefinition>& tones() const
         {
                  return tones_;
         }

         [[nodiscard]] const AudioModuleModes& supported_modes() const override;
         std::vector<ToneDefinition>& mutable_tones() { return tones_; }

 private:
         std::vector<ToneDefinition> tones_;
};

// Filter module.
class FilterModule : public AudioModuleWithEnvelope {
 public:
         explicit FilterModule(
                const std::string& id,
                float default_cutoff = 0.5F,
                float default_q = 0.5F
        );

         [[nodiscard]] const char* module_type() const override
         {
                 return "Filter";
         }

         [[nodiscard]] float default_parameter_value(
                                                const std::string& name) const override;

         // UI-level filter modes (low-pass / band-pass / high-pass).
         [[nodiscard]] const AudioModuleModes& supported_modes() const override;
         [[nodiscard]] int default_mode_index() const override;

         // Filter modules expose a dedicated XY control tab where the
         // X axis typically maps to cutoff (freq) and the Y axis to Q.
         [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

         // Mapping between the generic XYControl UI and the Filter
         // parameters: X drives `freq` (cutoff) and Y drives `q`
         // (resonance).
         [[nodiscard]] std::optional<AudioModule::XYControlMapping>
         xy_control_mapping() const override;

 protected:
         void on_mode_changed(int newIndex, const AudioModuleMode& mode) override;

 private:
};

// Global volume / dynamics / FX send module.
class VolumeModule : public AudioModule {
 public:
        explicit VolumeModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Volume";
        }

        [[nodiscard]] bool is_global_controller() const override
        {
                return true;
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;
};

// Tempo / global clock module.
class TempoModule : public AudioModule {
 public:
        explicit TempoModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Tempo";
        }

        [[nodiscard]] bool is_global_controller() const override
        {
                return true;
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        // Static BPM preset definitions used by the Tempo settings view.
        struct BpmPreset {
                const char* label;
                float bpm;
        };

        using BpmPresetList = std::array<BpmPreset, 9>;

        [[nodiscard]] static const BpmPresetList& bpm_presets();

        // Tempo exposes a dedicated settings tab that uses a
        // TextScroll-based view for BPM presets.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

        // Canonical BPM range for the global Tempo controller.
        static constexpr float kMinBpm = 40.0F;
        static constexpr float kMaxBpm = 400.0F;

        // Clamp a raw BPM value to the supported range.
        [[nodiscard]] static float ClampBpm(float bpm)
        {
                return std::clamp(bpm, kMinBpm, kMaxBpm);
        }

        // Map a normalised [0,1] value to a BPM in [kMinBpm,kMaxBpm].
        [[nodiscard]] static float BpmFromNormalised(float value01)
        {
                const float clamped = std::clamp(value01, 0.0F, 1.0F);
                return kMinBpm + (kMaxBpm - kMinBpm) * clamped;
        }

        // Convert a BPM value in the valid range back to [0,1].
        [[nodiscard]] static float NormalisedFromBpm(float bpm)
        {
                const float clamped = ClampBpm(bpm);
                return (clamped - kMinBpm) / (kMaxBpm - kMinBpm);
        }
};

// Accelerometer-based modulation module.
class AccelerometerModule : public AudioModule {
 public:
        explicit AccelerometerModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Accelerometer";
        }
};

// Low Frequency Oscillator module.
class LfoModule : public AudioModule {
 public:
        explicit LfoModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "LFO";
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        // LFO modules expose a dedicated XY control tab where the X
        // axis typically maps to frequency and the Y axis to depth
        // (mult), providing an immediate 2D modulation feel.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

        // Mapping between the generic XYControl UI and the LFO
        // parameters: X drives `freq` and Y drives `mult` (depth).
        [[nodiscard]] std::optional<AudioModule::XYControlMapping>
        xy_control_mapping() const override;
};

// Step sequencer module.
class SequencerModule : public AudioModule {
 public:
         enum class Mode {
                 kMonophonic = 0,
                 kPolyphonic,
                 kRandom,
         };

        explicit SequencerModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Sequencer";
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        // Reactable Sequencer version as declared in the .rtp
        // tangible. When the attribute `version` is not present we
        // treat it as version 1 (legacy pulse-based mode). Version 2
        // and above are reserved for future melodic/advanced modes.
        [[nodiscard]] int version() const { return version_; }
        void set_version(int version) { version_ = version; }

        [[nodiscard]] const std::vector<SequenceTrack>& tracks() const
        {
                return tracks_;
        }

        std::vector<SequenceTrack>& mutable_tracks() { return tracks_; }

                // High-level presets/steps API (MVP: monophonic only).
                [[nodiscard]] Mode mode() const { return mode_; }

        protected:
                void on_mode_changed(int newIndex,
                                     const AudioModuleMode& mode) override;

        public:

                static constexpr int kNumPresets = 6;
                [[nodiscard]] int current_preset() const { return current_preset_; }
                void set_current_preset(int index)
                {
                        if (index < 0) {
                                current_preset_ = 0;
                        } else if (index >= kNumPresets) {
                                current_preset_ = kNumPresets - 1;
                        } else {
                                current_preset_ = index;
                        }
                }

                [[nodiscard]] const SequencerPreset& preset(int index) const
                {
                        return presets_[static_cast<std::size_t>(index)];
                }

                SequencerPreset& mutable_preset(int index)
                {
                        return presets_[static_cast<std::size_t>(index)];
                }

                // ------------------------------------------------------------------
                // Monophonic pitch / volume panel controls on the current
                // preset. The pitch panel edits semitone offsets relative
                // to the generator's base note; the volume panel edits
                // each step's velocity.
                // ------------------------------------------------------------------

                [[nodiscard]] int step_pitch_offset(int stepIndex) const;
                void set_step_pitch_offset(int stepIndex, int semitones);

                [[nodiscard]] float step_velocity(int stepIndex) const;
                void set_step_velocity(int stepIndex, float value01);

                [[nodiscard]] bool step_enabled(int stepIndex) const;
                void set_step_enabled(int stepIndex, bool enabled);

                // Monophonic Pitch (tab_bars) while the monophonic
                // mode is active, Volume (volume) always, then the
                // generic Settings tab.
                [[nodiscard]] const SettingsTabs&
                supported_settings_tabs() const override;

                // Populate high-level presets/steps from low-level
                // SequenceTrack data loaded from .rtp files.
                void SyncPresetsFromTracks();

 private:
        std::vector<SequenceTrack> tracks_;
                Mode mode_{Mode::kMonophonic};
                int current_preset_{0};  // 0..kNumPresets-1
                std::array<SequencerPreset, kNumPresets> presets_{};
                int version_{1};
};

// Delay / echo module.
class DelayModule : public AudioModuleWithEnvelope {
 public:
        explicit DelayModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Delay";
        }

        [[nodiscard]] float default_parameter_value(const std::string& name) const override;

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        // Delay modules expose a dedicated XY control tab where the
        // X axis typically maps to delay time and the Y axis to
        // feedback amount, in addition to the standard Envelope and
        // Settings tabs.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

        // Tangible-level hardlinks can be expressed later as Connections,
        // but we keep the original ids here for parsing.
        [[nodiscard]] const std::vector<int>& hardlink_targets() const
        {
                return hardlink_targets_;
        }

        std::vector<int>& mutable_hardlink_targets()
        {
                return hardlink_targets_;
        }

        // Mapping between the generic XYControl UI and the Delay
        // parameters: X drives `delay` (time) and Y drives `fb`
        // (feedback amount).
        [[nodiscard]] std::optional<AudioModule::XYControlMapping>
        xy_control_mapping() const override;

 private:
         std::vector<int> hardlink_targets_;
};

// Modulation effect module (e.g. ringmod).
class ModulatorModule : public AudioModuleWithEnvelope {
 public:
        explicit ModulatorModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Modulator";
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

         // Mapping between the generic XYControl UI and the Modulator
         // parameters: X drives `effect` (flavour) and Y drives
         // `depth` (modulation depth).
         [[nodiscard]] std::optional<AudioModule::XYControlMapping>
         xy_control_mapping() const override;

        // Modulator modules expose a dedicated XY control tab where
        // the X axis typically maps to the effect flavour and the Y
        // axis to modulation depth, in addition to Envelope and
        // Settings.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;
 private:
};

// Waveshaper / distortion module.
class WaveShaperModule : public AudioModuleWithEnvelope {
 public:
        explicit WaveShaperModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "WaveShaper";
        }

         [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        // Waveshaper modules expose a dedicated XY control tab where
        // the X axis typically maps to the shaping effect and the Y
        // axis to the dry/wet mix, in addition to Envelope and
        // Settings.
        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

        // Mapping between the generic XYControl UI and the Waveshaper
        // parameters: X drives `effect` and Y drives `drywet`
        // (processing mix).
        [[nodiscard]] std::optional<AudioModule::XYControlMapping>
        xy_control_mapping() const override;
 private:
};

// Input module (external audio).
class InputModule : public AudioModuleWithEnvelope {
 public:
        explicit InputModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Input";
        }
 private:
};

// Loop player module.
class LoopModule : public AudioModuleWithEnvelope {
 public:
        explicit LoopModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Loop";
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;

        [[nodiscard]] const SettingsTabs& supported_settings_tabs() const override;

        [[nodiscard]] const std::vector<LoopDefinition>& loops() const
        {
                return loops_;
        }

        std::vector<LoopDefinition>& mutable_loops() { return loops_; }

 private:
         std::vector<LoopDefinition> loops_;
};

// Sample-based playback module.
class SampleplayModule : public AudioModule {
 public:
        explicit SampleplayModule(const std::string& id);

        [[nodiscard]] const char* module_type() const override
        {
                return "Sampleplay";
        }

        [[nodiscard]] const AudioModuleModes& supported_modes() const override;
        // Instruments as rebuilt from the SoundFont presets. Each
        // entry represents a concrete (bank, program, name) preset
        // that can be triggered via FluidSynth.
        [[nodiscard]] const std::vector<SampleInstrument>& instruments() const
        {
                return instruments_;
        }

        std::vector<SampleInstrument>& mutable_instruments()
        {
                return instruments_;
        }

        // Returns the index of the currently active instrument, or
        // -1 when there are no instruments defined.
        [[nodiscard]] int active_instrument_index() const;

        // Sets the active instrument index, clamping it to the valid
        // range [0, instruments().size()). If there are no
        // instruments, the index is set to -1.
        void set_active_instrument_index(int index);

        // Convenience helper used by the UI: advances the active
        // instrument index to the next available entry, wrapping
        // around at the end of the list.
        void CycleInstrument();

        // Returns a pointer to the currently active instrument, or
        // nullptr if there is none.
        [[nodiscard]] const SampleInstrument* active_instrument() const;

        // Logical bank/channel handling -----------------------------------
        //
        // Reactable patches for Sampleplay use the "channel" attribute
        // together with a list of <instrument> elements to describe
        // several "modes" (for example, drums vs synths). In this
        // project we interpret that attribute as a logical bank index
        // and map each bank to a specific SoundFont preset.

        // Current logical channel/bank index as loaded from the .rtp
        // attribute "channel" (typically 0 for drums, 1 for synths).
        [[nodiscard]] int channel() const { return channel_; }
        void set_channel(int channel) { channel_ = channel; }

        // Default preset indices per logical channel. The i-th element
        // in this vector represents the index in instruments_ of the
        // preset associated with logical bank i. Negative values
        // indicate that no valid preset was found for that bank.
        void set_default_preset_indices(std::vector<int> indices)
        {
                default_preset_indices_ = std::move(indices);
        }

        [[nodiscard]] const std::vector<int>& default_preset_indices() const
        {
                return default_preset_indices_;
        }

        // Switches logical bank (for example, from drums to synths) by
        // advancing the channel index and selecting the default preset
        // associated with that bank when available.
        void CycleBank();

        // Soundfont handling -------------------------------------------------
        //
        // The Sampleplay module can be associated with a single SoundFont
        // file (typically .sf2). For now we only provide a lightweight
        // loader that validates the basic SF2 header (RIFF/sfbk) and stores
        // the path for later use by the audio engine.

        [[nodiscard]] bool has_soundfont() const
        {
                return soundfont_loaded_;
        }

        [[nodiscard]] const std::string& soundfont_path() const
        {
                return soundfont_path_;
        }

        // Raw filename as declared in the Reactable patch (e.g.
        // "default.sf2"). This is kept separate from `soundfont_path_`,
        // which stores the fully resolved path validated by
        // LoadSoundfont(). UI code can use this value together with
        // soundtable::ui::loadFile to locate the asset within the
        // com.reactable/ tree.
        [[nodiscard]] const std::string& raw_soundfont_name() const
        {
                return raw_soundfont_name_;
        }

        void set_raw_soundfont_name(std::string name)
        {
                raw_soundfont_name_ = std::move(name);
        }

        // Attempts to associate this module with a SoundFont file.
        // On success, returns true and clears `error_message` (if non-null).
        // On failure, returns false and writes a short description of the
        // problem into `error_message` (if provided).
        bool LoadSoundfont(const std::string& path,
                           std::string* error_message = nullptr);

 private:
        std::vector<SampleInstrument> instruments_;
        std::string raw_soundfont_name_;
        std::string soundfont_path_;
        bool soundfont_loaded_{false};
        int active_instrument_index_{-1};
        int channel_{0};
        std::vector<int> default_preset_indices_;
};

// Creates a fresh module of the given Reactable type (the string
// returned by AudioModule::module_type()) with the default values set
// by its constructor. The New table reset uses this to return every
// module to its empty default. Returns nullptr for unknown types.
std::unique_ptr<AudioModule> CreateModuleWithDefaults(const std::string& type,
                                                      const std::string& id);

}  // namespace soundtable
