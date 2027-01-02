#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <memory>

#include <juce_gui_extra/juce_gui_extra.h>

#include "MainComponent_TextScroll.h"
#include "MainComponent_XYControl.h"
#include "TableMenu.h"

#include "InteractionSystem.h"

class AudioEngine;

namespace soundtable {
class LoopModule;
}  // namespace soundtable

#include "MainComponent_LoopFileBrowser.h"

#include "TrackingOscReceiver.h"
#include "core/AudioGraph.h"
#include "core/Scene.h"
#include "core/SampleplaySequencePlan.h"

class MainComponent : public juce::Component, public juce::Timer {
public:
    explicit MainComponent(AudioEngine& audioEngine,
                           const juce::String& initialSessionPath,
                           bool startNewSession);
    ~MainComponent() override;
    void autostartCameraTracker();

    void paint(juce::Graphics& g) override;
    void resized() override;

    // Explicit mouseMove handler that does not trigger repaints by
    // itself. Plain hover events are handled via the base
    // juce::Component implementation; visual updates are driven by
    // the timer and explicit drag/click gestures.
    void mouseMove(const juce::MouseEvent& event) override;

    void mouseDown(const juce::MouseEvent& event) override;
    void mouseDrag(const juce::MouseEvent& event) override;
    void mouseUp(const juce::MouseEvent& event) override;
    void mouseDoubleClick(const juce::MouseEvent& event) override;
    void mouseWheelMove(const juce::MouseEvent& event,
                        const juce::MouseWheelDetails& wheel) override;

    void rotationTrackingUpdate(std::unordered_map<std::int64_t, float>* rotationDeltaDegrees);
    void timerCallback() override;

    void updateAudioRoutingAndVoices(
        const std::unordered_map<std::int64_t, soundtable::ObjectInstance>& objects,
        const std::unordered_map<std::string, std::unique_ptr<soundtable::AudioModule>>& modules,
        const std::vector<soundtable::AudioGraph::Edge>& audioEdges,
        const std::unordered_map<std::string, std::int64_t>& moduleToObjectId,
        float globalVolumeGain);

    void updateRotationDrivenControllers(
        const std::unordered_map<std::int64_t, soundtable::ObjectInstance>& objects,
        const std::unordered_map<std::string, std::unique_ptr<soundtable::AudioModule>>& modules,
        const std::unordered_map<std::int64_t, float>& rotationDeltaDegrees);

    void updateSequencerAndPulses(
        const std::vector<soundtable::AudioGraph::Edge>& graphEdges,
        double dt);

    void runSequencerStep(
        int stepIndex,
        const std::vector<soundtable::AudioGraph::Edge>& graphEdges);

private:
    struct GeometryCache {
        std::unordered_map<std::string, std::int64_t> moduleToObjectId;
    };

    [[nodiscard]] GeometryCache buildGeometryCache() const;

    void paintCentralPulses(juce::Graphics& g,
                            const juce::Rectangle<float>& bounds,
                            juce::Point<float> centre) const;

    void paintObjectsAndPanels(juce::Graphics& g,
                               const juce::Rectangle<float>& bounds,
                               double bpmLabelAlpha,
                               double nowSeconds);

    void paintSequencerOverlays(juce::Graphics& g,
                                const juce::Rectangle<float>& bounds,
                                juce::Point<float> centre) const;

    void paintDockAndHud(juce::Graphics& g,
                         const juce::Rectangle<float>& bounds,
                         const juce::Rectangle<float>& dockAreaUi,
                         double bpmLabelAlpha);

    void paintModuleConnections(juce::Graphics& g,
                                const juce::Rectangle<float>& bounds,
                                juce::Point<float> centre,
                                const void* visualFrameState);

    juce::Path connectionPathScratch_;

    [[nodiscard]] bool isInsideMusicArea(
        const soundtable::ObjectInstance& obj) const;

    void reconcileSpatialRouting();

    // Map an ObjectInstance in table space (centre-origin, radius 1)
    // to component-space pixels for a given bounds rectangle.
    static juce::Point<float> objectTableToScreen(
        const soundtable::ObjectInstance& obj,
        const juce::Rectangle<float>& bounds);

    [[nodiscard]] float moduleControlRotation(const soundtable::ObjectInstance& obj) const;

    // Generic pointer handlers shared by mouse and external TUIO
    // cursor input.
    void handlePointerDown(juce::Point<float> position,
                           const juce::ModifierKeys& mods);
    void handlePointerDrag(juce::Point<float> position,
                           const juce::ModifierKeys& mods);
    void handlePointerUp(const juce::ModifierKeys& mods);

    // Entry points used by TrackingOscReceiver to mirror TUIO 2Dcur
    // events into the same interaction model as the mouse. The
    // coordinates are normalised in [0,1] over the full component
    // bounds and projected to pixels internally.
    void handleTuioCursorDown(float normX, float normY);
    void handleTuioCursorMove(float normX, float normY);
    void handleTuioCursorUp();

    void applyControlDropMuteIfNeeded(const juce::ModifierKeys& mods);

    // When changing the pitch or frequency control of a module (for
    // example, via the side Freq bar, the radial pitch UI or by
    // rotating the tangible), decide whether we should retrigger its
    // audio envelope. For Oscillator modules we treat any
    // pitch/frequency change as a new note event and explicitly
    // restart the per-voice envelope so that the updated ADSR
    // settings are applied consistently, matching MIDI-style
    // retrigger semantics.
    void maybeRetriggerOscillatorOnFreqChange(
        const std::string& moduleId,
        soundtable::AudioModule* module);

    // When the sustain-related shape of an Oscillator envelope
    // changes (for example, points_y in the Reactable envelope),
    // update the sustain level used by the currently assigned voice
    // so that the audible volume reflects the new sustain without
    // requiring a note retrigger.
    void updateOscillatorSustainFromEnvelope(const std::string& moduleId);

    bool loadAtlasResources();
    bool unloadAtlasResources();

    AudioEngine& audioEngine_;
    soundtable::Scene scene_;

    // Logical audio graph derived from the Scene. This is the Phase 2
    // building block towards per-connection audio buffers: it captures
    // modules as nodes and connections as typed edges (audio/MIDI).
    soundtable::AudioGraph audioGraph_;

    // OSC bridge that updates the Scene from tracking messages.
    TrackingOscReceiver trackingOscReceiver_{scene_, 3333};

    // Tracking state for simple click-and-drag interaction.
    std::optional<std::int64_t> draggedObjectId_;

    // Last known angle in degrees for each tracked object, used to
    // compute per-frame rotation deltas that modulate module
    // frequency parameters.
    std::unordered_map<std::int64_t, float> lastObjectAngleDegrees_;

    // Automatic audio routes share a mute key per source output. Hardlinks
    // and control links keep a mute key per connection.
    std::unordered_set<std::string> mutedConnections_;
    [[nodiscard]] std::string connectionMuteKey(const soundtable::Connection& connection) const;
    [[nodiscard]] bool isConnectionMuted(const soundtable::Connection& connection) const;
    std::unordered_set<std::string> toggledSpatialHardlinks_;
    std::unordered_set<std::string> removedSpatialModules_;

    // Pairs of objects that are currently colliding (touching) and have
    // already triggered a hardlink toggle while in contact. Used to
    // detect new collision events as objects move.
    std::unordered_set<std::string> activeHardlinkCollisions_;

    std::optional<std::uint64_t> audioGraphRevision_;
    std::optional<std::uint64_t> audioGraphGeometryRevision_;
    std::unordered_set<std::string> activeAudioGraphModules_;

    struct SpatialRoutingInputs {
        std::uint64_t geometry;
        std::uint64_t topology;
        juce::Rectangle<int> bounds;
        bool operator==(const SpatialRoutingInputs&) const = default;
    };
    std::optional<SpatialRoutingInputs> spatialRoutingInputs_;

    // Transport / tempo visualisation.
    float bpm_{120.0F};
    double beatPhase_{0.0};
    int beatIndex_{0};

    // Timestamp (seconds, hi-res clock) of the last time the global
    // BPM value changed in response to user interaction. Used by the
    // paint code to show a transient BPM label that fades out after a
    // short period of inactivity.
    double bpmLastChangeSeconds_{0.0};

    // Lightweight input activity indicator driven by OSC/TUIO
    // traffic. The UI shows a small label ("OSC" or "TUIO") near
    // the top-right corner of the component, just to the left of the
    // dock strip, along with a short-lived green dot that flashes on
    // each received message. The label disappears after 60 seconds
    // of inactivity.
    enum class InputActivityKind { kNone = 0, kOsc = 1, kTuio = 2 };
    struct InputActivityDisplay {
        InputActivityKind kind{InputActivityKind::kNone};
        bool pulse{false};

        bool operator==(const InputActivityDisplay&) const = default;
    };
    InputActivityKind lastInputActivityKind_{InputActivityKind::kNone};
    double lastInputActivitySeconds_{0.0};
    [[nodiscard]] InputActivityDisplay inputActivityDisplay(double nowSeconds) const;
    [[nodiscard]] double getBpmLabelAlpha(double nowSeconds) const;

    // Sampleplay instrument label visibility: per-module timestamp of
    // the last time the instrument was changed or the module entered
    // the musical area. Used by the paint code to fade out the
    // instrument title after a short period of inactivity.
    std::unordered_map<std::string, double>
        sampleplayLabelLastChangeSeconds_;

    // Loop sample label visibility: per-module timestamp of the last
    // time the selected slot changed or the module entered the
    // musical area. Used by the paint code to fade out the currently
    // selected loop filename after a short period of inactivity.
    std::unordered_map<std::string, double>
        loopLabelLastChangeSeconds_;

    // Delay feedback note overlay: per-DelayModule state storing the
    // most recently selected small segment (index in [0,7]) and the
    // timestamp of that change. Used by the paint code to draw a
    // short-lived tempo note icon near the top-left of the node when
    // the user selects one of the discrete delay durations in
    // feedback mode.
    struct DelayNoteOverlayState {
        int segmentIndex{-1};
        double lastChangeSeconds{0.0};
    };

    std::unordered_map<std::string, DelayNoteOverlayState>
        delayNoteOverlays_;

    // Loop playhead trail: recent history of playback phases per
    // Loop module so that the UI can render a short white trail
    // behind the rotating red play bar. Samples are kept within a
    // small time window and capped to a fixed maximum count to keep
    // the structure lightweight.
    struct LoopPlayTrailSample {
        float phase01{0.0F};
        double timestampSeconds{0.0};
    };

    std::unordered_map<std::string, std::vector<LoopPlayTrailSample>>
        loopPlayTrails_;

    // Last timer tick timestamp (seconds) used to derive dt for
    // animations, so visuals remain stable if the timer frequency
    // changes.
    double lastTimerSeconds_{0.0};

    // Last repaint timestamp (seconds) used to cap the maximum UI
    // refresh rate independently of the timer frequency. This allows
    // us to run audio/logic updates at a higher rate while keeping
    // the more expensive paint calls at a lower, but still smooth,
    // cadence.
    double lastRepaintSeconds_{0.0};
    bool fullRepaintPending_{true};
    bool paintedCentralPulses_{false};
    InputActivityDisplay paintedInputActivity_;
    double paintedBpmLabelAlpha_{0.0};

    // Cached background image for the static table geometry
    // (black backdrop, coloured disc and soft outer ring). This is
    // rendered only when the component bounds or the table colour
    // change, so that hot paint paths can simply blit the cached
    // image instead of rebuilding gradients and edge tables every
    // frame.
    juce::Image tableBackgroundCache_;
    bool tableBackgroundDirty_{true};

    // Cached background panel for the right-hand dock strip
    // (rounded rectangle + outline + static "Dock" title). The
    // dynamic dock contents (bubbles, icons, BPM labels) are still
    // drawn every frame, but the expensive panel geometry and text
    // are rendered once per size change.
    juce::Image dockBackgroundCache_;
    bool dockBackgroundDirty_{true};

    // Master output (type=Output in .rtp) presentation state.
    juce::Colour masterColour_{juce::Colours::white};
    bool masterMuted_{false};

    struct Pulse {
        float age{0.0F};
        bool strong{false};
    };

    std::vector<Pulse> pulses_;
    static constexpr float kCentralDotRadius = 6.0F;
    static constexpr float kCentralRippleReach = 50.0F;

    // Animation phases.
    double connectionFlowPhase_{0.0};

    // Visual sequencer phase used only for UI widgets
    // (independent from the audio runtime).
    double sequencerPhase_{0.0};
    int sequencerStep_{0};

    // Ring blink: the last step that actually sent a note and the
    // wall-clock second it fired; the outer ring paints that
    // segment red and fades it back over a few hundred ms.
    int sequencerBlinkStep_{-1};
    double sequencerBlinkSeconds_{0.0};

    // Audio sequencer phase/step (16 steps per bar) used by the
    // monophonic runtime of the Sequencer module.
    double sequencerAudioPhase_{0.0};
    int sequencerAudioStep_{0};

    // Contador absoluto de steps de audio avanzados desde el inicio
    // del transporte. Se usa para garantizar que, si el timer se
    // retrasa y se saltan varios steps ideales entre dos llamadas a
    // `timerCallback`, se ejecuten todos los pasos intermedios en
    // orden en lugar de sólo el último, reduciendo saltos
    // perceptibles en el patrón rítmico.
    std::int64_t sequencerAudioStepCounter_{0};

    // Simple beat counter advancing with the global transport.
    // Used to tag MidiNoteEvent events with a beat position without
    // introducing a full MIDI scheduler yet.
    double transportBeats_{0.0};

    // High-resolution pulse counter used for BPM-synchronised
    // centre ripples. Internally we run at two pulses per beat
    // (eight per 4/4 bar) so that we can apply small phase
    // adjustments without affecting the audio transport; only
    // every second pulse (quarter-note rate) is actually rendered.
    int lastPulseStep_{0};

    // When true, Sequencer steps modulate the volume (velocity) of
    // destination modules: note velocity in Sampleplay and the
    // per-module sequencer gain factor in Oscillator. When false,
    // the Sequencer only controls pitch/trigger and volume is
    // assumed to be controlled by other MIDI sources.
    bool sequencerControlsVolume_{true};

    // Per-oscillator gain factor driven by the Sequencer when
    // `sequencerControlsVolume_` is true. This represents the
    // instantaneous MIDI velocity mapped to [0,1] for each
    // Oscillator module and is applied on top of the user-facing
    // `gain` parameter (white handle). The effective audio gain is
    // the minimum of the module `gain` and this sequencer factor,
    // and the corresponding grey handle in the UI cannot exceed the
    // white handle.
    std::unordered_map<std::string, float> oscillatorSequencerGain_;

    // Set of module ids that are currently contributing audible audio
    // to the master bus. Used by the visual layer to decide which
    // lines should display a waveform instead of a plain line.
    std::unordered_set<std::string> modulesWithActiveAudio_;

    // Mapping from module id to the AudioEngine voice index currently
    // representing its audio chain (generator and optional downstream
    // module). This lets the paint code fetch a module-specific
    // waveform instead of relying on the global mix only.
    std::unordered_map<std::string, int> moduleVoiceIndex_;
    // Level inputs of each oscillator voice from the last routing pass,
    // so sequencer gain steps can be resolved on the audio thread.
    struct OscillatorVoiceRoute {
        std::string moduleId;
        bool controlsGain{false};
        float baseLevel{0.0F};
        float levelRange{0.0F};
        float userGain{0.0F};
        float outputScale{0.0F};
    };
    static constexpr std::size_t kOscillatorVoiceSlots = 16;  // AudioEngine::kMaxVoices
    std::array<OscillatorVoiceRoute, kOscillatorVoiceSlots> oscillatorVoiceRoutes_;

    // Ids of the Filter modules currently driving the global
    // Sampleplay and Loop buses, as resolved by the audio routing
    // step. Used by the paint layer to decide when a Filter radial
    // should reflect the corresponding bus waveform (FX output)
    // instead of only aggregating its raw inputs.
    std::string currentSampleplayFilterModuleId_{};
    std::unordered_set<std::string> sampleplayRoutedModules_;
    std::string currentLoopFilterModuleId_{};

    struct BusFilterLogState {
        std::string sampleplayFilterModuleId;
        int sampleplayFilterMode{0};
        double sampleplayFilterCutoffHz{0.0};
        float sampleplayFilterQ{0.7071F};
        std::string loopFilterModuleId;
        int loopFilterMode{0};
        double loopFilterCutoffHz{0.0};
        float loopFilterQ{0.7071F};
    };

    std::optional<BusFilterLogState> lastBusFilterLogState_{};

    // Visual source mapping per audio connection. This is the first
    // step towards conceptual "per-connection buffers": rather than
    // deciding ad-hoc in the paint code whether a connection should
    // use pre- or post-filter signal (or Sampleplay), the audio-side
    // logic fills this map based on the Scene and the module→voice
    // mapping. Later, when an explicit audio graph with per-connection
    // taps exists, this structure will be able to point at real
    // per-connection buffers in the engine.
    struct ConnectionVisualSource {
        enum class Kind { kNone = 0, kVoicePre, kVoicePost, kSampleplay };
        Kind kind{Kind::kNone};
        int voiceIndex{-1};  // válido para kVoicePre/kVoicePost
    };

    std::unordered_map<std::string, ConnectionVisualSource>
        connectionVisualSources_;

    // Per-instrument side controls (left: freq, right: gain).
    std::int64_t sideControlObjectId_{0};
    enum class SideControlKind { kNone = 0, kFreq = 1, kGain = 2 };
    SideControlKind sideControlKind_{SideControlKind::kNone};

    // Per-module adjustment mode control (bottom button + radial menu).
    // The bottom button lives in the gap between the left/right side
    // controls. Dragging from that button towards the module's local
    // left axis reveals a small radial menu of supported modes
    // (waveforms, filter types, etc.) around the node. When the user
    // releases the pointer over one of the radial icons, the
    // corresponding mode index is applied via the AudioModule mode API.
    std::int64_t modeControlObjectId_{0};
    juce::Point<float> modeDragStartLocal_{};
    bool modeDragActive_{false};
    float modeDragProgress_{0.0F};
    struct ModeSelectionState {
        std::string moduleId;
        bool menuVisible{false};
    };
    ModeSelectionState modeSelection_{};

    struct AtlasSprite {
        juce::Rectangle<int> bounds;
    };

    juce::Image atlasImage_;
    std::unordered_map<std::string, AtlasSprite> atlasSprites_;
    bool atlasLoaded_{false};

    // Cache of pre-scaled atlas icons keyed by sprite id and
    // destination size. This avoids re-sampling the large atlas
    // image on every frame when drawing module and dock icons; the
    // cached images remain in SingleChannel format so they can still
    // be tinted at paint time via Graphics::setColour.
    std::unordered_map<std::string, juce::Image> atlasIconCache_;

    // Dock (right-hand strip) scroll state.
    float dockScrollOffset_{0.0F};
    bool isDraggingDockScroll_{false};
    float dockLastDragY_{0.0F};

    // Dock width calculation constants.
    static constexpr float kDockMaxWidth = 100.0F;
    static constexpr float kDockWidthRatio = 0.20F;

    // Default module panel size in component-space pixels.
    // Use a square window area; tabs live just below it.
    static constexpr float kModulePanelWidth = 110.0F;
    static constexpr float kModulePanelHeight = 110.0F;

    [[nodiscard]] float calculateDockWidth(float boundsWidth) const {
        return juce::jmin(kDockMaxWidth, boundsWidth * kDockWidthRatio);
    }

    void invalidateTableBackground();
    void renderTableBackgroundIfNeeded(const juce::Rectangle<int>& bounds);

    void requestSceneRepaint() noexcept { fullRepaintPending_ = true; }
    void updateSceneRepaint(double nowSeconds);

    void initialiseTableMenu();
    void toggleCameraTracker();
    void startCameraTracker();
    void checkCameraTracker();
    void saveTable();
    void newTable();
    void dockAllObjects();
    soundtable::ui::TableProject tableProject_;
    juce::TextButton tableMenuButton_{juce::String::fromUTF8("\xe2\x89\xa1")};
    soundtable::ui::TableMenu tableMenu_{tableProject_};
    std::unique_ptr<juce::ChildProcess> cameraTracker_;
    juce::String pendingCameraTrackerToken_;
    bool cameraTrackerStopping_{false};
    std::unique_ptr<juce::FileChooser> saveTableChooser_;
    bool tuioMenuGesture_{false};
    juce::Point<int> tuioMenuPosition_;
    juce::Component::SafePointer<juce::Button> tuioMenuButton_;

    void invalidateDockBackground();
    void renderDockBackgroundIfNeeded(
        const juce::Rectangle<int>& dockBounds);

    // Retrieve or lazily create a pre-scaled SingleChannel icon
    // image for the given atlas sprite id and destination size. The
    // returned image can be drawn with drawImageAt after setting the
    // desired tint colour on the Graphics context. Returns an
    // invalid image if the sprite is not found or the atlas is not
    // loaded.
    [[nodiscard]] juce::Image getCachedAtlasIcon(const std::string& iconId,
                                                 int destWidth,
                                                 int destHeight);

    void paintNodeBodyAndOutline(juce::Graphics& g,
                                 float cx,
                                 float cy,
                                 float nodeRadius,
                                 juce::Colour bodyColour);

    void paintNodeSideControls(juce::Graphics& g,
                               const soundtable::ObjectInstance& object,
                               const soundtable::AudioModule* moduleForObject,
                               float cx,
                               float cy,
                               float ringRadius,
                               float sliderTop,
                               float sliderBottom,
                               float freqValue,
                               float gainValue,
                               bool showFreqControl,
                               bool showGainControl);

    void paintNodeIconAndModeButton(juce::Graphics& g,
                                    const soundtable::ObjectInstance& object,
                                    const soundtable::AudioModule* moduleForObject,
                                    float cx,
                                    float cy,
                                    float nodeRadius,
                                    juce::Colour bodyColour);

    void paintNodeModeOverlayAndIcons(juce::Graphics& g,
                                      const soundtable::ObjectInstance& object,
                                      const soundtable::AudioModule* moduleForObject,
                                      float cx,
                                      float cy,
                                      float ringRadius,
                                      float sliderTop,
                                      float sliderBottom,
                                      float nodeRadius);

    void paintNodeLabelsAndLoopTrail(juce::Graphics& g,
                                     const soundtable::AudioModule* moduleForObject,
                                     float cx,
                                     float cy,
                                     float nodeRadius,
                                     float ringRadius,
                                     juce::Colour bodyColour,
                                     double nowSeconds);

    void paintNodeModulePanel(juce::Graphics& g,
                              const juce::Rectangle<float>& bounds,
                              const soundtable::ObjectInstance& object,
                              const soundtable::AudioModule* moduleForObject,
                              float cx,
                              float cy,
                              bool insideMusic);

    void paintNodeDebugOverlay(juce::Graphics& g,
                               const soundtable::ObjectInstance& object,
                               float cx,
                               float cy,
                               float nodeRadius) const;

    void paintNodeTempoOverlay(juce::Graphics& g,
                               const soundtable::AudioModule* moduleForObject,
                               float cx,
                               float cy,
                               float nodeRadius,
                               double bpmLabelAlpha) const;

    void paintDelayNoteOverlay(juce::Graphics& g,
                               const soundtable::AudioModule* moduleForObject,
                               const std::string& moduleId,
                               float cx,
                               float cy,
                               float nodeRadius,
                               double nowSeconds);

    // Per-module detail panel anchored near the node.
    struct ModulePanelState {
        enum class Tab {
            kEnvelope = 0,
            kSettings = 1,
            // Loop-specific tab used for file/sample selection.
            kLoopFiles = 2,
            // Generic 2D XY control pad (e.g. Filter, LFO).
            kXYControl = 3,
            // Oscillator sub-oscillator layering view.
            kSuboscillators = 4,
            // Piano-roll view for free real-time note playback.
            kPianoRoll = 5,
            // Sequencer Monophonic Pitch: 16 bars of semitone
            // offsets relative to the base note.
            kSeqPitch = 6,
            // Sequencer Volume: 16 bars of step velocities.
            kSeqVolume = 7,
        };

        std::string moduleId;
        Tab activeTab{Tab::kSettings};
        bool visible{false};
        // Sub-oscillator selected in the Suboscillators panel whose
        // selector cell is highlighted (dark red) and whose waveform,
        // amplitude, detune and transpose the sliders below edit.
        int selectedSubOscillator{0};
    };

    // Per-module panel state; allows multiple detail panels to be
    // open simultaneously, one per logical module.
    std::unordered_map<std::string, ModulePanelState> modulePanels_;

    // Piano-roll performance state per module. `pianoRollHeldMidi_`
    // holds the note currently sustained (absent when idle) and
    // `pianoRollActiveMidi_` the last note played; both feed the
    // piano-roll display strip and let the audio routing gate the
    // oscillator voice like a MIDI note. `pianoRollBaseMidi_`
    // captures the lower-block octave at the first note-on of a
    // performance and keeps it fixed while the piano is in use.
    std::unordered_map<std::string, int> pianoRollHeldMidi_;
    std::unordered_map<std::string, int> pianoRollActiveMidi_;
    std::unordered_map<std::string, int> pianoRollBaseMidi_;

    void pianoRollNoteOn(const std::string& moduleId, int midi);
    void pianoRollNoteOff(const std::string& moduleId);
    [[nodiscard]] int pianoRollHeldNote(
        const std::string& moduleId) const;
    [[nodiscard]] int pianoRollBaseMidi(
        const std::string& moduleId) const;

    // 16-slot selection ring around a Sequencer node (the module's
    // outer circle): returns the step index whose slot contains
    // `position`, or -1 when the pointer misses the ring.
    [[nodiscard]] int sequencerRingSlotAt(
        const soundtable::ObjectInstance& object,
        const juce::Rectangle<float>& bounds,
        juce::Point<float> position) const;

    // Lightweight per-LoopModule browser state and associated
    // TextScrollList. The concrete behaviour lives in the
    // LoopFileBrowser helper.
    using LoopFileBrowserState = LoopFileBrowser::State;
    std::unordered_map<std::string, LoopFileBrowserState>
        loopFileBrowsers_;
    std::unordered_map<std::string,
                       std::unique_ptr<soundtable::ui::TextScrollList>>
        loopFileLists_;

    // Per-TempoModule BPM preset lists backed by TextScrollList.
    std::unordered_map<std::string,
                       std::unique_ptr<soundtable::ui::TextScrollList>>
        tempoPresetLists_;

    // Per-module XY control instances used by modules that expose an
    // XY pad tab (e.g. Filter, LFO). These are lightweight UI-only
    // components; their logical values are mapped to module
    // parameters on demand.
    std::unordered_map<std::string,
                       std::unique_ptr<soundtable::ui::XYControl>>
        xyControls_;

    // Resolved base directory for com.reactable/Samples used by the
    // Loop file browser. May be empty when assets are not available.
    juce::File samplesRootDir_{}
        ;

    // Helper that encapsulates Loop file browser logic (directory
    // traversal, TextScrollList population and selection handling).
    std::unique_ptr<class LoopFileBrowser> loopFileBrowser_;

    // Generic drag state for per-module detail panels (Envelope, LoopFiles,
    // and future settings views). When a gesture starts inside a panel's
    // interactive area, this structure captures ownership of the pointer so
    // that drags do not leak into global gestures such as line cutting or
    // module moves.
    enum class PanelDragKind {
        kNone = 0,
        // Continuous ADSR envelope adjustment on one of the four bars.
        kEnvelopeBar,
        // Vertical scrolling over the LoopFiles TextScrollList.
        kLoopFilesScroll,
        // Continuous drag inside the per-module XY control pad.
        kXYControl,
        // Continuous drag on one of the Suboscillators panel sliders.
        // The index identifies the slider: 0 = amplitude, 1 = detune,
        // 2 = transpose.
        kSubOscillatorSlider,
        // Continuous drag on one of the Oscillator Bite/Sweep
        // sliders in the cog tab. The index identifies the slider:
        // 0 = bite, 1 = sweep.
        kOscSettingSlider,
        // Pointer held on a piano-roll bar: the gesture owns the
        // pointer until release so notes play while held, like a
        // MIDI key. `index` carries the last note-on MIDI value.
        kPianoRoll,
        // Continuous drag on one of the Sequencer pitch bars; the
        // index is the step being edited.
        kSeqPitchBar,
        // Continuous drag on one of the Sequencer volume bars; the
        // index is the step being edited.
        kSeqVolumeBar,
    };

    struct ActivePanelDrag {
        PanelDragKind kind{PanelDragKind::kNone};
        std::string moduleId;
        // Per-kind index (for example, 0..3 for envelope bars).
        int index{-1};
    };

    std::optional<ActivePanelDrag> activePanelDrag_;

    // Geometry for the module detail panel relative to an object
    // on the table.
    [[nodiscard]] juce::Rectangle<float> getModulePanelBounds(
        const soundtable::ObjectInstance& object,
        const juce::Rectangle<float>& bounds) const;

    void toggleHardlinkBetweenObjects(std::int64_t objectIdA,
                                      std::int64_t objectIdB);

    // Prepare numeric beat and sequencer notes; dispatch belongs to audio.
    void prepareSampleplaySchedule(
        const std::vector<soundtable::AudioGraph::Edge>& graphEdges,
        const GeometryCache& geometry, float globalVolumeGain);
    soundtable::SampleplaySequencePlan sampleplayPlanScratch_;

    // Mark the Sampleplay instrument label for a given module id as
    // recently active so that the UI keeps it visible and restarts
    // its fade-out timer.
    void markSampleplayInstrumentLabelActive(const std::string& moduleId);

    // Mark the Loop sample label for a given module id as recently
    // active so that the UI keeps it visible and restarts its
    // fade-out timer.
    void markLoopSampleLabelActive(const std::string& moduleId);

    // Mark the Delay feedback note overlay for a given module id as
    // recently changed, storing the active small segment index. This
    // drives a short-lived tempo note icon overlay near the
    // top-left corner of the Delay node in feedback mode.
    void markDelayNoteSegmentActive(const std::string& moduleId,
                                    int segmentIndex);

    // Loop file browser helpers used by the LoopFiles panel tab.
    [[nodiscard]] soundtable::ui::TextScrollList*
    getLoopFileList(const std::string& moduleId,
                    const soundtable::LoopModule& loopModule);

    // Tempo BPM preset helpers used by the Tempo settings tab.
    [[nodiscard]] soundtable::ui::TextScrollList*
    getOrCreateTempoPresetList(const std::string& moduleId);

    // XY control helpers used by modules exposing the XY settings tab.
    [[nodiscard]] soundtable::ui::XYControl*
    getOrCreateXYControl(const std::string& moduleId);

    // Touch interface state.
    bool isTouchActive_{false};
    bool isTouchHeld_{false};
    bool touchStartedInDock_{false};

    // Explicit interaction mode flag: when true, the current gesture
    // is interpreted as a "cut" gesture (red cursor + trail) that
    // can mute lines by crossing them. When false, the gesture is a
    // regular interaction (drag modules, adjust side controls, click
    // and hold on lines, etc.) rendered with a white cursor.
    bool isCutModeActive_{false};
    juce::Point<float> currentTouchPosition_;

    // Last known pointer position in component coordinates, updated on
    // pointer down and drag. Used by pointer-up handlers that need the
    // release position (for example, selecting a mode from the radial
    // adjustment menu) even though the JUCE mouseUp callback only
    // forwards modifier keys.
    juce::Point<float> lastPointerPosition_{};

    struct TrailPoint {
        juce::Point<float> position;
        double timestamp;  // High-resolution timestamp in seconds.
    };
    std::vector<TrailPoint> touchTrail_;
    static constexpr int kMaxTrailPoints = 500;
    static constexpr bool kEnableTrailFade = true;
    static constexpr double kTrailFadeDurationSeconds = 0.4;

    // Line cutting with touch: track connections and object-to-center
    // lines that have been "cut" during the current touch drag and
    // should toggle their mute state when the touch is released.
    std::unordered_set<std::string> touchCutConnections_;
    std::unordered_set<std::int64_t> touchCutObjects_;
    
    // Track which lines are currently being intersected (in the
    // intersection zone) to detect when we enter/exit and toggle only
    // on transitions.
    std::unordered_set<std::string> touchCurrentlyIntersectingConnections_;
    std::unordered_set<std::int64_t> touchCurrentlyIntersectingObjects_;

    // Click-and-hold mute state: when the user clicks on a sound line,
    // the module is muted while the button is held down. The split point
    // (normalized 0-1) along the connection determines where the waveform
    // visibility transitions to dashed line.
    struct ConnectionHoldState {
        std::string connection_key;
        std::int64_t object_id{0};   // For object-to-center lines.
        bool is_object_line{false};  // True if object-to-center, false if module-to-module.
        float split_point{0.0F};     // Normalized position along the line (0=source, 1=destination).
        // When true, releasing the hold should unmute the underlying
        // connection or radial if it was muted at the start of the
        // gesture. This lets users click/hold on an already-muted
        // line to clear its mute without performing a cut gesture.
        bool unmute_on_release{false};
        std::string mute_key;
    };
    std::optional<ConnectionHoldState> activeConnectionHold_;

    // Centralised interaction façade that receives normalised pointer and
    // wheel events from mouse and TUIO sources and forwards them into the
    // shared input logic.
    soundtable::ui::InteractionSystem interactionSystem_{*this};

    // Allow the interaction system to access private helpers and state so
    // that it can delegate to the existing input logic without duplicating
    // public wrappers.
    friend class soundtable::ui::InteractionSystem;

    // Rebuild the mapping from Scene::connections() to visual
    // waveform sources (pre/post voice or Sampleplay) using the
    // current module→voice assignment and module metadata. This lets
    // the paint code query a single source per connection instead of
    // reimplementing routing heuristics.
    void updateConnectionVisualSources();

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(MainComponent)
};
