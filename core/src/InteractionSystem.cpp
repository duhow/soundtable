#include "InteractionSystem.h"

#include "AudioEngine.h"
#include "MainComponent.h"
#include "MainComponent_ModulePanelEnvelope.h"
#include "MainComponent_ModulePanelOscSettings.h"
#include "MainComponent_ModulePanelSequencer.h"
#include "MainComponent_ModulePanelSubOscillators.h"
#include "MainComponent_PianoRoll.h"
#include "MainComponentHelpers.h"
#include "core/AudioModules.h"

namespace soundtable::ui {

namespace {

juce::ModifierKeys buildModifierKeys(const InteractionSystem::PointerEvent& event)
{
    juce::ModifierKeys mods;
    if (event.isRightButton) {
        mods = mods.withFlags(juce::ModifierKeys::rightButtonModifier);
    }
    if (event.isCtrlDown) {
        mods = mods.withFlags(juce::ModifierKeys::ctrlModifier);
    }
    if (event.isShiftDown) {
        mods = mods.withFlags(juce::ModifierKeys::shiftModifier);
    }
    return mods;
}

}  // namespace

InteractionSystem::InteractionSystem(MainComponent& owner) noexcept
    : owner_(owner)
{
}

void InteractionSystem::handlePointerDown(const PointerEvent& event)
{
    // Queue damage even when an interaction returns before the end of its handler.
    owner_.requestSceneRepaint();
    cutGeometryRevision_.reset();
    cutTopologyRevision_.reset();
    const auto bounds = owner_.getLocalBounds().toFloat();
    const float radius = 30.0F;
    const bool isRightClick = event.isRightButton;

    const juce::Point<float> position = event.position;
    const juce::ModifierKeys mods = buildModifierKeys(event);

    // Any new pointer-down gesture cancels active panel drags.
    owner_.activePanelDrag_.reset();

    // Track touch interface state for visual feedback.
    owner_.isTouchActive_ = true;
    owner_.isTouchHeld_ = false;
    owner_.currentTouchPosition_ = position;
    owner_.touchTrail_.clear();
    owner_.touchCutConnections_.clear();
    owner_.touchCutObjects_.clear();
    owner_.touchCurrentlyIntersectingConnections_.clear();
    owner_.touchCurrentlyIntersectingObjects_.clear();
    // Reset cut mode; it will only be enabled explicitly at the end
    // of this handler if the pointer started on empty musical space
    // (no module, no line, no dock interaction).
    owner_.isCutModeActive_ = false;

    // Determine if touch started in dock area.
    const float dockWidthMain = owner_.calculateDockWidth(bounds.getWidth());
    auto boundsCopy = bounds;
    juce::Rectangle<float> dockAreaMain =
        boundsCopy.removeFromRight(dockWidthMain);
    owner_.touchStartedInDock_ = dockAreaMain.contains(position);

    // Remember the start position so that pointer-up logic that does
    // not receive coordinates (e.g. radial mode selection) can still
    // reason about where the gesture finished.
    owner_.lastPointerPosition_ = position;

    // If a per-module detail panel is visible, give it priority so
    // clicks on its tabs do not start other gestures such as drags
    // or cut-mode.
    if (!owner_.modulePanels_.empty()) {
        const auto& objects = owner_.scene_.objects();
        const auto& modules = owner_.scene_.modules();

        for (auto& [moduleId, panelState] : owner_.modulePanels_) {
            if (!panelState.visible) {
                continue;
            }

            const soundtable::ObjectInstance* panelObject = nullptr;
            for (const auto& [id, obj] : objects) {
                juce::ignoreUnused(id);
                if (obj.logical_id() == moduleId && !obj.docked()) {
                    panelObject = &obj;
                    break;
                }
            }

            if (panelObject == nullptr ||
                !owner_.isInsideMusicArea(*panelObject)) {
                continue;
            }
            const auto centrePos =
                MainComponent::objectTableToScreen(*panelObject, bounds);
            const float cx = centrePos.x;
            const float cy = centrePos.y;

            const float rotationAngle = owner_.moduleControlRotation(*panelObject);

            juce::Point<float> localPos = position;
            if (rotationAngle != 0.0F) {
                localPos = localPos.transformedBy(
                    juce::AffineTransform::rotation(-rotationAngle,
                                                    cx, cy));
            }

            const auto panelBounds =
                owner_.getModulePanelBounds(*panelObject, bounds);
            const auto modIt = modules.find(panelState.moduleId);
            const soundtable::AudioModule* moduleForPanel =
                (modIt != modules.end() && modIt->second != nullptr)
                    ? modIt->second.get()
                    : nullptr;

            // Tab hit-test: square tabs just below the panel, using
            // the same geometry as in the paint path. Consult the
            // module for its supported settings tabs so that the
            // interaction logic stays in sync with the visual
            // ordering.
            constexpr float kTabStripHeight = 26.0F;
            const soundtable::AudioModule::SettingsTabs* settingsTabsPtr =
                nullptr;
            if (moduleForPanel != nullptr) {
                settingsTabsPtr =
                    &moduleForPanel->supported_settings_tabs();
            }
            const int settingsTabCount =
                (settingsTabsPtr != nullptr)
                    ? static_cast<int>(settingsTabsPtr->size())
                    : 0;
            const int tabCount = settingsTabCount + 1;  // + close
            const float tabSide = kTabStripHeight;
            const float tabSpacing = 0.0F;
            const float tabOriginX = panelBounds.getX();
            const float tabOriginY = panelBounds.getBottom();

            int hitIndex = -1;
            for (int i = 0; i < tabCount; ++i) {
                const float x = tabOriginX +
                                (tabSide + tabSpacing) *
                                    static_cast<float>(i);
                juce::Rectangle<float> tabBounds(
                    x, tabOriginY, tabSide, kTabStripHeight);
                if (tabBounds.contains(localPos)) {
                    hitIndex = i;
                    break;
                }
            }

            if (hitIndex >= 0) {
                const int closeIndex = settingsTabCount;

                if (hitIndex == closeIndex) {
                    panelState.visible = false;
                } else if (settingsTabsPtr != nullptr &&
                           hitIndex >= 0 &&
                           hitIndex < settingsTabCount) {
                    const auto& desc =
                        (*settingsTabsPtr)[static_cast<std::size_t>(
                            hitIndex)];
                    using Kind = soundtable::AudioModule::SettingsTabKind;
                    switch (desc.kind) {
                    case Kind::kEnvelope:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kEnvelope;
                        break;
                    case Kind::kLoopFiles:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kLoopFiles;
                        break;
                    case Kind::kXYControl:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kXYControl;
                        break;
                    case Kind::kSuboscillators:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kSuboscillators;
                        break;
                    case Kind::kPianoRoll:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kPianoRoll;
                        break;
                    case Kind::kSequencerPitch:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kSeqPitch;
                        break;
                    case Kind::kSequencerVolume:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kSeqVolume;
                        break;
                    case Kind::kSettings:
                    default:
                        panelState.activeTab =
                            MainComponent::ModulePanelState::Tab::kSettings;
                        break;
                    }
                }

                return;
            }

            // If no tab was clicked, handle interaction inside the
            // Envelope content area (ADSR bars and preset buttons)
            // when the Envelope tab is active.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kEnvelope &&
                moduleForPanel != nullptr) {
                auto* envModule =
                    dynamic_cast<soundtable::AudioModuleWithEnvelope*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (envModule == nullptr) {
                    continue;
                }
                const ModuleEnvelopeHitResult hit =
                    hitTestModuleEnvelope(
                        panelBounds, localPos,
                        kModuleEnvelopeMaxAttackMs,
                        kModuleEnvelopeMaxDecayMs,
                        kModuleEnvelopeMaxDurationMs,
                        kModuleEnvelopeMaxReleaseMs);

                if (hit.kind == ModuleEnvelopeHitKind::kNone) {
                    continue;
                }

                auto clampMs = [](float value, float maxMs) {
                    if (!std::isfinite(value) || value < 0.0F) {
                        return 0.0F;
                    }
                    if (value > maxMs) {
                        return maxMs;
                    }
                    return value;
                };

                if (hit.kind == ModuleEnvelopeHitKind::kPresetLeft ||
                    hit.kind == ModuleEnvelopeHitKind::kPresetRight) {
                    // Apply one of the two predefined ADSR templates.
                    auto& env = envModule->mutable_envelope();
                    if (hit.kind == ModuleEnvelopeHitKind::kPresetLeft) {
                        // Erase-style short envelope.
                        envModule->set_envelope_attack(0.0F);
                        envModule->set_envelope_decay(0.0F);
                        envModule->set_envelope_duration(25.0F);
                        envModule->set_envelope_release(20.0F);
                        env.points_x = {0.0F, 0.0F, 0.0F, 0.2F, 1.0F};
                        env.points_y = {0.0F, 1.0F, 1.0F, 1.0F, 0.0F};
                    } else {
                        // Canonical ADSR-style envelope.
                        envModule->set_envelope_attack(125.0F);
                        envModule->set_envelope_decay(125.0F);
                        envModule->set_envelope_duration(468.75F);
                        envModule->set_envelope_release(125.0F);
                        applyCanonicalEnvelopePoints(env);
                    }

                    // If this module is an Oscillator currently
                    // carrying audio, update its sustain level so
                    // the audible volume follows the new envelope
                    // shape immediately.
                    owner_.updateOscillatorSustainFromEnvelope(
                        panelState.moduleId);

                    return;
                }

                if (hit.kind == ModuleEnvelopeHitKind::kBar &&
                    hit.barIndex >= 0 && hit.barIndex < 4) {
                    const int bar = hit.barIndex;
                    const float visual01 = juce::jlimit(0.0F, 1.0F,
                                                       hit.value01);

                    if (bar == 2) {
                        // Sustain bar: use linear visual mapping based on
                        // the third control point in points_y (index 2).
                        // The envelope is seeded with the canonical ADSR
                        // shape when it has no plateau points yet, so a
                        // fresh module's Sustain bar behaves like the
                        // other bars instead of ignoring the gesture.
                        auto& env = envModule->mutable_envelope();
                        applyEnvelopeSustainLevel(
                            env, juce::jlimit(0.0F, 1.0F, visual01));

                        // Keep the currently active Oscillator voice in
                        // sync so sustain changes are audible immediately.
                        owner_.updateOscillatorSustainFromEnvelope(
                            panelState.moduleId);
                    } else {
                        const float clamped01 =
                            moduleEnvelopeNormalisedFromVisual(visual01);

                        const float maxMs =
                            (bar == 0)
                                ? kModuleEnvelopeMaxAttackMs
                                : (bar == 1)
                                      ? kModuleEnvelopeMaxDecayMs
                                      : kModuleEnvelopeMaxReleaseMs;

                        const float scaled = clampMs(clamped01 * maxMs, maxMs);

                        if (bar == 0) {
                            envModule->set_envelope_attack(scaled);
                        } else if (bar == 1) {
                            envModule->set_envelope_decay(scaled);
                        } else {
                            envModule->set_envelope_release(scaled);
                        }
                    }

                    // Start continuous drag tracking for this bar.
                    owner_.activePanelDrag_ = MainComponent::ActivePanelDrag{
                        MainComponent::PanelDragKind::kEnvelopeBar,
                        panelState.moduleId,
                        bar};

                    return;
                }
            }

            // LoopFiles tab: start interaction inside the content
            // area with the TextScrollList backing the Loop file
            // browser. Dragging will scroll the list; releasing over
            // the same item will select it.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kLoopFiles &&
                moduleForPanel != nullptr) {
                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(4.0F, 4.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                const auto* loopModule = dynamic_cast<const soundtable::LoopModule*>(moduleForPanel);
                if (loopModule == nullptr) {
                    continue;
                }
                auto* list = owner_.getLoopFileList(panelState.moduleId, *loopModule);
                if (list == nullptr) {
                    continue;
                }

                const float localY =
                    localPos.y - contentBounds.getY();

                list->beginPointerAt(localY);
                // The selection (and sample loading) will be handled
                // on pointer-up if released over the same item.
                owner_.activePanelDrag_ = MainComponent::ActivePanelDrag{
                    MainComponent::PanelDragKind::kLoopFilesScroll,
                    panelState.moduleId,
                    -1};
                return;
            }

            // XYControl tab: start interaction inside the content
            // area with the per-module XY pad. Movement updates the
            // underlying module parameters in real time.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kXYControl &&
                moduleForPanel != nullptr) {
                auto* filterModule =
                    dynamic_cast<soundtable::FilterModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                auto* lfoModule =
                    dynamic_cast<soundtable::LfoModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));

                juce::ignoreUnused(filterModule, lfoModule);

                auto* xy = owner_.getOrCreateXYControl(panelState.moduleId);
                if (xy == nullptr) {
                    continue;
                }

                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(6.0F, 6.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                const float localX =
                    localPos.x - contentBounds.getX();
                const float localY =
                    localPos.y - contentBounds.getY();

                xy->beginPointerAt(localX, localY);
                owner_.activePanelDrag_ = MainComponent::ActivePanelDrag{
                    MainComponent::PanelDragKind::kXYControl,
                    panelState.moduleId,
                    -1};
                return;
            }

            // Settings (cog) tab on an Oscillator: the Bite and Sweep
            // sliders act as continuous drags.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kSettings &&
                moduleForPanel != nullptr) {
                auto* oscModule =
                    dynamic_cast<soundtable::OscillatorModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (oscModule != nullptr) {
                    const auto hit = hitTestModuleOscSettings(
                        panelBounds, localPos);

                    if (hit.kind == ModuleOscSettingsHitKind::kBite ||
                        hit.kind == ModuleOscSettingsHitKind::kSweep) {
                        const int sliderIndex =
                            hit.kind == ModuleOscSettingsHitKind::kBite
                                ? 0
                                : 1;
                        applyModuleOscSettingsSliderValue(
                            *oscModule, sliderIndex, hit.value01);
                        owner_.activePanelDrag_ =
                            MainComponent::ActivePanelDrag{
                                MainComponent::PanelDragKind::
                                    kOscSettingSlider,
                                panelState.moduleId,
                                sliderIndex};
                        owner_.requestSceneRepaint();
                        return;
                    }
                    continue;
                }
            }

            // Piano-roll tab: bars play notes while the pointer is
            // held, like a MIDI key; the display strip is purely
            // informational.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kPianoRoll &&
                moduleForPanel != nullptr) {
                auto* oscModule =
                    dynamic_cast<soundtable::OscillatorModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (oscModule == nullptr) {
                    continue;
                }

                const auto geom =
                    computePianoRollGeometry(panelBounds);
                const auto hit = hitTestPianoRoll(
                    geom, localPos,
                    owner_.pianoRollBaseMidi(panelState.moduleId));

                if (hit.kind == PianoRollHitKind::kLowerBar ||
                    hit.kind == PianoRollHitKind::kUpperBar) {
                    owner_.pianoRollNoteOn(panelState.moduleId,
                                           hit.midi);
                    owner_.activePanelDrag_ =
                        MainComponent::ActivePanelDrag{
                            MainComponent::PanelDragKind::kPianoRoll,
                            panelState.moduleId,
                            hit.midi};
                    return;
                }
                // Display strip: nothing to interact with.
                continue;
            }

            // Sequencer pitch/volume tabs: a tap on a bar applies
            // the value immediately and starts a continuous drag,
            // like the other panel sliders.
            if ((panelState.activeTab ==
                     MainComponent::ModulePanelState::Tab::kSeqPitch ||
                 panelState.activeTab ==
                     MainComponent::ModulePanelState::Tab::kSeqVolume) &&
                moduleForPanel != nullptr) {
                auto* seqModule =
                    dynamic_cast<soundtable::SequencerModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (seqModule == nullptr) {
                    continue;
                }

                const auto geom =
                    computeSequencerBarsGeometry(panelBounds);
                const int bar = hitTestSequencerBars(geom, localPos);
                if (bar >= 0) {
                    const SequencerPanelKind kind =
                        panelState.activeTab ==
                                MainComponent::ModulePanelState::
                                    Tab::kSeqPitch
                            ? SequencerPanelKind::kPitch
                            : SequencerPanelKind::kVolume;
                    applySequencerBarDrag(*seqModule, kind, bar,
                                          localPos, geom.bars[bar]);
                    owner_.activePanelDrag_ =
                        MainComponent::ActivePanelDrag{
                            kind == SequencerPanelKind::kPitch
                                ? MainComponent::PanelDragKind::
                                      kSeqPitchBar
                                : MainComponent::PanelDragKind::
                                      kSeqVolumeBar,
                            panelState.moduleId, bar};
                    owner_.requestSceneRepaint();
                    return;
                }
                continue;
            }

            // Tempo settings tab: start interaction inside the BPM
            // preset TextScrollList so that dragging scrolls the
            // list and releasing over an item selects it.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kSettings &&
                moduleForPanel != nullptr) {
                auto* tempoModule =
                    dynamic_cast<soundtable::TempoModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (tempoModule == nullptr) {
                    continue;
                }

                auto* list =
                    owner_.getOrCreateTempoPresetList(panelState.moduleId);
                if (list == nullptr) {
                    continue;
                }

                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(4.0F, 4.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                // Map pointer position to list-local coordinates and
                // start a potential drag-to-scroll gesture. The
                // TextScrollList will only commit the selection on
                // pointer-up when releasing over the same item.
                const float localY =
                    localPos.y - contentBounds.getY();

                list->beginPointerAt(localY);
                owner_.activePanelDrag_ = MainComponent::ActivePanelDrag{
                    MainComponent::PanelDragKind::kLoopFilesScroll,
                    panelState.moduleId,
                    -1};
                return;
            }

            // Suboscillators tab: the selector cells choose which
            // sub-oscillator the sliders below edit, the tonalizer
            // button toggles global-tonality pitch control, the
            // waveform buttons set the selected sub-oscillator's
            // shape, and the three sliders start a continuous drag.
            if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kSuboscillators &&
                moduleForPanel != nullptr) {
                auto* oscModule =
                    dynamic_cast<soundtable::OscillatorModule*>(
                        const_cast<soundtable::AudioModule*>(
                            moduleForPanel));
                if (oscModule == nullptr) {
                    continue;
                }

                const auto hit = hitTestModuleSubOscillators(
                    panelBounds, localPos);

                switch (hit.kind) {
                case ModuleSubOscillatorHitKind::kSelectorCell:
                    panelState.selectedSubOscillator = juce::jlimit(
                        0, soundtable::OscillatorModule::kMaxSubOscillators - 1,
                        hit.index);
                    owner_.requestSceneRepaint();
                    return;

                case ModuleSubOscillatorHitKind::kTonalizer:
                    oscModule->set_sub_tonalizer(
                        !oscModule->sub_tonalizer());
                    owner_.requestSceneRepaint();
                    return;

                case ModuleSubOscillatorHitKind::kWaveform:
                    oscModule->set_sub_waveform(
                        panelState.selectedSubOscillator, hit.index);
                    owner_.requestSceneRepaint();
                    return;

                case ModuleSubOscillatorHitKind::kAmplitudeSlider:
                case ModuleSubOscillatorHitKind::kDetuneSlider:
                case ModuleSubOscillatorHitKind::kTransposeSlider: {
                    const int sliderIndex =
                        hit.kind ==
                                ModuleSubOscillatorHitKind::kAmplitudeSlider
                            ? 0
                            : (hit.kind ==
                                        ModuleSubOscillatorHitKind::kDetuneSlider
                                    ? 1
                                    : 2);
                    applyModuleSubOscillatorSliderValue(
                        *oscModule, panelState.selectedSubOscillator,
                        sliderIndex, hit.value01);
                    owner_.activePanelDrag_ =
                        MainComponent::ActivePanelDrag{
                            MainComponent::PanelDragKind::kSubOscillatorSlider,
                            panelState.moduleId,
                            sliderIndex};
                    owner_.requestSceneRepaint();
                    return;
                }

                case ModuleSubOscillatorHitKind::kNone:
                default:
                    continue;
                }
            }
        }
    }

    owner_.draggedObjectId_.reset();
    owner_.sideControlObjectId_ = 0;
    owner_.sideControlKind_ = MainComponent::SideControlKind::kNone;
    owner_.modeControlObjectId_ = 0;
    owner_.modeDragActive_ = false;
    owner_.modeDragProgress_ = 0.0F;

    const auto& objects = owner_.scene_.objects();
    const auto& modules = owner_.scene_.modules();

    // Right-click on an Oscillator tangible cycles its waveform
    // (sine -> saw -> square -> noise -> ...), updating the icon
    // to match the selected subtype. Right-click on a Filter tangible
    // cycles its mode (low-pass -> band-pass -> high-pass) and updates
    // the icon accordingly. Right-click on a Sampleplay tangible
    // cycles through the available instruments declared in the
    // Reactable patch, updating the title rendered next to the
    // module.
    if (isRightClick) {
        for (const auto& [id, object] : objects) {
            if (object.logical_id() == soundtable::MASTER_OUTPUT_ID ||
                object.docked()) {
                continue;
            }

            const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
            const auto cx = centrePos.x;
            const auto cy = centrePos.y;

            const auto dx = static_cast<float>(position.x) - cx;
            const auto dy = static_cast<float>(position.y) - cy;
            const auto distanceSquared = dx * dx + dy * dy;

            if (distanceSquared > radius * radius) {
                continue;
            }

            const auto modIt = modules.find(object.logical_id());
            if (modIt == modules.end() ||
                modIt->second == nullptr) {
                continue;
            }

            auto* oscModule = dynamic_cast<soundtable::OscillatorModule*>(
                modIt->second.get());
            if (oscModule != nullptr) {
                oscModule->cycle_mode_forward();
                owner_.repaint();
                return;
            }

            auto* filterModule =
                dynamic_cast<soundtable::FilterModule*>(modIt->second.get());
            if (filterModule != nullptr) {
                filterModule->cycle_mode_forward();
                owner_.repaint();
                return;
            }

            if (auto* sampleModule =
                    dynamic_cast<soundtable::SampleplayModule*>(
                        modIt->second.get())) {
                // Right-click on Sampleplay cycles instruments within
                // the current logical bank. Holding CTRL while
                // right-clicking switches to the next logical bank
                // (e.g. drums  synth) using the default preset
                // associated with that bank.
                if (mods.isCtrlDown()) {
                    sampleModule->CycleBank();
                } else {
                    sampleModule->CycleInstrument();
                }
                owner_.markSampleplayInstrumentLabelActive(
                    sampleModule->id());
                owner_.repaint();
                return;
            }
        }
        // Right-click that does not hit any oscillator or filter tangible
        // falls through without side effects.
        return;
    }

    // First, try to grab one of the per-instrument side controls
    // (left: Freq, right: Gain). Clicking anywhere on the control
    // bar (not solo en el handle) moves the value to that position
    // and starts a drag gesture from there.
    const float nodeRadius = 26.0F;
    const float ringRadius = nodeRadius + 10.0F;
    // Match the visual geometry of the side Freq/Gain arcs: they
    // almost complete a semi-circle around the node, with a small
    // gap at the top so the radial audio line can pass between
    // both bars without being occluded.
    const float sliderMargin = 3.0F;

    for (const auto& [id, object] : objects) {
        if (object.logical_id() == soundtable::MASTER_OUTPUT_ID) {
            continue;
        }

        const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
        const auto cx = centrePos.x;
        const auto cy = centrePos.y;

        const bool insideMusic = owner_.isInsideMusicArea(object);
        const float rotationAngle = owner_.moduleControlRotation(object);

        const auto modIt = modules.find(object.logical_id());
        const soundtable::AudioModule* moduleForObject =
            (modIt != modules.end()) ? modIt->second.get() : nullptr;
        const bool isTempoModule =
            (moduleForObject != nullptr &&
             moduleForObject->is<soundtable::TempoModule>());
        const bool isDelayModule =
            (moduleForObject != nullptr &&
             moduleForObject->is<soundtable::DelayModule>());
        bool freqEnabled = false;
        bool gainEnabled = false;
        float freqValue = 0.5F;
        float gainValue = 0.5F;
        if (moduleForObject != nullptr) {
            if (isTempoModule) {
                freqValue = soundtable::TempoModule::NormalisedFromBpm(owner_.bpm_);
            } else if (moduleForObject->is<soundtable::LoopModule>()) {
                // Loop modules use the left bar to select the
                // current sample slot via the normalised "sample"
                // parameter.
                freqValue = moduleForObject->GetParameterOrDefault(
                    "sample", 0.0F);
            } else if (isDelayModule) {
                // Delay modules reuse the left bar to control either
                // delay time (feedback mode) or effect amount
                // (reverb mode), mirroring the visual mapping in
                // MainComponent_Paint.
                const auto* mode = moduleForObject->current_mode();
                const bool isFeedbackMode =
                    (mode != nullptr && mode->type == "feedback");

                if (isFeedbackMode) {
                    freqValue = moduleForObject->GetParameterOrDefault(
                        "delay", 0.66F);
                } else {
                    freqValue = moduleForObject->GetParameterOrDefault(
                        "fb", 0.5F);
                }
            } else {
                freqValue = moduleForObject->GetParameterOrDefault(
                    "freq",
                    moduleForObject->default_parameter_value("freq"));
            }

            gainEnabled = moduleForObject->uses_gain_control();

            if (const auto* volumeModule =
                    dynamic_cast<const soundtable::VolumeModule*>(
                        moduleForObject)) {
                gainValue = volumeModule->GetParameterOrDefault(
                    "volume",
                    volumeModule->default_parameter_value("volume"));
            } else if (moduleForObject->type() ==
                       soundtable::ModuleType::kFilter) {
                gainValue = moduleForObject->GetParameterOrDefault(
                    "q",
                    moduleForObject->default_parameter_value("q"));
            } else {
                gainValue = moduleForObject->GetParameterOrDefault(
                    "gain",
                    moduleForObject->default_parameter_value("gain"));
            }

            freqEnabled =
                moduleForObject->uses_frequency_control() ||
                moduleForObject->uses_pitch_control() ||
                isTempoModule ||
                moduleForObject->is<soundtable::LoopModule>() ||
                isDelayModule;
        }
        freqValue = juce::jlimit(0.0F, 1.0F, freqValue);
        gainValue = juce::jlimit(0.0F, 1.0F, gainValue);

        const float sliderTop = cy - ringRadius + sliderMargin;
        const float sliderBottom = cy + ringRadius - sliderMargin;

        const float freqHandleY = juce::jmap(freqValue, 0.0F, 1.0F,
                                             sliderBottom, sliderTop);
        const float gainHandleY = juce::jmap(gainValue, 0.0F, 1.0F,
                                             sliderBottom, sliderTop);

        const float freqDy = freqHandleY - cy;
        const float gainDy = gainHandleY - cy;
        const float freqInside = ringRadius * ringRadius - freqDy * freqDy;
        const float gainInside = ringRadius * ringRadius - gainDy * gainDy;

        float freqHandleX = cx - ringRadius;
        float gainHandleX = cx + ringRadius;
        if (freqInside >= 0.0F) {
            const float dx = std::sqrt(freqInside);
            freqHandleX = cx - dx;
        }
        if (gainInside >= 0.0F) {
            const float dx = std::sqrt(gainInside);
            gainHandleX = cx + dx;
        }

        juce::Point<float> click = position;
        if (insideMusic) {
            click = click.transformedBy(
                juce::AffineTransform::rotation(-rotationAngle, cx, cy));
        }

        const float clickDx = click.x - cx;
        const float clickDy = click.y - cy;
        const float clickDistSq = clickDx * clickDx + clickDy * clickDy;
        const float moduleCircleRadius = nodeRadius;
        const bool insideModuleCircle =
            (clickDistSq <= moduleCircleRadius * moduleCircleRadius);

        auto isOnFreqControlBar = [sliderTop, sliderBottom](float hx,
                                    juce::Point<float> p) {
            // Treat the side control as a vertical bar that extends
            // further towards the outside of the table (screen left),
            // while keeping the inner edge close to the node so that
            // the centre area remains available to grab the module.
            const float halfWidthRight = 14.0F;
            const float extraLeft = 7.0F;
            const float leftBoundary = hx - (halfWidthRight + extraLeft);
            const float rightBoundary = hx + halfWidthRight;
            const bool withinX = (p.x >= leftBoundary && p.x <= rightBoundary);
            const bool withinY = (p.y >= sliderTop && p.y <= sliderBottom);
            return withinX && withinY;
        };

        auto isOnGainControlBar = [sliderTop, sliderBottom](float hx,
                                    juce::Point<float> p) {
            // Extend the clickable area slightly further towards the
            // outside of the table (screen right) while keeping the
            // inner edge close to the node so that the centre area
            // remains available to grab the module.
            const float halfWidthLeft = 14.0F;
            const float extraRight = 7.0F;
            const float leftBoundary = hx - halfWidthLeft;
            const float rightBoundary = hx + halfWidthLeft + extraRight;
            const bool withinX = (p.x >= leftBoundary && p.x <= rightBoundary);
            const bool withinY = (p.y >= sliderTop && p.y <= sliderBottom);
            return withinX && withinY;
        };

        const bool modeMenuVisibleForThisModule =
            (owner_.modeSelection_.menuVisible &&
             owner_.modeSelection_.moduleId == object.logical_id());

        // Clicking anywhere on the frequency bar. While the
        // adjustment mode menu is open for this module, disable
        // interaction with the Freq bar to avoid accidental
        // parameter changes when the user is targeting the mode
        // icons.
        if (!insideModuleCircle && !modeMenuVisibleForThisModule &&
            freqEnabled && isOnFreqControlBar(freqHandleX, click)) {
            owner_.sideControlObjectId_ = id;
            owner_.sideControlKind_ = MainComponent::SideControlKind::kFreq;

            const float clampedY = juce::jlimit(sliderTop, sliderBottom, click.y);
            const float value = juce::jmap(clampedY, sliderBottom, sliderTop,
                                           0.0F, 1.0F);

            if (isTempoModule) {
                const float newBpm =
                    soundtable::TempoModule::BpmFromNormalised(value);
                owner_.bpm_ = soundtable::TempoModule::ClampBpm(newBpm);

                owner_.bpmLastChangeSeconds_ =
                    juce::Time::getMillisecondCounterHiRes() /
                    1000.0;

                owner_.scene_.SetModuleParameter(object.logical_id(), "tempo",
                                          owner_.bpm_);
            } else {
                const auto& modulesForFreq = owner_.scene_.modules();
                const auto modItFreq =
                    modulesForFreq.find(object.logical_id());
                soundtable::AudioModule* moduleForFreq =
                    (modItFreq != modulesForFreq.end() &&
                     modItFreq->second != nullptr)
                        ? modItFreq->second.get()
                        : nullptr;

                if (moduleForFreq != nullptr &&
                    moduleForFreq->uses_pitch_control()) {
                    // Map absolute click position on the pitch
                    // control to a MIDI note within the same musical
                    // window used by the visual segments (roughly
                    // C2C8). This updates the `midifreq` parameter
                    // and, for
                    // Oscillator modules, also keeps the underlying
                    // `freq` parameter in sync so that the audio
                    // engine continues to derive Hz from the same
                    // pitch.
                    constexpr float kMinMidi = 24.0F;
                    constexpr float kMaxMidi = 108.0F;

                    const float previousMidi =
                        moduleForFreq->GetParameterOrDefault(
                            "midifreq", 57.0F);

                    const float clamped = juce::jlimit(0.0F, 1.0F, value);
                    float newMidi = juce::jmap(clamped,
                                               0.0F, 1.0F,
                                               kMinMidi,
                                               kMaxMidi);

                    auto* oscModule =
                        dynamic_cast<soundtable::OscillatorModule*>(
                            moduleForFreq);
                    float effectivePrevMidi = previousMidi;
                    float effectiveNewMidi = newMidi;
                    if (oscModule != nullptr) {
                        if (oscModule->play_midi_note_from_rotation()) {
                            // Quantise only the *effective* MIDI
                            // note used for audio, while keeping the
                            // stored `midifreq` parameter continuous
                            // so the UI (triangle marker) can follow
                            // rotation smoothly between segments.
                            effectivePrevMidi = std::round(previousMidi);
                            effectiveNewMidi = std::round(newMidi);
                            effectivePrevMidi = juce::jlimit(kMinMidi, kMaxMidi,
                                                             effectivePrevMidi);
                            effectiveNewMidi = juce::jlimit(kMinMidi, kMaxMidi,
                                                             effectiveNewMidi);
                        }

                        const double targetHz = 440.0 *
                                                std::pow(
                                                    2.0,
                                                    (static_cast<double>(
                                                         effectiveNewMidi) -
                                                     69.0) /
                                                        12.0);

                        const double baseHz =
                            oscModule->base_frequency_hz();
                        const double rangeHz =
                            oscModule->frequency_range_hz();
                        if (rangeHz > 0.0) {
                            const double norm =
                                (targetHz - baseHz) / rangeHz;
                            const float freqParam = juce::jlimit(
                                0.0F, 1.0F,
                                static_cast<float>(norm));
                            owner_.scene_.SetModuleParameter(
                                object.logical_id(), "freq",
                                freqParam);
                        }
                    }
                    // Always update the raw MIDI parameter so the
                    // radial UI (segments + triangle) follows
                    // rotation or clicks smoothly.
                    owner_.scene_.SetModuleParameter(object.logical_id(),
                                              "midifreq", newMidi);

                    // Only retrigger the Oscillator envelope when
                    // the *effective* musical note changes. In
                    // MIDI-from-rotation mode this corresponds to a
                    // semitone change; otherwise it behaves like a
                    // continuous pitch change.
                    if (oscModule != nullptr) {
                        const float comparePrev =
                            oscModule->play_midi_note_from_rotation()
                                ? effectivePrevMidi
                                : previousMidi;
                        const float compareNew =
                            oscModule->play_midi_note_from_rotation()
                                ? effectiveNewMidi
                                : newMidi;

                        if (std::abs(compareNew - comparePrev) >
                            1.0e-4F) {
                            owner_.maybeRetriggerOscillatorOnFreqChange(
                                object.logical_id(), moduleForFreq);
                        }
                    }
                } else if (auto* loopModule = dynamic_cast<soundtable::LoopModule*>(
                               moduleForFreq)) {
                    // Map click position to one of four discrete
                    // sample slots and update the "sample"
                    // parameter. Also mark the loop label as
                    // recently active so the filename overlay
                    // appears.
                    // The bottom segment (near sliderBottom) is
                    // index 0 and the top segment is index 3,
                    // consistent with the drawing order in
                    // MainComponent_Paint.
                    const float clamped = juce::jlimit(0.0F, 1.0F, value);
                    int segIndex =
                        static_cast<int>(clamped * 4.0F);
                    if (segIndex < 0) {
                        segIndex = 0;
                    } else if (segIndex > 3) {
                        segIndex = 3;
                    }
                    const float sampleValue =
                        (static_cast<float>(segIndex) + 0.5F) / 4.0F;
                    owner_.scene_.SetModuleParameter(object.logical_id(),
                                              "sample", sampleValue);
                    owner_.markLoopSampleLabelActive(loopModule->id());
                } else if (auto* delayModule =
                               dynamic_cast<soundtable::DelayModule*>(
                                   moduleForFreq)) {
                    // Map click position on the delay side bar to a
                    // continuous delay value in [0,1] (feedback
                    // mode) or a continuous effect amount (reverb
                    // mode). The DSP keeps quantising the delay time
                    // internally to 8 rhythmic divisions, while the
                    // UI exposes a continuous 0–1 bar.
                    const auto* mode = delayModule->current_mode();
                    const bool isFeedbackMode =
                        (mode != nullptr && mode->type == "feedback");

                    const float clamped =
                        juce::jlimit(0.0F, 1.0F, value);

                    if (isFeedbackMode) {
                        owner_.scene_.SetModuleParameter(
                            object.logical_id(), "delay", clamped);

                        // Only the upper half of the bar (0.5–1.0)
                        // is split into 8 discrete segments. Map
                        // that range to indices 0..7 for the
                        // overlay.
                        constexpr float splitT = 0.5F;
                        if (clamped > splitT) {
                            const float topNorm = juce::jlimit(
                                0.0F, 1.0F,
                                (clamped - splitT) /
                                    (1.0F - splitT));
                            int segIndex = static_cast<int>(
                                topNorm * 8.0F);
                            if (segIndex < 0) {
                                segIndex = 0;
                            } else if (segIndex > 7) {
                                segIndex = 7;
                            }
                            owner_.markDelayNoteSegmentActive(
                                object.logical_id(), segIndex);
                        }
                    } else {
                        owner_.scene_.SetModuleParameter(
                            object.logical_id(), "fb", clamped);
                    }
                } else {
                    float previousFreq = 0.0F;
                    if (moduleForFreq != nullptr) {
                        previousFreq = moduleForFreq->GetParameterOrDefault(
                            "freq",
                            moduleForFreq->default_parameter_value("freq"));
                    }

                    if (std::abs(value - previousFreq) <= 1.0e-4F) {
                        return;
                    }

                    owner_.scene_.SetModuleParameter(object.logical_id(), "freq",
                                              value);

                    owner_.maybeRetriggerOscillatorOnFreqChange(
                        object.logical_id(), moduleForFreq);
                }
            }

            return;
        }

        // Clicking anywhere on the gain bar.
        if (!insideModuleCircle &&
            gainEnabled && isOnGainControlBar(gainHandleX, click)) {
            owner_.sideControlObjectId_ = id;
            owner_.sideControlKind_ = MainComponent::SideControlKind::kGain;

            const float clampedY = juce::jlimit(sliderTop, sliderBottom, click.y);
            const float value = juce::jmap(clampedY, sliderBottom, sliderTop,
                                           0.0F, 1.0F);

            const auto& modulesForGain = owner_.scene_.modules();
            const auto modItGain = modulesForGain.find(object.logical_id());
            if (modItGain != modulesForGain.end() &&
                modItGain->second != nullptr) {
                auto* module = modItGain->second.get();
                if (module->type() == soundtable::ModuleType::kFilter) {
                    owner_.scene_.SetModuleParameter(object.logical_id(), "q",
                                              value);
                } else if (dynamic_cast<soundtable::VolumeModule*>(module) !=
                           nullptr) {
                    owner_.scene_.SetModuleParameter(object.logical_id(), "volume",
                                              value);
                } else if (dynamic_cast<soundtable::LoopModule*>(module) !=
                           nullptr ||
                           dynamic_cast<soundtable::SampleplayModule*>(
                               module) != nullptr) {
                    // Loop and Sampleplay expose their main level as
                    // "amp" instead of "gain".
                    owner_.scene_.SetModuleParameter(object.logical_id(), "amp",
                                              value);
                } else {
                    owner_.scene_.SetModuleParameter(object.logical_id(), "gain",
                                              value);
                }
            } else {
                owner_.scene_.SetModuleParameter(object.logical_id(), "gain",
                                          value);
            }

            return;
        }

        // Bottom adjustment mode button: small rectangular area centred
        // below the node body, in the gap between the left/right side
        // controls. We perform hit-testing in module-local coordinates
        // so that the button naturally rotates with the module when it
        // lives inside the musical area.
        if (moduleForObject != nullptr &&
            !moduleForObject->supported_modes().empty()) {
            const float buttonWidth = nodeRadius * 1.4F;
            const float buttonHeight = 12.0F;
            const float buttonCenterY = cy + nodeRadius + 8.0F;

            const float buttonLeft = cx - buttonWidth * 0.5F;
            const float buttonRight = cx + buttonWidth * 0.5F;
            const float buttonTop = buttonCenterY - buttonHeight * 0.5F;
            const float buttonBottom =
                buttonCenterY + buttonHeight * 0.5F;

            if (!insideModuleCircle && click.x >= buttonLeft &&
                click.x <= buttonRight && click.y >= buttonTop &&
                click.y <= buttonBottom) {
                const bool menuVisibleForThis =
                    (owner_.modeSelection_.menuVisible &&
                     owner_.modeSelection_.moduleId ==
                         object.logical_id());

                if (menuVisibleForThis) {
                    // Toggle off: cancel the mode menu for this
                    // module without changing its current mode.
                    owner_.modeSelection_ = MainComponent::ModeSelectionState{};
                    owner_.modeControlObjectId_ = 0;
                    owner_.modeDragActive_ = false;
                    owner_.modeDragProgress_ = 0.0F;
                    return;
                }

                // Start a new drag gesture from the bottom button.
                owner_.modeControlObjectId_ = id;
                owner_.modeDragActive_ = false;
                owner_.modeDragProgress_ = 0.0F;
                owner_.modeDragStartLocal_ = click;
                owner_.modeSelection_ = MainComponent::ModeSelectionState{};
                owner_.modeSelection_.moduleId = object.logical_id();
                return;
            }
        }
    }

    // Next, try to select an object by clicking on its circle.
    for (const auto& [id, object] : objects) {
        if (object.logical_id() == soundtable::MASTER_OUTPUT_ID ||
            object.docked()) {
            continue;
        }
        const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
        const auto cx = centrePos.x;
        const auto cy = centrePos.y;

        const auto dx = static_cast<float>(position.x) - cx;
        const auto dy = static_cast<float>(position.y) - cy;
        const auto distanceSquared = dx * dx + dy * dy;

        if (distanceSquared <= radius * radius) {
            owner_.draggedObjectId_ = id;
            break;
        }
    }

    // If no free object was picked, try selecting a docked module from the
    // right-hand dock strip so it can be dragged into the musical area.
    if (!owner_.draggedObjectId_) {
        std::vector<std::pair<std::int64_t, const soundtable::ObjectInstance*>>
            dockedObjects;
        dockedObjects.reserve(objects.size());
        for (const auto& [id, obj] : objects) {
            if (obj.docked()) {
                dockedObjects.emplace_back(id, &obj);
            }
        }

        if (!dockedObjects.empty()) {
            std::sort(dockedObjects.begin(), dockedObjects.end(),
                      [](const auto& a, const auto& b) {
                          return a.first < b.first;
                      });

            auto dockBounds = bounds;
            const float dockWidthPick =
                owner_.calculateDockWidth(dockBounds.getWidth());
            juce::Rectangle<float> dockAreaPick =
                dockBounds.removeFromRight(dockWidthPick);

            const float titleHeight = 24.0F;
            juce::Rectangle<float> titleArea =
                dockAreaPick.removeFromTop(titleHeight);
            juce::ignoreUnused(titleArea);

            const float availableHeight = dockAreaPick.getHeight();
            const float nodeRadiusDock = 18.0F;
            const float verticalPadding = 12.0F;
            const float slotHeight =
                nodeRadiusDock * 2.0F + verticalPadding;
            const float contentHeight =
                slotHeight * static_cast<float>(dockedObjects.size());
            const float minOffset =
                (contentHeight > availableHeight)
                    ? (availableHeight - contentHeight)
                    : 0.0F;
            owner_.dockScrollOffset_ = juce::jlimit(minOffset, 0.0F,
                                             owner_.dockScrollOffset_);
            const float baseY = dockAreaPick.getY() + owner_.dockScrollOffset_;

            for (std::size_t i = 0; i < dockedObjects.size(); ++i) {
                const auto id = dockedObjects[i].first;

                const float cy = baseY + (static_cast<float>(i) + 0.5F) *
                                            slotHeight;
                const float cx = dockAreaPick.getX() +
                                 dockAreaPick.getWidth() * 0.5F;

                const float dx = static_cast<float>(position.x) - cx;
                const float dy = static_cast<float>(position.y) - cy;
                const float distanceSquared = dx * dx + dy * dy;

                if (distanceSquared <= nodeRadiusDock * nodeRadiusDock) {
                    owner_.draggedObjectId_ = id;
                    return;
                }
            }
        }
        // If click is inside the dock but not on any module, start a
        // simple drag-based scroll gesture.
        auto dockBounds = bounds;
        const float dockWidthDrag =
            owner_.calculateDockWidth(dockBounds.getWidth());
        juce::Rectangle<float> dockAreaDrag =
            dockBounds.removeFromRight(dockWidthDrag);
        if (dockAreaDrag.contains(position)) {
            owner_.isDraggingDockScroll_ = true;
            owner_.dockLastDragY_ = static_cast<float>(position.y);
            return;
        }
    }

    // If no object was selected, check if the click is near a line
    // connecting an object to the centre to toggle that instrument's mute,
    // or near a connection between instruments to toggle the source's mute.
    if (!owner_.draggedObjectId_) {
        const auto centre = bounds.getCentre();
        const auto click = position;
        constexpr float maxDistance = 6.0F;
        const float maxDistanceSq = maxDistance * maxDistance;

        const auto& objectsLocal = owner_.scene_.objects();
        auto isPointNearSegment = [](juce::Point<float> p, juce::Point<float> a,
                                     juce::Point<float> b,
                                     const float maxDistSq) {
            const auto ab = b - a;
            const auto ap = p - a;
            const auto abLenSq = ab.x * ab.x + ab.y * ab.y;
            float t = 0.0F;
            if (abLenSq > 0.0F) {
                t = (ap.x * ab.x + ap.y * ab.y) / abLenSq;
                t = juce::jlimit(0.0F, 1.0F, t);
            }
            const auto closest = a + ab * t;
            const auto dx = p.x - closest.x;
            const auto dy = p.y - closest.y;
            const auto distSq = dx * dx + dy * dy;
            return distSq <= maxDistSq;
        };

        // First, allow muting via connections between instruments.
        const auto geometry = owner_.buildGeometryCache();
        const auto& moduleToObjectId = geometry.moduleToObjectId;

        for (const auto& conn : owner_.scene_.connections()) {
            // Master connections are drawn and held as radials, including hardlinks.
            if (conn.to_module_id == soundtable::MASTER_OUTPUT_ID) {
                continue;
            }

            const auto fromIdIt = moduleToObjectId.find(conn.from_module_id);
            const auto toIdIt = moduleToObjectId.find(conn.to_module_id);
            if (fromIdIt == moduleToObjectId.end() ||
                toIdIt == moduleToObjectId.end()) {
                continue;
            }

            const auto fromObjIt = objectsLocal.find(fromIdIt->second);
            const auto toObjIt = objectsLocal.find(toIdIt->second);
            if (fromObjIt == objectsLocal.end() ||
                toObjIt == objectsLocal.end()) {
                continue;
            }

            const auto& fromObj = fromObjIt->second;
            const auto& toObj = toObjIt->second;

            if (!owner_.isInsideMusicArea(fromObj) || !owner_.isInsideMusicArea(toObj) ||
                (!conn.is_hardlink &&
                 !isConnectionGeometricallyActive(fromObj, toObj))) {
                continue;
            }

            const auto fromPos = MainComponent::objectTableToScreen(fromObj, bounds);
            const auto fx = fromPos.x;
            const auto fy = fromPos.y;
            const auto toPos = MainComponent::objectTableToScreen(toObj, bounds);
            const auto tx = toPos.x;
            const auto ty = toPos.y;

            if (isPointNearSegment(click, {fx, fy}, {tx, ty}, maxDistanceSq)) {
                const std::string key = makeConnectionKey(conn);

                // Calculate normalized position along the line (0=from, 1=to).
                const juce::Point<float> p1{fx, fy};
                const juce::Point<float> p2{tx, ty};
                const auto ab = p2 - p1;
                const auto ap = click - p1;
                const auto abLenSq = ab.x * ab.x + ab.y * ab.y;
                float splitPoint = 0.5F;  // Default to mid-point.
                if (abLenSq > 0.0F) {
                    splitPoint = (ap.x * ab.x + ap.y * ab.y) / abLenSq;
                    splitPoint = juce::jlimit(0.0F, 1.0F, splitPoint);
                }

                // Store hold state for temporary mute/visualisation.
                // The actual mute is driven by activeConnectionHold_
                // in timerCallback() rather than by mutating
                // mutedConnections_. When the connection is already
                // muted at the start of the gesture, remember that so
                // that releasing the hold can clear that mute.
                const bool isCurrentlyMuted = owner_.isConnectionMuted(conn);
                owner_.activeConnectionHold_ = MainComponent::ConnectionHoldState{
                    key,
                    0,   // Not an object-to-center line.
                    false,
                    splitPoint,
                    isCurrentlyMuted,
                    owner_.connectionMuteKey(conn)};

                return;
            }
        }

        // Fallback: muting via the line centre -> object. Only objects that
        // actually render a visible line to the master in paint() should be
        // clickable here (i.e. only modules that carry audio and not pure
        // control/MIDI modules such as the Sequencer).
        for (const auto& [id, object] : objectsLocal) {
            if (object.logical_id() == soundtable::MASTER_OUTPUT_ID ||
                object.docked()) {
                continue;
            }

            if (!owner_.isInsideMusicArea(object)) {
                continue;
            }

            if (!owner_.audioEngine_.audioGraph().routes_directly_to_master(
                    object.logical_id())) {
                continue;
            }

            const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
            const auto cx = centrePos.x;
            const auto cy = centrePos.y;

            if (isPointNearSegment(click, centre, {cx, cy}, maxDistanceSq)) {
                // Calculate normalized position along the line (0=object, 1=center).
                const juce::Point<float> p1{cx, cy};
                const juce::Point<float> p2 = centre;
                const auto ab = p2 - p1;
                const auto ap = click - p1;
                const auto abLenSq = ab.x * ab.x + ab.y * ab.y;
                float splitPoint = 0.5F; // Default to mid-point.
                if (abLenSq > 0.0F) {
                    splitPoint = (ap.x * ab.x + ap.y * ab.y) / abLenSq;
                    splitPoint = juce::jlimit(0.0F, 1.0F, splitPoint);
                }
                
                // Store hold state and apply temporary mute. Also
                // record whether the implicit modulemaster
                // connection is currently muted so that releasing a
                // hold on an already-muted radial clears that mute.
                bool isRadialMuted = false;
                for (const auto& conn : owner_.audioEngine_.audioGraph().audio_edges_view()) {
                    if (conn.from_module_id != object.logical_id() ||
                        conn.to_module_id != soundtable::MASTER_OUTPUT_ID) {
                        continue;
                    }

                    if (owner_.isConnectionMuted(conn.as_connection())) {
                        isRadialMuted = true;
                        break;
                    }
                }

                owner_.activeConnectionHold_ = MainComponent::ConnectionHoldState{
                    "",  // No connection key for object-to-center lines.
                    id,
                    true,
                    splitPoint,
                    isRadialMuted,
                    {}
                };

                return;
            }
        }
    }

    // If we reach this point without having started a drag, dock
    // scroll, side control adjustment or hold-mute on a line, and the
    // pointer is inside the musical area (but not in the dock), treat
    // this gesture as a "cut" gesture. This enables the red cursor +
    // trail and line-cut logic during mouseDrag.
    if (!owner_.touchStartedInDock_ &&
        !owner_.draggedObjectId_ &&
        owner_.sideControlObjectId_ == 0 &&
        owner_.sideControlKind_ == MainComponent::SideControlKind::kNone &&
        !owner_.isDraggingDockScroll_ &&
        !owner_.activeConnectionHold_.has_value()) {
        const auto localBounds = owner_.getLocalBounds().toFloat();
        const auto centre = localBounds.getCentre();
        const float tableRadius =
            0.45F * std::min(localBounds.getWidth(),
                              localBounds.getHeight());

        const float dx = static_cast<float>(position.x) - centre.x;
        const float dy = static_cast<float>(position.y) - centre.y;
        const float distSq = dx * dx + dy * dy;

        if (distSq <= tableRadius * tableRadius) {
            owner_.isCutModeActive_ = true;
        }
    }
}

void InteractionSystem::handlePointerDrag(const PointerEvent& event)
{
    owner_.requestSceneRepaint();
    const auto bounds = owner_.getLocalBounds().toFloat();

    const juce::Point<float> position = event.position;
    const juce::ModifierKeys mods = buildModifierKeys(event);

    // Update touch state during drag.
    owner_.isTouchHeld_ = true;
    owner_.currentTouchPosition_ = position;
    owner_.lastPointerPosition_ = position;

    // Add point to trail only if touch started in window area (not dock).
    if (!owner_.touchStartedInDock_) {
        const double currentTime =
            juce::Time::getMillisecondCounterHiRes() / 1000.0;
        owner_.touchTrail_.push_back({position, currentTime});

        // Remove old points that have fully faded out and limit trail size.
        if (MainComponent::kEnableTrailFade) {
            owner_.touchTrail_.erase(
                std::remove_if(
                    owner_.touchTrail_.begin(), owner_.touchTrail_.end(),
                    [currentTime](const MainComponent::TrailPoint& point) {
                        return (currentTime - point.timestamp) >=
                               MainComponent::kTrailFadeDurationSeconds;
                    }),
                owner_.touchTrail_.end());
        }

        // Hard limit trail size to prevent memory growth.
        if (owner_.touchTrail_.size() >
            static_cast<size_t>(MainComponent::kMaxTrailPoints)) {
            owner_.touchTrail_.erase(owner_.touchTrail_.begin());
        }

        // 16-slot selection ring around Sequencer nodes: tapping a
        // slot toggles that sequence step's selection.
        {
            const auto bounds = owner_.getLocalBounds().toFloat();
            const auto& objects = owner_.scene_.objects();
            const auto& modules = owner_.scene_.modules();
            for (const auto& [id, obj] : objects) {
                juce::ignoreUnused(id);
                if (obj.docked() || !owner_.isInsideMusicArea(obj)) {
                    continue;
                }
                const auto modIt = modules.find(obj.logical_id());
                if (modIt == modules.end() || modIt->second == nullptr) {
                    continue;
                }
                auto* seqModule =
                    dynamic_cast<soundtable::SequencerModule*>(
                        modIt->second.get());
                if (seqModule == nullptr) {
                    continue;
                }
                const int slot =
                    owner_.sequencerRingSlotAt(obj, bounds, position);
                if (slot >= 0) {
                    seqModule->set_step_enabled(
                        slot, !seqModule->step_enabled(slot));
                    owner_.requestSceneRepaint();
                    return;
                }
            }
        }

        // Before line cutting, allow scrolling inside an open
        // TextScroll-based module panel (LoopFiles, Tempo presets)
        // by dragging over its TextScrollList, but only when a drag
        // actually started inside that panel's content area.
        if (owner_.activePanelDrag_.has_value() &&
            owner_.activePanelDrag_->kind ==
                MainComponent::PanelDragKind::kLoopFilesScroll) {
            const auto activeModuleId =
                owner_.activePanelDrag_->moduleId;

            const auto& modules = owner_.scene_.modules();
            const auto& objects = owner_.scene_.objects();
            for (const auto& [moduleId, panelState] : owner_.modulePanels_) {
                if (!panelState.visible ||
                    moduleId != activeModuleId) {
                    continue;
                }

                // Locate the object that owns this panel by matching
                // logical_id with the module id stored in the panel
                // state.
                const soundtable::ObjectInstance* objectPtr = nullptr;
                for (const auto& [objId, obj] : objects) {
                    juce::ignoreUnused(objId);
                    if (obj.logical_id() == moduleId) {
                        objectPtr = &obj;
                        break;
                    }
                }

                if (objectPtr == nullptr) {
                    continue;
                }

                const auto& object = *objectPtr;
                const auto modIt = modules.find(object.logical_id());
                if (modIt == modules.end() ||
                    modIt->second == nullptr) {
                    continue;
                }

                const auto* moduleForPanel = modIt->second.get();

                soundtable::ui::TextScrollList* list = nullptr;

                if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kLoopFiles) {
                    const auto* loopModule = dynamic_cast<const soundtable::LoopModule*>(moduleForPanel);
                    if (loopModule == nullptr) {
                        continue;
                    }

                    list = owner_.getLoopFileList(panelState.moduleId, *loopModule);
                } else if (panelState.activeTab ==
                           MainComponent::ModulePanelState::Tab::kSettings) {
                    auto* tempoModule =
                        dynamic_cast<soundtable::TempoModule*>(
                            const_cast<soundtable::AudioModule*>(
                                moduleForPanel));
                    if (tempoModule == nullptr) {
                        continue;
                    }

                    list = owner_.getOrCreateTempoPresetList(panelState.moduleId);
                }

                if (list == nullptr) {
                    continue;
                }

                const auto centrePos =
                    MainComponent::objectTableToScreen(object, bounds);
                const float cx = centrePos.x;
                const float cy = centrePos.y;

                // Match the same rotation logic used for panel
                // hit-tests in handlePointerDown so that the
                // LoopFiles content area stays aligned with the
                // rotated module.
                const float rotationAngle = owner_.moduleControlRotation(object);

                juce::Point<float> localPos = position;
                if (rotationAngle != 0.0F) {
                    localPos = localPos.transformedBy(
                        juce::AffineTransform::rotation(
                            -rotationAngle, cx, cy));
                }

                auto panelBounds =
                    owner_.getModulePanelBounds(object, bounds);

                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(4.0F, 4.0F);

                // Even when the pointer is dragged outside the
                // visual content area, keep updating the scroll
                // based on its vertical displacement.
                const float localY =
                    localPos.y - contentBounds.getY();
                list->dragPointerTo(localY);
                return;
            }
        }

        // Line cutting: detect when the touch trail crosses audio lines
        // (connections or object-to-center lines) and toggle them for
        // mute when the touch is released.
        // This is only enabled in explicit cut mode (red cursor) and is
        // skipped while dragging modules, adjusting side controls or
        // holding a line for temporary mute.
        if (owner_.isCutModeActive_ &&
            owner_.touchTrail_.size() >= 2 &&
            !owner_.draggedObjectId_ &&
            owner_.sideControlKind_ == MainComponent::SideControlKind::kNone &&
            !owner_.activeConnectionHold_.has_value()) {
            const auto centre = bounds.getCentre();
            const auto& objects = owner_.scene_.objects();
            // Use only the most recent segment with increased threshold
            // for better detection at varying speeds.
            const auto& prevPoint = owner_.touchTrail_[owner_.touchTrail_.size() - 2];
            const auto& currPoint = owner_.touchTrail_[owner_.touchTrail_.size() - 1];
            const float detectionThreshold = 15.0F;

            // Check intersections con las líneas objeto-centro. Debe
            // corresponderse con los módulos que realmente dibujan una
            // radial hacia el master en paint(): sólo módulos que
            // producen/consumen audio, excluyendo controladores globales
            // y módulos sólo MIDI/control como el Sequencer.
            for (const auto& [id, object] : objects) {
                if (object.logical_id() == soundtable::MASTER_OUTPUT_ID || object.docked() ||
                    !owner_.isInsideMusicArea(object)) {
                    continue;
                }

                if (!owner_.audioEngine_.audioGraph().routes_directly_to_master(
                        object.logical_id())) {
                    continue;
                }

                const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
                const auto cx = centrePos.x;
                const auto cy = centrePos.y;

                // Check intersection with the latest segment.
                const bool intersects = lineSegmentsIntersect(
                    prevPoint.position, currPoint.position, {cx, cy},
                    centre, detectionThreshold);

                const bool wasIntersecting =
                    owner_.touchCurrentlyIntersectingObjects_.find(id) !=
                    owner_.touchCurrentlyIntersectingObjects_.end();

                if (intersects && !wasIntersecting) {
                    // Just entered intersection zone: toggle.
                    owner_.touchCurrentlyIntersectingObjects_.insert(id);
                    
                    if (owner_.touchCutObjects_.find(id) !=
                        owner_.touchCutObjects_.end()) {
                        owner_.touchCutObjects_.erase(id);
                    } else {
                        owner_.touchCutObjects_.insert(id);
                    }
                } else if (!intersects && wasIntersecting) {
                    // Just exited intersection zone: update state.
                    owner_.touchCurrentlyIntersectingObjects_.erase(id);
                }
            }

            const auto geometryRevision = owner_.scene_.geometry_revision();
            if (cutGeometryRevision_ != geometryRevision) {
                cutObjectIds_ = owner_.buildGeometryCache().moduleToObjectId;
                cutGeometryRevision_ = geometryRevision;
            }

            const auto& connections = owner_.scene_.connections();
            const auto topologyRevision = owner_.scene_.topology_revision();
            if (cutTopologyRevision_ != topologyRevision) {
                cutConnectionKeys_.clear();
                cutConnectionKeys_.reserve(connections.size());
                for (const auto& conn : connections) {
                    cutConnectionKeys_.push_back(makeConnectionKey(conn));
                }
                cutTopologyRevision_ = topologyRevision;
            }

            // Check intersections with module-to-module connections.
            for (std::size_t edge = 0; edge < connections.size(); ++edge) {
                const auto& conn = connections[edge];
                // Skip explicit connections that target the
                // invisible Output/master (id MASTER_OUTPUT_ID).
                // Cutting the objectcentre radial already toggles
                // the implicit modulemaster route; including these
                // edges here would cause a double toggle (radial
                // + connection) for the same underlying path,
                // effectively cancelling the mute.
                if (conn.to_module_id == soundtable::MASTER_OUTPUT_ID) {
                    continue;
                }

                const auto fromId = cutObjectIds_.find(conn.from_module_id);
                const auto toId = cutObjectIds_.find(conn.to_module_id);
                if (fromId == cutObjectIds_.end() || toId == cutObjectIds_.end()) {
                    continue;
                }
                const auto fromIt = objects.find(fromId->second);
                const auto toIt = objects.find(toId->second);
                if (fromIt == objects.end() || toIt == objects.end()) {
                    continue;
                }

                const auto& fromObj = fromIt->second;
                const auto& toObj = toIt->second;

                if (!owner_.isInsideMusicArea(fromObj) ||
                    !owner_.isInsideMusicArea(toObj) ||
                    (!conn.is_hardlink &&
                     !isConnectionGeometricallyActive(fromObj, toObj))) {
                    continue;
                }

                const auto fromPos =
                    MainComponent::objectTableToScreen(fromObj, bounds);
                const auto toPos =
                    MainComponent::objectTableToScreen(toObj, bounds);
                const auto fx = fromPos.x;
                const auto fy = fromPos.y;
                const auto tx = toPos.x;
                const auto ty = toPos.y;

                const std::string& key = cutConnectionKeys_[edge];

                // Check intersection with the latest segment.
                const bool intersects = lineSegmentsIntersect(
                    prevPoint.position, currPoint.position, {fx, fy},
                    {tx, ty}, detectionThreshold);

                const bool wasIntersecting =
                    owner_.touchCurrentlyIntersectingConnections_.find(key) !=
                    owner_.touchCurrentlyIntersectingConnections_.end();

                if (intersects && !wasIntersecting) {
                    // Just entered intersection zone: toggle.
                    owner_.touchCurrentlyIntersectingConnections_.insert(key);
                    
                    if (owner_.touchCutConnections_.find(key) !=
                        owner_.touchCutConnections_.end()) {
                        owner_.touchCutConnections_.erase(key);
                    } else {
                        owner_.touchCutConnections_.insert(key);
                    }
                } else if (!intersects && wasIntersecting) {
                    // Just exited intersection zone: update state.
                    owner_.touchCurrentlyIntersectingConnections_.erase(key);
                }
            }
        }
    }

    // Continuous ADSR envelope adjustment while dragging on a bar in
    // the per-module Envelope view. This takes precedence over cut
    // gestures and other drags.
    if (owner_.activePanelDrag_.has_value() &&
        owner_.activePanelDrag_->kind == MainComponent::PanelDragKind::kEnvelopeBar) {
        const MainComponent::ActivePanelDrag dragState = *owner_.activePanelDrag_;
        if (!dragState.moduleId.empty() && dragState.index >= 0 &&
            dragState.index < 4) {
            const auto& objects = owner_.scene_.objects();
            const auto& modules = owner_.scene_.modules();

            const auto modIt = modules.find(dragState.moduleId);
            if (modIt != modules.end() && modIt->second != nullptr) {
                auto* modulePtr = modIt->second.get();
                auto* envModule =
                    dynamic_cast<soundtable::AudioModuleWithEnvelope*>(
                        modulePtr);
                if (envModule != nullptr) {
                    const soundtable::ObjectInstance* panelObject = nullptr;
                    for (const auto& [id, obj] : objects) {
                        juce::ignoreUnused(id);
                        if (obj.logical_id() == dragState.moduleId &&
                            !obj.docked() && owner_.isInsideMusicArea(obj)) {
                            panelObject = &obj;
                            break;
                        }
                    }

                    if (panelObject != nullptr) {
                        const auto centrePos =
                            MainComponent::objectTableToScreen(*panelObject, bounds);
                        const float cx = centrePos.x;
                        const float cy = centrePos.y;

                        const float rotationAngle = owner_.moduleControlRotation(*panelObject);

                        juce::Point<float> localPos = position;
                        if (rotationAngle != 0.0F) {
                            localPos = localPos.transformedBy(
                                juce::AffineTransform::rotation(
                                    -rotationAngle, cx, cy));
                        }

                        const auto panelBounds =
                            owner_.getModulePanelBounds(*panelObject, bounds);
                        const auto geom = computeModuleEnvelopeGeometry(
                            panelBounds);

                        const float valueRangeTop = geom.barsArea.getY();
                        const float valueRangeBottom =
                            geom.barsArea.getBottom();
                        const float clampedY = juce::jlimit(
                            valueRangeTop, valueRangeBottom, localPos.y);
                        const float value01Visual = juce::jmap(
                            clampedY, valueRangeBottom, valueRangeTop,
                            0.0F, 1.0F);

                        if (dragState.index == 2) {
                            // Sustain bar: edit sustain level linearly via
                            // the third control point in points_y. Same
                            // seeding as the pointer-down path so drags
                            // started on a fresh module also work.
                            auto& env = envModule->mutable_envelope();
                            applyEnvelopeSustainLevel(
                                env, juce::jlimit(0.0F, 1.0F,
                                                  value01Visual));

                            owner_.updateOscillatorSustainFromEnvelope(
                                dragState.moduleId);
                        } else {
                            auto clampMs = [](float value, float maxMs) {
                                if (!std::isfinite(value) || value < 0.0F) {
                                    return 0.0F;
                                }
                                if (value > maxMs) {
                                    return maxMs;
                                }
                                return value;
                            };

                            const float maxMs =
                                (dragState.index == 0)
                                    ? kModuleEnvelopeMaxAttackMs
                                    : (dragState.index == 1)
                                          ? kModuleEnvelopeMaxDecayMs
                                          : kModuleEnvelopeMaxReleaseMs;

                            const float visual01 = juce::jlimit(
                                0.0F, 1.0F, value01Visual);
                            const float normalised01 =
                                moduleEnvelopeNormalisedFromVisual(visual01);
                            const float scaled = clampMs(
                                normalised01 * maxMs, maxMs);

                            if (dragState.index == 0) {
                                envModule->set_envelope_attack(scaled);
                            } else if (dragState.index == 1) {
                                envModule->set_envelope_decay(scaled);
                            } else {
                                envModule->set_envelope_release(scaled);
                            }
                        }

                        return;
                    }
                }
            }
        }
    }

    // Continuous XY pad adjustment while dragging inside the
    // per-module XYControl view. This behaves similarly to LoopFiles
    // scroll in that it owns the gesture while active.
    if (owner_.activePanelDrag_.has_value() &&
        owner_.activePanelDrag_->kind == MainComponent::PanelDragKind::kXYControl) {
        const MainComponent::ActivePanelDrag dragState = *owner_.activePanelDrag_;
        if (!dragState.moduleId.empty()) {
            const auto& objectsLocal = owner_.scene_.objects();
            const auto& modulesLocal = owner_.scene_.modules();

            const auto modIt = modulesLocal.find(dragState.moduleId);
            if (modIt != modulesLocal.end() &&
                modIt->second != nullptr) {
                const auto* modulePtr = modIt->second.get();

                const soundtable::ObjectInstance* panelObject = nullptr;
                for (const auto& [id, obj] : objectsLocal) {
                    juce::ignoreUnused(id);
                    if (obj.logical_id() == dragState.moduleId &&
                        !obj.docked() && owner_.isInsideMusicArea(obj)) {
                        panelObject = &obj;
                        break;
                    }
                }

                if (panelObject != nullptr) {
                    const auto centrePos =
                        MainComponent::objectTableToScreen(*panelObject, bounds);
                    const float cx = centrePos.x;
                    const float cy = centrePos.y;

                    const float rotationAngle = owner_.moduleControlRotation(*panelObject);

                    juce::Point<float> localPos = position;
                    if (rotationAngle != 0.0F) {
                        localPos = localPos.transformedBy(
                            juce::AffineTransform::rotation(
                                -rotationAngle, cx, cy));
                    }

                    auto panelBounds =
                        owner_.getModulePanelBounds(*panelObject, bounds);
                    juce::Rectangle<float> contentBounds = panelBounds;
                    contentBounds.reduce(6.0F, 6.0F);

                    auto* xy =
                        owner_.getOrCreateXYControl(dragState.moduleId);
                    if (xy != nullptr) {
                        const float localX =
                            localPos.x - contentBounds.getX();
                        const float localY =
                            localPos.y - contentBounds.getY();
                        xy->dragPointerTo(localX, localY);
                        return;
                    }
                }
            }
        }
    }

    // Continuous Suboscillators slider adjustment while dragging. The
    // gesture owns the pointer until release, like the envelope bars
    // and the XY pad.
    if (owner_.activePanelDrag_.has_value() &&
        owner_.activePanelDrag_->kind ==
            MainComponent::PanelDragKind::kSubOscillatorSlider) {
        const MainComponent::ActivePanelDrag dragState =
            *owner_.activePanelDrag_;
        if (!dragState.moduleId.empty() && dragState.index >= 0 &&
            dragState.index <= 2) {
            const auto& objects = owner_.scene_.objects();
            const auto& modules = owner_.scene_.modules();

            const auto modIt = modules.find(dragState.moduleId);
            if (modIt != modules.end() && modIt->second != nullptr) {
                auto* oscModule = dynamic_cast<soundtable::OscillatorModule*>(
                    modIt->second.get());

                const soundtable::ObjectInstance* panelObject = nullptr;
                for (const auto& [id, obj] : objects) {
                    juce::ignoreUnused(id);
                    if (obj.logical_id() == dragState.moduleId &&
                        !obj.docked() && owner_.isInsideMusicArea(obj)) {
                        panelObject = &obj;
                        break;
                    }
                }

                if (oscModule != nullptr && panelObject != nullptr) {
                    const auto centrePos = MainComponent::objectTableToScreen(
                        *panelObject, bounds);
                    const float cx = centrePos.x;
                    const float cy = centrePos.y;

                    const float rotationAngle =
                        owner_.moduleControlRotation(*panelObject);

                    juce::Point<float> localPos = position;
                    if (rotationAngle != 0.0F) {
                        localPos = localPos.transformedBy(
                            juce::AffineTransform::rotation(
                                -rotationAngle, cx, cy));
                    }

                    const auto panelBounds =
                        owner_.getModulePanelBounds(*panelObject, bounds);
                    const auto geom =
                        computeModuleSubOscillatorGeometry(panelBounds);

                    const juce::Rectangle<float>& slider =
                        dragState.index == 0
                            ? geom.amplitudeRow
                            : (dragState.index == 1 ? geom.detuneRow
                                                    : geom.transposeRow);

                    const float value01 = juce::jlimit(
                        0.0F, 1.0F,
                        juce::jmap(localPos.x, slider.getX(),
                                   slider.getRight(), 0.0F, 1.0F));

                    const auto panelIt =
                        owner_.modulePanels_.find(dragState.moduleId);
                    const int selectedSub = panelIt != owner_.modulePanels_.end()
                        ? panelIt->second.selectedSubOscillator
                        : 0;

                    applyModuleSubOscillatorSliderValue(*oscModule,
                                                        selectedSub,
                                                        dragState.index,
                                                        value01);
                    owner_.requestSceneRepaint();
                    return;
                }
            }
        }
    }

    // Continuous Bite/Sweep slider adjustment while dragging, same
    // gesture ownership rules as the Suboscillators sliders.
    if (owner_.activePanelDrag_.has_value() &&
        owner_.activePanelDrag_->kind ==
            MainComponent::PanelDragKind::kOscSettingSlider) {
        const MainComponent::ActivePanelDrag dragState =
            *owner_.activePanelDrag_;
        if (!dragState.moduleId.empty() &&
            (dragState.index == 0 || dragState.index == 1)) {
            const auto& objects = owner_.scene_.objects();
            const auto& modules = owner_.scene_.modules();

            const auto modIt = modules.find(dragState.moduleId);
            if (modIt != modules.end() && modIt->second != nullptr) {
                auto* oscModule = dynamic_cast<soundtable::OscillatorModule*>(
                    modIt->second.get());

                const soundtable::ObjectInstance* panelObject = nullptr;
                for (const auto& [id, obj] : objects) {
                    juce::ignoreUnused(id);
                    if (obj.logical_id() == dragState.moduleId &&
                        !obj.docked() && owner_.isInsideMusicArea(obj)) {
                        panelObject = &obj;
                        break;
                    }
                }

                if (oscModule != nullptr && panelObject != nullptr) {
                    const auto centrePos = MainComponent::objectTableToScreen(
                        *panelObject, bounds);
                    const float cx = centrePos.x;
                    const float cy = centrePos.y;

                    const float rotationAngle =
                        owner_.moduleControlRotation(*panelObject);

                    juce::Point<float> localPos = position;
                    if (rotationAngle != 0.0F) {
                        localPos = localPos.transformedBy(
                            juce::AffineTransform::rotation(
                                -rotationAngle, cx, cy));
                    }

                    const auto panelBounds =
                        owner_.getModulePanelBounds(*panelObject, bounds);
                    const auto geom =
                        computeModuleOscSettingsGeometry(panelBounds);

                    const juce::Rectangle<float>& slider =
                        dragState.index == 0 ? geom.biteRow
                                             : geom.sweepRow;

                    const float value01 = juce::jlimit(
                        0.0F, 1.0F,
                        juce::jmap(localPos.x, slider.getX(),
                                   slider.getRight(), 0.0F, 1.0F));

                    applyModuleOscSettingsSliderValue(*oscModule,
                                                      dragState.index,
                                                      value01);
                    owner_.requestSceneRepaint();
                    return;
                }
            }
        }
    }

    // Piano-roll drag: sliding across bars retriggers the held note
    // (glissando-like), like pressing new keys while the first is
    // still down. The note is released on pointer-up.
    if (owner_.activePanelDrag_.has_value() &&
        owner_.activePanelDrag_->kind ==
            MainComponent::PanelDragKind::kPianoRoll) {
        const MainComponent::ActivePanelDrag dragState =
            *owner_.activePanelDrag_;

        const auto& objects = owner_.scene_.objects();
        const soundtable::ObjectInstance* panelObject = nullptr;
        for (const auto& [id, obj] : objects) {
            juce::ignoreUnused(id);
            if (obj.logical_id() == dragState.moduleId &&
                !obj.docked() && owner_.isInsideMusicArea(obj)) {
                panelObject = &obj;
                break;
            }
        }

        if (panelObject != nullptr) {
            const auto centrePos = MainComponent::objectTableToScreen(
                *panelObject, bounds);
            const float cx = centrePos.x;
            const float cy = centrePos.y;

            const float rotationAngle =
                owner_.moduleControlRotation(*panelObject);

            juce::Point<float> localPos = position;
            if (rotationAngle != 0.0F) {
                localPos = localPos.transformedBy(
                    juce::AffineTransform::rotation(
                        -rotationAngle, cx, cy));
            }

            const auto panelBounds =
                owner_.getModulePanelBounds(*panelObject, bounds);
            const auto geom = computePianoRollGeometry(panelBounds);
            const auto hit = hitTestPianoRoll(
                geom, localPos,
                owner_.pianoRollBaseMidi(dragState.moduleId));

            if ((hit.kind == PianoRollHitKind::kLowerBar ||
                 hit.kind == PianoRollHitKind::kUpperBar) &&
                hit.midi !=
                    owner_.pianoRollHeldNote(dragState.moduleId)) {
                owner_.pianoRollNoteOn(dragState.moduleId, hit.midi);
            }
            owner_.requestSceneRepaint();
            return;
        }
    }

    // Continuous Sequencer pitch/volume bar adjustment while
    // dragging, same gesture ownership rules as the other panel
    // sliders.
    if (owner_.activePanelDrag_.has_value() &&
        (owner_.activePanelDrag_->kind ==
             MainComponent::PanelDragKind::kSeqPitchBar ||
         owner_.activePanelDrag_->kind ==
             MainComponent::PanelDragKind::kSeqVolumeBar)) {
        const MainComponent::ActivePanelDrag dragState =
            *owner_.activePanelDrag_;

        const auto& modules = owner_.scene_.modules();
        const auto& objects = owner_.scene_.objects();

        const auto modIt = modules.find(dragState.moduleId);
        if (modIt != modules.end() && modIt->second != nullptr) {
            auto* seqModule =
                dynamic_cast<soundtable::SequencerModule*>(
                    modIt->second.get());

            const soundtable::ObjectInstance* panelObject = nullptr;
            for (const auto& [id, obj] : objects) {
                juce::ignoreUnused(id);
                if (obj.logical_id() == dragState.moduleId &&
                    !obj.docked() && owner_.isInsideMusicArea(obj)) {
                    panelObject = &obj;
                    break;
                }
            }

            if (seqModule != nullptr && panelObject != nullptr &&
                dragState.index >= 0 &&
                dragState.index < kSequencerPanelBars) {
                const auto centrePos =
                    MainComponent::objectTableToScreen(*panelObject,
                                                       bounds);
                const float cx = centrePos.x;
                const float cy = centrePos.y;

                const float rotationAngle =
                    owner_.moduleControlRotation(*panelObject);

                juce::Point<float> localPos = position;
                if (rotationAngle != 0.0F) {
                    localPos = localPos.transformedBy(
                        juce::AffineTransform::rotation(
                            -rotationAngle, cx, cy));
                }

                const auto panelBounds =
                    owner_.getModulePanelBounds(*panelObject, bounds);
                const auto geom =
                    computeSequencerBarsGeometry(panelBounds);

                // Track the pointer by position so drawing across
                // the panel edits every bar it crosses, not just
                // the one where the gesture started.
                const int bar = hitTestSequencerBars(geom, localPos);
                if (bar >= 0) {
                    applySequencerBarDrag(
                        *seqModule,
                        dragState.kind ==
                                MainComponent::PanelDragKind::kSeqPitchBar
                            ? SequencerPanelKind::kPitch
                            : SequencerPanelKind::kVolume,
                        bar, localPos, geom.bars[static_cast<std::size_t>(bar)]);
                    owner_.requestSceneRepaint();
                    return;
                }
            }
        }
    }

    // Adjustment mode drag: when the gesture started on the bottom
    // mode button for a given module, interpret horizontal movement in
    // module-local space. Dragging towards the module's local left
    // axis reveals the radial menu of supported modes around the
    // node once the drag distance reaches the module's radius. While
    // dragging, the alpha of the bottom icon interpolates towards
    // 60% based on the drag distance.
    if (owner_.modeControlObjectId_ != 0) {
        const auto& objects = owner_.scene_.objects();
        const auto itObj = objects.find(owner_.modeControlObjectId_);
        if (itObj == objects.end()) {
            return;
        }

        const auto& object = itObj->second;
        const auto boundsLocal = owner_.getLocalBounds().toFloat();
        const auto centre = boundsLocal.getCentre();
        const float tableRadius =
            0.45F *
            std::min(boundsLocal.getWidth(), boundsLocal.getHeight());
        const float cx = centre.x + object.x() * tableRadius;
        const float cy = centre.y + object.y() * tableRadius;

        const bool insideMusic = owner_.isInsideMusicArea(object);
        const float rotationAngle = owner_.moduleControlRotation(object);

        juce::Point<float> mousePos = position;
        if (insideMusic) {
            mousePos = mousePos.transformedBy(
                juce::AffineTransform::rotation(-rotationAngle, cx,
                                                cy));
        }

        const float dxLocal = mousePos.x - owner_.modeDragStartLocal_.x;
        const float nodeRadius = 26.0F;
        // Left/right drag progress in module-local space. Negative
        // dxLocal corresponds to a drag towards the module's local
        // left (radial mode menu), positive towards its local right
        // (detail panel).
        const float leftProgress =
            juce::jlimit(0.0F, 1.0F, (-dxLocal) / nodeRadius);
        const float rightProgress =
            juce::jlimit(0.0F, 1.0F, dxLocal / nodeRadius);

        // Preserve the existing behaviour for the bottom icon alpha:
        // only leftward drags fade the icon as the adjustment mode
        // radial menu is revealed.
        owner_.modeDragProgress_ = leftProgress;

        // Dragging from the bottom mode button towards the module's
        // local right opens the per-module detail panel anchored near
        // the node. This gesture is mutually exclusive with the
        // radial mode menu: once the panel opens, we cancel the
        // mode-drag state.
        if (rightProgress >= 1.0F) {
            const auto& modulesLocal = owner_.scene_.modules();
            const auto modIt = modulesLocal.find(object.logical_id());

            MainComponent::ModulePanelState panel{};
            panel.moduleId = object.logical_id();
            panel.visible = true;
            panel.activeTab = MainComponent::ModulePanelState::Tab::kSettings;

            // Default to the first settings tab declared by the
            // module, matching the double-click behaviour, so every
            // module (including Oscillator's Suboscillators tab)
            // opens on its primary view.
            if (modIt != modulesLocal.end() &&
                modIt->second != nullptr) {
                auto* modulePtr = modIt->second.get();
                const auto& tabs = modulePtr->supported_settings_tabs();
                if (!tabs.empty()) {
                    using Kind = soundtable::AudioModule::SettingsTabKind;
                    switch (tabs.front().kind) {
                    case Kind::kEnvelope:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kEnvelope;
                        break;
                    case Kind::kLoopFiles:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kLoopFiles;
                        break;
                    case Kind::kXYControl:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kXYControl;
                        break;
                    case Kind::kSuboscillators:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kSuboscillators;
                        break;
                    case Kind::kPianoRoll:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kPianoRoll;
                        break;
                    case Kind::kSequencerPitch:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kSeqPitch;
                        break;
                    case Kind::kSequencerVolume:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kSeqVolume;
                        break;
                    case Kind::kSettings:
                    default:
                        panel.activeTab = MainComponent::ModulePanelState::Tab::kSettings;
                        break;
                    }
                } else if (dynamic_cast<soundtable::AudioModuleWithEnvelope*>(
                               modulePtr) != nullptr) {
                    panel.activeTab = MainComponent::ModulePanelState::Tab::kEnvelope;
                }
            }

            owner_.modulePanels_[panel.moduleId] = panel;

            // Cancel any pending radial adjustment menu.
            owner_.modeSelection_ = MainComponent::ModeSelectionState{};
            owner_.modeDragActive_ = false;
            owner_.modeControlObjectId_ = 0;
            owner_.modeDragProgress_ = 0.0F;

            return;
        }

        // Leftward drags continue to control the adjustment mode
        // radial menu as before.
        if (leftProgress >= 1.0F) {
            owner_.modeDragActive_ = true;
            owner_.modeSelection_.moduleId = object.logical_id();
            owner_.modeSelection_.menuVisible = true;
        }

        // Mode-drag gestures are exclusive: do not treat them as
        // cut gestures or regular drags.
        return;
    }

    // Dragging the dock scroll area (vertical scroll / pagination).
    if (owner_.isDraggingDockScroll_) {
        auto dockBounds = bounds;
        const float dockWidth = owner_.calculateDockWidth(dockBounds.getWidth());
        juce::Rectangle<float> dockArea =
            dockBounds.removeFromRight(dockWidth);

        const float titleHeight = 24.0F;
        juce::Rectangle<float> titleArea =
            dockArea.removeFromTop(titleHeight);
        juce::ignoreUnused(titleArea);

        const auto& objects = owner_.scene_.objects();
        std::size_t dockCount = 0;
        for (const auto& [id, obj] : objects) {
            juce::ignoreUnused(id);
            if (obj.docked()) {
                ++dockCount;
            }
        }

        if (dockCount == 0) {
            return;
        }

        const float availableHeight = dockArea.getHeight();
        const float nodeRadiusDock = 18.0F;
        const float verticalPadding = 12.0F;
        const float slotHeight =
            nodeRadiusDock * 2.0F + verticalPadding;
        const float contentHeight =
            slotHeight * static_cast<float>(dockCount);
        const float minOffset =
            (contentHeight > availableHeight)
                ? (availableHeight - contentHeight)
                : 0.0F;

        const float currentY = static_cast<float>(position.y);
        const float dy = currentY - owner_.dockLastDragY_;
        owner_.dockLastDragY_ = currentY;

        owner_.dockScrollOffset_ = juce::jlimit(minOffset, 0.0F,
                                         owner_.dockScrollOffset_ + dy);
        owner_.repaint();
        return;
    }

    // Dragging per-instrument side controls (Freq / Gain).
    if (owner_.sideControlKind_ != MainComponent::SideControlKind::kNone &&
        owner_.sideControlObjectId_ != 0) {
        auto objects = owner_.scene_.objects();
        const auto itObj = objects.find(owner_.sideControlObjectId_);
        if (itObj == objects.end()) {
            return;
        }

        const auto& object = itObj->second;

        const auto centre = bounds.getCentre();
        const float tableRadius =
            0.45F * std::min(bounds.getWidth(), bounds.getHeight());
        const float cx = centre.x + object.x() * tableRadius;
        const float cy = centre.y + object.y() * tableRadius;

        const bool insideMusic = owner_.isInsideMusicArea(object);
        const float rotationAngle = owner_.moduleControlRotation(object);

        juce::Point<float> mousePos = position;
        if (insideMusic) {
            mousePos = mousePos.transformedBy(
                juce::AffineTransform::rotation(-rotationAngle, cx, cy));
        }

        const float nodeRadius = 26.0F;
        const float ringRadius = nodeRadius + 10.0F;
        const float sliderMargin = 6.0F;
        const float sliderTop = cy - ringRadius + sliderMargin;
        const float sliderBottom = cy + ringRadius - sliderMargin;

        const float mouseY = mousePos.y;
        const float clampedY = juce::jlimit(sliderTop, sliderBottom, mouseY);
        const float value = juce::jmap(clampedY, sliderBottom, sliderTop,
                                       0.0F, 1.0F);

        if (owner_.sideControlKind_ == MainComponent::SideControlKind::kFreq) {
            const auto& modulesForFreq = owner_.scene_.modules();
            const auto modItFreq =
                modulesForFreq.find(object.logical_id());
            soundtable::AudioModule* moduleForFreq =
                (modItFreq != modulesForFreq.end() &&
                 modItFreq->second != nullptr)
                    ? modItFreq->second.get()
                    : nullptr;

            const bool isTempoModule =
                (moduleForFreq != nullptr &&
                 moduleForFreq->is<soundtable::TempoModule>());

            if (isTempoModule) {
                const float newBpm =
                    soundtable::TempoModule::BpmFromNormalised(value);
                const float clampedBpm =
                    soundtable::TempoModule::ClampBpm(newBpm);

                if (clampedBpm == owner_.bpm_) {
                    return;
                }

                owner_.bpm_ = clampedBpm;
                owner_.bpmLastChangeSeconds_ =
                    juce::Time::getMillisecondCounterHiRes() /
                    1000.0;

                owner_.scene_.SetModuleParameter(object.logical_id(), "tempo",
                                          owner_.bpm_);
                return;
            }

            if (moduleForFreq != nullptr &&
                moduleForFreq->uses_pitch_control()) {
                // Dragging on a pitch-controlled module updates the
                // `midifreq` parameter within the same musical
                // window used by the visual segments (roughly
                // C2–C8), keeping the Oscillator's `freq` parameter
                // in sync so that the audible pitch and the UI
                // always match.
                constexpr float kMinMidi = 24.0F;
                constexpr float kMaxMidi = 108.0F;

                const float previousMidi =
                    moduleForFreq->GetParameterOrDefault(
                        "midifreq", 57.0F);

                const float clamped = juce::jlimit(0.0F, 1.0F, value);
                float newMidi = juce::jmap(clamped,
                                           0.0F, 1.0F,
                                           kMinMidi,
                                           kMaxMidi);

                auto* oscModule =
                    dynamic_cast<soundtable::OscillatorModule*>(
                        moduleForFreq);
                float effectivePrevMidi = previousMidi;
                float effectiveNewMidi = newMidi;
                if (oscModule != nullptr) {
                    if (oscModule->play_midi_note_from_rotation()) {
                        // Quantise only the *effective* MIDI
                        // note used for audio, while keeping the
                        // stored `midifreq` parameter continuous
                        // so the UI (triangle marker) can follow
                        // rotation smoothly between segments.
                        effectivePrevMidi = std::round(previousMidi);
                        effectiveNewMidi = std::round(newMidi);
                        effectivePrevMidi = juce::jlimit(kMinMidi, kMaxMidi,
                                                         effectivePrevMidi);
                        effectiveNewMidi = juce::jlimit(kMinMidi, kMaxMidi,
                                                         effectiveNewMidi);
                    }

                    const double targetHz = 440.0 *
                                            std::pow(
                                                2.0,
                                                (static_cast<double>(
                                                     effectiveNewMidi) -
                                                 69.0) /
                                                    12.0);

                    const double baseHz =
                        oscModule->base_frequency_hz();
                    const double rangeHz =
                        oscModule->frequency_range_hz();
                    if (rangeHz > 0.0) {
                        const double norm =
                            (targetHz - baseHz) / rangeHz;
                        const float freqParam = juce::jlimit(
                            0.0F, 1.0F,
                            static_cast<float>(norm));
                        owner_.scene_.SetModuleParameter(
                            object.logical_id(), "freq",
                            freqParam);
                    }
                }
                // Always update the raw MIDI parameter so the
                // radial UI (segments + triangle) follows
                // rotation or clicks smoothly.
                owner_.scene_.SetModuleParameter(object.logical_id(),
                                          "midifreq", newMidi);

                // Only retrigger the Oscillator envelope when
                // the *effective* musical note changes. In
                // MIDI-from-rotation mode this corresponds to a
                // semitone change; otherwise it behaves like a
                // continuous pitch change.
                if (oscModule != nullptr) {
                    const float comparePrev =
                        oscModule->play_midi_note_from_rotation()
                            ? effectivePrevMidi
                            : previousMidi;
                    const float compareNew =
                        oscModule->play_midi_note_from_rotation()
                            ? effectiveNewMidi
                            : newMidi;

                    if (std::abs(compareNew - comparePrev) >
                        1.0e-4F) {
                        owner_.maybeRetriggerOscillatorOnFreqChange(
                            object.logical_id(), moduleForFreq);
                    }
                }

                return;
            }

                    if (auto* loopModule = dynamic_cast<soundtable::LoopModule*>(
                        moduleForFreq)) {
                // Map drag position to one of four discrete
                // sample slots and update the "sample"
                // parameter. Also mark the loop label as
                // recently active so the filename overlay
                // appears.
                // The bottom segment (near sliderBottom) is
                // index 0 and the top segment is index 3,
                // consistent with the drawing order in
                // MainComponent_Paint.
                const float clamped = juce::jlimit(0.0F, 1.0F, value);
                int segIndex = static_cast<int>(clamped * 4.0F);
                if (segIndex < 0) {
                    segIndex = 0;
                } else if (segIndex > 3) {
                    segIndex = 3;
                }
                const float sampleValue =
                    (static_cast<float>(segIndex) + 0.5F) / 4.0F;
                owner_.scene_.SetModuleParameter(object.logical_id(),
                                          "sample", sampleValue);
                owner_.markLoopSampleLabelActive(loopModule->id());
                return;
            }

                if (auto* delayModule = dynamic_cast<soundtable::DelayModule*>(
                    moduleForFreq)) {
                // Drag on Delay mirrors the click mapping: delay is
                // a continuous 0–1 control in feedback mode and fb
                // is continuous in reverb mode.
                const auto* mode = delayModule->current_mode();
                const bool isFeedbackMode =
                    (mode != nullptr && mode->type == "feedback");

                const float clamped =
                    juce::jlimit(0.0F, 1.0F, value);

                if (isFeedbackMode) {
                    owner_.scene_.SetModuleParameter(
                        object.logical_id(), "delay", clamped);

                    constexpr float splitT = 0.5F;
                    if (clamped > splitT) {
                        const float topNorm = juce::jlimit(
                            0.0F, 1.0F,
                            (clamped - splitT) /
                                (1.0F - splitT));
                        int segIndex = static_cast<int>(
                            topNorm * 8.0F);
                        if (segIndex < 0) {
                            segIndex = 0;
                        } else if (segIndex > 7) {
                            segIndex = 7;
                        }
                        owner_.markDelayNoteSegmentActive(
                            object.logical_id(), segIndex);
                    }
                } else {
                    owner_.scene_.SetModuleParameter(
                        object.logical_id(), "fb", clamped);
                }

                return;
            }

            float previousFreq = 0.0F;
            if (moduleForFreq != nullptr) {
                previousFreq = moduleForFreq->GetParameterOrDefault(
                    "freq",
                    moduleForFreq->default_parameter_value("freq"));
            }

            if (std::abs(value - previousFreq) <= 1.0e-4F) {
                return;
            }

            owner_.scene_.SetModuleParameter(object.logical_id(), "freq",
                                      value);

            owner_.maybeRetriggerOscillatorOnFreqChange(
                object.logical_id(), moduleForFreq);
            return;
        }

        if (owner_.sideControlKind_ == MainComponent::SideControlKind::kGain) {
            const auto& modulesForGain = owner_.scene_.modules();
            const auto modItGain = modulesForGain.find(object.logical_id());
            if (modItGain != modulesForGain.end() &&
                modItGain->second != nullptr) {
                auto* module = modItGain->second.get();
                if (module->type() == soundtable::ModuleType::kFilter) {
                    owner_.scene_.SetModuleParameter(object.logical_id(), "q",
                                              value);
                } else if (dynamic_cast<soundtable::VolumeModule*>(module) !=
                           nullptr) {
                    owner_.scene_.SetModuleParameter(object.logical_id(),
                                              "volume", value);
                } else if (dynamic_cast<soundtable::LoopModule*>(module) !=
                           nullptr ||
                           dynamic_cast<soundtable::SampleplayModule*>(
                               module) != nullptr) {
                    // Loop and Sampleplay expose their main level as
                    // "amp" instead of "gain".
                    owner_.scene_.SetModuleParameter(object.logical_id(),
                                              "amp", value);
                } else {
                    owner_.scene_.SetModuleParameter(object.logical_id(),
                                              "gain", value);
                }
            } else {
                owner_.scene_.SetModuleParameter(object.logical_id(), "gain",
                                          value);
            }

            return;
        }
    }

    // Dragging modules on the table or from the dock into the table.
    if (owner_.draggedObjectId_) {
        auto objects = owner_.scene_.objects();
        const auto itObj = objects.find(*owner_.draggedObjectId_);
        if (itObj == objects.end()) {
            return;
        }

        auto updated = itObj->second;
        const bool wasDocked = updated.docked();
        const bool wasInsideMusic = owner_.isInsideMusicArea(updated);

        const auto boundsLocal = owner_.getLocalBounds().toFloat();
        const auto centre = boundsLocal.getCentre();
        const float tableRadius =
            0.45F * std::min(boundsLocal.getWidth(),
                              boundsLocal.getHeight());

        const float dx = static_cast<float>(position.x) - centre.x;
        const float dy = static_cast<float>(position.y) - centre.y;
        const float tableX = juce::jlimit(-1.0F, 1.0F, dx / tableRadius);
        const float tableY = juce::jlimit(-1.0F, 1.0F, dy / tableRadius);

        if (updated.docked()) {
            // While the pointer is inside the dock area, keep the module
            // docked so it remains visible in the dock list. Only when the
            // drag leaves the dock area do we convert it into a regular
            // object on the table.
            auto dockBounds = boundsLocal;
            const float dockWidth =
                owner_.calculateDockWidth(dockBounds.getWidth());
            juce::Rectangle<float> dockArea =
                dockBounds.removeFromRight(dockWidth);

            if (dockArea.contains(position)) {
                // Still inside the dock: do not change Scene; the icon in the
                // dock is the visual feedback while the user aims the drag.
                return;
            }

            // Pointer has left the dock area: instantiate the object on the
            // table at the dragged position, marking it as undocked.
            updated = soundtable::ObjectInstance(
                updated.tracking_id(), updated.logical_id(), tableX, tableY,
                updated.angle_radians(), false);
        } else {
            updated.set_position(tableX, tableY);
        }

        const bool isNowInsideMusic = updated.inside_music_area();
        owner_.scene_.UpsertObject(updated);

        // When a module becomes active on the musical surface (either by
        // leaving the dock or by entering the circle from outside), normalise
        // its frequency control parameter by explicitly writing its
        // current value back into the Scene. This mirrors the effect of
        // clicking on the freq side control once, ensuring that modules
        // like Filter have their cutoff parameter initialised in the
        // same way even before the user interacts with the slider.
        if ((wasDocked || !wasInsideMusic) && isNowInsideMusic) {
            const auto& modulesForObject = owner_.scene_.modules();
            const auto modIt =
                modulesForObject.find(updated.logical_id());
            if (modIt != modulesForObject.end() &&
                modIt->second != nullptr) {
                auto* module = modIt->second.get();

                if (module->uses_frequency_control()) {
                    const float currentFreq =
                        module->GetParameterOrDefault(
                            "freq",
                            module->default_parameter_value("freq"));
                    owner_.scene_.SetModuleParameter(module->id(), "freq",
                                              currentFreq);
                }

                // When a Sampleplay module enters the musical area, also
                // (re)start the visibility timer for its instrument label
                // so that the text is fully visible for a few seconds and
                // then fades out.
                if (auto* sampleModule =
                        dynamic_cast<soundtable::SampleplayModule*>(module)) {
                    owner_.markSampleplayInstrumentLabelActive(
                        sampleModule->id());
                }
            }
        }

        // If CONTROL is held while dragging a module inside the musical
        // area, apply a safety mute by setting its volume to 0 as soon as
        // it is on the table.
        owner_.applyControlDropMuteIfNeeded(mods);

        owner_.repaint();
        return;
    }
}

void InteractionSystem::handlePointerUp(const PointerEvent& event)
{
    juce::ignoreUnused(event);
    owner_.requestSceneRepaint();

    const auto bounds = owner_.getLocalBounds().toFloat();
    const auto& objects = owner_.scene_.objects();
    const auto& modules = owner_.scene_.modules();

    // Before applying cut-gesture semantics, propagate pointer-up to
    // the active panel drag (if any). For TextScroll-based panels
    // (LoopFiles, Tempo presets), this allows the TextScrollList to
    // commit a click-to-select when releasing over the same item.
    if (owner_.activePanelDrag_.has_value()) {
        const MainComponent::ActivePanelDrag dragState = *owner_.activePanelDrag_;

        if (dragState.kind == MainComponent::PanelDragKind::kLoopFilesScroll &&
            !dragState.moduleId.empty()) {
            const auto activeModuleId = dragState.moduleId;

            for (const auto& [moduleId, panelState] : owner_.modulePanels_) {
                if (!panelState.visible ||
                    moduleId != activeModuleId) {
                    continue;
                }

                // Locate the object that owns this panel by matching
                // logical_id with the module id stored in the panel
                // state.
                const soundtable::ObjectInstance* objectPtr = nullptr;
                for (const auto& [objId, obj] : objects) {
                    juce::ignoreUnused(objId);
                    if (obj.logical_id() == moduleId) {
                        objectPtr = &obj;
                        break;
                    }
                }

                if (objectPtr == nullptr) {
                    continue;
                }

                const auto& object = *objectPtr;
                const auto modIt = modules.find(object.logical_id());
                if (modIt == modules.end() ||
                    modIt->second == nullptr) {
                    continue;
                }

                const auto* moduleForPanel = modIt->second.get();

                soundtable::ui::TextScrollList* list = nullptr;

                if (panelState.activeTab ==
                    MainComponent::ModulePanelState::Tab::kLoopFiles) {
                    const auto* loopModule = dynamic_cast<const soundtable::LoopModule*>(moduleForPanel);
                    if (loopModule == nullptr) {
                        continue;
                    }

                    list = owner_.getLoopFileList(panelState.moduleId, *loopModule);
                } else if (panelState.activeTab ==
                           MainComponent::ModulePanelState::Tab::kSettings) {
                    auto* tempoModule =
                        dynamic_cast<soundtable::TempoModule*>(
                            const_cast<soundtable::AudioModule*>(
                                moduleForPanel));
                    if (tempoModule == nullptr) {
                        continue;
                    }

                    list = owner_.getOrCreateTempoPresetList(panelState.moduleId);
                }

                if (list == nullptr) {
                    continue;
                }

                const auto centrePos =
                    MainComponent::objectTableToScreen(object, bounds);
                const float cx = centrePos.x;
                const float cy = centrePos.y;

                // Match the same rotation logic used for panel hit-tests
                // in handlePointerDown so that the LoopFiles content
                // area stays aligned with the rotated module.
                const float rotationAngle = owner_.moduleControlRotation(object);

                juce::Point<float> localPos = owner_.lastPointerPosition_;
                if (rotationAngle != 0.0F) {
                    localPos = localPos.transformedBy(
                        juce::AffineTransform::rotation(
                            -rotationAngle, cx, cy));
                }

                auto panelBounds =
                    owner_.getModulePanelBounds(object, bounds);

                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(4.0F, 4.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                const float localY =
                    localPos.y - contentBounds.getY();
                list->endPointerAt(localY);
                // Do not early-return: cut gestures and other state
                // updates should still be processed.
            }
        }

        if (dragState.kind == MainComponent::PanelDragKind::kXYControl &&
            !dragState.moduleId.empty()) {
            const auto activeModuleId = dragState.moduleId;

            for (const auto& [moduleId, panelState] : owner_.modulePanels_) {
                if (!panelState.visible ||
                    moduleId != activeModuleId) {
                    continue;
                }

                const soundtable::ObjectInstance* objectPtr = nullptr;
                for (const auto& [objId, obj] : objects) {
                    juce::ignoreUnused(objId);
                    if (obj.logical_id() == moduleId) {
                        objectPtr = &obj;
                        break;
                    }
                }

                if (objectPtr == nullptr) {
                    continue;
                }

                const auto& object = *objectPtr;
                const auto modIt = modules.find(object.logical_id());
                if (modIt == modules.end() ||
                    modIt->second == nullptr) {
                    continue;
                }

                if (panelState.activeTab !=
                    MainComponent::ModulePanelState::Tab::kXYControl) {
                    continue;
                }

                const auto centrePos =
                    MainComponent::objectTableToScreen(object, bounds);
                const float cx = centrePos.x;
                const float cy = centrePos.y;

                const float rotationAngle = owner_.moduleControlRotation(object);

                juce::Point<float> localPos = owner_.lastPointerPosition_;
                if (rotationAngle != 0.0F) {
                    localPos = localPos.transformedBy(
                        juce::AffineTransform::rotation(
                            -rotationAngle, cx, cy));
                }

                auto panelBounds =
                    owner_.getModulePanelBounds(object, bounds);
                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(6.0F, 6.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                auto* xy = owner_.getOrCreateXYControl(panelState.moduleId);
                if (xy == nullptr) {
                    continue;
                }

                const float localX =
                    localPos.x - contentBounds.getX();
                const float localY =
                    localPos.y - contentBounds.getY();
                xy->endPointerAt(localX, localY);
                // Do not early-return: cut gestures and other state
                // updates should still be processed.
            }
        }

        // A held piano-roll bar releases its note on pointer-up,
        // like letting go of a MIDI key.
        if (owner_.activePanelDrag_.has_value() &&
            owner_.activePanelDrag_->kind ==
                MainComponent::PanelDragKind::kPianoRoll) {
            owner_.pianoRollNoteOff(owner_.activePanelDrag_->moduleId);
        }

        // Clear any active panel drag state after handling pointer-up.
        owner_.activePanelDrag_.reset();
    }

    // Handle click-and-hold mute release.
    // Always clear hold state when releasing. If the hold started on
    // an already-muted line and requested unmute-on-release, clear
    // that mute now (without requiring a cut gesture).
    if (owner_.activeConnectionHold_.has_value()) {
        const MainComponent::ConnectionHoldState hold = *owner_.activeConnectionHold_;

        if (hold.unmute_on_release) {
            if (hold.is_object_line && hold.object_id != 0) {
                const auto objIt = objects.find(hold.object_id);
                if (objIt != objects.end()) {
                    const auto& obj = objIt->second;
                    const std::string moduleId = obj.logical_id();

                    for (const auto& conn : owner_.audioEngine_.audioGraph().audio_edges_view()) {
                        if (conn.from_module_id != moduleId ||
                            conn.to_module_id !=
                                soundtable::MASTER_OUTPUT_ID) {
                            continue;
                        }

                        owner_.mutedConnections_.erase(owner_.connectionMuteKey(conn.as_connection()));
                    }
                }
            } else if (!hold.is_object_line) {
                owner_.mutedConnections_.erase(hold.mute_key);
            }
        }

        owner_.activeConnectionHold_.reset();
    }

    // Apply mute toggle to lines that were cut during touch drag.

    // Object-to-centre lines: cutting this line is equivalent to
    // toggling the implicit connection from the module to the master
    // Output (-1). No per-object or per-module mute state is kept; all
    // mute is expressed as connection-level state.
    for (const auto& objectId : owner_.touchCutObjects_) {
        const auto objIt = objects.find(objectId);
        if (objIt == objects.end()) {
            continue;
        }

        const auto& obj = objIt->second;
        const std::string moduleId = obj.logical_id();

        // Toggle the current Master link, whether implicit or hardlinked.
        for (const auto& conn : owner_.audioEngine_.audioGraph().audio_edges_view()) {
            if (conn.from_module_id != moduleId ||
                conn.to_module_id != soundtable::MASTER_OUTPUT_ID) {
                continue;
            }

            const auto key = owner_.connectionMuteKey(conn.as_connection());
            if (owner_.mutedConnections_.erase(key) == 0U) {
                owner_.mutedConnections_.insert(key);
            }
        }
    }

    // Hit testing identifies the drawn edge; muting uses the route's mute key.
    for (const auto& conn : owner_.scene_.connections()) {
        if (owner_.touchCutConnections_.contains(makeConnectionKey(conn))) {
            const auto key = owner_.connectionMuteKey(conn);
            if (owner_.mutedConnections_.erase(key) == 0U) {
                owner_.mutedConnections_.insert(key);
            }
        }
    }

    // Mode selection via radial menu: if a gesture started on the
    // bottom adjustment button and the radial menu is visible for a
    // module that exposes supported modes, treat releasing the
    // pointer over one of the icons as choosing that mode. The
    // geometry mirrors the paint code so that hit-testing matches
    // the visual layout.
    if (owner_.modeSelection_.menuVisible &&
        !owner_.modeSelection_.moduleId.empty()) {
        const auto& modulesLocal = owner_.scene_.modules();
        const auto modIt = modulesLocal.find(owner_.modeSelection_.moduleId);
        if (modIt != modulesLocal.end() && modIt->second != nullptr) {
            auto* module = modIt->second.get();
            const auto& modes = module->supported_modes();
            const int modeCount = static_cast<int>(modes.size());

            if (modeCount > 0) {
                const auto geometry = owner_.buildGeometryCache();
                const auto& moduleToObjectId = geometry.moduleToObjectId;
                const auto objIdIt =
                    moduleToObjectId.find(owner_.modeSelection_.moduleId);
                if (objIdIt != moduleToObjectId.end()) {
                    const auto objIt = objects.find(objIdIt->second);
                    if (objIt != objects.end()) {
                        const auto& object = objIt->second;

                        const auto boundsLocal =
                            owner_.getLocalBounds().toFloat();
                        const auto centrePos =
                            MainComponent::objectTableToScreen(object, boundsLocal);
                        const float cx = centrePos.x;
                        const float cy = centrePos.y;

                        const bool insideMusic =
                            owner_.isInsideMusicArea(object);
                        const float rotationAngle = owner_.moduleControlRotation(object);

                        juce::Point<float> localPos =
                            owner_.lastPointerPosition_;
                        if (insideMusic) {
                            localPos = localPos.transformedBy(
                                juce::AffineTransform::rotation(
                                    -rotationAngle, cx, cy));
                        }

                        const float nodeRadius = 26.0F;
                        const float ringRadius = nodeRadius + 10.0F;
                        const int baseIconSize = 16;

                        // Mirror the geometry used in paint(): five
                        // virtual slots distributed along the left
                        // Freq arc between sliderBottom (t=0) y
                        // sliderTop (t=1), using the same 3 px
                        // margins.
                        const float sliderMargin = 3.0F;
                        const float sliderTop =
                            cy - ringRadius + sliderMargin;
                        const float sliderBottom =
                            cy + ringRadius - sliderMargin;

                        const float dyTop = sliderTop - cy;
                        const float dyBottom = sliderBottom - cy;
                        const float sinTop = juce::jlimit(
                            -1.0F, 1.0F, dyTop / ringRadius);
                        const float sinBottom = juce::jlimit(
                            -1.0F, 1.0F,
                            dyBottom / ringRadius);
                        float angleTop = std::asin(sinTop);
                        const float angleBottom =
                            std::asin(sinBottom);

                        // Usar la misma compresión del arco que en
                        // paint(), de forma que los iconos no se
                        // salgan por la parte superior de la barra
                        // de Freq.
                        {
                            const float angleRange = angleTop - angleBottom;
                            const float compression = 0.85F;
                            angleTop = angleBottom + angleRange * compression;
                        }

                        const int maxSlots = 4;
                        const float extraLeft = 7.0F;

                        // Choose the icon radius so that the
                        // bottom-most slot lies on the same
                        // horizontal line as the adjustment button,
                        // while keeping all icons on a circular arc
                        // that broadly follows the Freq bar.
                        const float buttonCenterY =
                            cy + nodeRadius + 8.0F;
                        float radiusIcons = ringRadius + 6.0F;
                        if (std::abs(sinBottom) > 1e-3F) {
                            const float candidateRadius =
                                (buttonCenterY - cy) / sinBottom;
                            if (candidateRadius > 0.0F) {
                                radiusIcons = candidateRadius;
                            }
                        }

                        const int currentIndex =
                            module->current_mode_index();

                        int selectedIndex = -1;
                        for (int i = 0; i < modeCount; ++i) {
                            const int slotIndex =
                                std::min(i, maxSlots - 1);
                            const float t =
                                static_cast<float>(slotIndex) /
                                static_cast<float>(maxSlots - 1);
                            const float angle = juce::jmap(
                                t, 0.0F, 1.0F, angleBottom,
                                angleTop);

                            const float cosA = std::cos(angle);
                            const float sinA = std::sin(angle);

                            const float iconCx =
                                cx - radiusIcons * cosA - extraLeft;
                            const float iconCy =
                                cy + radiusIcons * sinA;

                            const bool isActive =
                                (i == currentIndex);
                            const float scale =
                                isActive ? 1.25F : 1.0F;
                            const float iconSize =
                                static_cast<float>(baseIconSize) *
                                scale;

                            // Generous hitbox: circular area around
                            // each icon centre, extended a bit beyond
                            // the drawn size so taps y drags ligeros
                            // sigan registrándose como selección.
                            const float hitRadius =
                                iconSize * 0.6F + 6.0F;

                            const float dx =
                                localPos.x - iconCx;
                            const float dy =
                                localPos.y - iconCy;
                            const float distSq = dx * dx + dy * dy;

                            if (distSq <=
                                hitRadius * hitRadius) {
                                selectedIndex = i;
                                break;
                            }
                        }

                        if (selectedIndex >= 0) {
                            module->set_mode(
                                selectedIndex);
                            // Close the menu after a successful
                            // selection and reset drag progress so
                            // the bottom icon returns to its
                            // default alpha.
                            owner_.modeSelection_ = MainComponent::ModeSelectionState{};
                            owner_.modeDragProgress_ = 0.0F;
                        }
                    }
                }
            }
        }
    }

    // Clear touch state.
    owner_.isTouchActive_ = false;
    owner_.isTouchHeld_ = false;
    owner_.touchStartedInDock_ = false;
    owner_.touchTrail_.clear();
    owner_.touchCutConnections_.clear();
    owner_.touchCutObjects_.clear();
    owner_.touchCurrentlyIntersectingConnections_.clear();
    owner_.touchCurrentlyIntersectingObjects_.clear();

    // Leaving any gesture ends cut mode; the next cut gesture must
    // start explicitly on empty musical space.
    owner_.isCutModeActive_ = false;

    owner_.repaint();

    owner_.draggedObjectId_.reset();
    owner_.sideControlObjectId_ = 0;
    owner_.sideControlKind_ = MainComponent::SideControlKind::kNone;
    owner_.isDraggingDockScroll_ = false;
    owner_.modeControlObjectId_ = 0;
    owner_.modeDragActive_ = false;
    owner_.modeDragProgress_ = 0.0F;
}

void InteractionSystem::handleWheel(const WheelEvent& event)
{
    const auto bounds = owner_.getLocalBounds().toFloat();

    const float wheelDelta = static_cast<float>(event.deltaY);
    if (wheelDelta == 0.0F) {
        return;
    }
    owner_.requestSceneRepaint();

    // -----
    // 1) Check if we are interacting with the Dock (right area).

    // Limit mouse wheel scrolling to the dock area only.
    auto dockBounds = bounds;
    const float dockWidth = owner_.calculateDockWidth(dockBounds.getWidth());
    juce::Rectangle<float> dockArea =
        dockBounds.removeFromRight(dockWidth);

    if (!dockArea.contains(event.position)) {
        // Allow default JUCE behaviour to run first.
        // The concrete MainComponent::mouseWheelMove implementation
        // calls juce::Component::mouseWheelMove before delegating into
        // this InteractionSystem, so there is nothing else to do here.
    }

    if (dockArea.contains(event.position)) {
        const auto& objects = owner_.scene_.objects();
        std::size_t dockCount = 0;
        for (const auto& [id, obj] : objects) {
            juce::ignoreUnused(id);
            if (obj.docked()) {
                ++dockCount;
            }
        }

        if (dockCount == 0) {
            return;
        }

        // Replicate the same boundary logic used when dragging the dock.
        const float titleHeight = 24.0F;
        juce::Rectangle<float> titleArea =
            dockArea.removeFromTop(titleHeight);
        juce::ignoreUnused(titleArea);

        const float availableHeight = dockArea.getHeight();
        const float nodeRadiusDock = 18.0F;
        const float verticalPadding = 12.0F;
        const float slotHeight =
            nodeRadiusDock * 2.0F + verticalPadding;
        const float contentHeight =
            slotHeight * static_cast<float>(dockCount);
        const float minOffset =
            (contentHeight > availableHeight)
                ? (availableHeight - contentHeight)
                : 0.0F;

        // deltaY > 0 means wheel up; scroll content in steps proportional
        // to the height of a single dock slot so that each wheel notch
        // advances approximately one module.
        const float scrollStepPixels = slotHeight;
        const float delta = static_cast<float>(wheelDelta) *
                            scrollStepPixels;

        const float previousOffset = owner_.dockScrollOffset_;
        owner_.dockScrollOffset_ = juce::jlimit(minOffset, 0.0F,
                                               owner_.dockScrollOffset_ + delta);

        // Only repaint when the effective dock offset actually changes;
        // if we are already at a boundary, wheel events should not
        // trigger extra frames.
        if (owner_.dockScrollOffset_ != previousOffset) {
            owner_.repaint();
        }
        return;
    }

    // -----
    // 2) LoopFiles panel: scroll TextScrollList with mouse wheel.
    {
        const auto& modules = owner_.scene_.modules();
        const auto& objects = owner_.scene_.objects();

        for (const auto& [moduleId, panelState] : owner_.modulePanels_) {
            if (!panelState.visible ||
                panelState.activeTab !=
                    MainComponent::ModulePanelState::Tab::kLoopFiles) {
                continue;
            }

            // Locate the object that owns this panel.
            const soundtable::ObjectInstance* objectPtr = nullptr;
            for (const auto& [objId, obj] : objects) {
                juce::ignoreUnused(objId);
                if (obj.logical_id() == moduleId) {
                    objectPtr = &obj;
                    break;
                }
            }

            if (objectPtr == nullptr) {
                continue;
            }

            const auto& object = *objectPtr;
            const auto modIt = modules.find(object.logical_id());
            if (modIt == modules.end() ||
                modIt->second == nullptr) {
                continue;
            }

            const auto* moduleForPanel = modIt->second.get();
            const auto* loopModule = dynamic_cast<const soundtable::LoopModule*>(moduleForPanel);
            if (loopModule != nullptr) {
                const auto centrePos =
                    MainComponent::objectTableToScreen(object, bounds);
                const float cx = centrePos.x;
                const float cy = centrePos.y;

                const float rotationAngle = owner_.moduleControlRotation(object);

                juce::Point<float> localPos = event.position;
                if (rotationAngle != 0.0F) {
                    localPos = localPos.transformedBy(
                        juce::AffineTransform::rotation(-rotationAngle,
                                                        cx, cy));
                }

                auto panelBounds =
                    owner_.getModulePanelBounds(object, bounds);

                juce::Rectangle<float> contentBounds = panelBounds;
                contentBounds.reduce(4.0F, 4.0F);

                if (!contentBounds.contains(localPos)) {
                    continue;
                }

                if (auto* list = owner_.getLoopFileList(panelState.moduleId, *loopModule)) {
                    list->handleWheelDelta(wheelDelta);
                }
                return;
            }
        }
    }

    // -----
    // 3) Tempo settings panel: scroll BPM preset TextScrollList with
    // mouse wheel.
    {
        const auto& modules = owner_.scene_.modules();
        const auto& objects = owner_.scene_.objects();

        for (const auto& [moduleId, panelState] : owner_.modulePanels_) {
            if (!panelState.visible ||
                panelState.activeTab !=
                    MainComponent::ModulePanelState::Tab::kSettings) {
                continue;
            }

            // Locate the object that owns this panel.
            const soundtable::ObjectInstance* objectPtr = nullptr;
            for (const auto& [objId, obj] : objects) {
                juce::ignoreUnused(objId);
                if (obj.logical_id() == moduleId) {
                    objectPtr = &obj;
                    break;
                }
            }

            if (objectPtr == nullptr) {
                continue;
            }

            const auto& object = *objectPtr;
            const auto modIt = modules.find(object.logical_id());
            if (modIt == modules.end() ||
                modIt->second == nullptr) {
                continue;
            }

            const auto* moduleForPanel = modIt->second.get();
            auto* tempoModule =
                dynamic_cast<soundtable::TempoModule*>(
                    const_cast<soundtable::AudioModule*>(
                        moduleForPanel));
            if (tempoModule == nullptr) {
                continue;
            }

            auto* list =
                owner_.getOrCreateTempoPresetList(panelState.moduleId);
            if (list == nullptr) {
                continue;
            }

            const auto centrePos =
                MainComponent::objectTableToScreen(object, bounds);
            const float cx = centrePos.x;
            const float cy = centrePos.y;

            const float rotationAngle = owner_.moduleControlRotation(object);

            juce::Point<float> localPos = event.position;
            if (rotationAngle != 0.0F) {
                localPos = localPos.transformedBy(
                    juce::AffineTransform::rotation(-rotationAngle,
                                                    cx, cy));
            }

            auto panelBounds =
                owner_.getModulePanelBounds(object, bounds);

            juce::Rectangle<float> contentBounds = panelBounds;
            contentBounds.reduce(4.0F, 4.0F);

            if (!contentBounds.contains(localPos)) {
                continue;
            }

            list->handleWheelDelta(wheelDelta);
            return;
        }
    }

    // -----
    // 3) Interaction with Modules on the table surface.

    // When the cursor is over specific modules on the table surface,
    // repurpose the mouse wheel for direct parameter tweaks instead
    // of scrolling the dock: Tempo adjusts BPM, Loop cycles samples.
    {
        const auto& objects = owner_.scene_.objects();
        const auto& modules = owner_.scene_.modules();

        const float interactionRadius = 30.0F;
        bool toRepaint = false;

        for (const auto& [id, object] : objects) {
            juce::ignoreUnused(id);

            const auto modIt = modules.find(object.logical_id());
            if (modIt == modules.end() || modIt->second == nullptr) {
                continue;
            }

            auto* module = modIt->second.get();

            if (object.docked()) {
                // Wheel gestures are only active when the tangible
                // is on the table surface.
                continue;
            }

            const auto centrePos = MainComponent::objectTableToScreen(object, bounds);
            const float cx = centrePos.x;
            const float cy = centrePos.y;

            const float dx = static_cast<float>(event.position.x) - cx;
            const float dy = static_cast<float>(event.position.y) - cy;
            const float distSq = dx * dx + dy * dy;
            if (distSq > interactionRadius * interactionRadius) {
                continue;
            }

            // TempoModule: fine-grained BPM nudging.
            if (auto* tempoModule =
                    dynamic_cast<soundtable::TempoModule*>(module)) {
                const float baseStep =
                    event.isShiftDown ? 5.0F : 1.0F;
                const float step =
                    (wheelDelta > 0.0F) ? baseStep : -baseStep;
                const float newBpm =
                    soundtable::TempoModule::ClampBpm(owner_.bpm_ + step);

                if (newBpm == owner_.bpm_) {
                    return;
                }

                owner_.bpm_ = newBpm;
                owner_.bpmLastChangeSeconds_ =
                    juce::Time::getMillisecondCounterHiRes() / 1000.0;

                // Keep the logical Tempo module parameter in sync
                // with the global BPM so that serialisation and
                // other consumers observe the updated tempo value.
                owner_.scene_.SetModuleParameter(tempoModule->id(), "tempo",
                                                 owner_.bpm_);

                toRepaint = true;
            }

            // LoopModule: cycle through the four discrete sample
            // slots using the normalised "sample" parameter.
            else if (auto* loopModule =
                    dynamic_cast<soundtable::LoopModule*>(module)) {
                float sampleParam = loopModule->GetParameterOrDefault(
                    "sample", 0.0F);
                sampleParam = juce::jlimit(0.0F, 1.0F, sampleParam);

                // Iterate over 4 sample slots, if jumping to last/first
                // then scroll infinite to wrap around.
                int segIndex = static_cast<int>(sampleParam * 4.0F);
                segIndex = std::clamp(segIndex, 0, 3);
                segIndex = (segIndex + (wheelDelta > 0.0F ? 1 : -1) + 4) % 4;

                // Position as decimal to place the Triangle
                // in the middle of the segment.
                const float newSampleValue =
                    (static_cast<float>(segIndex) + 0.5F) / 4.0F;
                owner_.scene_.SetModuleParameter(loopModule->id(), "sample",
                                                 newSampleValue);
                owner_.markLoopSampleLabelActive(loopModule->id());

                toRepaint = true;
            }

            if (toRepaint) {
                owner_.repaint();
            }
            return;
        }
    }
}

}  // namespace soundtable::ui
