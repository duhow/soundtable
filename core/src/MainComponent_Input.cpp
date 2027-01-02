#include "MainComponent.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

#include "AudioEngine.h"
#include "MainComponentHelpers.h"
#include "MainComponent_ModulePanelEnvelope.h"
#include "core/AudioModules.h"

using soundtable::ui::isConnectionGeometricallyActive;
using soundtable::ui::makeConnectionKey;

void MainComponent::mouseMove(const juce::MouseEvent& event)
{
    // Do not trigger repaints on plain hover events. All visual
    // updates are driven by the timer and by explicit drag/click
    // gestures (mouseDown/mouseDrag/mouseUp/mouseWheelMove).
    juce::Component::mouseMove(event);
}

void MainComponent::mouseDoubleClick(const juce::MouseEvent& event)
{
    // Ignore right-button double-clicks so that only left-button
    // double-clicks open the per-module detail panel.
    if (event.mods.isRightButtonDown()) {
        juce::Component::mouseDoubleClick(event);
        return;
    }

    const auto bounds = getLocalBounds().toFloat();
    const auto& objects = scene_.objects();
    const auto& modules = scene_.modules();

    const juce::Point<float> pos = event.position;
    constexpr float kHitRadius = 30.0F;

    for (const auto& [id, object] : objects) {
        juce::ignoreUnused(id);

        if (object.docked() ||
            object.logical_id() == soundtable::MASTER_OUTPUT_ID) {
            continue;
        }

        if (!isInsideMusicArea(object)) {
            continue;
        }

        const auto centrePos = objectTableToScreen(object, bounds);
        const float cx = centrePos.x;
        const float cy = centrePos.y;

        const float dx = pos.x - cx;
        const float dy = pos.y - cy;
        const float distSq = dx * dx + dy * dy;
        if (distSq > kHitRadius * kHitRadius) {
            continue;
        }

        // Open or focus the per-module detail panel for the module
        // under the double-click. The window remains open until the
        // user explicitly clicks the close tab.
        ModulePanelState panel{};
        panel.moduleId = object.logical_id();
        panel.visible = true;

        // Default to the first settings tab declared by the module.
        // This allows each module to decide whether the initial view
        // should be Envelope, Files, Settings, etc.
        panel.activeTab = ModulePanelState::Tab::kSettings;

        const auto modIt = modules.find(panel.moduleId);
        if (modIt != modules.end() && modIt->second != nullptr) {
            auto* modulePtr = modIt->second.get();
            const auto& tabs = modulePtr->supported_settings_tabs();
            if (!tabs.empty()) {
                using Kind = soundtable::AudioModule::SettingsTabKind;
                const Kind kind = tabs.front().kind;
                switch (kind) {
                case Kind::kEnvelope:
                    panel.activeTab = ModulePanelState::Tab::kEnvelope;
                    break;
                case Kind::kLoopFiles:
                    panel.activeTab = ModulePanelState::Tab::kLoopFiles;
                    break;
                case Kind::kXYControl:
                    panel.activeTab = ModulePanelState::Tab::kXYControl;
                    break;
                case Kind::kSuboscillators:
                    panel.activeTab =
                        ModulePanelState::Tab::kSuboscillators;
                    break;
                case Kind::kPianoRoll:
                    panel.activeTab = ModulePanelState::Tab::kPianoRoll;
                    break;
                case Kind::kSequencerPitch:
                    panel.activeTab = ModulePanelState::Tab::kSeqPitch;
                    break;
                case Kind::kSequencerVolume:
                    panel.activeTab = ModulePanelState::Tab::kSeqVolume;
                    break;
                case Kind::kSettings:
                default:
                    panel.activeTab = ModulePanelState::Tab::kSettings;
                    break;
                }
            }
        }

        modulePanels_[panel.moduleId] = panel;
        requestSceneRepaint();
        return;
    }

    // Fallback to default behaviour when double-clicking outside
    // any module.
    juce::Component::mouseDoubleClick(event);
}

void MainComponent::mouseWheelMove(const juce::MouseEvent& event,
                                   const juce::MouseWheelDetails& wheel)
{
    // Allow the JUCE base class to handle any default behaviour
    // (scrolling in parent components, etc.) before applying our own
    // interaction mapping.
    juce::Component::mouseWheelMove(event, wheel);

    soundtable::ui::InteractionSystem::WheelEvent normalised{};
    normalised.position = event.position;
    normalised.deltaY = static_cast<float>(wheel.deltaY);
    normalised.isCtrlDown = event.mods.isCtrlDown();
    normalised.isShiftDown = event.mods.isShiftDown();
    normalised.source = soundtable::ui::InteractionSystem::WheelEvent::Source::kMouse;

    interactionSystem_.handleWheel(normalised);
}

void MainComponent::mouseDown(const juce::MouseEvent& event)
{
    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = event.position;
    normalised.isPrimary = true;
    normalised.isRightButton = event.mods.isRightButtonDown();
    normalised.isCtrlDown = event.mods.isCtrlDown();
    normalised.isShiftDown = event.mods.isShiftDown();
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerDown(normalised);
}

void MainComponent::handlePointerDown(juce::Point<float> position,
                                      const juce::ModifierKeys& mods)
{
    soundtable::ui::InteractionSystem::PointerEvent event{};
    event.position = position;
    event.isPrimary = true;
    event.isRightButton = mods.isRightButtonDown();
    event.isCtrlDown = mods.isCtrlDown();
    event.isShiftDown = mods.isShiftDown();
    event.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerDown(event);
}

void MainComponent::mouseDrag(const juce::MouseEvent& event)
{
    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = event.position;
    normalised.isPrimary = true;
    normalised.isRightButton = event.mods.isRightButtonDown();
    normalised.isCtrlDown = event.mods.isCtrlDown();
    normalised.isShiftDown = event.mods.isShiftDown();
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerDrag(normalised);
}

void MainComponent::handlePointerDrag(juce::Point<float> position,
                                      const juce::ModifierKeys& mods)
{
    soundtable::ui::InteractionSystem::PointerEvent event{};
    event.position = position;
    event.isPrimary = true;
    event.isRightButton = mods.isRightButtonDown();
    event.isCtrlDown = mods.isCtrlDown();
    event.isShiftDown = mods.isShiftDown();
    event.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerDrag(event);
}

void MainComponent::maybeRetriggerOscillatorOnFreqChange(
    const std::string& moduleId, soundtable::AudioModule* module)
{
    // Only Oscillator modules expose a per-voice amplitude envelope
    // that we can explicitly retrigger on pitch/frequency changes.
    if (module == nullptr ||
        !module->is<soundtable::OscillatorModule>()) {
        return;
    }

    const auto it = moduleVoiceIndex_.find(moduleId);
    if (it == moduleVoiceIndex_.end()) {
        return;
    }

    const int voiceIndex = it->second;
    if (voiceIndex < 0 || voiceIndex >= AudioEngine::kMaxVoices) {
        return;
    }

    // Treat any effective pitch/frequency change as a new MIDI-style
    // note event for this Oscillator voice so that the envelope
    // restarts from its attack phase and the updated ADSR settings
    // are always applied, regardless of whether the visual envelope
    // has a sustain plateau or behaves like a one-shot shape.
    audioEngine_.triggerVoiceEnvelope(voiceIndex);
}

// ------------------------------------------------------------------
// Piano-roll performance state
// ------------------------------------------------------------------

void MainComponent::pianoRollNoteOn(const std::string& moduleId,
                                    const int midi)
{
    // Capture the lower-block octave only when a performance starts
    // (no active note yet). During a performance the roll keeps its
    // octave and default note fixed, so dragging across notes never
    // shifts the instrument.
    const bool startingPerformance =
        !pianoRollActiveMidi_.contains(moduleId);

    pianoRollHeldMidi_[moduleId] = midi;
    pianoRollActiveMidi_[moduleId] = midi;
    if (startingPerformance) {
        pianoRollBaseMidi_[moduleId] = 12 * (midi / 12);
    }

    const auto it = moduleVoiceIndex_.find(moduleId);
    if (it != moduleVoiceIndex_.end() && it->second >= 0 &&
        it->second < AudioEngine::kMaxVoices) {
        audioEngine_.triggerVoiceEnvelope(it->second);
    }
    requestSceneRepaint();
}

void MainComponent::pianoRollNoteOff(const std::string& moduleId)
{
    pianoRollHeldMidi_.erase(moduleId);
    // Drop the captured octave so the next performance re-anchors
    // the roll to the octave of its first note.
    pianoRollBaseMidi_.erase(moduleId);
    requestSceneRepaint();
}

int MainComponent::pianoRollHeldNote(const std::string& moduleId) const
{
    const auto it = pianoRollHeldMidi_.find(moduleId);
    return it != pianoRollHeldMidi_.end() ? it->second : -1;
}

int MainComponent::pianoRollBaseMidi(const std::string& moduleId) const
{
    const auto it = pianoRollBaseMidi_.find(moduleId);
    if (it != pianoRollBaseMidi_.end()) {
        return it->second;
    }
    // No performance yet: fall back to a fixed middle octave so the
    // roll always renders somewhere sensible.
    return 60;
}



void MainComponent::updateOscillatorSustainFromEnvelope(
    const std::string& moduleId)
{
    const auto& modules = scene_.modules();
    const auto modIt = modules.find(moduleId);
    if (modIt == modules.end() || modIt->second == nullptr) {
        return;
    }

    auto* module = modIt->second.get();
    auto* oscModule = dynamic_cast<soundtable::OscillatorModule*>(module);
    if (oscModule == nullptr) {
        return;
    }

    const auto& env = oscModule->envelope();

    // The shared analysis is also used by the per-tick audio routing,
    // so the UI sync and the routing can never disagree about the
    // sustain level (e.g. a Sustain bar dragged down to 0).
    const soundtable::EnvelopeSustainAnalysis analysis =
        soundtable::analyseEnvelopeSustain(env);
    const float sustainLevel = analysis.sustainLevel;
    const bool hasSustainPlateau = analysis.hasSustainPlateau;

    const float effectiveReleaseMs =
        (env.release > 0.0F) ? env.release : env.decay;
    const float durationMsToUse =
        hasSustainPlateau ? 0.0F : env.duration;

    const auto voiceIt = moduleVoiceIndex_.find(moduleId);
    if (voiceIt == moduleVoiceIndex_.end()) {
        return;
    }

    const int voiceIndex = voiceIt->second;
    if (voiceIndex < 0 || voiceIndex >= AudioEngine::kMaxVoices) {
        return;
    }

    audioEngine_.setVoiceEnvelope(voiceIndex, env.attack, env.decay,
                                  durationMsToUse, effectiveReleaseMs,
                                  sustainLevel);
}

void MainComponent::mouseUp(const juce::MouseEvent& event)
{
    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = lastPointerPosition_;
    normalised.isPrimary = true;
    normalised.isRightButton = event.mods.isRightButtonDown();
    normalised.isCtrlDown = event.mods.isCtrlDown();
    normalised.isShiftDown = event.mods.isShiftDown();
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerUp(normalised);
}

void MainComponent::handlePointerUp(const juce::ModifierKeys& mods)
{
    juce::ignoreUnused(mods);

    soundtable::ui::InteractionSystem::PointerEvent event{};
    event.position = lastPointerPosition_;
    event.isPrimary = true;
    event.isRightButton = false;
    event.isCtrlDown = false;
    event.isShiftDown = false;
    event.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kMouse;

    interactionSystem_.handlePointerUp(event);
}

void MainComponent::handleTuioCursorDown(const float normX,
                                         const float normY)
{
    const auto bounds = getLocalBounds().toFloat();
    juce::Point<float> position{bounds.getX() + normX * bounds.getWidth(),
                                bounds.getY() + normY * bounds.getHeight()};
    tuioMenuPosition_ = position.roundToInt();
    tuioMenuGesture_ = tableMenu_.isVisible() ||
                       tableMenuButton_.getBounds().contains(tuioMenuPosition_);
    if (tuioMenuGesture_) {
        tuioMenuButton_ = dynamic_cast<juce::Button*>(getComponentAt(tuioMenuPosition_));
        return;
    }

    juce::Logger::writeToLog(
        "[soundtable-core] TUIO cursor DOWN at px=" +
        juce::String(position.x, 1) + "," +
        juce::String(position.y, 1));

    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = position;
    normalised.isPrimary = true;
    normalised.isRightButton = false;
    normalised.isCtrlDown = false;
    normalised.isShiftDown = false;
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kTuio;

    interactionSystem_.handlePointerDown(normalised);
}

void MainComponent::handleTuioCursorMove(const float normX,
                                         const float normY)
{
    const auto bounds = getLocalBounds().toFloat();
    juce::Point<float> position{bounds.getX() + normX * bounds.getWidth(),
                                bounds.getY() + normY * bounds.getHeight()};
    if (tuioMenuGesture_) {
        tuioMenuPosition_ = position.roundToInt();
        return;
    }
    if (tableMenu_.isVisible()) {
        return;
    }

    juce::Logger::writeToLog(
        "[soundtable-core] TUIO cursor MOVE at px=" +
        juce::String(position.x, 1) + "," +
        juce::String(position.y, 1));

    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = position;
    normalised.isPrimary = true;
    normalised.isRightButton = false;
    normalised.isCtrlDown = false;
    normalised.isShiftDown = false;
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kTuio;

    interactionSystem_.handlePointerDrag(normalised);
}

void MainComponent::handleTuioCursorUp()
{
    if (tuioMenuGesture_) {
        tuioMenuGesture_ = false;
        if (auto* button = tuioMenuButton_.getComponent();
            button != nullptr && button->isEnabled() &&
            getComponentAt(tuioMenuPosition_) == button) {
            button->triggerClick();
        } else if (tuioMenuButton_ == nullptr && tableMenu_.isVisible()) {
            tableMenu_.dismissIfOutside(tableMenu_.getLocalPoint(this, tuioMenuPosition_));
        }
        tuioMenuButton_ = nullptr;
        return;
    }
    soundtable::ui::InteractionSystem::PointerEvent normalised{};
    normalised.position = lastPointerPosition_;
    normalised.isPrimary = true;
    normalised.isRightButton = false;
    normalised.isCtrlDown = false;
    normalised.isShiftDown = false;
    normalised.source = soundtable::ui::InteractionSystem::PointerEvent::Source::kTuio;

    interactionSystem_.handlePointerUp(normalised);
}

void MainComponent::applyControlDropMuteIfNeeded(
    const juce::ModifierKeys& mods)
{
    if (!mods.isCtrlDown()) {
        return;
    }

    if (!draggedObjectId_) {
        return;
    }

    const auto& objects = scene_.objects();
    const auto it = objects.find(*draggedObjectId_);
    if (it == objects.end()) {
        return;
    }

    const auto& obj = it->second;
    if (!isInsideMusicArea(obj)) {
        return;
    }

    const auto& modules = scene_.modules();
    const auto modIt = modules.find(obj.logical_id());
    if (modIt == modules.end() || modIt->second == nullptr) {
        return;
    }

    auto* module = modIt->second.get();

    // Only apply this behaviour to Loop, Oscillator and Sampleplay
    // modules, mapping to their respective gain/amp parameters.
    if (module->is<soundtable::OscillatorModule>()) {
        scene_.SetModuleParameter(obj.logical_id(), "gain", 0.0F);
    } else if (module->is<soundtable::LoopModule>() ||
               module->is<soundtable::SampleplayModule>()) {
        scene_.SetModuleParameter(obj.logical_id(), "amp", 0.0F);
    }
}
