// MainComponent core construction; rendering, input and audio logic live in
// the split translation units:
//  - MainComponent_Paint.cpp
//  - MainComponent_Input.cpp
//  - MainComponent_Audio.cpp
//  - MainComponent_Atlas.cpp

#include "MainComponent.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include "AudioEngine.h"
#include "core/AudioModules.h"
#include "core/ReactableRtpLoader.h"
#include "core/ReactableRtzLoader.h"
#include "core/SoundfontUtils.h"
#include "MainComponentHelpers.h"
#include "MainComponent_TextScroll.h"
#include "MainComponent_LoopFileBrowser.h"
#include "MainComponent_PanelWidgets.h"

void MainComponent::invalidateTableBackground()
{
    tableBackgroundDirty_ = true;
}

void MainComponent::renderTableBackgroundIfNeeded(
    const juce::Rectangle<int>& bounds)
{
    const int width = bounds.getWidth();
    const int height = bounds.getHeight();

    if (width <= 0 || height <= 0) {
        return;
    }

    const bool sizeChanged = tableBackgroundCache_.isNull() ||
                             tableBackgroundCache_.getWidth() != width ||
                             tableBackgroundCache_.getHeight() != height;

    if (!sizeChanged && !tableBackgroundDirty_) {
        return;
    }

    // The table background is fully opaque (solid black + coloured
    // disc and gradient ring), so we can use an RGB image without
    // alpha to reduce per-pixel blending work when blitting.
    tableBackgroundCache_ = juce::Image(juce::Image::RGB, width, height,
                                        false);
    juce::Graphics g(tableBackgroundCache_);

    // Match the previous behaviour: solid black background behind
    // the coloured table disc and its soft outer ring.
    g.fillAll(juce::Colours::black);

    const auto floatBounds = bounds.toFloat();
    const auto centre = floatBounds.getCentre();
    const float tableRadius =
        0.45F * std::min(floatBounds.getWidth(), floatBounds.getHeight());

    const bool hasAudioInitError = audioEngine_.hasInitialisationError();

    const juce::Colour tableColour = hasAudioInitError
                                         ? juce::Colour::fromRGB(
                                               0x80, 0x1a, 0x1a)
                                         : juce::Colour::fromRGB(
                                               0x00, 0x1a, 0x80);

    const float borderThickness = 40.0F;
    const float outerRadius = tableRadius + borderThickness;

    {
        juce::Graphics::ScopedSaveState borderState(g);

        juce::Path borderRing;
        borderRing.addEllipse(centre.x - outerRadius,
                              centre.y - outerRadius,
                              outerRadius * 2.0F,
                              outerRadius * 2.0F);
        borderRing.addEllipse(centre.x - tableRadius,
                              centre.y - tableRadius,
                              tableRadius * 2.0F,
                              tableRadius * 2.0F);
        borderRing.setUsingNonZeroWinding(false);

        juce::ColourGradient borderGradient(tableColour, centre.x, centre.y,
                                            juce::Colours::black, centre.x,
                                            centre.y + outerRadius, true);

        const double innerStop =
            static_cast<double>(tableRadius / outerRadius);
        borderGradient.addColour(innerStop, tableColour);
        borderGradient.addColour(1.0, juce::Colours::black);

        g.setGradientFill(borderGradient);
        g.fillPath(borderRing);
    }

    g.setColour(tableColour);
    g.fillEllipse(centre.x - tableRadius, centre.y - tableRadius,
                  tableRadius * 2.0F, tableRadius * 2.0F);

    tableBackgroundDirty_ = false;
}

MainComponent::InputActivityDisplay MainComponent::inputActivityDisplay(
    const double nowSeconds) const
{
    const double idle = nowSeconds - lastInputActivitySeconds_;
    if (lastInputActivitySeconds_ <= 0.0 || idle < 0.0 || idle > 60.0) {
        return {};
    }
    return {lastInputActivityKind_, idle <= 0.25};
}

double MainComponent::getBpmLabelAlpha(const double nowSeconds) const
{
    const double elapsed = nowSeconds - bpmLastChangeSeconds_;
    if (bpmLastChangeSeconds_ <= 0.0 || elapsed < 0.0) {
        return 0.0;
    }
    return juce::jlimit(0.0, 1.0, 6.0 - elapsed);
}

void MainComponent::updateSceneRepaint(const double nowSeconds)
{
    constexpr double kMaxRepaintsPerSecond = 60.0;
    const double minRepaintInterval = 1.0 / kMaxRepaintsPerSecond;

    // Allow timer jitter: JUCE rounds the 60 Hz period down to 16 ms,
    // so a strict comparison would skip some frames.
    constexpr double kTimerJitterSeconds = 0.002;
    if (nowSeconds - lastRepaintSeconds_ <
        minRepaintInterval - kTimerJitterSeconds) {
        return;
    }

    const auto activity = inputActivityDisplay(nowSeconds);
    const double bpmAlpha = getBpmLabelAlpha(nowSeconds);
    const bool hasPulses = !pulses_.empty();
    const auto& objects = scene_.objects();
    // On-table nodes can have live waveforms, playheads or sequencer
    // highlights even when no object has moved.
    const bool hasLiveNodes = std::any_of(objects.begin(), objects.end(), [](const auto& entry) {
        const auto& object = entry.second;
        return !object.docked() && object.logical_id() != soundtable::MASTER_OUTPUT_ID;
    });

    if (fullRepaintPending_ || hasLiveNodes || isTouchActive_ ||
        activity != paintedInputActivity_ ||
        std::abs(bpmAlpha - paintedBpmLabelAlpha_) > 0.0) {
        repaint();
        fullRepaintPending_ = false;
        paintedInputActivity_ = activity;
        paintedBpmLabelAlpha_ = bpmAlpha;
    } else if (hasPulses || paintedCentralPulses_) {
        // Include stroke and antialiasing, and clear the final ring
        // once the pulse list becomes empty.
        constexpr float diameter = 2.0F * (kCentralDotRadius + kCentralRippleReach + 5.0F);
        repaint(getLocalBounds().toFloat().withSizeKeepingCentre(diameter, diameter)
                    .getSmallestIntegerContainer());
    } else {
        return;
    }
    paintedCentralPulses_ = hasPulses;
    lastRepaintSeconds_ = nowSeconds;
}

void MainComponent::invalidateDockBackground()
{
    dockBackgroundDirty_ = true;
}

void MainComponent::renderDockBackgroundIfNeeded(
    const juce::Rectangle<int>& dockBounds)
{
    const int width = dockBounds.getWidth();
    const int height = dockBounds.getHeight();

    if (width <= 0 || height <= 0) {
        return;
    }

    const bool sizeChanged = dockBackgroundCache_.isNull() ||
                             dockBackgroundCache_.getWidth() != width ||
                             dockBackgroundCache_.getHeight() != height;

    if (!sizeChanged && !dockBackgroundDirty_) {
        return;
    }

    dockBackgroundCache_ =
        juce::Image(juce::Image::RGB, width, height, false);
    juce::Graphics g(dockBackgroundCache_);

    g.fillAll(juce::Colours::transparentBlack);

    juce::Rectangle<float> area(0.0F, 0.0F,
                                static_cast<float>(width),
                                static_cast<float>(height));

    g.setColour(juce::Colour::fromRGB(0x40, 0x40, 0x40));
    g.fillRoundedRectangle(area, 10.0F);
    g.setColour(juce::Colours::white.withAlpha(0.25F));
    g.drawRoundedRectangle(area, 10.0F, 1.5F);

    g.setColour(juce::Colours::white.withAlpha(0.7F));
    g.setFont(15.0F);
    const float titleHeight = 24.0F;
    juce::Rectangle<float> titleArea =
        area.removeFromTop(titleHeight);
    g.drawText("Dock", titleArea.reduced(6.0F, 0.0F),
               juce::Justification::centredLeft, false);

    dockBackgroundDirty_ = false;
}

juce::Rectangle<float> MainComponent::getModulePanelBounds(
    const soundtable::ObjectInstance& object,
    const juce::Rectangle<float>& bounds) const
{
    const auto centrePos = objectTableToScreen(object, bounds);
    const float cx = centrePos.x;
    const float cy = centrePos.y;

    // Base geometry for the panel in the same (pre-rotated)
    // coordinate system que el cuerpo del módulo y sus barras
    // laterales. El pintado del nodo aplica después una
    // AffineTransform de rotación alrededor de (cx, cy), de modo que
    // este rectángulo también rota y se mantiene siempre en el lado
    // "derecho" local del módulo.
    constexpr float kNodeRadius = 26.0F;
    const float ringRadius = kNodeRadius + 10.0F;

    // Coloca el panel muy cerca de la barra de volumen (Gain),
    // apenas separado del anillo de controles laterales para que se
    // perciba visualmente unido al módulo.
    const float horizontalOffset = ringRadius + 10.0F;
    const float verticalLift = 10.0F;

    const float px = cx + horizontalOffset;
    const float py = cy - (kModulePanelHeight * 0.5F) - verticalLift;

    return {px, py, kModulePanelWidth, kModulePanelHeight};
}

MainComponent::MainComponent(AudioEngine& audioEngine,
                             const juce::String& initialSessionPath,
                             bool startNewSession)
    : audioEngine_(audioEngine)
{
    setSize(1280, 720);
    // MainComponent fully covers its bounds with an opaque background
    // (black backdrop + coloured table image), so hint JUCE that it
    // does not require clearing or blending with underlying content.
    setOpaque(true);
    invalidateTableBackground();

    // Resolve the root of the com.reactable content tree so that we
    // have a stable base directory for Sessions/ and Samples/ when
    // importing .rtz archives.
    juce::File comReactableRoot;
    {
        const juce::File defaultRtp =
            soundtable::ui::loadFile("Resources/default.rtp");
        if (defaultRtp.existsAsFile()) {
            comReactableRoot = defaultRtp.getParentDirectory()
                                      .getParentDirectory();
        } else {
            const juce::File cwd =
                juce::File::getCurrentWorkingDirectory();
            comReactableRoot = cwd.getChildFile("com.reactable");
        }
    }

    // Base directory for Samples/ content used by the Loop file
    // browser. It is resolved even if assets are missing so that the
    // browser can still operate against an empty directory.
    samplesRootDir_ = comReactableRoot.getChildFile("Samples");

    // Load a Reactable patch when starting from a session file rather
    // than from a new table.
    const auto loadPatchFromFile =
        [this, comReactableRoot](const juce::File& patchFile) {
        using soundtable::LoadReactablePatchFromFile;
        using soundtable::LoadReactableSessionFromRtz;
        using soundtable::ReactablePatchMetadata;

        if (!patchFile.existsAsFile()) {
            return false;
        }

        soundtable::ReactablePatchMetadata metadata;
        std::string error;
        std::string rtpEntry;

        scene_ = soundtable::Scene{};
        audioGraphRevision_.reset();
        spatialRoutingInputs_.reset();
        activeHardlinkCollisions_.clear();

        const juce::String extension =
            patchFile.getFileExtension().toLowerCase();

        bool ok = false;
        if (extension == ".rtz") {
            ok = LoadReactableSessionFromRtz(
                patchFile.getFullPathName().toStdString(),
                comReactableRoot.getFullPathName().toStdString(),
                scene_, &metadata, &error, &rtpEntry);
        } else {
            ok = LoadReactablePatchFromFile(
                patchFile.getFullPathName().toStdString(), scene_,
                &metadata, &error);
        }
        if (ok) {
            const auto rtpFile = rtpEntry.empty() ? patchFile
                : comReactableRoot.getChildFile("Sessions").getChildFile(juce::String(rtpEntry));
            tableProject_.load(patchFile, rtpFile, rtpEntry, metadata);
            masterColour_ =
                soundtable::ui::colourFromArgb(metadata.master_colour_argb);
            masterMuted_ = metadata.master_muted;

            // Log basic project metadata (authors and title) when a
            // session is successfully loaded.
            juce::String author =
                juce::String(metadata.author_name).trim();
            juce::String title =
                juce::String(metadata.patch_name).trim();

            juce::String info;
            if (author.isNotEmpty() && title.isNotEmpty()) {
                info = author + " - " + title;
            } else if (author.isNotEmpty()) {
                info = author;
            } else if (title.isNotEmpty()) {
                info = title;
            }

            juce::String logMessage("Loaded project: ");
            if (info.isNotEmpty()) {
                logMessage += info;
            }
            juce::Logger::writeToLog(logMessage);

            // Seed per-connection mute state from the Scene model.
            // Reactable hardlinks can declare muted="1" and the
            // loader maps that into Connection::muted. Mirror that
            // into mutedConnections_ so that the visual and audio
            // mute state matches the session on load.
            mutedConnections_.clear();
            for (const auto& conn : scene_.connections()) {
                if (!conn.muted) {
                    continue;
                }
                mutedConnections_.insert(connectionMuteKey(conn));
            }

            // If the loaded scene contains a Tempo module, initialise
            // the global BPM from its `tempo` parameter so that visual
            // pulses and transport widgets match the patch settings.
            const auto& modules = scene_.modules();
            for (const auto& [id, modulePtr] : modules) {
                if (modulePtr == nullptr) {
                    continue;
                }

                const auto* tempoModule =
                    dynamic_cast<const soundtable::TempoModule*>(
                        modulePtr.get());
                if (tempoModule == nullptr) {
                    continue;
                }

                const float tempoValue = tempoModule->GetParameterOrDefault(
                    "tempo", 120.0F);
                bpm_ = soundtable::TempoModule::ClampBpm(tempoValue);
                break;
            }
            return true;
        }

        juce::Logger::writeToLog(
            juce::String("[soundtable-core] Failed to load session: ") +
            patchFile.getFullPathName() + " (" + juce::String(error) +
            ")");
        return false;
    };

    const auto loadSampleplaySoundfonts = [this]() {
        const auto& modules = scene_.modules();

        // Track whether we have already configured a SoundFont path
        // in the audio engine so that multiple Sampleplay modules
        // sharing el mismo archivo no causen recargas redundantes.
        bool audioEngineSoundfontSet = false;

        for (const auto& [id, modulePtr] : modules) {
            juce::ignoreUnused(id);
            if (modulePtr == nullptr) {
                continue;
            }

            auto* sampleModule =
                dynamic_cast<soundtable::SampleplayModule*>(
                    modulePtr.get());
            if (sampleModule == nullptr) {
                continue;
            }

            // Remember the instrument names declared in the .rtp
            // (index 0 → drums, index 1 → synths, etc.) that we will
            // later map to actual SoundFont presets by name.
            std::vector<std::string> preferredInstrumentNames;
            const auto& rtpInstruments = sampleModule->instruments();
            preferredInstrumentNames.reserve(rtpInstruments.size());
            for (const auto& inst : rtpInstruments) {
                preferredInstrumentNames.push_back(inst.name);
            }

            std::string rawName = sampleModule->raw_soundfont_name();
            if (rawName.empty()) {
                // Fallback to the default Reactable soundfont name
                // used by the bundled patches.
                rawName = "default.sf2";
            }

            const juce::String relativePath =
                juce::String("Soundfonts/") + rawName;
            const juce::File sf2File =
                soundtable::ui::loadFile(relativePath);
            if (!sf2File.existsAsFile()) {
                juce::Logger::writeToLog(
                    juce::String("[soundtable-core] Sampleplay: soundfont not "
                                 "found: ") +
                    sf2File.getFullPathName());
                continue;
            }

            std::string error;
            const bool ok = sampleModule->LoadSoundfont(
                sf2File.getFullPathName().toStdString(), &error);
            if (!ok) {
                juce::Logger::writeToLog(
                    juce::String("[soundtable-core] Sampleplay: failed to load "
                                 "soundfont: ") +
                    sf2File.getFullPathName() + " (" + error + ")");
                continue;
            }

            // Inform the AudioEngine about the SoundFont path so it
            // can initialise its internal FluidSynth-backed synth.
            if (!audioEngineSoundfontSet) {
                audioEngine_.setSampleplaySoundfont(
                    sampleModule->soundfont_path());
                audioEngineSoundfontSet = true;
            }

            // Once the SoundFont is loaded and validated, enumerate
            // all presets using FluidSynth and rebuild the
            // SampleplayModule instrument list from the actual
            // contents of the .sf2 file, ignoring the list in the
            // .rtp (except for the preferred default name).
            std::vector<soundtable::SoundfontPreset> presets;
            std::string enumError;
            if (!soundtable::EnumerateSoundfontPresets(
                    sampleModule->soundfont_path(), presets,
                    &enumError)) {
                juce::Logger::writeToLog(
                    juce::String("[soundtable-core] Sampleplay: failed to "
                                 "enumerate presets: ") +
                    sf2File.getFullPathName() + " (" + enumError + ")");
                continue;
            }

            auto& instruments = sampleModule->mutable_instruments();
            instruments.clear();
            instruments.reserve(presets.size());

            for (const auto& p : presets) {
                soundtable::SampleInstrument inst;
                inst.name = p.name;
                inst.bank = p.bank;
                inst.program = p.program;
                instruments.push_back(std::move(inst));
            }

            // Build default preset indices per logical bank: for each
            // <instrument> declared in the .rtp, try to find a matching
            // preset name in the SoundFont and remember its index.
            std::vector<int> defaultPresetIndices(
                preferredInstrumentNames.size(), -1);

            auto containsIgnoreCase =
                [](const std::string& haystack,
                   const std::string& needle) noexcept {
                    if (needle.empty()) {
                        return true;
                    }
                    auto it = std::search(
                        haystack.begin(), haystack.end(),
                        needle.begin(), needle.end(),
                        [](unsigned char ch1, unsigned char ch2) {
                            return static_cast<int>(
                                       std::tolower(ch1)) ==
                                   static_cast<int>(
                                       std::tolower(ch2));
                        });
                    return it != haystack.end();
                };

            // Pre-compute indices of presets that live on banks other
            // than 0. In many GM/GS SoundFonts, drum kits are located
            // on banks >= 128.
            std::vector<int> nonZeroBankPresetIndices;
            std::vector<int> highBankPresetIndices;
            nonZeroBankPresetIndices.reserve(instruments.size());
            highBankPresetIndices.reserve(instruments.size());
            for (std::size_t i = 0; i < instruments.size(); ++i) {
                const int bank = instruments[i].bank;
                if (bank != 0) {
                    nonZeroBankPresetIndices.push_back(
                        static_cast<int>(i));
                    if (bank >= 128) {
                        highBankPresetIndices.push_back(
                            static_cast<int>(i));
                    }
                }
            }

            for (std::size_t bankIdx = 0;
                 bankIdx < preferredInstrumentNames.size(); ++bankIdx) {
                const auto& name = preferredInstrumentNames[bankIdx];
                if (name.empty()) {
                    continue;
                }

                const bool isDrumLogicalBank =
                    containsIgnoreCase(name, "drumset") ||
                    containsIgnoreCase(name, "drum");

                int matchedIndex = -1;

                // 1) Exact match against preset name.
                for (std::size_t i = 0; i < instruments.size(); ++i) {
                    if (instruments[i].name == name) {
                        matchedIndex = static_cast<int>(i);
                        break;
                    }
                }

                // 2) For drum banks without an exact match, first try to
                //    assign a preset from a physical bank different from 0,
                //    prioritising higher banks (>= 128) typically used for
                //    percussion in GM/GS SoundFonts.
                if (matchedIndex < 0 && isDrumLogicalBank) {
                    if (!highBankPresetIndices.empty()) {
                        matchedIndex = highBankPresetIndices.front();
                    } else if (!nonZeroBankPresetIndices.empty()) {
                        matchedIndex =
                            nonZeroBankPresetIndices.front();
                    }
                }

                // 3) If we still have no mapping for a drum bank and there
                //    are no alternative physical banks, make a final generic
                //    attempt by searching for presets whose name suggests
                //    percussion. This keeps compatibility with SF2 files
                //    that only use bank 0 but include kits such as
                //    "Warehouse Percussion", without depending on specific
                //    names.
                if (matchedIndex < 0 && isDrumLogicalBank) {
                    for (std::size_t i = 0; i < instruments.size(); ++i) {
                        const auto& presetName = instruments[i].name;
                        if (containsIgnoreCase(presetName,
                                               "percussion") ||
                            containsIgnoreCase(presetName,
                                               "kit") ||
                            containsIgnoreCase(presetName,
                                               "drum")) {
                            matchedIndex = static_cast<int>(i);
                            break;
                        }
                    }
                }

                // 4) If we still do not have a mapping, leave the index at
                //    -1. Later logic will pick the first known valid preset
                //    or, ultimately, index 0.
                defaultPresetIndices[bankIdx] = matchedIndex;
            }

            sampleModule->set_default_preset_indices(
                std::move(defaultPresetIndices));

            // Choose the active instrument according to the logical
            // channel declared in the .rtp (attribute "channel"). If
            // there is no valid preset for that channel, fall back to
            // the first valid preset we know about, or index 0.
            const auto& defaults =
                sampleModule->default_preset_indices();
            int chosenIndex = -1;
            const int channel = sampleModule->channel();
            if (channel >= 0 &&
                channel < static_cast<int>(defaults.size())) {
                const int idx =
                    defaults[static_cast<std::size_t>(channel)];
                if (idx >= 0 &&
                    idx < static_cast<int>(instruments.size())) {
                    chosenIndex = idx;
                }
            }

            if (chosenIndex < 0) {
                for (const int idx : defaults) {
                    if (idx >= 0 &&
                        idx < static_cast<int>(instruments.size())) {
                        chosenIndex = idx;
                        break;
                    }
                }
            }

            if (chosenIndex < 0 && !instruments.empty()) {
                chosenIndex = 0;
            }

            if (chosenIndex >= 0) {
                sampleModule->set_active_instrument_index(chosenIndex);
            }
        }
    };

    // Bridge TUIO cursor events from the OSC receiver into the same
    // interaction model used by regular mouse input. Las coordenadas
    // llegan normalizadas en [0,1] sobre todo el componente.
    trackingOscReceiver_.setTuioCursorCallbacks(
        [this](float normX, float normY, std::int32_t /*sessionId*/) {
            handleTuioCursorDown(normX, normY);
        },
        [this](float normX, float normY, std::int32_t /*sessionId*/) {
            handleTuioCursorMove(normX, normY);
        },
        [this](std::int32_t /*sessionId*/) {
            handleTuioCursorUp();
        });

    trackingOscReceiver_.setObjectRemovedCallback([this](const std::string& id) {
        soundtable::resetAutomaticConnectionMute(id, mutedConnections_);
        removedSpatialModules_.insert(id);
    });

    // Track high-level input activity (OSC vs TUIO) so that the UI
    // can expose a small traffic indicator near the dock. The
    // callback runs on the JUCE message thread, so it can safely
    // touch UI state. The timer invalidates the indicator only when it changes.
    trackingOscReceiver_.setActivityCallback(
        [this](TrackingOscReceiver::ActivityKind kind) {
            const double nowSeconds =
                juce::Time::getMillisecondCounterHiRes() / 1000.0;
            const auto previous = inputActivityDisplay(nowSeconds);

            if (kind == TrackingOscReceiver::ActivityKind::kTuio) {
                lastInputActivityKind_ = InputActivityKind::kTuio;
            } else {
                lastInputActivityKind_ = InputActivityKind::kOsc;
            }

            lastInputActivitySeconds_ = nowSeconds;
            if (inputActivityDisplay(nowSeconds) != previous) {
                requestSceneRepaint();
            }
        });

    // Lazy-initialised helper for the Loop file browser. It is
    // constructed once we know the Samples/ root directory.
    loopFileBrowser_ = std::make_unique<LoopFileBrowser>(
        loopFileBrowsers_, loopFileLists_, samplesRootDir_,
        [this]() { requestSceneRepaint(); },
        [this](const std::string& moduleId) {
            markLoopSampleLabelActive(moduleId);
        },
        [this](const std::string& moduleId) -> soundtable::LoopModule* {
            auto* base = scene_.FindModule(moduleId);
            return dynamic_cast<soundtable::LoopModule*>(base);
        },
        [this](const std::string& moduleId,
               int slotIndex,
               const std::string& fullPath,
               float beats,
               std::string* error) {
            return audioEngine_.loadLoopSampleFromFile(
                moduleId, slotIndex, fullPath, beats, error);
        },
        [this](const std::string& moduleId, int slotIndex) {
            audioEngine_.clearLoopSample(moduleId, slotIndex);
        },
        [this](const std::string& moduleId, int slotIndex) {
            return audioEngine_.getLoopSampleBeats(moduleId,
                                                   slotIndex);
        });

    const auto loadLoopSamples = [this]() {
        const auto& modules = scene_.modules();

        for (const auto& [id, modulePtr] : modules) {
            juce::ignoreUnused(id);
            if (modulePtr == nullptr) {
                continue;
            }

            auto* loopModule =
                dynamic_cast<soundtable::LoopModule*>(modulePtr.get());
            if (loopModule == nullptr) {
                continue;
            }

            // Order loops by the `order` field and load up to the
            // first four entries. Filenames are resolved relative to
            // com.reactable/Samples/.
            std::vector<soundtable::LoopDefinition> loops =
                loopModule->loops();
            std::sort(loops.begin(), loops.end(),
                      [](const soundtable::LoopDefinition& a,
                         const soundtable::LoopDefinition& b) {
                          return a.order < b.order;
                      });

            int slotIndex = 0;
            for (const auto& loopDef : loops) {
                if (slotIndex >= 4) {
                    break;
                }
                // Empty saved slots still occupy a position in the player.
                const int targetSlot = slotIndex++;
                if (loopDef.filename.empty()) {
                    continue;
                }

                const juce::String relativePath =
                    juce::String("Samples/") +
                    juce::String(loopDef.filename);
                const juce::File audioFile =
                    soundtable::ui::loadFile(relativePath);
                if (!audioFile.existsAsFile()) {
                    juce::Logger::writeToLog(
                        juce::String("[soundtable-core] Loop: sample not "
                                     "found: ") +
                        loopDef.filename);
                    continue;
                }

                std::string error;
                const bool ok = audioEngine_.loadLoopSampleFromFile(
                    loopModule->id(), targetSlot,
                    audioFile.getFullPathName().toStdString(),
                    loopDef.beats, &error);
                if (!ok) {
                    juce::Logger::writeToLog(
                        juce::String("[soundtable-core] Loop: failed to load "
                                     "sample: ") +
                        audioFile.getFullPathName() + " (" +
                        juce::String(error) + ")");
                }
            }
        }
    };

    bool loaded = false;

    // 1) If an explicit session path was provided on startup, try
    //    to load it and validate that it is a proper Reactable
    //    .rtp project.
    const bool hasExplicitSessionArg =
        initialSessionPath.isNotEmpty();
    if (startNewSession) {
        tableProject_.createNew(scene_, bpm_);
        juce::Logger::writeToLog("Started a new empty session");
    } else if (hasExplicitSessionArg) {
        const juce::File userFile =
            juce::File::getCurrentWorkingDirectory().getChildFile(
                initialSessionPath);
        if (!userFile.existsAsFile()) {
            juce::Logger::writeToLog(
                juce::String("[soundtable-core] Session file not found: ") +
                userFile.getFullPathName());
        } else {
            loaded = loadPatchFromFile(userFile);
        }
    }

    // 2) If no file was provided or loading the explicit file
    //    failed, fall back to a bundled patch. When resources are
    //    available and no explicit session was requested, prefer the
    //    Loopdemo session; otherwise keep the original default.
    if (!startNewSession && !loaded) {
        juce::File fallbackFile;

        if (!hasExplicitSessionArg) {
            const juce::File loopdemoFile =
                soundtable::ui::loadFile("Sessions/Loopdemo.rtp");
            if (loopdemoFile.existsAsFile()) {
                fallbackFile = loopdemoFile;
            }
        }

        if (!fallbackFile.existsAsFile()) {
            fallbackFile = soundtable::ui::loadFile("Resources/default.rtp");
        }

        if (fallbackFile.existsAsFile()) {
            loaded = loadPatchFromFile(fallbackFile);
        }
    }

    // 3) If we still have no valid scene (e.g. running without
    //    assets), use the original minimal demo scene.
    if (!startNewSession && !loaded) {
        tableProject_.loadDemo();
        // Fallback: example scene with a couple of modules and an
        // explicit Output/master so that connection-level mute via
        // radials and AudioGraph-based routing behave consistently
        // with real Reactable patches.
        auto osc1 = std::make_unique<soundtable::OscillatorModule>("1");
        auto filter1 =
            std::make_unique<soundtable::FilterModule>("2");
        auto output =
            std::make_unique<soundtable::OutputModule>(soundtable::MASTER_OUTPUT_ID);

        (void)scene_.AddModule(std::move(osc1));
        (void)scene_.AddModule(std::move(filter1));
        (void)scene_.AddModule(std::move(output));

        // Basic chain Osc -> Filter -> Output(master).
        {
            soundtable::Connection c1{
                .from_module_id = "1",
                .from_port_name = "out",
                .to_module_id = "2",
                .to_port_name = "in",
                .is_hardlink = false};
            (void)scene_.AddConnection(c1);

            soundtable::Connection c2{
                .from_module_id = "2",
                .from_port_name = "out",
                .to_module_id = soundtable::MASTER_OUTPUT_ID,
                .to_port_name = "in",
                .is_hardlink = false};
            (void)scene_.AddConnection(c2);

            // Auto-wire the Oscillator directly to Output so that
            // its radial to the master exists in the Scene model and
            // can be muted via line-cutting gestures, mirroring the
            // behaviour of patches loaded from .rtp.
            soundtable::Connection c3{
                .from_module_id = "1",
                .from_port_name = "out",
                .to_module_id = soundtable::MASTER_OUTPUT_ID,
                .to_port_name = "in",
                .is_hardlink = false};
            (void)scene_.AddConnection(c3);
        }

        // Normalized positions on the table. The Output tangible is
        // represented as an object with logical_id MASTER_OUTPUT_ID but remains
        // invisible in the UI (MainComponent_Paint filters it out).
        scene_.UpsertObject(
            soundtable::ObjectInstance(1, "1", 0.3F, 0.5F, 0.0F));
        scene_.UpsertObject(soundtable::ObjectInstance(
            2, "2", 0.7F, 0.5F, 0.0F));
        scene_.UpsertObject(soundtable::ObjectInstance(
            -1, soundtable::MASTER_OUTPUT_ID, 0.5F, 0.1F, 0.0F));
    }
    initialiseTableMenu();

    // Attempt to resolve and load SoundFont2 files for any
    // Sampleplay modules present in the patch. The loader stores the
    // raw filename from the .rtp file; here we look it up under
    // com.reactable/Soundfonts/ and validate it via
    // SampleplayModule::LoadSoundfont.
    loadSampleplaySoundfonts();

    // Resolve and load audio files for any Loop modules present in
    // the patch. The .rtp loader has already populated the
    // LoopDefinition list; here we resolve filenames under
    // com.reactable/Samples/ and hand them to the AudioEngine.
    loadLoopSamples();

    // Reset the global loop beat counter so that Loop modules start
    // from a well-defined transport origin for this session.
    audioEngine_.resetLoopBeatCounter(0U);

    // Load Reactable icon atlas (atlas_2048.png + atlas_2048.xml) so that
    // modules can be rendered with their original icons instead of only
    // text labels or procedural shapes. If loading fails, the UI will
    // gracefully fall back to the existing vector-based icons and labels.
    (void)loadAtlasResources();

    // Periodically map scene state to audio parameters and refresh the
    // UI. Use a relatively high update rate so that waveform
    // visualisations and other animations feel responsive and the
    // Sequencer step triggering jitter remains low relative to the
    // audio transport.
    const double nowSeconds =
        juce::Time::getMillisecondCounterHiRes() / 1000.0;
    lastTimerSeconds_ = nowSeconds;
    lastRepaintSeconds_ = nowSeconds;
    // Sequencer notes are dispatched by the audio callback, so the
    // timer only drives routing, visuals and parameter mirroring; it
    // matches the 60 Hz repaint cap.
    startTimerHz(60);
}

juce::Image MainComponent::getCachedAtlasIcon(const std::string& iconId,
                                              int destWidth,
                                              int destHeight)
{
    if (!atlasLoaded_ || iconId.empty() || !atlasImage_.isValid() ||
        destWidth <= 0 || destHeight <= 0) {
        return {};
    }

    const auto spriteIt = atlasSprites_.find(iconId);
    if (spriteIt == atlasSprites_.end()) {
        return {};
    }

    const auto key = iconId + "#" + std::to_string(destWidth) + "x" +
                     std::to_string(destHeight);

    const auto cacheIt = atlasIconCache_.find(key);
    if (cacheIt != atlasIconCache_.end() && cacheIt->second.isValid() &&
        cacheIt->second.getWidth() == destWidth &&
        cacheIt->second.getHeight() == destHeight) {
        return cacheIt->second;
    }

    const auto& src = spriteIt->second.bounds;
    if (src.getWidth() <= 0 || src.getHeight() <= 0) {
        return {};
    }

    juce::Image scaled(juce::Image::SingleChannel, destWidth, destHeight,
                       true);
    {
        juce::Graphics g(scaled);
        // Copy the alpha mask from the atlas into the target image,
        // resampling to the requested size. The resulting
        // SingleChannel image can then be tinted at paint time.
        g.drawImage(atlasImage_, 0, 0, destWidth, destHeight, src.getX(),
                    src.getY(), src.getWidth(), src.getHeight());
    }

    atlasIconCache_[key] = scaled;
    return scaled;
}

void MainComponent::resized()
{
    tableMenuButton_.setBounds(12, 12, 48, 40);
    tableMenu_.setBounds(getLocalBounds());
    invalidateTableBackground();
    invalidateDockBackground();
    requestSceneRepaint();
    juce::Component::resized();
}

MainComponent::~MainComponent()
{
    stopTimer();
    if (cameraTracker_ && cameraTracker_->isRunning()) {
        cameraTracker_->kill();
        cameraTracker_->waitForProcessToFinish(250);
    }
}

void MainComponent::initialiseTableMenu()
{
    tableMenuButton_.setTitle("Table menu");
    addAndMakeVisible(tableMenuButton_);
    addChildComponent(tableMenu_);
    tableMenuButton_.setAlwaysOnTop(true);
    tableMenuButton_.onClick = [this] {
        if (tableMenu_.isVisible()) {
            tableMenu_.onClose();
        } else {
            tableMenu_.show();
        }
    };
    tableMenu_.onClose = [this] {
        tableMenu_.setVisible(false);
        tableMenuButton_.grabKeyboardFocus();
    };
    tableMenu_.onSave = [this] { saveTable(); };
    tableMenu_.onNewTable = [this] {
        newTable();
        tableMenu_.onClose();
    };
#if JUCE_LINUX
    tableMenu_.onCameraTracker = [this] { toggleCameraTracker(); };
    trackingOscReceiver_.setTrackerReadyCallback([this](const juce::String& launchToken) {
        if (cameraTracker_ && !cameraTrackerStopping_ && pendingCameraTrackerToken_.isNotEmpty() &&
            launchToken == pendingCameraTrackerToken_) {
            pendingCameraTrackerToken_.clear();
            tableMenu_.setCameraTrackerAction("Close camera tracker");
            tableMenu_.setStatus("Camera tracker connected via TUIO.");
        }
    });
#endif
    tableMenu_.onRemoveObjects = [this] {
        dockAllObjects();
        tableMenu_.onClose();
    };
}

void MainComponent::autostartCameraTracker()
{
#if JUCE_LINUX
    if (soundtable::ui::CameraPreferences::autostartEnabled()) {
        startCameraTracker();
    }
#endif
}

void MainComponent::toggleCameraTracker()
{
    if (cameraTracker_) {
        checkCameraTracker();
        if (!cameraTracker_) return;
        if (cameraTrackerStopping_) return;
        if (cameraTracker_->kill()) {
            cameraTrackerStopping_ = true;
            tableMenu_.setCameraTrackerAction("Closing camera tracker...", false);
        } else {
            checkCameraTracker();
            if (cameraTracker_) tableMenu_.setStatus("Could not close the camera tracker.");
        }
        return;
    }
    startCameraTracker();
}

void MainComponent::startCameraTracker()
{
    if (cameraTracker_) return;
    const auto tracker = juce::File::getSpecialLocation(juce::File::currentExecutableFile)
                             .getSiblingFile("soundtable-tracker");
    if (!tracker.existsAsFile()) {
        tableMenu_.setStatus("Camera tracker was not found.");
        return;
    }

    juce::String error;
    auto options = soundtable::ui::CameraPreferences::trackerArguments(error);
    if (!options) {
        tableMenu_.setStatus(error);
        return;
    }

    juce::StringArray args{tracker.getFullPathName()};
    args.addArray(*options);
    const auto launchToken = juce::Uuid{}.toString();
    args.addArray({"--launch-token", launchToken});
    auto process = std::make_unique<juce::ChildProcess>();
    // The tracker can run indefinitely, so do not pipe output we won't read.
    if (!process->start(args, 0)) {
        tableMenu_.setStatus("Could not start the camera tracker.");
        return;
    }
    cameraTracker_ = std::move(process);
    pendingCameraTrackerToken_ = launchToken;
    tableMenu_.setCameraTrackerAction("Cancel tracker startup");
    tableMenu_.setStatus("Waiting for camera tracker...");
}

void MainComponent::checkCameraTracker()
{
    if (!cameraTracker_ || cameraTracker_->isRunning()) {
        return;
    }
    const auto exitCode = cameraTracker_->getExitCode();
    const bool closed = cameraTrackerStopping_ || (exitCode == 0 && pendingCameraTrackerToken_.isEmpty());
    cameraTracker_.reset();
    pendingCameraTrackerToken_.clear();
    cameraTrackerStopping_ = false;
    tableMenu_.setCameraTrackerAction("Open camera tracker");
    tableMenu_.setStatus(closed ? "Camera tracker closed."
                                : "Camera tracker failed. Check the camera.");
}

void MainComponent::saveTable()
{
    const auto suggested = tableProject_.suggestedSaveFile();
    saveTableChooser_ = std::make_unique<juce::FileChooser>(
        "Save table", suggested, "*" + suggested.getFileExtension(),
        false, false, this);
    saveTableChooser_->launchAsync(
        juce::FileBrowserComponent::saveMode |
        juce::FileBrowserComponent::canSelectFiles |
        juce::FileBrowserComponent::warnAboutOverwriting,
        [safe = juce::Component::SafePointer<MainComponent>(this),
         extension = suggested.getFileExtension()](const juce::FileChooser& chooser) {
            if (safe == nullptr || chooser.getResult() == juce::File()) {
                return;
            }
            const auto selected = chooser.getResult();
            const auto destination = selected.withFileExtension(extension);
            if (selected != destination && destination.exists()) {
                safe->tableMenu_.setStatus("Choose the existing file by its full name to replace it.");
                return;
            }
            const bool saved = safe->tableProject_.save(
                destination, safe->scene_, safe->masterMuted_,
                [safe](const soundtable::Connection& connection) {
                    return safe->isConnectionMuted(connection);
                });
            safe->tableMenu_.setStatus(saved ? "Saved " + destination.getFileName()
                                            : "Could not save the table.");
        });
}

void MainComponent::newTable()
{
    // The scene returns to its empty default: every module is rebuilt
    // with its constructor values and every tangible returns to the
    // dock, so nothing is set on the table surface.
    scene_.ResetToDefaults();

    // Loop samples live in the AudioEngine keyed by module id; the
    // rebuilt Loop modules start from empty slots.
    for (const auto& [moduleId, module] : scene_.modules()) {
        if (module != nullptr &&
            dynamic_cast<soundtable::LoopModule*>(module.get()) != nullptr) {
            for (int slot = 0; slot < 4; ++slot) {
                audioEngine_.clearLoopSample(moduleId, slot);
            }
        }
    }
    audioEngine_.resetLoopBeatCounter(0U);

    // Session-wide state returns to its empty defaults.
    mutedConnections_.clear();
    toggledSpatialHardlinks_.clear();
    removedSpatialModules_.clear();
    activeHardlinkCollisions_.clear();
    lastObjectAngleDegrees_.clear();

    masterColour_ = juce::Colours::white;
    masterMuted_ = false;
    bpm_ = 120.0F;
    bpmLastChangeSeconds_ = 0.0;

    beatPhase_ = 0.0;
    beatIndex_ = 0;
    pulses_.clear();
    sequencerPhase_ = 0.0;
    sequencerStep_ = 0;
    sequencerAudioPhase_ = 0.0;
    sequencerAudioStep_ = 0;
    sequencerAudioStepCounter_ = 0;
    transportBeats_ = 0.0;
    lastPulseStep_ = 0;

    oscillatorSequencerGain_.clear();
    modulesWithActiveAudio_.clear();
    moduleVoiceIndex_.clear();
    connectionVisualSources_.clear();
    sampleplayRoutedModules_.clear();
    currentSampleplayFilterModuleId_.clear();
    currentLoopFilterModuleId_.clear();
    lastBusFilterLogState_.reset();
    sampleplayLabelLastChangeSeconds_.clear();
    loopLabelLastChangeSeconds_.clear();
    delayNoteOverlays_.clear();
    loopPlayTrails_.clear();

    audioGraphRevision_.reset();
    audioGraphGeometryRevision_.reset();
    spatialRoutingInputs_.reset();
    activeAudioGraphModules_.clear();

    // Interaction and per-module UI state.
    draggedObjectId_.reset();
    sideControlObjectId_ = 0;
    sideControlKind_ = SideControlKind::kNone;
    modeControlObjectId_ = 0;
    modeDragStartLocal_ = {};
    modeDragActive_ = false;
    modeDragProgress_ = 0.0F;
    modeSelection_ = ModeSelectionState{};
    activeConnectionHold_.reset();
    activePanelDrag_.reset();
    isCutModeActive_ = false;
    isDraggingDockScroll_ = false;
    touchCutConnections_.clear();
    touchCutObjects_.clear();
    touchCurrentlyIntersectingConnections_.clear();
    touchCurrentlyIntersectingObjects_.clear();
    touchTrail_.clear();
    modulePanels_.clear();
    loopFileBrowsers_.clear();
    loopFileLists_.clear();
    tempoPresetLists_.clear();
    xyControls_.clear();
    dockScrollOffset_ = 0.0F;

    // The project metadata of a new table starts empty.
    tableProject_.clear();

    repaint();
}

void MainComponent::dockAllObjects()
{
    for (const auto& [id, object] : scene_.objects()) {
        if (object.logical_id() != soundtable::MASTER_OUTPUT_ID && scene_.DockObject(id)) {
            soundtable::resetAutomaticConnectionMute(object.logical_id(), mutedConnections_);
            removedSpatialModules_.insert(object.logical_id());
        }
    }
    modulePanels_.clear();
    dockScrollOffset_ = 0.0F;
    repaint();
}

void MainComponent::markSampleplayInstrumentLabelActive(
    const std::string& moduleId)
{
    const double nowSeconds =
        juce::Time::getMillisecondCounterHiRes() / 1000.0;
    sampleplayLabelLastChangeSeconds_[moduleId] = nowSeconds;
}

void MainComponent::markLoopSampleLabelActive(
    const std::string& moduleId)
{
    const double nowSeconds =
        juce::Time::getMillisecondCounterHiRes() / 1000.0;
    loopLabelLastChangeSeconds_[moduleId] = nowSeconds;
}

void MainComponent::markDelayNoteSegmentActive(
    const std::string& moduleId, int segmentIndex)
{
    if (segmentIndex < 0) {
        return;
    }

    const double nowSeconds =
        juce::Time::getMillisecondCounterHiRes() / 1000.0;

    auto& state = delayNoteOverlays_[moduleId];
    state.segmentIndex = segmentIndex;
    state.lastChangeSeconds = nowSeconds;
}

void MainComponent::ensureLoopFileBrowserInitialised(
    const std::string& moduleId, soundtable::LoopModule* loopModule)
{
    if (loopFileBrowser_ == nullptr) {
        return;
    }
    loopFileBrowser_->ensureInitialised(moduleId, loopModule);
}

void MainComponent::rebuildLoopFileBrowserEntries(
    const std::string& moduleId, soundtable::LoopModule* loopModule)
{
    if (loopFileBrowser_ == nullptr) {
        return;
    }
    loopFileBrowser_->rebuildEntries(moduleId, loopModule);
}

void MainComponent::onLoopFileSelectionChanged(
    const std::string& moduleId, const int rowIndex)
{
    if (loopFileBrowser_ == nullptr) {
        return;
    }
    loopFileBrowser_->handleSelectionChanged(moduleId, rowIndex);
}

soundtable::ui::TextScrollList*
MainComponent::getOrCreateLoopFileList(const std::string& moduleId)
{
    if (loopFileBrowser_ == nullptr) {
        return nullptr;
    }
    return loopFileBrowser_->getOrCreateList(moduleId);
}

soundtable::ui::TextScrollList*
MainComponent::getOrCreateTempoPresetList(const std::string& moduleId)
{
    return soundtable::ui::getOrCreatePanelWidget(tempoPresetLists_, moduleId,
        [this, &moduleId](soundtable::ui::TextScrollList& list) {
            soundtable::ui::configurePanelList(list, [this, moduleId](int index) {
                const auto& presets = soundtable::TempoModule::bpm_presets();
                if (index < 0 ||
                    index >= static_cast<int>(presets.size())) {
                    return;
                }

                const float newBpm = soundtable::TempoModule::ClampBpm(
                    presets[static_cast<std::size_t>(index)].bpm);

                if (newBpm == bpm_) {
                    return;
                }

                bpm_ = newBpm;
                bpmLastChangeSeconds_ =
                    juce::Time::getMillisecondCounterHiRes() / 1000.0;

                scene_.SetModuleParameter(moduleId, "tempo", bpm_);

                requestSceneRepaint();
            });
        });
}

soundtable::ui::XYControl*
MainComponent::getOrCreateXYControl(const std::string& moduleId)
{
    return soundtable::ui::getOrCreatePanelWidget(xyControls_, moduleId,
        [](soundtable::ui::XYControl&) {});
}
