#include "MainComponent.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <unordered_set>

#include "AudioEngine.h"
#include "MainComponentHelpers.h"
#include "core/AudioModules.h"

using soundtable::ui::isConnectionGeometricallyActive;
using soundtable::ui::makeConnectionKey;

namespace {

// Shared analysis of Reactable-style envelopes to derive a sustain
// level and whether a clear sustain plateau exists. This is used
// when initialising per-voice envelopes.
struct EnvelopeAnalysis {
    float sustainLevel{1.0F};
    bool hasSustainPlateau{false};
};

[[nodiscard]] EnvelopeAnalysis analyseEnvelope(const soundtable::Envelope& e)
{
    EnvelopeAnalysis result{};

    const auto& xs = e.points_x;
    const auto& ys = e.points_y;
    const std::size_t n = ys.size();
    if (n == 0 || xs.size() != n) {
        result.sustainLevel = 1.0F;
        result.hasSustainPlateau = false;
        return result;
    }

    // Search for the widest internal “flat” segment with y>0 and a
    // minimum width in X. That segment is interpreted as sustain.
    constexpr float kMinPlateauWidth = 0.15F;

    float bestLevel = 1.0F;
    float bestWidth = 0.0F;

    for (std::size_t i = 1; i + 1 < n;) {
        const float y = ys[i];
        if (y <= 0.0F) {
            ++i;
            continue;
        }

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

    if (bestWidth >= kMinPlateauWidth && bestLevel > 0.0F) {
        result.sustainLevel = bestLevel;
        result.hasSustainPlateau = true;
        return result;
    }

    // Without a clear plateau, fall back to the maximum y>0 before
    // the last point and mark the envelope as one-shot.
    float maxY = 0.0F;
    for (std::size_t i = 0; i + 1 < n; ++i) {
        maxY = std::max(maxY, ys[i]);
    }
    if (maxY > 0.0F) {
        result.sustainLevel = maxY;
    } else {
        result.sustainLevel = 1.0F;
    }

    result.hasSustainPlateau = false;
    return result;
}

}  // namespace

void MainComponent::updateAudioRoutingAndVoices(
    const std::unordered_map<std::int64_t, soundtable::ObjectInstance>& objects,
    const std::unordered_map<std::string, std::unique_ptr<soundtable::AudioModule>>& modules,
    const std::vector<soundtable::AudioGraph::Edge>& audioEdges,
    const std::unordered_map<std::string, std::int64_t>& moduleToObjectId,
    const float globalVolumeGain)
{
    const auto& graph = audioEngine_.audioGraph();
    const auto masterIsOpen = [&](const std::string& moduleId) {
        return std::any_of(audioEdges.begin(), audioEdges.end(), [&](const auto& edge) {
            if (edge.from_module_id != moduleId ||
                edge.to_module_id != soundtable::MASTER_OUTPUT_ID) {
                return false;
            }
            const auto obj = moduleToObjectId.find(moduleId);
            if (activeConnectionHold_ && activeConnectionHold_->is_object_line &&
                obj != moduleToObjectId.end() &&
                activeConnectionHold_->object_id == obj->second) {
                return false;
            }
            return !isConnectionMuted(edge.as_connection());
        });
    };

    const auto findActiveObject = [&](const std::string& id)
        -> const soundtable::ObjectInstance* {
        const auto key = moduleToObjectId.find(id);
        if (key == moduleToObjectId.end()) {
            return nullptr;
        }
        const auto object = objects.find(key->second);
        return object != objects.end() && isInsideMusicArea(object->second)
            ? &object->second : nullptr;
    };

    // Publish the global tonality used by oscillator sub-oscillators
    // whose tonalizer toggle is enabled. The Tonalizer is a global
    // controller, so the first declared tone supplies the key and
    // scale; an absent or tone-less Tonalizer disables the snap.
    {
        int tonalizerKey = 0;
        std::array<float, 12> tonalizerScale{};
        int tonalizerScaleCount = 0;
        for (const auto& [id, modulePtr] : modules) {
            juce::ignoreUnused(id);
            const auto* tonalizer =
                dynamic_cast<const soundtable::TonalizerModule*>(
                    modulePtr.get());
            if (tonalizer == nullptr) {
                continue;
            }
            const auto& tones = tonalizer->tones();
            if (!tones.empty()) {
                tonalizerKey = tones.front().key;
                const auto& scale = tones.front().scale;
                tonalizerScaleCount = static_cast<int>(
                    std::min(scale.size(),
                             std::size_t{tonalizerScale.size()}));
                for (int i = 0; i < tonalizerScaleCount; ++i) {
                    tonalizerScale[static_cast<std::size_t>(i)] =
                        scale[static_cast<std::size_t>(i)];
                }
            }
            break;
        }
        audioEngine_.setTonalizerScale(tonalizerKey, tonalizerScale,
                                       tonalizerScaleCount);
    }
    using Stage = AudioEngine::SerialStage;
    AudioEngine::SerialStages serialStages;
    bool hasActiveSerialModule = false;
    for (const auto& [id, node] : graph.nodes()) {
        if (id == soundtable::MASTER_OUTPUT_ID || node.is_global_controller ||
            !(node.produces_audio || node.consumes_audio)) {
            continue;
        }
        if (findActiveObject(id) == nullptr) {
            continue;
        }
        auto& stage = serialStages[id];
        const auto& module = *modules.at(id);
        hasActiveSerialModule = true;
        if (const auto* filter = dynamic_cast<const soundtable::FilterModule*>(&module)) {
            stage.kind = Stage::Kind::kFilter;
            stage.mode = filter->current_mode()->id;
            stage.frequency = static_cast<float>(filter->base_frequency_hz() +
                filter->frequency_range_hz() * juce::jlimit(0.0F, 1.0F,
                    filter->GetParameterOrDefault("freq", filter->default_parameter_value("freq"))));
            stage.resonance = 0.5F + 9.5F * filter->GetParameterOrDefault(
                "q", filter->default_parameter_value("q"));
        } else if (const auto* effect = dynamic_cast<const soundtable::DelayModule*>(&module)) {
            const auto* mode = effect->current_mode();
            const auto type = mode != nullptr ? mode->type : std::string{};
            if (type != "delay" && type != "feedback" && type != "reverb") {
                continue; // This mode has no DSP implementation.
            }
            stage.kind = type == "reverb" ? Stage::Kind::kReverb : Stage::Kind::kDelay;
            stage.time = juce::jlimit(0.0F, 1.0F, effect->GetParameterOrDefault("delay", 0.66F));
            stage.feedback = juce::jlimit(0.0F, type == "reverb" ? 1.0F : 0.95F,
                effect->GetParameterOrDefault("fb", 0.5F));
            stage.gain = juce::jlimit(0.0F, 1.0F, effect->GetParameterOrDefault("gain", 1.0F));
        } else if (const auto* sample = dynamic_cast<const soundtable::SampleplayModule*>(&module)) {
            stage.kind = Stage::Kind::kSampleplay;
            stage.soundfont = sample->soundfont_path();
            stage.gain = globalVolumeGain;
        }
    }

    soundtable::AudioRenderPlan serialPlan;
    if (hasActiveSerialModule) {
        serialPlan = soundtable::AudioRenderPlan::Build(graph, [&](const auto& edge) {
            const auto* from = findActiveObject(edge.from_module_id);
            if (from == nullptr) {
                return false;
            }
            if (edge.to_module_id == soundtable::MASTER_OUTPUT_ID) {
                return masterIsOpen(edge.from_module_id);
            }
            const auto* to = findActiveObject(edge.to_module_id);
            const auto key = makeConnectionKey(edge.as_connection());
            return to != nullptr && !isConnectionMuted(edge.as_connection()) &&
                (edge.is_hardlink || isConnectionGeometricallyActive(*from, *to)) &&
                (!activeConnectionHold_ || activeConnectionHold_->is_object_line ||
                 activeConnectionHold_->connection_key != key);
        }, [&](const auto& node) { return serialStages.contains(node.id); });
    }
    const bool serialRendering = !serialPlan.nodes().empty();
    const auto legacyVoiceEdges = serialRendering
        ? std::span<const soundtable::AudioGraph::Edge>{} : std::span{audioEdges};
    AudioEngine::SerialVoices serialVoices;

    struct DelaySelection {
        bool active{false};
        float delayParam{0.0F};
        float feedback{0.0F};
        float reverbAmount{0.0F};
        float wetGain{1.0F};
        std::unordered_set<std::string> effectModuleIds;
        std::unordered_set<std::string> sampleplayModuleIds;
        std::unordered_set<std::string> voiceModuleIdSet;
        std::unordered_set<std::string> loopModuleIdSet;
        std::vector<std::string> loopModuleIds;
    } delaySelectionFeedback, delaySelectionReverb;

    // Temporary hold-mute: if the user is holding down either the
    // Sampleplay radial to the master or one of its direct audio
    // connections, force the global Sampleplay path gain to 0 while
    // the gesture is active. This mirrors the behaviour implemented
    // for Oscillator generators, where hold-mute silences the chain
    // without modifying persistent mute state.
    bool holdBlocksSampleplay = false;
    if (activeConnectionHold_.has_value()) {
        const auto& hold = *activeConnectionHold_;

        if (hold.is_object_line) {
            const auto objIt = objects.find(hold.object_id);
            if (objIt != objects.end()) {
                const auto& obj = objIt->second;
                const auto modIt = modules.find(obj.logical_id());
                if (modIt != modules.end() &&
                    modIt->second != nullptr &&
                    modIt->second->is<soundtable::SampleplayModule>()) {
                    holdBlocksSampleplay = true;
                }
            }
        } else if (!hold.connection_key.empty()) {
            for (const auto& edge : audioEdges) {
                soundtable::Connection tmpConn{edge.from_module_id,
                                           edge.from_port_name,
                                           edge.to_module_id,
                                           edge.to_port_name,
                                           edge.is_hardlink};
                const std::string key = makeConnectionKey(tmpConn);
                if (key != hold.connection_key) {
                    continue;
                }

                const auto modIt = modules.find(edge.from_module_id);
                if (modIt != modules.end() &&
                    modIt->second != nullptr &&
                    modIt->second->is<soundtable::SampleplayModule>()) {
                    holdBlocksSampleplay = true;
                }
                break;
            }
        }
    }

    // Configure optional Delay / Reverb FX buses based on all active
    // DelayModule instances inside the musical area. Each Delay module
    // contributes the sources connected to it, and the first instance
    // per mode (feedback / reverb) defines the parameters applied by
    // the audio engine.
    {
        auto maybeInitialiseSelection =
            [](DelaySelection& selection,
               const soundtable::DelayModule& module,
               const bool isReverb) {
                if (selection.active) {
                    return;
                }

                selection.active = true;
                selection.delayParam =
                    module.GetParameterOrDefault("delay", 0.66F);
                selection.feedback =
                    module.GetParameterOrDefault("fb", 0.5F);
                selection.reverbAmount = selection.feedback;
                selection.wetGain =
                    module.GetParameterOrDefault(
                        "gain", module.default_parameter_value("gain"));
                if (!isReverb) {
                    selection.reverbAmount = 0.0F;
                }
            };

        auto accumulateDelaySources =
            [&](soundtable::DelayModule* delayModule,
                const soundtable::ObjectInstance& delayObj,
                DelaySelection& selection) {
                for (const auto& edge : audioEdges) {
                    if (edge.to_module_id != delayModule->id()) {
                        continue;
                    }

                    const auto srcModIt = modules.find(edge.from_module_id);
                    if (srcModIt == modules.end() ||
                        srcModIt->second == nullptr) {
                        continue;
                    }

                    const auto srcObjIdIt =
                        moduleToObjectId.find(edge.from_module_id);
                    if (srcObjIdIt == moduleToObjectId.end()) {
                        continue;
                    }

                    const auto srcObjIt = objects.find(srcObjIdIt->second);
                    if (srcObjIt == objects.end()) {
                        continue;
                    }

                    const auto& srcObj = srcObjIt->second;
                    if (!isInsideMusicArea(srcObj)) {
                        continue;
                    }

                    if (!edge.is_hardlink) {
                        if (!isConnectionGeometricallyActive(srcObj, delayObj)) {
                            continue;
                        }
                    }

                    soundtable::Connection tmpConn{
                        edge.from_module_id,
                        edge.from_port_name,
                        edge.to_module_id,
                        edge.to_port_name,
                        edge.is_hardlink};
                    const std::string key = makeConnectionKey(tmpConn);
                    if (isConnectionMuted(tmpConn) ||
                        (activeConnectionHold_ && !activeConnectionHold_->is_object_line &&
                         activeConnectionHold_->connection_key == key)) {
                        continue;
                    }

                    auto* sourceModule = srcModIt->second.get();
                    if (sourceModule->is<soundtable::LoopModule>()) {
                        if (selection.loopModuleIdSet
                                .insert(sourceModule->id())
                                .second) {
                            selection.loopModuleIds.push_back(
                                sourceModule->id());
                        }
                    } else if (sourceModule->is<soundtable::SampleplayModule>()) {
                        selection.sampleplayModuleIds.insert(sourceModule->id());
                    } else {
                        selection.voiceModuleIdSet.insert(sourceModule->id());
                    }
                }
            };

        for (const auto& [objId, obj] : objects) {
            juce::ignoreUnused(objId);

            const auto modIt = modules.find(obj.logical_id());
            if (modIt == modules.end() || modIt->second == nullptr) {
                continue;
            }

            auto* module = modIt->second.get();
            auto* delayModule =
                dynamic_cast<soundtable::DelayModule*>(module);
            if (delayModule == nullptr) {
                continue;
            }

            if (!isInsideMusicArea(obj)) {
                continue;
            }

            if (!masterIsOpen(delayModule->id())) {
                continue;
            }

            const auto* mode = delayModule->current_mode();
            const std::string modeType =
                (mode != nullptr) ? mode->type : std::string();

            DelaySelection* selection = nullptr;
            if (modeType == "feedback" || modeType == "delay") {
                selection = &delaySelectionFeedback;
            } else if (modeType == "reverb") {
                selection = &delaySelectionReverb;
            } else {
                continue;
            }

            maybeInitialiseSelection(*selection, *delayModule,
                                     selection == &delaySelectionReverb);
            selection->effectModuleIds.insert(delayModule->id());
            accumulateDelaySources(delayModule, obj, *selection);
        }
    }

    // Configure per-module Loop parameters (selected slot and gain)
    // based on the current Scene and routing. Loops keep running
    // even when their radial to the master is muted; here we only
    // gate the gain passed to the AudioEngine.
    const auto publishLoop = [&](const soundtable::ObjectInstance& obj,
                                 const std::string& selectedFilterId) {
        const auto modIt = modules.find(obj.logical_id());
        if (modIt == modules.end() || modIt->second == nullptr) {
            return;
        }

        auto* module = modIt->second.get();
        auto* loopModule =
            dynamic_cast<soundtable::LoopModule*>(module);
        if (loopModule == nullptr) {
            return;
        }

        // Envelope parameters for this Loop module as loaded from
        // the .rtp envelope. We pass them to the audio engine so
        // that loop gain changes can be smoothed using attack /
        // release times.
        const auto& loopEnv = loopModule->envelope();

        // Check for temporary hold-mute gestures on this Loop module.
        // If the radial from this module to the master is being held,
        // or a direct audio connection originating from this module
        // is held, we treat the loop as muted while keeping playback
        // positions advancing in the engine.
        bool isHeldForLoop = false;
        if (activeConnectionHold_.has_value()) {
            const auto& hold = *activeConnectionHold_;

            if (hold.is_object_line && hold.object_id == obj.tracking_id()) {
                isHeldForLoop = true;
            } else if (!hold.is_object_line &&
                       !hold.connection_key.empty()) {
                for (const auto& edge : audioEdges) {
                    if (edge.from_module_id != loopModule->id()) {
                        continue;
                    }

                    soundtable::Connection tmpConn{edge.from_module_id,
                                               edge.from_port_name,
                                               edge.to_module_id,
                                               edge.to_port_name,
                                               edge.is_hardlink};
                    const std::string key = makeConnectionKey(tmpConn);
                    if (key == hold.connection_key) {
                        isHeldForLoop = true;
                        break;
                    }
                }
            }
        }

        if (!isInsideMusicArea(obj)) {
            // Keep playback positions advancing in the engine but
            // treat the module as effectively silent.
            audioEngine_.setLoopModuleParams(loopModule->id(), 0,
                                             0.0F,
                                             loopEnv.attack,
                                             loopEnv.decay,
                                             loopEnv.duration,
                                             loopEnv.release,
                                             /*routeThroughFilter=*/false,
                                             /*mixToMaster=*/false);
            return;
        }

        const bool mixLoopToMaster = masterIsOpen(loopModule->id());

        float ampParam = loopModule->GetParameterOrDefault(
            "amp", 1.0F);
        ampParam = juce::jlimit(0.0F, 1.0F, ampParam);

        // Map the Loop "amp" parameter through the same global
        // volume curve used for generators and Sampleplay.
        float loopGain = ampParam;
        if (loopGain > 0.0F) {
            const float db = -40.0F * (1.0F - loopGain);
            const float linear = std::pow(10.0F, db / 20.0F);
            loopGain = linear * globalVolumeGain;
        }

        if (isHeldForLoop && !serialRendering) {
            loopGain = 0.0F;
        }

        // Determine whether this Loop module currently feeds at
        // least one active Filter module via an audio edge that is
        // inside the musical area, respects the geometric cone for
        // dynamic links and is not muted at connection level. Only
        // such loops feed the global Loop bus filter. Unfiltered loops
        // may feed a terminal FX bus or their own radial, but not both.
        bool routeThroughLoopFilter = false;
        for (const auto& edge : audioEdges) {
            if (edge.from_module_id != loopModule->id() ||
                edge.to_module_id != selectedFilterId) {
                continue;
            }

            const auto destModIt = modules.find(edge.to_module_id);
            if (destModIt == modules.end() ||
                destModIt->second == nullptr) {
                continue;
            }

            auto* candidateFilter =
                dynamic_cast<soundtable::FilterModule*>(
                    destModIt->second.get());
            if (candidateFilter == nullptr) {
                continue;
            }

            const auto toObjIdIt =
                moduleToObjectId.find(edge.to_module_id);
            if (toObjIdIt == moduleToObjectId.end()) {
                continue;
            }

            const auto objIt = objects.find(toObjIdIt->second);
            if (objIt == objects.end()) {
                continue;
            }

            const auto& destObj = objIt->second;
            if (!isInsideMusicArea(destObj)) {
                continue;
            }

            if (!edge.is_hardlink &&
                !isConnectionGeometricallyActive(obj, destObj)) {
                continue;
            }

            soundtable::Connection tmpConn{edge.from_module_id,
                                       edge.from_port_name,
                                       edge.to_module_id,
                                       edge.to_port_name,
                                       edge.is_hardlink};
            if (isConnectionMuted(tmpConn)) {
                continue;
            }

            routeThroughLoopFilter = true;
            break;
        }

        // Derive selected slot index from the normalised "sample"
        // parameter in [0,1]. We quantise it to four segments.
        float sampleParam = loopModule->GetParameterOrDefault(
            "sample", 0.0F);
        sampleParam = juce::jlimit(0.0F, 1.0F, sampleParam);
        int selectedIndex = static_cast<int>(sampleParam * 4.0F);
        if (selectedIndex < 0) {
            selectedIndex = 0;
        } else if (selectedIndex > 3) {
            selectedIndex = 3;
        }

        audioEngine_.setLoopModuleParams(loopModule->id(),
                 selectedIndex, loopGain,
                 loopEnv.attack,
                 loopEnv.decay,
                 loopEnv.duration,
                 loopEnv.release,
                 routeThroughLoopFilter, mixLoopToMaster);

        if (loopGain > 0.0F &&
            (mixLoopToMaster || routeThroughLoopFilter ||
             delaySelectionFeedback.loopModuleIdSet.contains(loopModule->id()) ||
             delaySelectionReverb.loopModuleIdSet.contains(loopModule->id()))) {
            modulesWithActiveAudio_.insert(loopModule->id());
        }
    };

    // Configure optional filters on the global Sampleplay and Loop
    // paths when there are active Sampleplay   Filter or Loop  
    // Filter connections. Since both Sampleplay and Loop engines do
    // not occupy individual generator voices, we approximate the
    // desired routing by selecting the closest compatible Filter
    // connected to any source module of that kind and applying its
    // parameters to a dedicated stereo filter bus in the
    // AudioEngine.
    int sampleplayFilterMode = 0;
    double sampleplayFilterCutoffHz = 0.0;
    float sampleplayFilterQ = 0.7071F;
    std::string sampleplayFilterModuleId;
    std::unordered_map<std::string, std::unordered_set<std::string>> sampleplayFilterInputs;
    {
        const soundtable::FilterModule* bestFilter = nullptr;
        float bestDistSq = std::numeric_limits<float>::max();

        for (const auto& [objId, obj] : objects) {
            juce::ignoreUnused(objId);

            const auto modIt = modules.find(obj.logical_id());
            if (modIt == modules.end() || modIt->second == nullptr) {
                continue;
            }

            auto* srcModule = modIt->second.get();
            if (!srcModule->is<soundtable::SampleplayModule>()) {
                continue;
            }

            if (!isInsideMusicArea(obj)) {
                continue;
            }

            // Scan audio edges for Sampleplay   Filter connections
            // that are active (inside area, respect cone for
            // dynamic links and not muted at connection level).
            for (const auto& edge : audioEdges) {
                if (edge.from_module_id != srcModule->id() ||
                    edge.to_module_id == "-1") {
                    continue;
                }

                const auto destModIt = modules.find(edge.to_module_id);
                if (destModIt == modules.end() ||
                    destModIt->second == nullptr) {
                    continue;
                }

                auto* candidateFilter =
                    dynamic_cast<soundtable::FilterModule*>(
                        destModIt->second.get());
                if (candidateFilter == nullptr) {
                    continue;
                }

                const auto toObjIdIt =
                    moduleToObjectId.find(edge.to_module_id);
                if (toObjIdIt == moduleToObjectId.end()) {
                    continue;
                }

                const auto objIt = objects.find(toObjIdIt->second);
                if (objIt == objects.end()) {
                    continue;
                }

                const auto& destObj = objIt->second;
                if (!isInsideMusicArea(destObj)) {
                    continue;
                }

                if (!edge.is_hardlink &&
                    !isConnectionGeometricallyActive(obj, destObj)) {
                    continue;
                }

                soundtable::Connection tmpConn{
                    edge.from_module_id,
                    edge.from_port_name,
                    edge.to_module_id,
                    edge.to_port_name,
                    edge.is_hardlink};
                if (isConnectionMuted(tmpConn)) {
                    continue;
                }

                if (!masterIsOpen(candidateFilter->id()) &&
                    !delaySelectionFeedback.voiceModuleIdSet.contains(candidateFilter->id()) &&
                    !delaySelectionReverb.voiceModuleIdSet.contains(candidateFilter->id())) {
                    continue;
                }
                sampleplayFilterInputs[candidateFilter->id()].insert(srcModule->id());

                const float dx = destObj.x() - obj.x();
                const float dy = destObj.y() - obj.y();
                const float distSq = dx * dx + dy * dy;

                if (bestFilter == nullptr || distSq < bestDistSq) {
                    bestFilter = candidateFilter;
                    bestDistSq = distSq;
                }
            }
        }

        if (bestFilter != nullptr) {
            float filterFreqParam = bestFilter->GetParameterOrDefault(
                "freq",
                bestFilter->default_parameter_value("freq"));
            filterFreqParam =
                juce::jlimit(0.0F, 1.0F, filterFreqParam);
            const double fb = bestFilter->base_frequency_hz();
            const double fr = bestFilter->frequency_range_hz();
            sampleplayFilterCutoffHz =
                fb + fr * static_cast<double>(filterFreqParam);

            const float qParam = bestFilter->GetParameterOrDefault(
                "q",
                bestFilter->default_parameter_value("q"));
            const float minQ = 0.5F;
            const float maxQ = 10.0F;
            sampleplayFilterQ =
                minQ + (maxQ - minQ) * qParam;

            const auto mode = bestFilter->current_mode();
            sampleplayFilterMode = mode->id;
            sampleplayFilterModuleId = bestFilter->id();
        }
    }

    int loopFilterMode = 0;
    double loopFilterCutoffHz = 0.0;
    float loopFilterQ = 0.7071F;
    std::string loopFilterModuleId;
    {
        const soundtable::FilterModule* bestFilter = nullptr;
        float bestDistSq = std::numeric_limits<float>::max();

        for (const auto& [objId, obj] : objects) {
            juce::ignoreUnused(objId);

            const auto modIt = modules.find(obj.logical_id());
            if (modIt == modules.end() || modIt->second == nullptr) {
                continue;
            }

            auto* srcModule = modIt->second.get();
            auto* loopModule =
                dynamic_cast<soundtable::LoopModule*>(srcModule);
            if (loopModule == nullptr) {
                continue;
            }

            if (!isInsideMusicArea(obj)) {
                continue;
            }

            // Scan audio edges for Loop   Filter connections that
            // are active (inside area, respect cone for dynamic
            // links and not muted at connection level).
            for (const auto& edge : audioEdges) {
                if (edge.from_module_id != loopModule->id() ||
                    edge.to_module_id == "-1") {
                    continue;
                }

                const auto destModIt = modules.find(edge.to_module_id);
                if (destModIt == modules.end() ||
                    destModIt->second == nullptr) {
                    continue;
                }

                auto* candidateFilter =
                    dynamic_cast<soundtable::FilterModule*>(
                        destModIt->second.get());
                if (candidateFilter == nullptr) {
                    continue;
                }

                const auto toObjIdIt =
                    moduleToObjectId.find(edge.to_module_id);
                if (toObjIdIt == moduleToObjectId.end()) {
                    continue;
                }

                const auto objIt = objects.find(toObjIdIt->second);
                if (objIt == objects.end()) {
                    continue;
                }

                const auto& destObj = objIt->second;
                if (!isInsideMusicArea(destObj)) {
                    continue;
                }

                if (!edge.is_hardlink &&
                    !isConnectionGeometricallyActive(obj, destObj)) {
                    continue;
                }

                soundtable::Connection tmpConn{
                    edge.from_module_id,
                    edge.from_port_name,
                    edge.to_module_id,
                    edge.to_port_name,
                    edge.is_hardlink};
                if (isConnectionMuted(tmpConn)) {
                    continue;
                }

                const float dx = destObj.x() - obj.x();
                const float dy = destObj.y() - obj.y();
                const float distSq = dx * dx + dy * dy;

                if (bestFilter == nullptr || distSq < bestDistSq) {
                    bestFilter = candidateFilter;
                    bestDistSq = distSq;
                }
            }
        }

        if (bestFilter != nullptr) {
            float filterFreqParam = bestFilter->GetParameterOrDefault(
                "freq",
                bestFilter->default_parameter_value("freq"));
            filterFreqParam =
                juce::jlimit(0.0F, 1.0F, filterFreqParam);
            const double fb = bestFilter->base_frequency_hz();
            const double fr = bestFilter->frequency_range_hz();
            loopFilterCutoffHz =
                fb + fr * static_cast<double>(filterFreqParam);

            const float qParam = bestFilter->GetParameterOrDefault(
                "q",
                bestFilter->default_parameter_value("q"));
            const float minQ = 0.5F;
            const float maxQ = 10.0F;
            loopFilterQ = minQ + (maxQ - minQ) * qParam;

            const auto mode = bestFilter->current_mode();
            loopFilterMode = mode->id;
            loopFilterModuleId = bestFilter->id();
        }
    }

    audioEngine_.setSampleplayFilter(sampleplayFilterMode,
                                     sampleplayFilterCutoffHz,
                                     sampleplayFilterQ);
    audioEngine_.setLoopFilter(loopFilterMode,
                               loopFilterCutoffHz,
                               loopFilterQ, masterIsOpen(loopFilterModuleId));
    for (const auto& entry : objects) {
        publishLoop(entry.second, loopFilterModuleId);
    }

    // Expose the currently selected bus filters to the visual layer
    // so that Filter modules driving Sampleplay/Loop can render
    // their radials from the corresponding bus Voices.
    currentSampleplayFilterModuleId_ = sampleplayFilterModuleId;
    currentLoopFilterModuleId_ = loopFilterModuleId;

    // The serial renderer schedules each Sampleplay independently.
    // Keep bus-specific admission only for the legacy renderer.
    sampleplayRoutedModules_.clear();
    bool mixSampleplayToMaster = false;
    if (serialRendering) {
        for (const auto& [id, stage] : serialStages) {
            if (stage.kind == Stage::Kind::kSampleplay) {
                sampleplayRoutedModules_.insert(id);
            }
        }
    } else if (!sampleplayFilterModuleId.empty()) {
        sampleplayRoutedModules_ = std::move(sampleplayFilterInputs.at(sampleplayFilterModuleId));
        mixSampleplayToMaster = masterIsOpen(sampleplayFilterModuleId);
    } else {
        for (const auto& entry : objects) {
            const auto& object = entry.second;
            const auto mod = modules.find(object.logical_id());
            if (isInsideMusicArea(object) && mod != modules.end() && mod->second &&
                mod->second->is<soundtable::SampleplayModule>() &&
                masterIsOpen(object.logical_id())) {
                sampleplayRoutedModules_.insert(object.logical_id());
            }
        }
        mixSampleplayToMaster = !sampleplayRoutedModules_.empty();
        if (!mixSampleplayToMaster) {
            sampleplayRoutedModules_ = delaySelectionFeedback.sampleplayModuleIds;
            sampleplayRoutedModules_.insert(delaySelectionReverb.sampleplayModuleIds.begin(),
                                            delaySelectionReverb.sampleplayModuleIds.end());
        }
    }
    audioEngine_.setSampleplayOutputGain(
        !holdBlocksSampleplay && !sampleplayRoutedModules_.empty() ? globalVolumeGain : 0.0F,
        mixSampleplayToMaster);

    // Emit a compact log line with the effective bus filter
    // configuration when it changes so routing issues can be
    // diagnosed from the console without spamming identical lines.
    const BusFilterLogState filterLogState{sampleplayFilterModuleId,
                                           sampleplayFilterMode,
                                           sampleplayFilterCutoffHz,
                                           sampleplayFilterQ,
                                           loopFilterModuleId,
                                           loopFilterMode,
                                           loopFilterCutoffHz,
                                           loopFilterQ};

    bool emitBusFilterLog = !lastBusFilterLogState_.has_value();
    if (lastBusFilterLogState_.has_value()) {
        constexpr double kCutoffTolerance = 1.0e-3;
        constexpr double kQTolerance = 1.0e-4;
        const auto& prev = *lastBusFilterLogState_;

        emitBusFilterLog =
            prev.sampleplayFilterModuleId !=
                filterLogState.sampleplayFilterModuleId ||
            prev.sampleplayFilterMode !=
                filterLogState.sampleplayFilterMode ||
            std::abs(prev.sampleplayFilterCutoffHz -
                     filterLogState.sampleplayFilterCutoffHz) >
                kCutoffTolerance ||
            std::abs(static_cast<double>(prev.sampleplayFilterQ) -
                     static_cast<double>(filterLogState.sampleplayFilterQ)) >
                kQTolerance ||
            prev.loopFilterModuleId !=
                filterLogState.loopFilterModuleId ||
            prev.loopFilterMode != filterLogState.loopFilterMode ||
            std::abs(prev.loopFilterCutoffHz -
                     filterLogState.loopFilterCutoffHz) > kCutoffTolerance ||
            std::abs(static_cast<double>(prev.loopFilterQ) -
                     static_cast<double>(filterLogState.loopFilterQ)) >
                kQTolerance;
    }

    if (emitBusFilterLog) {
        juce::String msg("[soundtable-core][filter-routing] spModule=");
        if (!sampleplayFilterModuleId.empty()) {
            msg << sampleplayFilterModuleId.c_str();
        } else {
            msg << "none";
        }
        msg << " spMode=" << sampleplayFilterMode
            << " spCutHz=" << sampleplayFilterCutoffHz
            << " spQ=" << sampleplayFilterQ
            << " loopModule=";
        if (!loopFilterModuleId.empty()) {
            msg << loopFilterModuleId.c_str();
        } else {
            msg << "none";
        }
        msg << " loopMode=" << loopFilterMode
            << " loopCutHz=" << loopFilterCutoffHz
            << " loopQ=" << loopFilterQ;
        juce::Logger::writeToLog(msg);
    }

    lastBusFilterLogState_ = filterLogState;

    struct VoiceParams {
        double frequency{0.0};
        float level{0.0F};
        int waveform{0};
        bool mixToMaster{false};
        bool feedEffects{false};
        const soundtable::AudioModule* downstream{nullptr};
    };

    VoiceParams voices[AudioEngine::kMaxVoices];
    static_assert(kOscillatorVoiceSlots == AudioEngine::kMaxVoices);
    int voiceIndex = 0;
    for (auto& route : oscillatorVoiceRoutes_) {
        route.moduleId.clear();
    }

    // Per-tick guard so we only emit one debug line for the first
    // active generator, keeping logs readable while still capturing
    // whether any Oscillator chain is actually producing audio.
    bool loggedGeneratorDebug = false;

    for (const auto& [objId, obj] : objects) {
        const auto modIt = modules.find(obj.logical_id());
        if (modIt == modules.end() || modIt->second == nullptr) {
            continue;
        }

        const auto* module = modIt->second.get();
        if (module->type() != soundtable::ModuleType::kGenerator) {
            continue;
        }

        if (!isInsideMusicArea(obj)) {
            continue;
        }

        const bool directSource = graph.routes_directly_to_master(module->id());
        const bool srcMuted =
            !serialRendering && directSource && !masterIsOpen(module->id());

        // Build all downstream routes from this generator according to
        // the current connection graph, respecting the musical area,
        // geometric cone for dynamic connections and connection-level
        // mute state. Each route will be mapped to a separate voice so
        // that hardlinks and multiple downstream modules can all carry
        // audio.
        struct GeneratorRoute {
            const soundtable::AudioModule* module{nullptr};
            std::int64_t objId{0};
            bool inside{false};
            bool connectionMuted{false};
            std::string connectionKey;
        };

        std::vector<GeneratorRoute> routes;
        routes.reserve(4U);

        for (const auto& edge : legacyVoiceEdges) {
            // Skip auto-wired connections from generators to the
            // invisible Output/master module (id MASTER_OUTPUT_ID).
            // The current runtime does not model the Output module as
            // an explicit processing node in the audio graph, so
            // treating it as a downstream target here would change
            // behaviour compared to scenes without auto-wiring
            // (generators direct to master).
            if (edge.to_module_id == soundtable::MASTER_OUTPUT_ID) {
                continue;
            }

            if (edge.from_module_id != module->id()) {
                continue;
            }

            const auto toObjIdIt = moduleToObjectId.find(edge.to_module_id);
            if (toObjIdIt == moduleToObjectId.end()) {
                continue;
            }

            const auto objIt = objects.find(toObjIdIt->second);
            if (objIt == objects.end()) {
                continue;
            }

            const auto& toObj = objIt->second;
            if (!isInsideMusicArea(toObj)) {
                continue;
            }

            // Dynamic connections are only considered active when the
            // destination lies inside the geometric cone of the
            // source. Hardlink connections remain active regardless of
            // the cone and are treated as always-on.
            if (!edge.is_hardlink &&
                !isConnectionGeometricallyActive(obj, toObj)) {
                continue;
            }

            const auto modDestIt = modules.find(edge.to_module_id);
            if (modDestIt == modules.end() || modDestIt->second == nullptr) {
                continue;
            }

            auto* candidate = modDestIt->second.get();

            GeneratorRoute route;
            route.module = candidate;
            route.objId = objIt->first;
            route.inside = true;
            soundtable::Connection tmpConn{
                edge.from_module_id,
                edge.from_port_name,
                edge.to_module_id,
                edge.to_port_name,
                edge.is_hardlink};
            route.connectionKey = makeConnectionKey(tmpConn);
            route.connectionMuted = isConnectionMuted(tmpConn);
            routes.push_back(std::move(route));
        }

        // A muted, inactive or unavailable downstream connection must
        // never turn into a direct-to-master fallback.
        if (routes.empty()) {
            if (!(serialRendering || directSource)) {
                continue;
            }
            routes.emplace_back();
        }

        const auto* oscModule =
            dynamic_cast<const soundtable::OscillatorModule*>(module);

        const float freqParam = module->GetParameterOrDefault(
            "freq", module->default_parameter_value("freq"));
        const double frequency =
            module->base_frequency_hz() +
            module->frequency_range_hz() * static_cast<double>(freqParam);

        const float baseLevel = module->base_level();
        const float levelRange = module->level_range();

        int waveformIndex = module->current_mode_index();

        for (const auto& route : routes) {
            const auto* downstreamModule = route.module;
            const bool downstreamInside = route.inside;

            const auto& outputId =
                downstreamModule != nullptr ? downstreamModule->id() : module->id();
            const bool outputIsTerminal = graph.routes_directly_to_master(outputId);
            const bool outputIsOpen = outputIsTerminal && masterIsOpen(outputId);
            const bool downstreamMutedToMaster =
                downstreamModule != nullptr && outputIsTerminal && !outputIsOpen;

            // Base gain comes from the module's own `gain`
            // parameter (white handle). For Oscillator modules, an
            // additional Sequencer-driven gain factor may further
            // reduce the effective level, but it can never raise it
            // above the user-set value.
            float userGainParam = module->GetParameterOrDefault(
                "gain", module->default_parameter_value("gain"));
            userGainParam = juce::jlimit(0.0F, 1.0F, userGainParam);
            float gainParam = userGainParam;

            if (downstreamModule != nullptr && downstreamInside) {
                // For most audio modules, let the downstream module's
                // gain control the chain level. Filters are treated
                // specially: their right-hand control represents
                // resonance (Q), not output volume, so it should not
                // affect the overall level used here.
                if (downstreamModule->type() !=
                    soundtable::ModuleType::kFilter) {
                    gainParam = downstreamModule->GetParameterOrDefault(
                        "gain", gainParam);
                }
            }

            // Apply Sequencer-driven gain only for Oscillator
            // generators when allowed. The Sequencer controls a
            // separate factor in [0,1] and the final effective gain
            // is the minimum of the white handle (user gain) and
            // this factor, so that external MIDI cannot push the
            // visible module volume above the user setting.
            if (oscModule != nullptr && sequencerControlsVolume_) {
                float seqGain = 1.0F;
                const auto it = oscillatorSequencerGain_.find(module->id());
                if (it != oscillatorSequencerGain_.end()) {
                    seqGain = juce::jlimit(0.0F, 1.0F, it->second);
                }
                const float cappedUserGain = userGainParam;
                gainParam = std::min(cappedUserGain, seqGain);
            }
            bool chainMuted = srcMuted || route.connectionMuted ||
                               downstreamMutedToMaster;

            const float extra = levelRange * gainParam;
            // Ensure that a gain parameter of 0.0 corresponds to true
            // silence, rather than the minimum base level.
            const float calculatedLevel =
                (gainParam <= 0.0F) ? 0.0F : (baseLevel + extra);

            // Check if this chain is being held for temporary mute
            // visualization. During hold, we still want to process
            // audio (for waveform capture) but with zero output level.
            const bool isBeingHeld = !serialRendering && activeConnectionHold_.has_value() &&
                                     ((activeConnectionHold_->is_object_line &&
                                       activeConnectionHold_->object_id ==
                                           objId) ||
                                      (!activeConnectionHold_->is_object_line &&
                                       !route.connectionKey.empty() &&
                                       route.connectionKey ==
                                           activeConnectionHold_
                                               ->connection_key));

            // Always allocate a voice per generator route (while
            // within the voice budget) so that the audio engine's
            // envelope can control the actual audible level,
            // including release/decay tails, even when the
            // instantaneous chain level or Sequencer-controlled
            // gain drop to zero.
            if (voiceIndex < AudioEngine::kMaxVoices) {
                voices[voiceIndex].frequency = frequency;
                // Output level: 0 if muted/held, otherwise normal
                // level.
                const float outputLevel =
                    (chainMuted || isBeingHeld)
                        ? 0.0F
                        : (calculatedLevel * globalVolumeGain);
                voices[voiceIndex].level = outputLevel;
                voices[voiceIndex].downstream = downstreamModule;
                voices[voiceIndex].feedEffects =
                    !route.connectionMuted && !isBeingHeld;
                voices[voiceIndex].mixToMaster = outputIsOpen &&
                    !route.connectionMuted && !isBeingHeld &&
                    !(downstreamModule != nullptr &&
                      downstreamModule->is<soundtable::DelayModule>());
                if (oscModule != nullptr) {
                    oscillatorVoiceRoutes_[static_cast<std::size_t>(
                        voiceIndex)] = {module->id(), sequencerControlsVolume_,
                                        baseLevel, levelRange, userGainParam,
                                        (chainMuted || isBeingHeld)
                                            ? 0.0F
                                            : globalVolumeGain};
                }
                voices[voiceIndex].waveform = waveformIndex;

#if !defined(NDEBUG)
                // Lightweight debug log to validate generator audio
                // state without flooding the log: only log the first
                // active generator per timer tick.
                if (!loggedGeneratorDebug) {
                    juce::String msg("[soundtable-core][audio-debug] gen=");
                    msg << module->id().c_str() << " freqHz="
                        << frequency << " level=" << calculatedLevel
                        << " out=" << outputLevel
                        << " muted=" << (chainMuted ? "1" : "0");
                    if (downstreamModule != nullptr && downstreamInside) {
                        msg << " downstream="
                            << downstreamModule->id().c_str();
                    } else {
                        msg << " downstream=none";
                    }
                    juce::Logger::writeToLog(msg);
                    loggedGeneratorDebug = true;
                }
#endif  // !defined(NDEBUG)

                const int assignedVoice = voiceIndex;
                if (serialRendering) {
                    serialVoices[static_cast<std::size_t>(assignedVoice)] = module->id();
                }
                ++voiceIndex;

                // Configure optional per-voice filter when the
                // generator feeds a FilterModule. The filter cutoff is
                // controlled by the filter module's own `freq`
                // parameter (left bar), and resonance by its `q`
                // parameter (right bar). For now we always use the
                // low-pass mode, but other modes are implemented in
                // the audio engine for future use.
                int filterMode = 0;
                double filterCutoffHz = 0.0;
                float filterQ = 0.7071F;

                if (downstreamModule != nullptr && downstreamInside &&
                    downstreamModule->type() ==
                        soundtable::ModuleType::kFilter) {
                    const auto* filterModule =
                        dynamic_cast<const soundtable::FilterModule*>(
                            downstreamModule);

                    float filterFreqParam =
                        downstreamModule->GetParameterOrDefault(
                            "freq",
                            downstreamModule->default_parameter_value(
                                "freq"));
                    // Frequency controls are modelled as normalised
                    // parameters in [0,1]. Some .rtp patches may
                    // contain legacy values outside that range; if
                    // used directly, the base+range mapping would
                    // yield extremely high cutoffs (≈186 kHz) that
                    // make the filter effectively transparent. Clamp
                    // the value here so the cutoff stays in the
                    // expected range.
                    filterFreqParam =
                        juce::jlimit(0.0F, 1.0F, filterFreqParam);
                    const double fb =
                        downstreamModule->base_frequency_hz();
                    const double fr =
                        downstreamModule->frequency_range_hz();
                    filterCutoffHz = fb +
                                     fr *
                                         static_cast<double>(
                                             filterFreqParam);

                    const float qParam =
                        downstreamModule->GetParameterOrDefault(
                            "q", downstreamModule->default_parameter_value(
                                      "q"));
                    const float minQ = 0.5F;
                    const float maxQ = 10.0F;
                    filterQ = minQ + (maxQ - minQ) * qParam;
                    // Map FilterModule::Mode to AudioEngine filter
                    // mode.
                    if (filterModule != nullptr) {
                        const auto& mode = filterModule->current_mode();
                        filterMode = mode->id;
                    } else {
                        // Default to low-pass if we do not know the
                        // mode.
                        filterMode = 1;
                    }
                }

                audioEngine_.setVoiceFilter(assignedVoice, filterMode,
                                            filterCutoffHz, filterQ);
                audioEngine_.setVoiceWaveform(assignedVoice,
                                              waveformIndex);

                if (oscModule != nullptr) {
                    const auto& env = oscModule->envelope();

                    const EnvelopeAnalysis analysis =
                        analyseEnvelope(env);

                    // For backwards compatibility with existing
                    // patches, preserve the previous behaviour of
                    // `release`: when the .rtp defines a
                    // release>0, use it directly; otherwise fall
                    // back to `decay` as the effective release.
                    const float effectiveReleaseMs =
                        (env.release > 0.0F) ? env.release : env.decay;

                    // When a clear sustain plateau is detected,
                    // treat the envelope as an ADSR gated by the
                    // lifetime of the Oscillator (duration=0).
                    // Otherwise, honour `env.duration` to keep the
                    // original one-shot behaviour (as in the default
                    // Oscillator saw in default.rtp).
                    const float durationMsToUse =
                        analysis.hasSustainPlateau ? 0.0F
                                                    : env.duration;

                    audioEngine_.setVoiceEnvelope(
                        assignedVoice, env.attack, env.decay,
                        durationMsToUse, effectiveReleaseMs,
                        analysis.sustainLevel);

                    // Publish the sub-oscillator state alongside the
                    // envelope so the audio thread layers the extra
                    // oscillators on this voice.
                    static_assert(
                        soundtable::OscillatorModule::kMaxSubOscillators ==
                        AudioEngine::SubOscillatorControls::
                            kMaxSubOscillators);
                    AudioEngine::SubOscillatorControls subControls;
                    for (int sub = 0;
                         sub < AudioEngine::SubOscillatorControls::
                                   kMaxSubOscillators;
                         ++sub) {
                        subControls.waveform[static_cast<std::size_t>(sub)] =
                            oscModule->sub_waveform(sub);
                        subControls.amplitude[static_cast<std::size_t>(sub)] =
                            oscModule->sub_amplitude(sub);
                        subControls.detune[static_cast<std::size_t>(sub)] =
                            oscModule->sub_detune(sub);
                        subControls.transpose[static_cast<std::size_t>(sub)] =
                            oscModule->sub_transpose(sub);
                    }
                    subControls.tonality = oscModule->sub_tonalizer();
                    audioEngine_.setVoiceSubOscillators(assignedVoice,
                                                        subControls);
                }

                // Mark generator and, when present, its downstream
                // module as visually active so the paint layer can
                // render waveforms on those paths. For visuals
                // consider only mutes at source or on the direct
                // connection; a mute on the downstream module's radial
                // (e.g. Filter→Master) should still allow Osc→Filter
                // to display a waveform even though the chain is
                // silent at the master.
                const bool visualChainMuted =
                    srcMuted || route.connectionMuted;
                if (!visualChainMuted) {
                    modulesWithActiveAudio_.insert(module->id());
                    moduleVoiceIndex_[module->id()] = assignedVoice;
                    if (downstreamModule != nullptr && downstreamInside &&
                        !route.connectionMuted) {
                        modulesWithActiveAudio_.insert(
                            downstreamModule->id());
                        moduleVoiceIndex_[downstreamModule->id()] =
                            assignedVoice;
                    }
                }
            }
        }
    }

    // Apply per-voice state to the AudioEngine. Any voices beyond the
    // active count are explicitly silenced so that oscillators removed
    // from the scene stop producing sound.
    for (int v = 0; v < AudioEngine::kMaxVoices; ++v) {
        if (v < voiceIndex) {
            audioEngine_.setVoice(v, voices[v].frequency, voices[v].level,
                                  voices[v].mixToMaster);
        } else {
            audioEngine_.setVoice(v, 0.0, 0.0F, false);
        }
    }
    audioEngine_.publishSerialRouting(std::move(serialPlan),
        serialRendering ? std::move(serialStages) : AudioEngine::SerialStages{},
        std::move(serialVoices));

    // Synchronise the per-connection visual source map with the
    // current Scene, modules and module→voice mapping. This allows
    // the paint layer to query a single abstraction per connection
    // (pre/post voice or Sampleplay) instead of reimplementing
    // routing heuristics based on module types.
    updateConnectionVisualSources();

    auto populateDelayTargetConfig =
        [&](const DelaySelection& selection,
            AudioEngine::DelayTargetConfig& config) {
            config = {};
            config.keepFxAlive = selection.active;
            if (!selection.active) {
                return false;
            }

            if (!sampleplayFilterModuleId.empty()) {
                config.includeSampleplayBus =
                    selection.voiceModuleIdSet.contains(sampleplayFilterModuleId);
            } else if (!mixSampleplayToMaster) {
                config.includeSampleplayBus = !selection.sampleplayModuleIds.empty();
            }
            config.includeFilteredLoopBus =
                selection.voiceModuleIdSet.contains(loopFilterModuleId);

            for (int v = 0; v < voiceIndex && v < 32; ++v) {
                const auto* downstream = voices[v].downstream;
                if (voices[v].feedEffects && downstream != nullptr &&
                    (selection.effectModuleIds.contains(downstream->id()) ||
                     selection.voiceModuleIdSet.contains(downstream->id()))) {
                    config.voiceMask |= (1u << static_cast<unsigned int>(v));
                }
            }

            for (const auto& loopId : selection.loopModuleIds) {
                if (config.loopTargetCount >=
                    AudioEngine::DelayTargetConfig::kMaxLoopTargets) {
                    break;
                }

                config.loopHashes[config.loopTargetCount] =
                    soundtable::HashModuleId(loopId);
                ++config.loopTargetCount;
            }

            return config.includeSampleplayBus || config.includeFilteredLoopBus ||
                     config.voiceMask != 0 ||
                     config.loopTargetCount > 0 || config.applyToGlobalMix;
        };

    auto applyDelayBusFromSelection =
        [&](int mode, const DelaySelection& selection) {
            AudioEngine::DelayTargetConfig targetConfig;
            const bool hasTargets =
                populateDelayTargetConfig(selection, targetConfig);

            if (!selection.active && !hasTargets) {
                audioEngine_.setDelayFxParams(
                    mode, 0.0F, 0.0F, 0.0F, 0.0F, targetConfig);
                return;
            }

            if (mode == 1) {
                audioEngine_.setDelayFxParams(
                    1, selection.delayParam,
                    selection.feedback,
                    /*reverbAmount=*/0.0F,
                    selection.wetGain,
                    targetConfig);
            } else {
                audioEngine_.setDelayFxParams(
                    2,
                    /*delayNormalised=*/0.0F,
                    /*feedback=*/0.0F,
                    selection.reverbAmount,
                    selection.wetGain,
                    targetConfig);
            }
        };

    applyDelayBusFromSelection(1, delaySelectionFeedback);
    applyDelayBusFromSelection(2, delaySelectionReverb);
}
