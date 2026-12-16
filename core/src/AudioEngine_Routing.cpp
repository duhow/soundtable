#include "AudioEngine.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "core/AudioModules.h"
#include "core/SampleplaySynth.h"

namespace {
juce::Reverb::Parameters wetReverbParameters(const float amount) noexcept
{
    juce::Reverb::Parameters params;
    params.roomSize = 0.5F + 0.5F * amount;
    params.damping = 0.2F + 0.6F * amount;
    params.wetLevel = amount;
    params.dryLevel = 0.0F;
    return params;
}
} // namespace

struct AudioEngine::SerialNodeState {
    SerialNodeState(const SerialStage& config, const double rate, const std::size_t blockSize)
        : sampleRate(rate)
    {
        switch (config.kind) {
            case SerialStage::Kind::kFilter:
                filterLeft.prepare({rate, 1, 1});
                filterRight.prepare({rate, 1, 1});
                break;
            case SerialStage::Kind::kDelay:
                delay.resize(kMaxDelaySamples);
                break;
            case SerialStage::Kind::kReverb:
                reverb = std::make_unique<juce::Reverb>();
                // Reset JUCE's gain ramps to the wet-only targets
                // before this stage becomes visible to the callback.
                reverb->setParameters(wetReverbParameters(config.feedback));
                reverb->setSampleRate(rate);
                break;
            case SerialStage::Kind::kSampleplay:
                synth = std::make_unique<soundtable::SampleplaySynth>();
                synth->setSampleRate(rate);
                if (!config.soundfont.empty()) {
                    std::string error;
                    if (!synth->loadSoundfont(config.soundfont, &error)) {
                        juce::Logger::writeToLog("[soundtable-core] Routed Sampleplay: " +
                                                 juce::String(error));
                    }
                }
                sampleLeft.resize(blockSize);
                sampleRight.resize(blockSize);
                break;
            case SerialStage::Kind::kSource:
                break;
        }
    }

    static_assert(std::atomic<float>::is_always_lock_free);
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
    const double sampleRate;
    std::array<std::atomic<float>, kWaveformHistorySize> waveform{};
    std::atomic<std::uint64_t> written{};
    FilterControl filterControl;
    DspFilter filterLeft;
    DspFilter filterRight;
    std::vector<soundtable::StereoSample> delay;
    std::size_t cursor{};
    std::size_t delayLength{1};
    std::unique_ptr<juce::Reverb> reverb;
    std::unique_ptr<soundtable::SampleplaySynth> synth;
    std::vector<float> sampleLeft;
    std::vector<float> sampleRight;
    std::vector<soundtable::SampleplaySynth::TimedNoteOn> notes;
    bool synthActive{};
    SerialStage stage;
};

void AudioEngine::publishSerialRouting(soundtable::AudioRenderPlan plan,
                                        SerialStages stages, SerialVoices voices)
{
    const auto generation = serialDeviceGeneration_.load(std::memory_order_acquire);
    if (publishedSerialRouting_.plan == plan &&
        publishedSerialRouting_.stages == stages &&
        publishedSerialRouting_.voices == voices &&
        publishedSerialRouting_.deviceGeneration == generation) {
        renderSerialRouting_.collectRetired();
        return;
    }

    SerialRouting next;
    next.plan = std::move(plan);
    next.stages = std::move(stages);
    next.voices = std::move(voices);
    next.deviceGeneration = generation;
    next.voiceNodes.fill(-1);
    const auto rate = serialSampleRate_.load(std::memory_order_relaxed);
    const auto blockSize = serialBlockSize_.load(std::memory_order_relaxed);

    for (const auto& node : next.plan.nodes()) {
        const auto& config = next.stages.at(node.id);
        std::shared_ptr<SerialNodeState> state;
        const auto& previous = publishedSerialRouting_;
        if (previous.deviceGeneration == generation) {
            for (const auto& old : previous.plan.nodes()) {
                if (old.id == node.id && previous.stages.at(node.id).kind == config.kind &&
                    previous.stages.at(node.id).soundfont == config.soundfont) {
                    state = previous.nodes[old.index];
                    break;
                }
            }
        }
        if (!state) {
            state = std::make_shared<SerialNodeState>(config, rate, blockSize);
            if (state->synth) {
                state->notes.reserve(soundtable::SampleplaySynth::kMaxTimedNotes);
            }
        } else if (state->synth) {
            std::string error;
            (void)state->synth->serviceControlThread(&error);
        }
        next.indices.emplace(node.id, node.index);
        next.nodes.push_back(std::move(state));
        for (std::size_t i = 0; i < next.voices.size(); ++i) {
            if (next.voices[i] == node.id) {
                next.voiceNodes[i] = static_cast<int>(node.index);
            }
        }
    }

    publishedSerialRouting_ = next;
    renderSerialRouting_.publish(std::make_unique<SerialRouting>(std::move(next)));
}

bool AudioEngine::serialRoutingEnabled() const noexcept
{
    return !publishedSerialRouting_.nodes.empty();
}

bool AudioEngine::serialConnectionOpen(const std::string& from,
                                       const std::string& to) const noexcept
{
    const auto& routing = publishedSerialRouting_;
    const auto src = routing.indices.find(from);
    if (src == routing.indices.end()) {
        return false;
    }
    const auto& node = routing.plan.nodes()[src->second];
    if (to == soundtable::MASTER_OUTPUT_ID) {
        return node.toMaster;
    }
    const auto dest = routing.indices.find(to);
    return dest != routing.indices.end() &&
           (node.destinations & (std::uint64_t{1} << dest->second)) != 0;
}

bool AudioEngine::readSerialWaveform(const std::string& moduleId,
                                      float* dst, const int count) const
{
    const auto& plan = publishedSerialRouting_.plan;
    const auto it = std::find_if(plan.nodes().begin(), plan.nodes().end(),
        [&](const auto& node) { return node.id == moduleId; });
    if (it == plan.nodes().end() || count <= 0) {
        return false;
    }
    const auto& state = *publishedSerialRouting_.nodes[it->index];
    const auto end = state.written.load(std::memory_order_acquire);
    const auto window = static_cast<std::uint64_t>(
        std::clamp(state.sampleRate * 0.05, 1.0, static_cast<double>(kWaveformHistorySize / 2)));
    const auto start = end >= window ? end - window : 0;
    for (int i = 0; i < count; ++i) {
        const auto offset = static_cast<std::uint64_t>(i) * window /
                            static_cast<std::uint64_t>(count);
        dst[i] = start + offset < end
            ? state.waveform[(start + offset) % state.waveform.size()].load(
                std::memory_order_relaxed)
            : 0.0F;
    }
    const auto current = state.written.load(std::memory_order_acquire);
    if (current - start >= state.waveform.size()) {
        std::fill_n(dst, count, 0.0F);
    }
    return true;
}

void AudioEngine::prepareSerialBlock(SerialRouting& routing, const double bpm) noexcept
{
    constexpr std::array beats{1.0 / 32.0, 1.0 / 16.0, 1.0 / 8.0, 1.0 / 4.0,
                               3.0 / 8.0, 2.0 / 4.0, 1.0, 2.0};
    for (const auto& node : routing.plan.nodes()) {
        auto& state = *routing.nodes[node.index];
        const auto& published = routing.stages.at(node.id);
        // The SoundFont locator is control-thread metadata; never copy
        // its string (or allocate) in the audio callback.
        state.stage.kind = published.kind;
        state.stage.mode = published.mode;
        state.stage.frequency = published.frequency;
        state.stage.resonance = published.resonance;
        state.stage.time = published.time;
        state.stage.feedback = published.feedback;
        state.stage.gain = published.gain;
        const auto& config = state.stage;
        switch (config.kind) {
            case SerialStage::Kind::kFilter:
                state.filterControl.publish(config.mode, config.frequency, config.resonance);
                (void)state.filterControl.apply(state.sampleRate, state.filterLeft, &state.filterRight);
                break;
            case SerialStage::Kind::kDelay: {
                const float time = std::isfinite(config.time) ? config.time : 0.0F;
                const auto segment = static_cast<std::size_t>(std::clamp(
                    static_cast<int>(std::clamp(time, 0.0F, 1.0F) *
                                     static_cast<float>(beats.size())),
                    0, static_cast<int>(beats.size()) - 1));
                const auto seconds = std::max(0.01, beats[segment] * (bpm > 0.0 ? 60.0 / bpm : 0.5));
                state.delayLength = static_cast<std::size_t>(std::clamp(
                    std::round(seconds * state.sampleRate), 1.0,
                    static_cast<double>(state.delay.size() - 1)));
                break;
            }
            case SerialStage::Kind::kReverb:
                state.reverb->setParameters(wetReverbParameters(config.feedback));
                break;
            case SerialStage::Kind::kSampleplay:
                state.notes.clear();
                state.synthActive = state.synth->prepareBlock();
                break;
            case SerialStage::Kind::kSource:
                break;
        }
    }
}

void AudioEngine::queueSerialNote(SerialRouting& routing,
                                  const soundtable::SampleplaySequenceNote& note,
                                  const int offset) noexcept
{
    const auto found = routing.indices.find(note.targetId);
    if (found == routing.indices.end()) {
        return;
    }
    auto& state = *routing.nodes[found->second];
    if (state.synth == nullptr) {
        return;
    }
    const auto generation = state.synth->preparedFontGeneration();
    if (generation == 0) {
        return;
    }
    if (state.notes.size() >= soundtable::SampleplaySynth::kMaxTimedNotes) {
        sampleplayScheduleOverflow_.store(true, std::memory_order_relaxed);
        return;
    }
    state.notes.push_back({offset, note.bank, note.program, note.midiKey, note.velocity01, generation});
}

void AudioEngine::renderSerialSampleplay(SerialRouting& routing, const int numSamples) noexcept
{
    for (const auto& ptr : routing.nodes) {
        auto& state = *ptr;
        if (state.synth == nullptr) {
            continue;
        }
        const auto count = static_cast<std::size_t>(numSamples);
        if (count > state.sampleLeft.size()) {
            state.synthActive = false;
            continue;
        }
        std::fill_n(state.sampleLeft.begin(), count, 0.0F);
        std::fill_n(state.sampleRight.begin(), count, 0.0F);
        if (state.synthActive || !state.notes.empty()) {
            state.synthActive = true;
            state.synth->renderPreparedBlock(state.sampleLeft.data(), state.sampleRight.data(),
                                             numSamples, state.notes);
        }
    }
}

soundtable::StereoSample AudioEngine::renderSerialFrame(
    SerialRouting& state, soundtable::AudioRenderPlan::FrameScratch& scratch,
    soundtable::AudioRenderPlan::FrameScratch& dryScratch,
    soundtable::AudioRenderPlan::FrameScratch& sources,
    const std::array<float, kMaxVoices>& voiceSamples, const int index) noexcept
{
    for (std::size_t i = 0; i < voiceSamples.size(); ++i) {
        const int node = state.voiceNodes[i];
        if (node >= 0) {
            sources[static_cast<std::size_t>(node)] += {voiceSamples[i], voiceSamples[i]};
        }
    }
    return state.plan.render_frame(scratch, dryScratch,
        [&](const auto& node, soundtable::StereoSample sample, soundtable::StereoSample dry) {
            auto& dsp = *state.nodes[node.index];
            const auto& config = dsp.stage;
            sample += sources[node.index];
            switch (config.kind) {
                case SerialStage::Kind::kFilter:
                    return soundtable::StereoSample{
                        dsp.filterLeft.processSample(0, sample.left),
                        dsp.filterRight.processSample(0, sample.right)};
                case SerialStage::Kind::kDelay: {
                    const auto size = dsp.delay.size();
                    const auto past = dsp.delay[(dsp.cursor + size - dsp.delayLength) % size];
                    dsp.delay[dsp.cursor] = {sample.left + past.left * config.feedback,
                                             sample.right + past.right * config.feedback};
                    dsp.cursor = (dsp.cursor + 1) % size;
                    return soundtable::StereoSample{dry.left + past.left * config.gain,
                                                   dry.right + past.right * config.gain};
                }
                case SerialStage::Kind::kReverb:
                    dsp.reverb->processStereo(&sample.left, &sample.right, 1);
                    return soundtable::StereoSample{sample.left * config.gain, sample.right * config.gain};
                case SerialStage::Kind::kSampleplay:
                    if (dsp.synthActive) {
                        const auto i = static_cast<std::size_t>(index);
                        sample += {dsp.sampleLeft[i] * config.gain,
                                   dsp.sampleRight[i] * config.gain};
                    }
                    return sample;
                case SerialStage::Kind::kSource:
                    return sample;
            }
            return soundtable::StereoSample{};
        },
        [&](const auto& node, const soundtable::StereoSample sample) {
            auto& dsp = *state.nodes[node.index];
            const auto pos = dsp.written.load(std::memory_order_relaxed);
            const auto mono = std::abs(sample.left) >= std::abs(sample.right)
                            ? sample.left : sample.right;
            dsp.waveform[pos % dsp.waveform.size()].store(mono, std::memory_order_relaxed);
            dsp.written.store(pos + 1, std::memory_order_release);
        });
}
