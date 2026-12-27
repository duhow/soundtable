#include "core/Voices.h"

#include <algorithm>

namespace soundtable {

Voices::Voices(const int maxVoices, const int historySize) noexcept
    : maxVoices_(maxVoices > 0 ? maxVoices : 0),
      historySize_(historySize > 0 ? historySize : 0),
      writeIndices_(static_cast<std::size_t>(
          maxVoices_ > 0 ? maxVoices_ : 0)),
      buffer_(static_cast<std::size_t>(
          maxVoices_) * static_cast<std::size_t>(historySize_))
{
}

void Voices::setSampleRate(const double sampleRate) noexcept
{
    const double sr = (sampleRate > 0.0) ? sampleRate : 44100.0;
    sampleRate_.store(sr, std::memory_order_relaxed);
}

void Voices::reset() noexcept
{
    for (auto& sample : buffer_) {
        sample.store(0.0F, std::memory_order_relaxed);
    }
    for (int v = 0; v < maxVoices_; ++v) {
        writeIndices_[static_cast<std::size_t>(v)].store(
            0, std::memory_order_release);
    }
}

void Voices::writeSamples(const VoiceId voice,
                          const float* mono,
                          const int numSamples) noexcept
{
    if (mono == nullptr || numSamples <= 0 ||
        voice < 0 || voice >= maxVoices_ ||
        historySize_ <= 0 || buffer_.empty()) {
        return;
    }

    const auto historySize = static_cast<std::size_t>(historySize_);
    const auto voiceIdx = static_cast<std::size_t>(voice);
    auto& writeIndex = writeIndices_[voiceIdx];
    const auto baseWrite = writeIndex.load(std::memory_order_relaxed);
    const std::size_t voiceOffset = voiceIdx * historySize;
    auto localIndex = static_cast<std::size_t>(baseWrite % historySize);

    for (int i = 0; i < numSamples; ++i) {
        buffer_[voiceOffset + localIndex].store(mono[i], std::memory_order_relaxed);
        if (++localIndex == historySize) {
            localIndex = 0;
        }
    }
    writeIndex.store(baseWrite + static_cast<std::uint64_t>(numSamples),
                     std::memory_order_release);
}

void Voices::getSnapshot(const VoiceId voice,
                         float* dst,
                         const int numPoints,
                         double windowSeconds) const noexcept
{
    if (dst == nullptr || numPoints <= 0 ||
        voice < 0 || voice >= maxVoices_ ||
        historySize_ <= 0 || buffer_.empty()) {
        return;
    }

    const int historySize = historySize_;
    const std::size_t voiceIdx =
        static_cast<std::size_t>(voice);
    const auto writeIdx = writeIndices_[voiceIdx].load(std::memory_order_acquire);
    const int availableSamples = static_cast<int>(
        std::min(writeIdx, static_cast<std::uint64_t>(historySize)));

    if (availableSamples <= 0) {
        std::fill(dst, dst + numPoints, 0.0F);
        return;
    }

    double window = windowSeconds;
    if (window <= 0.0) {
        window = 0.05;  // ~50 ms default.
    }

    const double sr = sampleRate_.load(std::memory_order_relaxed);
    const double srSafe = (sr > 0.0) ? sr : 44100.0;

    int windowSamples = static_cast<int>(window * srSafe);
    windowSamples = std::max(1, std::min(windowSamples, availableSamples));

    const int startIndex = static_cast<int>(
        (writeIdx - static_cast<std::uint64_t>(windowSamples)) %
        static_cast<std::uint64_t>(historySize));

    const int points = std::min(numPoints, windowSamples);
    const float denom = static_cast<float>(
        std::max(points - 1, 1));

    const std::size_t voiceOffset =
        static_cast<std::size_t>(voice) *
        static_cast<std::size_t>(historySize);

    for (int i = 0; i < points; ++i) {
        const float t = static_cast<float>(i) / denom;
        const int offset = static_cast<int>(
            t * static_cast<float>(windowSamples - 1));
        const int localIndex =
            (startIndex + offset + historySize) % historySize;
        const std::size_t idx = voiceOffset +
                                static_cast<std::size_t>(localIndex);
        dst[i] = buffer_[idx].load(std::memory_order_relaxed);
    }

    // Pad with the last value when the requested resolution is
    // higher than the available history.
    for (int i = points; i < numPoints; ++i) {
        dst[i] = dst[points - 1];
    }
}

}  // namespace soundtable
