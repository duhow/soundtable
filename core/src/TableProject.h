#pragma once

#include <juce_graphics/juce_graphics.h>

#include "core/ReactableRtpLoader.h"

namespace soundtable::ui {

// Keeps the source document so saving does not discard unsupported RTP
// elements or replace an RTZ's bundled media with references.
class TableProject {
public:
    void load(const juce::File& source, const juce::File& patchFile,
              const std::string& archiveEntry,
              const ReactablePatchMetadata& metadata);
    void loadDemo();
    void createNew(Scene& scene, float bpm);

    // Resets the project metadata to the empty defaults of a new
    // table. The source document is kept so saving stays available.
    void clear();

    [[nodiscard]] juce::File suggestedSaveFile() const;
    [[nodiscard]] bool canSave() const { return document_ != nullptr; }
    [[nodiscard]] bool save(const juce::File& destination, const Scene& scene,
                            bool masterMuted,
                            const std::function<bool(const Connection&)>& isMuted) const;

    juce::String title;
    juce::String author;
    juce::String description;
    juce::String tags;
    juce::Image artwork;
    juce::StringArray performances;
    juce::StringArray recordings;

private:
    juce::File source_;
    std::string archiveEntry_;
    std::unique_ptr<juce::XmlElement> document_;
};

}  // namespace soundtable::ui
