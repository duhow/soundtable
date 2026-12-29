#pragma once

#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <juce_gui_basics/juce_gui_basics.h>

#include "MainComponent_TextScroll.h"

namespace soundtable {
class LoopModule;
}  // namespace soundtable

// Lightweight per-module file browser helper for Loop modules. It
// owns the directory traversal state and drives a TextScrollList with
// entries representing clear/parent/directory/file rows.
class LoopFileBrowser {
public:
    enum class EntryKind {
        kClearSample = 0,
        kParentFolder,
        kDirectory,
        kFile,
    };

    struct Entry {
        EntryKind kind{EntryKind::kFile};
        juce::File file;  // For directories, parent folder and files.
    };

    struct State {
        juce::File rootDir;      // com.reactable/Samples
        juce::File currentDir;   // Directory currently listed.
        juce::File listedDir;
        std::filesystem::file_time_type directoryModifiedAt{};
        std::chrono::steady_clock::time_point nextDirectoryCheck{};
        std::string selectedFilename;
        std::vector<Entry> entries;
        bool initialised{false};
    };

    using StateMap =
        std::unordered_map<std::string, State>;

    using ListMap = std::unordered_map<
        std::string,
        std::unique_ptr<soundtable::ui::TextScrollList>>;

    LoopFileBrowser(StateMap& stateMap,
                    ListMap& listMap,
                    juce::File samplesRootDir,
                    std::function<void()> repaintCallback,
                    std::function<void(const std::string&)> markLabelActive,
                    std::function<soundtable::LoopModule*(const std::string&)>
                        findLoopModule,
                    std::function<bool(const std::string& moduleId,
                                       int slotIndex,
                                       const std::string& fullPath,
                                       float beats,
                                       std::string* error)>
                        loadSampleFn,
                    std::function<void(const std::string& moduleId, int slotIndex)>
                        clearSampleFn,
                    std::function<int(const std::string& moduleId,
                                       int slotIndex)>
                        queryBeatsFn);

    // Keep the listing cached independently of the active sample slot.
    [[nodiscard]] soundtable::ui::TextScrollList*
    listFor(const std::string& moduleId, const soundtable::LoopModule& loopModule,
            bool allowDirectoryRefresh = true);

private:
    static int computeSlotIndexFromSampleParam(float sampleParam);
    static void rebuildEntries(State& state, soundtable::ui::TextScrollList& list);
    static void syncSelection(State& state, soundtable::ui::TextScrollList& list,
                              const soundtable::LoopModule& loopModule, bool force);
    void handleSelectionChanged(const std::string& moduleId,
                                int rowIndex);

    StateMap& stateMap_;
    ListMap& listMap_;
    juce::File samplesRootDir_;
    std::function<void()> repaintCallback_;
    std::function<void(const std::string&)> markLabelActive_;
    std::function<soundtable::LoopModule*(const std::string&)> findLoopModule_;
    std::function<bool(const std::string& moduleId,
                       int slotIndex,
                       const std::string& fullPath,
                       float beats,
                       std::string* error)>
        loadSampleFn_;
    std::function<void(const std::string& moduleId, int slotIndex)>
        clearSampleFn_;
    std::function<int(const std::string& moduleId, int slotIndex)>
        queryBeatsFn_;
};
