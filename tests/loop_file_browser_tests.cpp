#include "MainComponent_LoopFileBrowser.h"
#include "core/AudioModules.h"

#include <cassert>

int main()
{
    const juce::ScopedJuceInitialiser_GUI gui;
    const juce::TemporaryFile sampleRoot;
    const auto& root = sampleRoot.getFile();
    const auto folder = root.getChildFile("Folder");
    const auto nestedSample = folder.getChildFile("Nested.wav");
    const auto firstSample = root.getChildFile("First.wav");
    assert(folder.createDirectory().wasOk());
    assert(nestedSample.replaceWithText("test fixture"));
    assert(firstSample.replaceWithText("test fixture"));

    soundtable::LoopModule module("24");
    module.mutable_loops().resize(1);
    LoopFileBrowser::StateMap states;
    LoopFileBrowser::ListMap lists;
    int loads = 0;
    int clears = 0;
    LoopFileBrowser browser(states, lists, root, [] {}, [](const auto&) {},
        [&module](const auto&) { return &module; },
        [&loads](const auto&, int, const auto&, float, std::string*) {
            ++loads;
            return true;
        },
        [&clears](const auto&, int) { ++clears; },
        [](const auto&, int) { return 4; });

    auto* list = browser.listFor(module.id(), module);
    list->setSize(102, 102);
    assert(list->getNumItems() == 3);
    assert(list->getSelectedIndex() == 0);

    // Slot changes update the highlight without rebuilding the list.
    auto& state = states.at(module.id());
    state.nextDirectoryCheck = std::chrono::steady_clock::time_point::max();
    assert(root.getChildFile("Second.wav").replaceWithText("test fixture"));
    module.mutable_loops()[0].filename = "First.wav";
    assert(browser.listFor(module.id(), module) == list);
    assert(list->getSelectedIndex() == 2);
    assert(list->getNumItems() == 3);
    assert(loads == 0);
    module.SetParameter("sample", 0.25F);
    (void)browser.listFor(module.id(), module);
    assert(list->getSelectedIndex() == 0);

    // Do not change row indices while interacting, then pick up file changes.
    state.directoryModifiedAt = std::filesystem::file_time_type::min();
    state.nextDirectoryCheck = {};
    (void)browser.listFor(module.id(), module, false);
    assert(list->getNumItems() == 3);
    (void)browser.listFor(module.id(), module);
    assert(list->getNumItems() == 4);

    list->handleClickAt(10.0F, 27.0F);
    assert(state.currentDir == folder);
    assert(list->getNumItems() == 3);
    assert(list->getItem(1)->text == "< Parent Folder");
    list->handleClickAt(10.0F, 45.0F);
    assert(loads == 1 && root.getChildFile(module.loops().at(1).filename) == nestedSample);
    assert(list->getSelectedIndex() == 2);
    list->handleClickAt(10.0F, 9.0F);
    assert(clears == 1 && module.loops().at(1).filename.empty());
    assert(list->getSelectedIndex() == 0);
    list->handleClickAt(10.0F, 27.0F);
    assert(state.currentDir == root);
    assert(list->getNumItems() == 4);
    assert(root.deleteRecursively());
}
