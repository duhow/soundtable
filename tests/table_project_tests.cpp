#include "TableProject.h"
#include "core/ReactableRtzLoader.h"

#include <algorithm>
#include <cassert>
#include <filesystem>

namespace {

const juce::String kPatch = R"(<?xml version="1.0" encoding="UTF-8"?>
<reactablepatch>
  <tangibles>
    <tangible type="Output" id="-1" />
    <tangible type="Oscillator" id="1" x="0.2" y="0.2" amp="0.5" />
    <tangible type="Filter" id="0" x="0.4" y="0.4" />
  </tangibles>
  <details>
    <title>Rhythm &amp; Bass</title>
    <authors><author>Alice</author><author>Bob</author></authors>
    <description>A &lt; B</description>
    <tags>live, demo</tags>
    <artwork>Demo/cover.png</artwork>
  </details>
</reactablepatch>
<performances><performance name="Set.rtperf" description="Live set" /></performances>
<recordings><recording name="Mix.wav" /><recording name="Missing.wav" /></recordings>
)";

void checkSavedScene(const soundtable::Scene& scene,
                     const soundtable::ReactablePatchMetadata& metadata)
{
    assert(metadata.master_muted);
    const auto& oscillator = scene.objects().at(1);
    assert(oscillator.docked());
    assert(oscillator.x() == 0.25F);
    assert(!scene.objects().at(-1).docked());
    assert(scene.FindModule("1")->GetParameterOrDefault("amp", 0.0F) == 0.75F);
    assert(std::any_of(scene.connections().begin(), scene.connections().end(),
        [](const soundtable::Connection& connection) {
            return connection.from_module_id == "1" && connection.to_module_id == "0" &&
                   connection.is_hardlink && connection.muted;
        }));
}

void checkNewTable(const juce::File& dir)
{
    soundtable::Scene scene;
    soundtable::ui::TableProject project;
    project.loadDemo();
    project.createNew(scene, 120.0F);

    assert(project.title.isEmpty());
    assert(project.canSave());
    const auto checkEmptyScene = [](const soundtable::Scene& table) {
        assert(std::none_of(table.connections().begin(), table.connections().end(),
            [](const auto& connection) { return connection.is_hardlink; }));
        assert(table.modules().size() == 23);
        assert(table.objects().size() == table.modules().size());
        assert(!table.objects().at(-1).docked());
        assert(std::all_of(table.objects().begin(), table.objects().end(),
            [](const auto& entry) { return entry.first == -1 || entry.second.docked(); }));
        assert(table.FindModule("2")->GetParameterOrDefault("tempo", 0.0F) == 120.0F);
    };
    assert(scene.connections().empty());
    checkEmptyScene(scene);

    const auto output = dir.getChildFile("New table.rtp");
    assert(project.save(output, scene, false, [](const auto&) { return false; }));
    soundtable::Scene restored;
    assert(soundtable::LoadReactablePatchFromFile(output.getFullPathName().toStdString(),
                                                  restored, nullptr, nullptr));
    checkEmptyScene(restored);
}

#if defined(SOUNDTABLE_HAVE_LIBZIP)
void checkArchive(const juce::File& dir, const soundtable::Scene& scene)
{
    const auto source = dir.getChildFile("Demo.rtz");
    const auto output = dir.getChildFile("Copy.rtz");
    const auto patch = dir.getChildFile("Demo.rtp");
    const auto artwork = dir.getChildFile("Demo/cover.png");
    {
        juce::ZipFile::Builder zip;
        zip.addFile(patch, 0, "Demo/Demo.rtp");
        zip.addFile(artwork, 0, "Demo/Demo/cover.png");
        zip.addFile(dir.getChildFile("Mix.wav"), 0, "Demo/Demo/Mix.wav");
        zip.addFile(dir.getChildFile("Mix.wav"), 0, "Demo/Demo/sample.wav");
        zip.addFile(dir.getChildFile("Mix.wav"), 0, "Demo/Set.rtperf");
        auto stream = source.createOutputStream();
        assert(stream != nullptr && zip.writeToStream(*stream, nullptr));
    }

    const auto root = dir.getChildFile("content");
    soundtable::Scene imported;
    soundtable::ReactablePatchMetadata metadata;
    std::string entry;
    assert(soundtable::LoadReactableSessionFromRtz(source.getFullPathName().toStdString(),
        root.getFullPathName().toStdString(), imported, &metadata, nullptr, &entry));
    assert(entry == "Demo/Demo.rtp");
    const auto extracted = root.getChildFile("Sessions").getChildFile(juce::String(entry));
    soundtable::ui::TableProject project;
    project.load(source, extracted, entry, metadata);
    assert(project.artwork.isValid());
    assert(project.recordings.size() == 1 && project.recordings[0] == "Mix.wav");
    assert(project.save(output, scene, true, [](const auto&) { return true; }));
    assert(extracted.loadFileAsString() == kPatch);

    juce::ZipFile saved(output);
    assert(saved.getNumEntries() == 5);
    assert(saved.getEntry("Demo/Demo/sample.wav") != nullptr);
    assert(saved.getEntry("Demo/Set.rtperf") != nullptr);
    soundtable::Scene restored;
    assert(soundtable::LoadReactableSessionFromRtz(output.getFullPathName().toStdString(),
        root.getFullPathName().toStdString(), restored, &metadata, nullptr));
    checkSavedScene(restored, metadata);
}

void checkArchiveContainment(const juce::File& dir)
{
    const auto root = dir.getChildFile("contained");
    assert(root.createDirectory().wasOk());
    const auto patch = dir.getChildFile("Demo.rtp");
    const auto mix = dir.getChildFile("Mix.wav");

    {
        const auto rtz = dir.getChildFile("Unsafe.rtz");
        {
            juce::ZipFile::Builder zip;
            zip.addFile(patch, 0, "../Evil.rtp");
            auto stream = rtz.createOutputStream();
            assert(stream != nullptr && zip.writeToStream(*stream, nullptr));
        }
        soundtable::Scene scene;
        soundtable::ReactablePatchMetadata metadata;
        std::string error;
        assert(!soundtable::LoadReactableSessionFromRtz(
            rtz.getFullPathName().toStdString(),
            root.getFullPathName().toStdString(), scene, &metadata, &error,
            nullptr));
        assert(!root.getChildFile("Evil.rtp").exists());
    }

    {
        const std::filesystem::path rootFs =
            root.getFullPathName().toStdString();
        std::filesystem::create_directories(rootFs / "Samples");
        std::filesystem::create_directory_symlink(rootFs,
                                                  rootFs / "Samples" / "link");

        const auto rtz = dir.getChildFile("UnsafeSamples.rtz");
        {
            juce::ZipFile::Builder zip;
            zip.addFile(patch, 0, "Demo.rtp");
            zip.addFile(mix, 0, "Demo/keep.wav");
            zip.addFile(mix, 0, "Demo/../../escape.wav");
            zip.addFile(mix, 0, "Demo/link/through.wav");
            auto stream = rtz.createOutputStream();
            assert(stream != nullptr && zip.writeToStream(*stream, nullptr));
        }
        soundtable::Scene scene;
        soundtable::ReactablePatchMetadata metadata;
        std::string error;
        assert(soundtable::LoadReactableSessionFromRtz(
            rtz.getFullPathName().toStdString(),
            root.getFullPathName().toStdString(), scene, &metadata, &error,
            nullptr));
        assert(root.getChildFile("Sessions").getChildFile("Demo.rtp")
                   .existsAsFile());
        assert(root.getChildFile("Samples").getChildFile("keep.wav")
                   .existsAsFile());
        assert(!dir.getChildFile("escape.wav").exists());
        assert(!std::filesystem::exists(rootFs / "through.wav"));

        const auto sessionsText = (rootFs / "Sessions").string();
        const auto samplesText = (rootFs / "Samples").string();
        for (const auto& entry :
             std::filesystem::recursive_directory_iterator(rootFs)) {
            const auto text = entry.path().string();
            assert(text.rfind(sessionsText, 0U) == 0U ||
                   text.rfind(samplesText, 0U) == 0U);
        }
    }
}
#endif

}  // namespace

int main()
{
    const juce::TemporaryFile temporary;
    const auto& dir = temporary.getFile();
    assert(dir.createDirectory().wasOk());
    checkNewTable(dir);
    const auto source = dir.getChildFile("Demo.rtp");
    assert(source.replaceWithText(kPatch, false, false, "\n"));
    assert(dir.getChildFile("Mix.wav").replaceWithText("recording fixture"));
    const auto artwork = dir.getChildFile("Demo/cover.png");
    assert(artwork.getParentDirectory().createDirectory().wasOk());
    {
        auto stream = artwork.createOutputStream();
        const juce::Image image(juce::Image::RGB, 16, 16, true);
        assert(stream != nullptr && juce::PNGImageFormat().writeImageToStream(image, *stream));
    }

    soundtable::Scene scene;
    soundtable::ReactablePatchMetadata metadata;
    assert(soundtable::LoadReactablePatchFromFile(source.getFullPathName().toStdString(),
                                                  scene, &metadata, nullptr));
    soundtable::ui::TableProject project;
    project.load(source, source, {}, metadata);
    assert(project.title == "Rhythm & Bass");
    assert(project.author == "Alice, Bob");
    assert(project.description == "A < B");
    assert(project.tags == "live, demo");
    assert(project.artwork.isValid());
    assert(project.performances.size() == 1 && project.performances[0].contains("Live set"));
    assert(project.recordings.size() == 1 && project.recordings[0] == "Mix.wav");

    scene.UpsertObject(soundtable::ObjectInstance(1, "1", 0.25F, 0.5F, 1.0F));
    const auto geometry = scene.geometry_revision();
    assert(scene.DockObject(1));
    assert(scene.geometry_revision() > geometry);
    assert(!scene.DockObject(1));
    scene.SetModuleParameter("1", "amp", 0.75F);
    assert(scene.ToggleHardlink({.from_module_id = "1", .from_port_name = "out",
                                 .to_module_id = "0", .to_port_name = "in"}));
    const auto output = project.suggestedSaveFile();
    assert(project.save(output, scene, true, [](const auto&) { return true; }));
    assert(source.loadFileAsString() == kPatch);

    soundtable::Scene restored;
    assert(soundtable::LoadReactablePatchFromFile(output.getFullPathName().toStdString(),
                                                  restored, &metadata, nullptr));
    checkSavedScene(restored, metadata);
    project.load(output, output, {}, metadata);
    assert(project.performances.size() == 1);
    assert(project.recordings.size() == 1);
#if defined(SOUNDTABLE_HAVE_LIBZIP)
    checkArchive(dir, scene);
    checkArchiveContainment(dir);
#endif
    return 0;
}
