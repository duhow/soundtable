#include "TableProject.h"

#include <cmath>
#include <numbers>
#include <utility>

#if defined(SOUNDTABLE_HAVE_LIBZIP)
#include <zip.h>
#endif

#include "core/AudioModules.h"

namespace soundtable::ui {
namespace {

std::unique_ptr<juce::XmlElement> parseProject(juce::String text)
{
    // Older Reactable exports append performances/recordings as siblings
    // of the patch. Parse the fragments under a temporary root.
    text = text.trimStart();
    if (text.startsWith("<?xml")) {
        text = text.fromFirstOccurrenceOf("?>", false, false);
    }
    auto document = juce::parseXML("<table-project>" + text + "</table-project>");
    if (document == nullptr || document->getChildByName("reactablepatch") == nullptr) {
        return nullptr;
    }
    return document;
}

juce::String childText(const juce::XmlElement* parent, const char* tag)
{
    return parent == nullptr ? juce::String()
                             : parent->getChildElementAllSubText(tag, {}).trim();
}

juce::String basename(const juce::String& path)
{
    return path.fromLastOccurrenceOf("/", false, false);
}

class ProjectAssets {
public:
    ProjectAssets(const juce::File& source, const juce::String& archiveEntry)
        : directory_(source.getParentDirectory()),
          stem_(archiveEntry.isEmpty() ? source.getFileNameWithoutExtension()
                                      : basename(archiveEntry).upToLastOccurrenceOf(".", false, false)),
          prefix_(archiveEntry.substring(0, archiveEntry.lastIndexOfChar('/') + 1))
    {
        if (archiveEntry.isNotEmpty()) {
            archive_ = std::make_unique<juce::ZipFile>(source);
        }
    }

    const juce::ZipFile::ZipEntry* findEntry(const juce::String& name) const
    {
        // Restrict lookup to the project folder rather than searching for
        // a matching basename anywhere in a multi-folder archive.
        for (const auto& candidate : {prefix_ + name,
                                      prefix_ + stem_ + "/" + name,
                                      prefix_ + stem_ + "/" + basename(name),
                                      prefix_ + basename(name), name}) {
            if (const auto* entry = archive_->getEntry(candidate, true)) {
                return entry;
            }
        }
        return nullptr;
    }

    juce::File findFile(const juce::String& name) const
    {
        for (const auto& candidate : {name, stem_ + "/" + basename(name), basename(name)}) {
            const auto file = directory_.getChildFile(candidate);
            if (file.isAChildOf(directory_) && file.existsAsFile()) {
                return file;
            }
        }
        return {};
    }

    bool contains(const juce::String& name) const
    {
        return name.isNotEmpty() &&
               (archive_ ? findEntry(name) != nullptr : findFile(name).existsAsFile());
    }

    juce::Image loadArtwork(const juce::String& name) const
    {
        // A declared image wins; otherwise try the usual same-name artwork.
        for (const auto& candidate : {name, stem_ + "-artwork.png", stem_ + ".png",
                                      stem_ + ".jpg", stem_ + ".jpeg"}) {
            if (candidate.isEmpty()) {
                continue;
            }
            if (archive_) {
                const auto* entry = findEntry(candidate);
                constexpr int maxArtworkBytes = 16 * 1024 * 1024;
                if (entry == nullptr || entry->uncompressedSize > maxArtworkBytes) {
                    continue;
                }
                const std::unique_ptr<juce::InputStream> input(archive_->createStreamForEntry(*entry));
                if (input != nullptr) {
                    if (auto image = juce::ImageFileFormat::loadFrom(*input); image.isValid()) {
                        return image;
                    }
                }
            } else if (auto image = juce::ImageFileFormat::loadFrom(findFile(candidate)); image.isValid()) {
                return image;
            }
        }
        return {};
    }

private:
    juce::File directory_;
    juce::String stem_;
    juce::String prefix_;
    std::unique_ptr<juce::ZipFile> archive_;
};

const juce::XmlElement* findSection(const juce::XmlElement& document,
                                   const juce::XmlElement& patch,
                                   const char* name)
{
    if (const auto* section = patch.getChildByName(name)) {
        return section;
    }
    return document.getChildByName(name);
}

template <typename Number>
juce::String joinNumbers(const std::vector<Number>& values)
{
    juce::StringArray text;
    for (const auto value : values) {
        text.add(juce::String(value));
    }
    return text.joinIntoString(",");
}

void updateModule(juce::XmlElement& tangible, const AudioModule& module)
{
    for (const auto& [name, value] : module.parameters()) {
        tangible.setAttribute(juce::String(name), static_cast<double>(value));
    }
    if (const auto* mode = module.current_mode();
        mode != nullptr && module.supported_modes().size() > 1) {
        tangible.setAttribute("subtype", juce::String(mode->type));
    }
    if (dynamic_cast<const OscillatorModule*>(&module) != nullptr &&
        module.parameters().contains("freq")) {
        const auto hz = module.base_frequency_hz() + module.frequency_range_hz() *
            module.GetParameterOrDefault("freq", 0.0F);
        if (hz > 0.0) {
            tangible.setAttribute("midifreq", 69.0 + 12.0 * std::log2(hz / 440.0));
        }
    }
    if (const auto* enveloped = dynamic_cast<const AudioModuleWithEnvelope*>(&module)) {
        const auto& envelope = enveloped->envelope();
        auto* node = tangible.getChildByName("envelope");
        if (node == nullptr) {
            node = tangible.createNewChildElement("envelope");
        }
        node->setAttribute("attack", envelope.attack);
        node->setAttribute("decay", envelope.decay);
        node->setAttribute("duration", envelope.duration);
        node->setAttribute("release", envelope.release);
        node->setAttribute("points_x", joinNumbers(envelope.points_x));
        node->setAttribute("points_y", joinNumbers(envelope.points_y));
    }
    if (const auto* loop = dynamic_cast<const LoopModule*>(&module)) {
        auto* node = tangible.getChildByName("loop");
        for (const auto& sample : loop->loops()) {
            if (node == nullptr) {
                node = tangible.createNewChildElement("loop");
            }
            node->setAttribute("order", sample.order);
            node->setAttribute("beats", sample.beats);
            node->setAttribute("filename", juce::String(sample.filename));
            node = node->getNextElementWithTagName("loop");
        }
    }
}

bool saveArchive(const juce::File& source, const juce::File& destination,
                 const std::string& entryName, const juce::String& text)
{
#if defined(SOUNDTABLE_HAVE_LIBZIP)
    juce::TemporaryFile temporary(destination);
    const auto& copy = temporary.getFile();
    if (!source.copyFileTo(copy)) {
        return false;
    }
    auto* archive = zip_open(copy.getFullPathName().toRawUTF8(), 0, nullptr);
    if (archive == nullptr) {
        return false;
    }
    const auto index = zip_name_locate(archive, entryName.c_str(), 0);
    auto* data = index < 0 ? nullptr : zip_source_buffer(
        archive, text.toRawUTF8(), text.getNumBytesAsUTF8(), 0);
    if (data == nullptr || zip_file_replace(archive, static_cast<zip_uint64_t>(index), data, 0) != 0) {
        if (data != nullptr) {
            zip_source_free(data);
        }
        zip_discard(archive);
        return false;
    }
    if (zip_close(archive) != 0) {
        zip_discard(archive);
        return false;
    }
    return temporary.overwriteTargetFileWithTemporary();
#else
    juce::ignoreUnused(source, destination, entryName, text);
    return false;
#endif
}

}  // namespace

void TableProject::load(const juce::File& source, const juce::File& patchFile,
                        const std::string& archiveEntry,
                        const ReactablePatchMetadata& metadata)
{
    source_ = source;
    archiveEntry_ = archiveEntry;
    document_ = parseProject(patchFile.loadFileAsString());
    const auto* patch = document_ != nullptr ? document_->getChildByName("reactablepatch") : nullptr;
    const auto* details = patch != nullptr ? patch->getChildByName("details") : nullptr;

    title = childText(details, "title");
    if (title.isEmpty()) {
        title = juce::String(metadata.patch_name).trim();
    }
    if (title.isEmpty()) {
        title = source.getFileNameWithoutExtension();
    }
    juce::StringArray authors;
    if (const auto* list = details != nullptr ? details->getChildByName("authors") : nullptr) {
        for (const auto* item : list->getChildWithTagNameIterator("author")) {
            if (auto name = item->getAllSubText().trim(); name.isNotEmpty()) {
                authors.add(name);
            }
        }
    }
    author = authors.isEmpty() ? juce::String(metadata.author_name).trim()
                               : authors.joinIntoString(", ");
    description = childText(details, "description");
    tags = childText(details, "tags");

    const ProjectAssets assets(source, juce::String(archiveEntry));
    artwork = assets.loadArtwork(childText(details, "artwork"));
    performances.clear();
    recordings.clear();
    if (patch == nullptr) {
        return;
    }
    if (const auto* list = findSection(*document_, *patch, "performances")) {
        for (const auto* item : list->getChildWithTagNameIterator("performance")) {
            const auto name = item->getStringAttribute("name").trim();
            const auto label = item->getStringAttribute("description").trim();
            if (name.isNotEmpty()) {
                performances.add(label.isEmpty() ? basename(name)
                                                 : label + "  -  " + basename(name));
            }
        }
    }
    if (const auto* list = findSection(*document_, *patch, "recordings")) {
        for (const auto* item : list->getChildWithTagNameIterator("recording")) {
            const auto name = item->getStringAttribute("name").trim();
            if (assets.contains(name)) {
                recordings.addIfNotAlreadyThere(basename(name));
            }
        }
    }
}

void TableProject::loadDemo()
{
    title = "Demo table";
    document_ = parseProject(R"(<reactablepatch><tangibles>
        <tangible type="Output" id="-1"/>
        <tangible type="Oscillator" id="1"/>
        <tangible type="Filter" id="2"/>
        </tangibles><details><title>Demo table</title></details></reactablepatch>)");
}

void TableProject::createNew(Scene& scene, float bpm)
{
    *this = TableProject{};
    scene = Scene{};
    document_ = parseProject("<reactablepatch><tangibles/></reactablepatch>");
    auto* tangibles = document_->getChildByName("reactablepatch")->getChildByName("tangibles");

    // Keep the standard fiducial IDs without importing any patch state.
    constexpr std::pair<int, const char*> inventory[] = {
        {-1, "Output"}, {0, "Tonalizer"}, {1, "Volume"}, {2, "Tempo"},
        {3, "Accelerometer"}, {4, "LFO"}, {5, "Sequencer"}, {6, "Sequencer"},
        {8, "Filter"}, {9, "Filter"}, {10, "Delay"}, {11, "Delay"},
        {12, "Modulator"}, {14, "WaveShaper"}, {20, "Input"},
        {24, "Loop"}, {29, "Loop"}, {34, "Loop"}, {39, "Loop"},
        {46, "Oscillator"}, {47, "Oscillator"}, {48, "Sampleplay"}, {49, "Sampleplay"},
    };
    for (const auto& [id, type] : inventory) {
        const auto moduleId = std::to_string(id);
        auto module = CreateModuleWithDefaults(type, moduleId);
        if (module == nullptr) {
            continue;
        }
        if (dynamic_cast<TempoModule*>(module.get()) != nullptr) {
            module->SetParameter("tempo", bpm);
        }

        const bool docked = moduleId != MASTER_OUTPUT_ID;
        auto* tangible = tangibles->createNewChildElement("tangible");
        tangible->setAttribute("id", id);
        tangible->setAttribute("type", type);
        tangible->setAttribute("docked", docked ? 1 : 0);
        tangible->setAttribute("color", juce::String::toHexString(module->colour_argb()).substring(2));
        (void)scene.AddModule(std::move(module));
        scene.UpsertObject(ObjectInstance(id, moduleId, 0.0F, 0.0F, 0.0F, docked));
    }
}

void TableProject::clear()
{
    title.clear();
    author.clear();
    description.clear();
    tags.clear();
    artwork = {};
    performances.clear();
    recordings.clear();
}

juce::File TableProject::suggestedSaveFile() const
{
    const auto directory = source_.existsAsFile() ? source_.getParentDirectory()
        : juce::File::getSpecialLocation(juce::File::userDocumentsDirectory);
    juce::String name;
    if (source_.existsAsFile()) {
        name = source_.getFileNameWithoutExtension();
    } else if (title.isNotEmpty()) {
        name = title;
    } else {
        name = "New table";
    }
    return directory.getChildFile(name + " - copy" + (archiveEntry_.empty() ? ".rtp" : ".rtz"));
}

bool TableProject::save(const juce::File& destination, const Scene& scene,
                        bool masterMuted,
                        const std::function<bool(const Connection&)>& isMuted) const
{
    if (!canSave()) {
        return false;
    }
    juce::XmlElement document(*document_);
    auto* patch = document.getChildByName("reactablepatch");
    if (auto* tangibles = patch->getChildByName("tangibles")) {
        std::unordered_map<std::string, const ObjectInstance*> objects;
        for (const auto& entry : scene.objects()) {
            objects.emplace(entry.second.logical_id(), &entry.second);
        }
        for (auto* tangible : tangibles->getChildWithTagNameIterator("tangible")) {
            const auto id = tangible->getStringAttribute("id").toStdString();
            if (const auto it = objects.find(id); it != objects.end()) {
                const auto& object = *it->second;
                tangible->setAttribute("x", object.x());
                tangible->setAttribute("y", object.y());
                tangible->setAttribute("angle", object.angle_radians() * (180.0 / std::numbers::pi));
                tangible->setAttribute("docked", object.docked() ? 1 : 0);
            }
            if (const auto* module = scene.FindModule(id)) {
                updateModule(*tangible, *module);
                tangible->deleteAllChildElementsWithTagName("hardlink");
                for (const auto& connection : scene.connections()) {
                    if (connection.is_hardlink && connection.from_module_id == id) {
                        auto* link = tangible->createNewChildElement("hardlink");
                        link->setAttribute("to", juce::String(connection.to_module_id));
                        link->setAttribute("muted", isMuted(connection) ? 1 : 0);
                    }
                }
            }
            if (tangible->getStringAttribute("type") == "Output") {
                tangible->setAttribute("muted", masterMuted ? 1 : 0);
            }
        }
    }

    juce::String text = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    for (const auto* section : document.getChildIterator()) {
        text += section->toString(juce::XmlElement::TextFormat().withoutHeader());
        text += "\n";
    }
    if (!archiveEntry_.empty()) {
        return saveArchive(source_, destination, archiveEntry_, text);
    }
    return destination.replaceWithText(text);
}

}  // namespace soundtable::ui
