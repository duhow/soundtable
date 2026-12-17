#include "CameraPreferences.h"
#include "ResourceManager.h"

#include <algorithm>
#include <cmath>
#include <limits>

#if JUCE_LINUX
#include <cerrno>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace soundtable::ui {
namespace {

constexpr int kDefaultId = 1;
constexpr int kFirstValueId = 2;
constexpr auto kSettingsTag = "settings";
constexpr auto kCameraTag = "camera";

juce::File settingsFile()
{
    const auto& directory = ResourceManager::getInstance().getResourceDir();
    return juce::File(juce::String(directory)).getChildFile("settings.xml");
}

std::unique_ptr<juce::XmlElement> loadCameraSettings()
{
    const auto settings = juce::XmlDocument::parse(settingsFile().loadFileAsString());
    if (settings && settings->hasTagName(kSettingsTag)) {
        if (const auto* camera = settings->getChildByName(kCameraTag)) {
            return std::make_unique<juce::XmlElement>(*camera);
        }
    }

    return nullptr;
}

juce::String resolutionText(const std::pair<unsigned, unsigned>& size)
{
    return juce::String(size.first) + "x" + juce::String(size.second);
}

#if JUCE_LINUX
struct CameraFd {
    explicit CameraFd(const juce::String& path)
        : fd(::open(path.toRawUTF8(), O_RDONLY | O_NONBLOCK | O_CLOEXEC)) {}
    ~CameraFd() { if (fd >= 0) ::close(fd); }
    CameraFd(const CameraFd&) = delete;
    CameraFd& operator=(const CameraFd&) = delete;

    template <typename T>
    bool query(unsigned long request, T& data) const
    {
        if (fd < 0) return false;
        int result;
        do {
            result = ::ioctl(fd, request, &data);
        } while (result < 0 && errno == EINTR);
        return result == 0;
    }
    const int fd;
};

unsigned captureType(const v4l2_capability& capabilities)
{
    const auto flags = (capabilities.capabilities & V4L2_CAP_DEVICE_CAPS) != 0
                           ? capabilities.device_caps : capabilities.capabilities;
    if ((flags & V4L2_CAP_VIDEO_CAPTURE) != 0) return V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if ((flags & V4L2_CAP_VIDEO_CAPTURE_MPLANE) != 0) return V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    return 0;
}

juce::String stableIdentity(const juce::File& node)
{
    for (const auto* directory : {"/dev/v4l/by-id", "/dev/v4l/by-path"}) {
        for (const auto& alias : juce::File(directory).findChildFiles(juce::File::findFiles, false)) {
            if (alias.getLinkedTarget() == node) return alias.getFullPathName();
        }
    }
    return node.getFullPathName();
}

bool acceptsFormat(int index, unsigned width, unsigned height, const juce::String& format)
{
    // Formats the tracker cannot explicitly request are checked by enumeration only.
    if (format.isEmpty()) return true;

    CameraFd camera("/dev/video" + juce::String(index));
    v4l2_capability capabilities{};
    if (!camera.query(VIDIOC_QUERYCAP, capabilities)) return false;
    v4l2_format request{};
    request.type = captureType(capabilities);
    if (request.type == 0) return false;
    const unsigned fourcc = format == "mjpg" ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
    const auto tryFormat = [&](auto& pixels) {
        pixels.width = width;
        pixels.height = height;
        pixels.pixelformat = fourcc;
        pixels.field = V4L2_FIELD_ANY;
        // TRY_FMT is optional; the advertised mode is the fallback.
        return !camera.query(VIDIOC_TRY_FMT, request) ||
               (pixels.width == width && pixels.height == height && pixels.pixelformat == fourcc);
    };
    if (request.type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
        request.fmt.pix_mp = {};
        return tryFormat(request.fmt.pix_mp);
    }
    return tryFormat(request.fmt.pix);
}
#endif

}  // namespace

std::vector<CameraPreferences::Device> CameraPreferences::devices()
{
    std::vector<Device> result;
#if JUCE_LINUX
    for (const auto& node : juce::File("/dev").findChildFiles(juce::File::findFiles, false, "video*")) {
        const auto suffix = node.getFileName().substring(5);
        if (suffix.isEmpty() || !suffix.containsOnly("0123456789")) continue;
        CameraFd camera(node.getFullPathName());
        v4l2_capability capabilities{};
        if (!camera.query(VIDIOC_QUERYCAP, capabilities) || captureType(capabilities) == 0) continue;

        const auto name = juce::String::fromUTF8(reinterpret_cast<const char*>(capabilities.card),
                                                 sizeof(capabilities.card));
        result.push_back({suffix.getIntValue(), stableIdentity(node), name + " (" + node.getFileName() + ")"});
    }
    std::ranges::sort(result, {}, &Device::index);
#endif
    return result;
}

CameraPreferences::Modes CameraPreferences::modesFor([[maybe_unused]] int index)
{
    Modes result;
#if JUCE_LINUX
    CameraFd camera("/dev/video" + juce::String(index));
    v4l2_capability capabilities{};
    if (!camera.query(VIDIOC_QUERYCAP, capabilities)) return result;
    const auto type = captureType(capabilities);
    if (type == 0) return result;

    v4l2_fmtdesc format{};
    format.type = type;
    for (; camera.query(VIDIOC_ENUM_FMT, format); ++format.index) {
        const bool mjpeg = format.pixelformat == V4L2_PIX_FMT_MJPEG;
        const juce::String formatArg = mjpeg ? "mjpg" : format.pixelformat == V4L2_PIX_FMT_YUYV ? "yuyv" : "";
        const auto addMode = [&](unsigned width, unsigned height) {
            auto& rates = result[{width, height}];
            const auto addRate = [&](int rate) {
                const auto [it, inserted] = rates.try_emplace(rate, formatArg);
                if (!inserted && (mjpeg || it->second.isEmpty())) it->second = formatArg;
            };
            addRate(0);
            const auto addInterval = [&](const v4l2_fract& interval) {
                if (interval.numerator == 0) return;
                const auto fps = static_cast<double>(interval.denominator) / interval.numerator;
                // The tracker accepts whole FPS values, including nominal rates like 29.97 -> 30.
                const auto nominal = std::round(fps);
                if (nominal >= 1 && nominal < std::numeric_limits<int>::max() - kFirstValueId &&
                    std::abs(nominal - fps) < 0.1) {
                    addRate(static_cast<int>(nominal));
                }
            };
            v4l2_frmivalenum interval{};
            interval.pixel_format = format.pixelformat;
            interval.width = width;
            interval.height = height;
            for (; camera.query(VIDIOC_ENUM_FRAMEINTERVALS, interval); ++interval.index) {
                if (interval.type == V4L2_FRMIVAL_TYPE_DISCRETE) {
                    addInterval(interval.discrete);
                } else {
                    addInterval(interval.stepwise.min);
                    addInterval(interval.stepwise.max);
                    break;
                }
            }
        };
        v4l2_frmsizeenum size{};
        size.pixel_format = format.pixelformat;
        for (; camera.query(VIDIOC_ENUM_FRAMESIZES, size); ++size.index) {
            if (size.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
                addMode(size.discrete.width, size.discrete.height);
            } else {
                addMode(size.stepwise.min_width, size.stepwise.min_height);
                addMode(size.stepwise.max_width, size.stepwise.max_height);
                break;
            }
        }
    }
#endif
    return result;
}

CameraPreferences::CameraPreferences()
{
    const auto addField = [this](juce::Label& label, juce::ComboBox& field, const char* text) {
        label.setText(text, juce::dontSendNotification);
        field.setTitle(text);
        addAndMakeVisible(label);
        addAndMakeVisible(field);
    };
    addField(cameraLabel_, camera_, "Camera");
    addField(resolutionLabel_, resolution_, "Resolution");
    addField(fpsLabel_, fps_, "Frame rate");
    addAndMakeVisible(showViewer_);
    addAndMakeVisible(flipHorizontal_);
    addAndMakeVisible(flipVertical_);
    addAndMakeVisible(autostart_);
    addAndMakeVisible(save_);
    addAndMakeVisible(status_);
    camera_.setTextWhenNothingSelected("Select a camera");
    camera_.setTextWhenNoChoicesAvailable("No capture devices found");
    camera_.onChange = [this] { updateResolutions(); };
    resolution_.onChange = [this] { updateFrameRates(); };
    save_.onClick = [this] { save(); };
}

void CameraPreferences::reload()
{
    devices_ = devices();
    const auto config = loadCameraSettings();
    showViewer_.setToggleState(!config || config->getBoolAttribute("showViewer", true),
                               juce::dontSendNotification);
    flipHorizontal_.setToggleState(config && config->getBoolAttribute("flipHorizontal"),
                                   juce::dontSendNotification);
    flipVertical_.setToggleState(config && config->getBoolAttribute("flipVertical"),
                                 juce::dontSendNotification);
    autostart_.setToggleState(config && config->getBoolAttribute("autostart"),
                              juce::dontSendNotification);
    const auto savedDevice = config ? config->getStringAttribute("device") : juce::String();
    camera_.clear(juce::dontSendNotification);
    int selected = !devices_.empty() && savedDevice.isEmpty() ? 1 : 0;
    for (const auto& device : devices_) {
        const int id = camera_.getNumItems() + 1;
        camera_.addItem(device.name, id);
        if (device.identity == savedDevice) selected = id;
    }
    camera_.setSelectedId(selected, juce::dontSendNotification);
    updateResolutions();
    if (config && selected != 0) {
        const auto wanted = config->getStringAttribute("resolution");
        for (std::size_t i = 0; i < resolutions_.size(); ++i) {
            if (resolutionText(resolutions_[i]) == wanted) {
                resolution_.setSelectedId(kFirstValueId + static_cast<int>(i), juce::dontSendNotification);
                break;
            }
        }
        updateFrameRates();
        const int savedRate = config->getIntAttribute("fps");
        if (savedRate > 0 && savedRate < std::numeric_limits<int>::max() - kFirstValueId &&
            fps_.indexOfItemId(savedRate + kFirstValueId) >= 0) {
            fps_.setSelectedId(savedRate + kFirstValueId, juce::dontSendNotification);
        }
    }
    status_.setText(devices_.empty() ? "No accessible capture cameras found."
                        : selected == 0 ? "Saved camera is unavailable. Select another camera." : "",
                    juce::dontSendNotification);
}

void CameraPreferences::updateResolutions()
{
    const int selected = camera_.getSelectedId();
    modes_ = selected > 0 ? modesFor(devices_[static_cast<std::size_t>(selected - 1)].index) : Modes{};
    resolutions_.clear();
    resolution_.clear(juce::dontSendNotification);
    resolution_.addItem("Camera default", kDefaultId);
    for (const auto& [size, rates] : modes_) {
        resolution_.addItem(resolutionText(size), kFirstValueId + static_cast<int>(resolutions_.size()));
        resolutions_.push_back(size);
    }
    resolution_.setEnabled(!resolutions_.empty());
    resolution_.setSelectedId(kDefaultId, juce::dontSendNotification);
    updateFrameRates();
    status_.setText({}, juce::dontSendNotification);
}

void CameraPreferences::updateFrameRates()
{
    fps_.clear(juce::dontSendNotification);
    fps_.addItem("Camera default", kDefaultId);
    const int selected = resolution_.getSelectedId();
    if (selected >= kFirstValueId) {
        const auto& rates = modes_.at(resolutions_[static_cast<std::size_t>(selected - kFirstValueId)]);
        for (const auto& [rate, format] : rates) {
            if (rate > 0) fps_.addItem(juce::String(rate) + " FPS", rate + kFirstValueId);
        }
    }
    fps_.setEnabled(fps_.getNumItems() > 1);
    fps_.setSelectedId(kDefaultId, juce::dontSendNotification);
    status_.setText({}, juce::dontSendNotification);
}

bool CameraPreferences::updateSelectedCamera(juce::XmlElement& config)
{
    const int selected = camera_.getSelectedId();
    // Allow changing startup and display preferences with the saved camera unplugged.
    if (selected <= 0) return true;

    const auto& device = devices_[static_cast<std::size_t>(selected - 1)];
    const auto available = devices();
    const auto current = std::ranges::find(available, device.identity, &Device::identity);
    if (current == available.end()) {
        status_.setText("Camera is unavailable. Reopen preferences to refresh.",
                        juce::dontSendNotification);
        return false;
    }

    config.setAttribute("device", device.identity);
    config.setAttribute("resolution", juce::String());
    config.setAttribute("fps", 0);
    config.setAttribute("format", juce::String());
    const int sizeId = resolution_.getSelectedId();
    if (sizeId >= kFirstValueId) {
        const auto& size = resolutions_[static_cast<std::size_t>(sizeId - kFirstValueId)];
        const int rate = std::max(0, fps_.getSelectedId() - kFirstValueId);
        const auto verifiedModes = modesFor(current->index);
        const auto mode = verifiedModes.find(size);
        if (mode == verifiedModes.end() || !mode->second.contains(rate)) {
            status_.setText("This resolution and frame rate are not supported.",
                            juce::dontSendNotification);
            return false;
        }
        const auto& format = mode->second.at(rate);
#if JUCE_LINUX
        if (!acceptsFormat(current->index, size.first, size.second, format)) {
            status_.setText("The camera rejected this resolution and format.",
                            juce::dontSendNotification);
            return false;
        }
#endif
        config.setAttribute("resolution", resolutionText(size));
        config.setAttribute("fps", rate);
        config.setAttribute("format", format);
    }
    return true;
}

void CameraPreferences::save()
{
    const auto file = settingsFile();
    auto settings = file.exists() ? juce::XmlDocument::parse(file.loadFileAsString())
                                  : std::make_unique<juce::XmlElement>(kSettingsTag);
    if (!settings || !settings->hasTagName(kSettingsTag)) {
        status_.setText("Could not read settings.xml. No preferences were changed.",
                        juce::dontSendNotification);
        return;
    }

    auto* config = settings->getChildByName(kCameraTag);
    if (config == nullptr) config = settings->createNewChildElement(kCameraTag);
    if (!updateSelectedCamera(*config)) return;
    config->setAttribute("showViewer", showViewer_.getToggleState() ? 1 : 0);
    config->setAttribute("flipHorizontal", flipHorizontal_.getToggleState() ? 1 : 0);
    config->setAttribute("flipVertical", flipVertical_.getToggleState() ? 1 : 0);
    config->setAttribute("autostart", autostart_.getToggleState() ? 1 : 0);
    const bool saved = file.getParentDirectory().createDirectory().wasOk() && settings->writeTo(file);
    status_.setText(saved ? "Saved. Applies the next time you open the tracker."
                          : "Could not save camera preferences.", juce::dontSendNotification);
}

bool CameraPreferences::autostartEnabled()
{
    const auto config = loadCameraSettings();
    return config && config->getBoolAttribute("autostart");
}

std::optional<juce::StringArray> CameraPreferences::trackerArguments(juce::String& error)
{
    const auto config = loadCameraSettings();
    const auto saved = config ? config->getStringAttribute("device") : juce::String();
    const auto available = devices();
    const auto device = std::ranges::find_if(available, [&](const Device& candidate) {
        return saved.isEmpty() || candidate.identity == saved;
    });
    if (device == available.end()) {
        error = saved.isEmpty() ? "No camera found." : "Saved camera is unavailable.";
        return std::nullopt;
    }
    juce::StringArray args{"--camera", juce::String(device->index)};
    if (!config || config->getBoolAttribute("showViewer", true)) args.add("--viewer");
    if (config) {
        if (config->getBoolAttribute("flipHorizontal")) args.add("--flip-horizontal");
        if (config->getBoolAttribute("flipVertical")) args.add("--flip-vertical");
        const auto resolution = config->getStringAttribute("resolution");
        const auto format = config->getStringAttribute("format");
        const int rate = config->getIntAttribute("fps");
        if (resolution.isNotEmpty()) args.addArray({"--resolution", resolution});
        if (format == "mjpg" || format == "yuyv") args.addArray({"--camera-format", format});
        if (rate > 0) args.addArray({"--fps", juce::String(rate)});
    }
    return args;
}

void CameraPreferences::resized()
{
    auto area = getLocalBounds();
    const auto row = [&area](juce::Label& label, juce::ComboBox& field) {
        auto bounds = area.removeFromTop(34);
        label.setBounds(bounds.removeFromLeft(100));
        field.setBounds(bounds);
        area.removeFromTop(8);
    };
    row(cameraLabel_, camera_);
    row(resolutionLabel_, resolution_);
    row(fpsLabel_, fps_);
    showViewer_.setBounds(area.removeFromTop(30));
    flipHorizontal_.setBounds(area.removeFromTop(30));
    flipVertical_.setBounds(area.removeFromTop(30));
    autostart_.setBounds(area.removeFromTop(30));
    area.removeFromTop(8);
    save_.setBounds(area.removeFromTop(34).withWidth(150));
    status_.setBounds(area.removeFromTop(32));
}

}  // namespace soundtable::ui
