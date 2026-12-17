#pragma once

#include <map>
#include <optional>
#include <utility>
#include <vector>

#include <juce_gui_basics/juce_gui_basics.h>

namespace soundtable::ui {

class CameraPreferences final : public juce::Component {
public:
    CameraPreferences();
    void reload();
    void resized() override;
    static bool autostartEnabled();

    // Returns no arguments if the configured camera is unavailable.
    static std::optional<juce::StringArray> trackerArguments(juce::String& error);

private:
    using Resolution = std::pair<unsigned, unsigned>;
    using FrameRates = std::map<int, juce::String>;
    using Modes = std::map<Resolution, FrameRates>;

    struct Device {
        int index;
        juce::String identity;
        juce::String name;
    };

    static std::vector<Device> devices();
    static Modes modesFor(int index);
    void updateResolutions();
    void updateFrameRates();
    bool updateSelectedCamera(juce::XmlElement& config);
    void save();

    std::vector<Device> devices_;
    Modes modes_;
    std::vector<Resolution> resolutions_;
    juce::ComboBox camera_, resolution_, fps_;
    juce::Label cameraLabel_, resolutionLabel_, fpsLabel_, status_;
    juce::ToggleButton showViewer_{"Show camera preview window"};
    juce::ToggleButton flipHorizontal_{"Horizontal flip"};
    juce::ToggleButton flipVertical_{"Vertical flip"};
    juce::ToggleButton autostart_{"Autostart tracker when opening app"};
    juce::TextButton save_{"Save preferences"};
};

}  // namespace soundtable::ui
