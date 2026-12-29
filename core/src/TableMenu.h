#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

#include "CameraPreferences.h"
#include "TableProject.h"

namespace soundtable::ui {

class TableMenu final : public juce::Component {
public:
    explicit TableMenu(const TableProject& project);
    void show();
    void setStatus(const juce::String& text);
    void setCameraTrackerAction(const juce::String& text, bool enabled = true);
    void dismissIfOutside(juce::Point<int> position);
    void paint(juce::Graphics& graphics) override;
    void resized() override;
    void mouseDown(const juce::MouseEvent& event) override;
    bool keyPressed(const juce::KeyPress& key) override;

    std::function<void()> onClose;
    std::function<void()> onNewTable;
    std::function<void()> onSave;
    std::function<void()> onCameraTracker;
    std::function<void()> onRemoveObjects;

private:
    enum class Page { details, preview, performances, recordings, cameraPreferences };
    struct Overview final : juce::Component {
        void paint(juce::Graphics& graphics) override;

        juce::Image artwork;
        juce::Rectangle<int> artworkBounds;
        juce::TextLayout metadata;
        juce::Rectangle<float> metadataBounds;
        juce::Rectangle<int> trackerSeparatorBounds;
    };

    void setPage(Page page);
    void closeOrGoBack();
    int layoutOverview(int width);

    const TableProject& project_;
    Page page_{Page::details};
    juce::Rectangle<int> panel_;
    juce::Rectangle<int> artworkBounds_;
    juce::Label heading_;
    juce::Label author_;
    juce::Label status_;
    Overview overview_;
    juce::Viewport overviewViewport_;
    juce::TextEditor list_;
    CameraPreferences cameraPreferences_;
    juce::TextButton back_{"Back"};
    juce::TextButton preview_{"Open table preview"};
    juce::TextButton newTable_{"New table"};
    juce::TextButton save_{"Save table"};
    juce::TextButton performances_{"List performances"};
    juce::TextButton recordings_{"Audio recordings"};
    juce::TextButton remove_{"Remove all objects"};
    juce::TextButton cameraSettings_{"Camera preferences"};
    juce::TextButton cameraTracker_{"Open camera tracker"};
};

}  // namespace soundtable::ui
