#include "TableMenu.h"

#include <cmath>

namespace soundtable::ui {

namespace {
constexpr int kPanelPadding = 14;
constexpr int kOverviewWidth = 280;
constexpr int kDetailWidth = 560;
constexpr int kRowGap = 6;
const juce::Colour kMutedText(0xffb3bfd3);
const juce::Colour kSeparatorColour(0xff303950);
}

TableMenu::TableMenu(const TableProject& project) : project_(project)
{
    setWantsKeyboardFocus(true);
    for (auto* label : {&heading_, &author_, &status_}) {
        addAndMakeVisible(*label);
        label->setInterceptsMouseClicks(false, false);
        label->setBorderSize({});
    }
    heading_.setFont(juce::FontOptions(24.0F, juce::Font::bold));
    author_.setColour(juce::Label::textColourId, kMutedText);
    status_.setColour(juce::Label::textColourId, kMutedText);

    addAndMakeVisible(overviewViewport_);
    overviewViewport_.setViewedComponent(&overview_, false);
    overviewViewport_.setScrollBarsShown(true, false);

    addAndMakeVisible(list_);
    list_.setMultiLine(true, true);
    list_.setReadOnly(true);
    list_.setScrollbarsShown(true);
    list_.setFont(juce::FontOptions(16.0F));
    list_.setColour(juce::TextEditor::backgroundColourId, juce::Colour(0xff101521));
    list_.setColour(juce::TextEditor::outlineColourId, kSeparatorColour);
    list_.onEscapeKey = [this] { closeOrGoBack(); };

    for (auto* button : {&back_, &preview_, &newTable_, &save_, &performances_, &recordings_, &remove_,
                         &cameraSettings_, &cameraTracker_}) {
        button->setColour(juce::TextButton::buttonColourId, juce::Colour(0xff2a3851));
        button->setColour(juce::TextButton::textColourOffId, juce::Colours::white);
    }
    addAndMakeVisible(back_);
    addChildComponent(cameraPreferences_);
    for (auto* button : {&preview_, &newTable_, &save_, &performances_, &recordings_, &remove_,
                         &cameraSettings_, &cameraTracker_}) {
        overview_.addAndMakeVisible(*button);
    }
    back_.onClick = [this] { closeOrGoBack(); };
    preview_.onClick = [this] { setPage(Page::preview); };
    newTable_.onClick = [this] { if (onNewTable) onNewTable(); };
    performances_.onClick = [this] { setPage(Page::performances); };
    recordings_.onClick = [this] { setPage(Page::recordings); };
    save_.onClick = [this] { if (onSave) onSave(); };
    cameraSettings_.onClick = [this] { setPage(Page::cameraPreferences); };
    cameraTracker_.onClick = [this] { if (onCameraTracker) onCameraTracker(); };
    remove_.onClick = [this] { if (onRemoveObjects) onRemoveObjects(); };
}

void TableMenu::show()
{
    setStatus({});
    setPage(Page::details);
    setVisible(true);
    grabKeyboardFocus();
}

void TableMenu::setStatus(const juce::String& text)
{
    status_.setText(text, juce::dontSendNotification);
    status_.setVisible(page_ == Page::details && text.isNotEmpty());
    resized();
}

void TableMenu::setCameraTrackerAction(const juce::String& text, bool enabled)
{
    cameraTracker_.setButtonText(text);
    cameraTracker_.setEnabled(enabled);
}

void TableMenu::setPage(Page page)
{
    page_ = page;
    const bool overview = page == Page::details;
    back_.setVisible(!overview);
    author_.setVisible(overview && project_.author.isNotEmpty());
    status_.setVisible(overview && status_.getText().isNotEmpty());
    overviewViewport_.setVisible(overview);
    overview_.artwork = project_.artwork;
    preview_.setVisible(project_.artwork.isValid());
    save_.setEnabled(project_.canSave());
    recordings_.setVisible(!project_.recordings.isEmpty());
    cameraTracker_.setVisible(static_cast<bool>(onCameraTracker));
    cameraSettings_.setVisible(cameraTracker_.isVisible());
    cameraPreferences_.setVisible(page == Page::cameraPreferences);
    list_.setVisible(page == Page::performances || page == Page::recordings);

    juce::String heading;
    juce::String body;
    switch (page) {
    case Page::details:
        heading = project_.title;
        author_.setText("by " + project_.author, juce::dontSendNotification);
        break;
    case Page::preview:
        heading = "Table preview";
        break;
    case Page::performances:
        heading = "Performances";
        body = project_.performances.isEmpty() ? "No performances in this project."
                                               : project_.performances.joinIntoString("\n\n");
        break;
    case Page::recordings:
        heading = "Audio recordings";
        body = project_.recordings.joinIntoString("\n\n");
        break;
    case Page::cameraPreferences:
        heading = "Camera preferences";
        cameraPreferences_.reload();
        break;
    }
    heading_.setText(heading, juce::dontSendNotification);
    list_.setText(body, false);
    list_.moveCaretToTop(false);
    resized();
    overviewViewport_.setViewPosition(0, 0);
    if (isShowing()) {
        grabKeyboardFocus();
    }
    repaint();
}

void TableMenu::closeOrGoBack()
{
    if (page_ != Page::details) {
        setPage(Page::details);
    } else if (onClose) {
        onClose();
    }
}

bool TableMenu::keyPressed(const juce::KeyPress& key)
{
    if (key == juce::KeyPress::escapeKey) {
        closeOrGoBack();
        return true;
    }
    return false;
}

void TableMenu::mouseDown(const juce::MouseEvent& event)
{
    dismissIfOutside(event.getPosition());
}

void TableMenu::dismissIfOutside(juce::Point<int> position)
{
    if (!panel_.contains(position) && onClose) {
        onClose();
    }
}

int TableMenu::layoutOverview(int width)
{
    int y = 0;
    overview_.artworkBounds = {};
    overview_.metadataBounds = {};
    overview_.trackerSeparatorBounds = {};

    if (preview_.isVisible()) {
        const int size = juce::jmin(90, width);
        overview_.artworkBounds = {(width - size) / 2, y, size, size};
        y += size + kRowGap;
        preview_.setBounds(0, y, width, 34);
        y += 34 + kRowGap;
    }

    juce::AttributedString metadata;
    const auto appendSection = [&metadata](const juce::String& title, const juce::String& value) {
        if (value.isEmpty()) {
            return;
        }
        const juce::Font regular(juce::FontOptions(15.0F));
        if (metadata.getText().isNotEmpty()) {
            metadata.append("\n\n", regular, kMutedText);
        }
        metadata.append(title + "\n", juce::FontOptions(15.0F, juce::Font::bold), kMutedText);
        metadata.append(value, regular, juce::Colours::white);
    };
    appendSection("Description", project_.description);
    auto tags = juce::StringArray::fromTokens(project_.tags, ",", {});
    tags.trim();
    tags.removeEmptyStrings();
    appendSection("Tags", tags.joinIntoString(", "));
    if (metadata.getText().isNotEmpty() && width > 0) {
        overview_.metadata.createLayout(metadata, static_cast<float>(width));
        const float height = std::ceil(overview_.metadata.getHeight());
        overview_.metadataBounds = {0.0F, static_cast<float>(y), static_cast<float>(width), height};
        y += static_cast<int>(height) + 10;
    }

    for (auto* button : {&newTable_, &save_, &performances_, &recordings_, &remove_}) {
        if (button->isVisible()) {
            button->setBounds(0, y, width, 34);
            y += 34 + kRowGap;
        }
    }
    if (cameraTracker_.isVisible()) {
        overview_.trackerSeparatorBounds = {0, y, width, 1};
        y += 1 + kRowGap;
        cameraSettings_.setBounds(0, y, width, 34);
        y += 34 + kRowGap;
        cameraTracker_.setBounds(0, y, width, 34);
        y += 34 + kRowGap;
    }
    return y - kRowGap;
}

void TableMenu::resized()
{
    const auto available = getLocalBounds().withTrimmedTop(58).reduced(12);
    const bool overview = page_ == Page::details;
    panel_ = available.withWidth(juce::jmin(overview ? kOverviewWidth : kDetailWidth,
                                           available.getWidth()));
    artworkBounds_ = {};

    if (overview) {
        constexpr int headingHeight = 28;
        constexpr int authorHeight = 16;
        constexpr int statusHeight = 22;
        constexpr int headerGap = 10;
        const int fixedHeight = 2 * kPanelPadding + headingHeight + headerGap
                              + (author_.isVisible() ? authorHeight : 0)
                              + (status_.isVisible() ? statusHeight : 0);
        const int maxBodyHeight = juce::jmax(0, available.getHeight() - fixedHeight);
        int width = juce::jmax(0, panel_.getWidth() - 2 * kPanelPadding);
        int height = layoutOverview(width);
        if (height > maxBodyHeight) {
            width = juce::jmax(0, width - overviewViewport_.getScrollBarThickness());
            height = layoutOverview(width);
        }
        overview_.setSize(width, height);
        overview_.repaint();
        panel_.setHeight(juce::jmin(fixedHeight + height, available.getHeight()));
        auto content = panel_.reduced(kPanelPadding);
        heading_.setBounds(content.removeFromTop(headingHeight));
        if (author_.isVisible()) {
            author_.setBounds(content.removeFromTop(authorHeight));
        }
        content.removeFromTop(headerGap);
        if (status_.isVisible()) {
            status_.setBounds(content.removeFromBottom(statusHeight));
        }
        overviewViewport_.setBounds(content);
        return;
    }

    panel_.setHeight(juce::jmin(page_ == Page::cameraPreferences ? 410 : 460, available.getHeight()));
    auto content = panel_.reduced(kPanelPadding);
    auto header = content.removeFromTop(38);
    back_.setBounds(header.removeFromRight(76).reduced(0, 3));
    heading_.setBounds(header.withTrimmedRight(8));
    content.removeFromTop(8);
    if (page_ == Page::preview) {
        artworkBounds_ = content;
    } else if (page_ == Page::cameraPreferences) {
        cameraPreferences_.setBounds(content);
    } else {
        list_.setBounds(content);
    }
}

void TableMenu::Overview::paint(juce::Graphics& graphics)
{
    if (!artworkBounds.isEmpty() && artwork.isValid()) {
        graphics.drawImage(artwork, artworkBounds.toFloat(), juce::RectanglePlacement::centred);
    }
    if (!metadataBounds.isEmpty()) {
        metadata.draw(graphics, metadataBounds);
    }
    if (!trackerSeparatorBounds.isEmpty()) {
        graphics.setColour(kSeparatorColour);
        graphics.fillRect(trackerSeparatorBounds);
    }
}

void TableMenu::paint(juce::Graphics& graphics)
{
    graphics.fillAll(juce::Colours::black.withAlpha(0.55F));
    graphics.setColour(juce::Colour(0xff1a2130));
    graphics.fillRoundedRectangle(panel_.toFloat(), 12.0F);
    graphics.setColour(juce::Colour(0xff52637e));
    graphics.drawRoundedRectangle(panel_.toFloat(), 12.0F, 1.0F);
    if (!artworkBounds_.isEmpty() && project_.artwork.isValid()) {
        graphics.drawImage(project_.artwork, artworkBounds_.toFloat(),
                           juce::RectanglePlacement::centred);
    }
}

}  // namespace soundtable::ui
