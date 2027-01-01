#include "MainComponent_ModulePanelSubOscillators.h"

#include <algorithm>
#include <cmath>

namespace {

using soundtable::OscillatorModule;

constexpr int kRowCount = 5;
constexpr float kRowSpacing = 1.0F;
// Padding inside the slider rows for the title (left) and the value
// readout (right). The whole row acts as the slider rectangle.
constexpr float kSliderTextPadding = 5.0F;
constexpr float kSliderMarkerWidth = 1.5F;

// Selector and waveform highlight palette. Red is reserved for the
// selector cells (light red while the selected sub-oscillator
// sounds, dark red while silent); the other cells are grey with the
// same sounding split. Waveform and tonalizer highlights stay
// neutral white.
const juce::Colour kSubSoundingRed =
    juce::Colour::fromRGB(0xD9, 0x8C, 0x8C);
const juce::Colour kSubSilentRed = juce::Colour::fromRGB(0x8B, 0x2A, 0x2A);
const juce::Colour kSubAvailableGrey = juce::Colours::lightgrey;
const juce::Colour kSubDisabledGrey = juce::Colour::fromRGB(0x4A, 0x4A, 0x4A);

// Deterministic zig-zag used for the "random" waveform glyph so the
// shape stays stable across repaints.
constexpr float kRandomGlyphPattern[8] = {
    0.9F, -0.5F, 0.2F, -1.0F, 0.7F, -0.3F, 1.0F, -0.8F};

void addGlyphPoint(juce::Path& path, bool& started,
                   const juce::Rectangle<float>& area, const float t,
                   const float y)
{
    const float x = juce::jmap(t, 0.0F, 1.0F, area.getX(), area.getRight());
    if (!started) {
        path.startNewSubPath(x, y);
        started = true;
    } else {
        path.lineTo(x, y);
    }
}

// Draw one waveform shape glyph (sine, triangle, square or random)
// inside `area` using a polyline stroke.
void drawWaveformGlyph(juce::Graphics& g,
                       const juce::Rectangle<float>& area,
                       const int waveform, const juce::Colour& colour)
{
    if (area.getWidth() < 4.0F || area.getHeight() < 3.0F) {
        return;
    }

    const float midY = area.getCentreY();
    const float amp = area.getHeight() * 0.5F * 0.85F;

    juce::Path path;
    bool started = false;
    switch (waveform) {
        case 1: {  // Triangle
            addGlyphPoint(path, started, area, 0.0F, midY - amp);
            addGlyphPoint(path, started, area, 0.5F, midY + amp);
            addGlyphPoint(path, started, area, 1.0F, midY - amp);
            break;
        }
        case 2: {  // Square
            addGlyphPoint(path, started, area, 0.0F, midY - amp);
            addGlyphPoint(path, started, area, 0.5F, midY - amp);
            addGlyphPoint(path, started, area, 0.5F, midY + amp);
            addGlyphPoint(path, started, area, 1.0F, midY + amp);
            break;
        }
        case 3: {  // Random
            for (int i = 0; i < 8; ++i) {
                addGlyphPoint(path, started, area,
                              static_cast<float>(i) / 7.0F,
                              midY + kRandomGlyphPattern[i] * amp);
            }
            break;
        }
        case 0:
        default: {  // Sine
            constexpr int kSegments = 24;
            for (int i = 0; i <= kSegments; ++i) {
                const float t = static_cast<float>(i) /
                                static_cast<float>(kSegments);
                addGlyphPoint(path, started, area, t,
                              midY - std::sin(t * juce::MathConstants<float>::twoPi) * amp);
            }
            break;
        }
    }

    g.setColour(colour);
    g.strokePath(path,
                 juce::PathStrokeType(1.3F, juce::PathStrokeType::curved,
                                      juce::PathStrokeType::rounded));
}

// Draw one slider row as a full-width rectangle: subtle track, value
// fill starting from the left edge (or from the centre for centred
// sliders), a marker line at the current value, the row title inside
// on the left and the numeric readout inside on the right.
void drawSliderRow(juce::Graphics& g,
                   const juce::Rectangle<float>& row,
                   const float value01, const bool centreBased,
                   const juce::String& title,
                   const juce::String& valueText)
{
    const float clamped01 = juce::jlimit(0.0F, 1.0F, value01);

    g.setColour(juce::Colours::white.withAlpha(0.10F));
    g.fillRoundedRectangle(row, 2.0F);

    const float centreX = row.getCentreX();
    const float markerX = row.getX() + clamped01 * row.getWidth();

    juce::Rectangle<float> fill;
    if (centreBased) {
        fill = juce::Rectangle<float>(
            std::min(centreX, markerX), row.getY(),
            std::fabs(markerX - centreX), row.getHeight());
    } else {
        fill = juce::Rectangle<float>(row.getX(), row.getY(),
                                      markerX - row.getX(),
                                      row.getHeight());
    }
    if (fill.getWidth() > 0.5F) {
        g.setColour(juce::Colours::white.withAlpha(0.30F));
        g.fillRoundedRectangle(fill, 2.0F);
    }

    if (centreBased) {
        g.setColour(juce::Colours::white.withAlpha(0.30F));
        g.fillRect(centreX - 0.5F, row.getY(), 1.0F,
                   row.getHeight());
    }

    g.setColour(juce::Colours::white.withAlpha(0.85F));
    g.fillRect(markerX - kSliderMarkerWidth * 0.5F, row.getY(),
               kSliderMarkerWidth, row.getHeight());

    g.setColour(juce::Colours::white.withAlpha(0.9F));
    g.setFont(juce::Font(12.0F));

    const juce::Rectangle<float> titleBounds(
        row.getX() + kSliderTextPadding, row.getY(),
        row.getWidth() * 0.55F, row.getHeight());
    g.drawFittedText(title, titleBounds.toNearestInt(),
                     juce::Justification::centredLeft, 1);

    const float valueZone = row.getWidth() * 0.35F;
    const juce::Rectangle<float> valueBounds(
        row.getRight() - kSliderTextPadding - valueZone, row.getY(),
        valueZone, row.getHeight());
    g.drawFittedText(valueText, valueBounds.toNearestInt(),
                     juce::Justification::centredRight, 1);
}

}  // namespace

void applyModuleSubOscillatorSliderValue(
    soundtable::OscillatorModule& module, const int subIndex,
    const int sliderIndex, const float value01)
{
    const float clamped01 = juce::jlimit(0.0F, 1.0F, value01);

    switch (sliderIndex) {
        case 0: {
            // Amplitude: snap to one decimal so the readout matches
            // the audible value.
            const float snapped =
                std::round(clamped01 * 10.0F) / 10.0F;
            module.set_sub_amplitude(subIndex, snapped);
            break;
        }
        case 1: {
            // Detune in cents, snapped to one decimal.
            const float cents =
                juce::jmap(clamped01, -20.0F, 20.0F);
            module.set_sub_detune(subIndex,
                                  std::round(cents * 10.0F) / 10.0F);
            break;
        }
        case 2: {
            // Transpose in semitones, integer only.
            module.set_sub_transpose(
                subIndex,
                juce::roundToInt(juce::jmap(clamped01, -24.0F, 24.0F)));
            break;
        }
        default:
            break;
    }
}

ModuleSubOscillatorGeometry computeModuleSubOscillatorGeometry(
    const juce::Rectangle<float>& panelBounds)
{
    ModuleSubOscillatorGeometry geom{};
    geom.contentBounds = panelBounds;

    const float totalSpacing = kRowSpacing *
                               static_cast<float>(kRowCount - 1);
    const float rowHeight =
        (panelBounds.getHeight() - totalSpacing) /
        static_cast<float>(kRowCount);

    auto rowAt = [&](const int index) {
        const float y = panelBounds.getY() +
                        (rowHeight + kRowSpacing) *
                            static_cast<float>(index);
        return juce::Rectangle<float>(panelBounds.getX(), y,
                                      panelBounds.getWidth(), rowHeight);
    };

    geom.selectorRow = rowAt(0);
    geom.waveformRow = rowAt(1);
    geom.amplitudeRow = rowAt(2);
    geom.detuneRow = rowAt(3);
    geom.transposeRow = rowAt(4);

    // Tonalizer button: a square sitting on the right of the
    // selector row.
    const float buttonSide = rowHeight;
    geom.tonalizerButton = juce::Rectangle<float>(
        geom.selectorRow.getRight() - buttonSide, geom.selectorRow.getY(),
        buttonSide, rowHeight);

    // The selector row divides its remaining width into one cell per
    // sub-oscillator, filling the whole row.
    const int cells = OscillatorModule::kMaxSubOscillators;
    const float cellAreaWidth =
        geom.selectorRow.getWidth() - buttonSide;
    const float cellWidth =
        (cellAreaWidth - kRowSpacing *
                           static_cast<float>(cells - 1)) /
        static_cast<float>(cells);
    for (int i = 0; i < cells; ++i) {
        geom.selectorCells[static_cast<std::size_t>(i)] =
            juce::Rectangle<float>(
                geom.selectorRow.getX() +
                    (cellWidth + kRowSpacing) * static_cast<float>(i),
                geom.selectorRow.getY(), cellWidth, rowHeight);
    }

    // Waveform row: four evenly sized cells.
    const float waveformWidth =
        (geom.waveformRow.getWidth() -
             kRowSpacing * 3.0F) /
        4.0F;
    for (int i = 0; i < 4; ++i) {
        geom.waveformCells[static_cast<std::size_t>(i)] =
            juce::Rectangle<float>(
                geom.waveformRow.getX() +
                    (waveformWidth + kRowSpacing) *
                        static_cast<float>(i),
                geom.waveformRow.getY(), waveformWidth, rowHeight);
    }

    return geom;
}

ModuleSubOscillatorHitResult hitTestModuleSubOscillators(
    const juce::Rectangle<float>& panelBounds,
    const juce::Point<float> localPos)
{
    ModuleSubOscillatorHitResult result{};
    const auto geom = computeModuleSubOscillatorGeometry(panelBounds);

    if (geom.tonalizerButton.contains(localPos)) {
        result.kind = ModuleSubOscillatorHitKind::kTonalizer;
        return result;
    }

    for (int i = 0; i < OscillatorModule::kMaxSubOscillators; ++i) {
        if (geom.selectorCells[static_cast<std::size_t>(i)].contains(
                localPos)) {
            result.kind = ModuleSubOscillatorHitKind::kSelectorCell;
            result.index = i;
            return result;
        }
    }

    for (int i = 0; i < 4; ++i) {
        if (geom.waveformCells[static_cast<std::size_t>(i)].contains(
                localPos)) {
            result.kind = ModuleSubOscillatorHitKind::kWaveform;
            result.index = i;
            return result;
        }
    }

    // Sliders: the whole row is the slider rectangle; the pointer
    // value maps across its full width.
    auto sliderHit = [&](const juce::Rectangle<float>& row,
                         const ModuleSubOscillatorHitKind kind) {
        if (!row.contains(localPos)) {
            return false;
        }
        result.kind = kind;
        result.value01 = juce::jlimit(
            0.0F, 1.0F,
            juce::jmap(localPos.x, row.getX(), row.getRight(), 0.0F,
                       1.0F));
        return true;
    };
    if (sliderHit(geom.amplitudeRow,
                  ModuleSubOscillatorHitKind::kAmplitudeSlider)) {
        return result;
    }
    if (sliderHit(geom.detuneRow,
                  ModuleSubOscillatorHitKind::kDetuneSlider)) {
        return result;
    }
    if (sliderHit(geom.transposeRow,
                  ModuleSubOscillatorHitKind::kTransposeSlider)) {
        return result;
    }

    return result;
}

void paintModuleSubOscillatorView(
    juce::Graphics& g,
    const juce::Rectangle<float>& panelBounds,
    const soundtable::OscillatorModule& module,
    const int selectedSubOscillator,
    const bool atlasLoaded,
    const std::function<juce::Image(const std::string&, int, int)>&
        getCachedIcon)
{
    const int selected = juce::jlimit(
        0, OscillatorModule::kMaxSubOscillators - 1, selectedSubOscillator);
    const auto geom = computeModuleSubOscillatorGeometry(panelBounds);

    float amplitudes[OscillatorModule::kMaxSubOscillators];
    for (int i = 0; i < OscillatorModule::kMaxSubOscillators; ++i) {
        amplitudes[i] = module.sub_amplitude(i);
    }

    // Selector row: one cell per sub-oscillator. The selected cell is
    // red (light red while the sub-oscillator sounds, dark red while
    // silent); the other cells are grey with the same sounding split.
    for (int i = 0; i < OscillatorModule::kMaxSubOscillators; ++i) {
        const bool sounding = amplitudes[i] > 0.0F;
        juce::Colour colour;
        if (i == selected) {
            colour = sounding ? kSubSoundingRed : kSubSilentRed;
        } else {
            colour = sounding ? kSubAvailableGrey : kSubDisabledGrey;
        }
        g.setColour(colour);
        g.fillRoundedRectangle(
            geom.selectorCells[static_cast<std::size_t>(i)], 2.0F);
    }

    // Tonalizer button on the right of the selector row. Its active
    // state stays neutral: red is reserved for the selector cells.
    const bool tonalizerOn = module.sub_tonalizer();
    g.setColour(tonalizerOn ? juce::Colours::white.withAlpha(0.40F)
                            : juce::Colours::white.withAlpha(0.10F));
    g.fillRoundedRectangle(geom.tonalizerButton, 2.0F);

    const int tonalizerIconSize = juce::jmax(
        0, juce::roundToInt(geom.tonalizerButton.getHeight()) - 6);
    bool tonalizerIconDrawn = false;
    if (atlasLoaded && tonalizerIconSize > 0) {
        auto iconImage =
            getCachedIcon("tonalizer", tonalizerIconSize, tonalizerIconSize);
        if (iconImage.isValid()) {
            const float iconX =
                geom.tonalizerButton.getCentreX() -
                static_cast<float>(tonalizerIconSize) * 0.5F;
            const float iconY =
                geom.tonalizerButton.getCentreY() -
                static_cast<float>(tonalizerIconSize) * 0.5F;
            g.setColour(juce::Colours::white.withAlpha(
                tonalizerOn ? 0.95F : 0.75F));
            g.drawImageAt(iconImage, juce::roundToInt(iconX),
                          juce::roundToInt(iconY));
            tonalizerIconDrawn = true;
        }
    }
    if (!tonalizerIconDrawn) {
        // Fallback without the atlas: a sharp sign reads as "tonality"
        // on its own.
        g.setColour(juce::Colours::white.withAlpha(0.9F));
        g.setFont(juce::Font(12.0F));
        g.drawFittedText("#", geom.tonalizerButton.toNearestInt(),
                         juce::Justification::centred, 1);
    }

    // Waveform row: the shape currently used by the selected
    // sub-oscillator is highlighted with a neutral tint. The shapes
    // reuse the shared oscillator atlas icons instead of new glyphs;
    // triangle has no dedicated atlas icon, so it borrows the saw
    // one. Procedural glyphs remain as the atlas-less fallback.
    const int currentWaveform = module.sub_waveform(selected);
    const char* const waveformIconIds[4] = {
        "oscillator_sine", "oscillator_saw", "oscillator_square",
        "oscillator_noise"};
    for (int i = 0; i < 4; ++i) {
        const bool isCurrent = (i == currentWaveform);
        const auto cell =
            geom.waveformCells[static_cast<std::size_t>(i)];

        g.setColour(isCurrent ? juce::Colours::white.withAlpha(0.30F)
                              : juce::Colours::white.withAlpha(0.10F));
        g.fillRoundedRectangle(cell, 2.0F);

        const int iconSize = juce::jmax(
            0, juce::roundToInt(
                   juce::jmin(cell.getWidth(), cell.getHeight()) - 2.0F));
        bool iconDrawn = false;
        if (atlasLoaded && iconSize > 0) {
            auto iconImage = getCachedIcon(waveformIconIds[i], iconSize,
                                           iconSize);
            if (iconImage.isValid()) {
                const float iconX =
                    cell.getCentreX() - static_cast<float>(iconSize) * 0.5F;
                const float iconY =
                    cell.getCentreY() - static_cast<float>(iconSize) * 0.5F;
                g.setColour(juce::Colours::white.withAlpha(
                    isCurrent ? 0.95F : 0.70F));
                g.drawImageAt(iconImage, juce::roundToInt(iconX),
                              juce::roundToInt(iconY));
                iconDrawn = true;
            }
        }
        if (!iconDrawn) {
            drawWaveformGlyph(
                g, cell.reduced(4.0F, 5.0F), i,
                isCurrent ? juce::Colours::white
                          : juce::Colours::white.withAlpha(0.7F));
        }
    }

    // Slider rows for the selected sub-oscillator. Amplitude and
    // detune readouts keep one decimal; transpose is an integer.
    const float amplitude =
        amplitudes[static_cast<std::size_t>(selected)];
    drawSliderRow(g, geom.amplitudeRow, amplitude, false, "Amplitude",
                  juce::String(amplitude, 1));

    const float detune = module.sub_detune(selected);
    drawSliderRow(g, geom.detuneRow,
                  juce::jmap(detune, -20.0F, 20.0F, 0.0F, 1.0F), true,
                  "Detune", juce::String(detune, 1));

    const int transpose = module.sub_transpose(selected);
    drawSliderRow(
        g, geom.transposeRow,
        juce::jmap(static_cast<float>(transpose), -24.0F, 24.0F, 0.0F,
                   1.0F),
        true, "Transpose", juce::String(transpose));
}
