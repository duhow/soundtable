#include "MainComponent_PianoRoll.h"

namespace {

// Panel divides into ten equal rows: one for the display strip and
// 4.5 rows per piano block.
constexpr float kDisplayRowFraction = 0.10F;
constexpr float kBlockRowFraction = 0.45F;

constexpr float kBarSpacing = 1.0F;

const juce::Colour kHeldRed = juce::Colour::fromRGB(0xD9, 0x8C, 0x8C);
const juce::Colour kWhiteBar = juce::Colours::white.withAlpha(0.80F);
const juce::Colour kSharpBar = juce::Colour::fromRGB(0x5A, 0x5A, 0x5A);
// Display row fades one colour step against the piano blocks so the
// two read as different instruments: white keys grey, sharps black.
const juce::Colour kDisplayWhiteBar = juce::Colours::grey;
const juce::Colour kDisplaySharpBar = juce::Colour::fromRGB(0x1A, 0x1A, 0x1A);

}  // namespace

PianoRollGeometry computePianoRollGeometry(
    const juce::Rectangle<float>& panelBounds)
{
    PianoRollGeometry geom{};

    const float x = panelBounds.getX();
    const float w = panelBounds.getWidth();
    const float y0 = panelBounds.getY();
    const float h = panelBounds.getHeight();

    geom.displayRow = juce::Rectangle<float>(x, y0, w,
                                             h * kDisplayRowFraction);
    geom.upperBlock = juce::Rectangle<float>(
        x, y0 + h * kDisplayRowFraction, w, h * kBlockRowFraction);
    geom.lowerBlock = juce::Rectangle<float>(
        x, y0 + h * (kDisplayRowFraction + kBlockRowFraction), w,
        h * kBlockRowFraction);

    auto barsFor = [](const juce::Rectangle<float>& block,
                      std::array<juce::Rectangle<float>,
                                 kPianoRollBarsPerBlock>& bars) {
        const float barW =
            (block.getWidth() -
                 kBarSpacing *
                     static_cast<float>(kPianoRollBarsPerBlock - 1)) /
            static_cast<float>(kPianoRollBarsPerBlock);
        for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
            bars[static_cast<std::size_t>(i)] = juce::Rectangle<float>(
                block.getX() +
                    (barW + kBarSpacing) * static_cast<float>(i),
                block.getY(), barW, block.getHeight());
        }
    };
    barsFor(geom.displayRow, geom.displayBars);
    barsFor(geom.upperBlock, geom.upperBars);
    barsFor(geom.lowerBlock, geom.lowerBars);

    return geom;
}

PianoRollHitResult hitTestPianoRoll(const PianoRollGeometry& geom,
                                    const juce::Point<float> localPos,
                                    const int baseMidi)
{
    PianoRollHitResult result{};

    if (geom.displayRow.contains(localPos)) {
        result.kind = PianoRollHitKind::kDisplay;
        return result;
    }

    auto barHit = [&](const std::array<juce::Rectangle<float>,
                                       kPianoRollBarsPerBlock>& bars,
                      const PianoRollHitKind kind, const int offset) {
        for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
            if (bars[static_cast<std::size_t>(i)].contains(localPos)) {
                result.kind = kind;
                result.barIndex = i;
                result.midi = baseMidi + offset + i;
                return true;
            }
        }
        return false;
    };

    if (barHit(geom.lowerBars, PianoRollHitKind::kLowerBar, 0)) {
        return result;
    }
    if (barHit(geom.upperBars, PianoRollHitKind::kUpperBar, 12)) {
        return result;
    }
    return result;
}

void paintPianoRollView(juce::Graphics& g,
                        const juce::Rectangle<float>& panelBounds,
                        const int baseMidi,
                        const PianoRollVisualState& state)
{
    const auto geom = computePianoRollGeometry(panelBounds);

    // Display row: the same 13 bars as the blocks below, faded one
    // colour step and purely informational. The active note marks
    // its bar red by note name, ignoring the octave.
    const int activeChromatic =
        state.activeMidi == kPianoRollNoNote
            ? -1
            : ((state.activeMidi % 12) + 12) % 12;
    for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
        const auto& bar = geom.displayBars[static_cast<std::size_t>(i)];
        if (i == activeChromatic) {
            g.setColour(kHeldRed);
        } else {
            g.setColour(pianoRollIsSharp(i) ? kDisplaySharpBar
                                            : kDisplayWhiteBar);
        }
        g.fillRoundedRectangle(bar, 2.0F);
    }

    // Piano blocks: uniform vertical bars, white keys white, sharps
    // grey; the held bar lights up like the Suboscillators selector.
    auto drawBars = [&](const std::array<juce::Rectangle<float>,
                                         kPianoRollBarsPerBlock>& bars,
                        const int offset) {
        for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
            const auto& bar =
                bars[static_cast<std::size_t>(i)];
            const int midi = baseMidi + offset + i;
            if (midi == state.heldMidi) {
                g.setColour(kHeldRed);
            } else {
                g.setColour(pianoRollIsSharp(i) ? kSharpBar
                                                : kWhiteBar);
            }
            g.fillRoundedRectangle(bar, 2.0F);
        }
    };
    drawBars(geom.lowerBars, 0);
    drawBars(geom.upperBars, 12);
}