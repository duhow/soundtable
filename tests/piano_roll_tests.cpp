#include "MainComponent_PianoRoll.h"

#include <cassert>
#include <cmath>

namespace {

// Layout: ten equal rows rendered as three blocks; two piano blocks
// of 13 uniform bars each.
void checkGeometry()
{
    const juce::Rectangle<float> panel(0.0F, 0.0F, 260.0F, 100.0F);
    const auto geom = computePianoRollGeometry(panel);

    assert(std::fabs(geom.displayRow.getHeight() - 10.0F) < 0.01F);
    assert(std::fabs(geom.upperBlock.getHeight() - 45.0F) < 0.01F);
    assert(std::fabs(geom.lowerBlock.getHeight() - 45.0F) < 0.01F);

    for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
        assert(geom.lowerBars[i].getWidth() > 0.0F);
        assert(geom.upperBars[i].getWidth() > 0.0F);
        // Uniform bars: every bar in a block shares the same size.
        assert(std::fabs(geom.lowerBars[i].getWidth() -
                         geom.lowerBars[0].getWidth()) < 0.01F);
        assert(std::fabs(geom.upperBars[i].getWidth() -
                         geom.upperBars[0].getWidth()) < 0.01F);
    }

    // Sharp/black key classification.
    assert(pianoRollIsSharp(0) == false);
    assert(pianoRollIsSharp(1) == true);
    assert(pianoRollIsSharp(3) == true);
    assert(pianoRollIsSharp(6) == true);
    assert(pianoRollIsSharp(8) == true);
    assert(pianoRollIsSharp(10) == true);
    assert(pianoRollIsSharp(12) == false);
}

// Hit-testing maps bars to absolute MIDI notes; the display strip
// never becomes interactive.
void checkHitTest()
{
    const juce::Rectangle<float> panel(0.0F, 0.0F, 260.0F, 100.0F);
    const auto geom = computePianoRollGeometry(panel);
    constexpr int baseMidi = 60;

    const auto display = hitTestPianoRoll(
        geom, {geom.displayRow.getCentreX(),
               geom.displayRow.getCentreY()},
        baseMidi);
    assert(display.kind == PianoRollHitKind::kDisplay);

    const auto lower = hitTestPianoRoll(
        geom, {geom.lowerBars[7].getCentreX(),
               geom.lowerBars[7].getCentreY()},
        baseMidi);
    assert(lower.kind == PianoRollHitKind::kLowerBar);
    assert(lower.barIndex == 7);
    assert(lower.midi == baseMidi + 7);

    const auto upper = hitTestPianoRoll(
        geom, {geom.upperBars[0].getCentreX(),
               geom.upperBars[0].getCentreY()},
        baseMidi);
    assert(upper.kind == PianoRollHitKind::kUpperBar);
    assert(upper.midi == baseMidi + 12);

    // Do+ appears as the last bar of the lower block and the first
    // bar of the upper block: same absolute note.
    const auto lowerDoPlus = hitTestPianoRoll(
        geom, {geom.lowerBars[12].getCentreX(),
               geom.lowerBars[12].getCentreY()},
        baseMidi);
    assert(lowerDoPlus.midi == upper.midi);

    const auto outside = hitTestPianoRoll(geom, {-5.0F, 5.0F}, baseMidi);
    assert(outside.kind == PianoRollHitKind::kNone);
}

// The display strip is a 13-bar piano aligned with the lower block's
// columns, never interactive.
void checkDisplayStrip()
{
    const juce::Rectangle<float> panel(0.0F, 0.0F, 260.0F, 100.0F);
    const auto geom = computePianoRollGeometry(panel);

    for (int i = 0; i < kPianoRollBarsPerBlock; ++i) {
        assert(std::fabs(geom.displayBars[i].getX() -
                         geom.lowerBars[i].getX()) < 0.01F);
        assert(std::fabs(geom.displayBars[i].getWidth() -
                         geom.lowerBars[i].getWidth()) < 0.01F);
        assert(geom.displayBars[i].getY() < geom.lowerBlock.getY());
    }

    // A pointer anywhere in the strip hits the non-interactive
    // display, even over a bar column.
    const auto hit = hitTestPianoRoll(
        geom, {geom.displayBars[3].getCentreX(),
               geom.displayRow.getCentreY()},
        60);
    assert(hit.kind == PianoRollHitKind::kDisplay);
}

}  // namespace

int main()
{
    checkGeometry();
    checkHitTest();
    checkDisplayStrip();
    return 0;
}