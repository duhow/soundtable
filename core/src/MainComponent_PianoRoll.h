#pragma once

#include <array>
#include <functional>
#include <optional>

#include <juce_graphics/juce_graphics.h>

// Reusable piano-roll view for the module detail panel.
//
// The panel divides into ten equal rows rendered as three blocks:
//   1. Row 1 (rows 0-1/10): a display-only 13-bar piano, same bars
//      as the piano blocks below but not interactive and faded one
//      colour step (white keys grey, sharps black) to tell the row
//      apart. The Oscillator's active note — the note assigned when
//      spinning the module outside the panel — marks its bar red by
//      note name, ignoring the octave.
//   2. Rows 2-6.5 (4.5/10): the upper piano block covering
//      Do+ to Do++.
//   3. Rows 6.5-10 (4.5/10): the lower piano block covering the
//      current octave Do to Do+.
// Each piano block renders 13 vertical bars, one per chromatic note
// (Do to Do+ inclusive): white keys in white, sharps in grey. All
// bars share the same height and spacing, like a piano roll rather
// than a raised piano keyboard. Notes play while the pointer holds a
// bar, like a MIDI note.
//
// The component is module-agnostic: callers supply the base octave
// (the MIDI note of Do in the lower block) and the visual state
// (held/active note plus the tonalizer scale), so the same layout
// can back other modules such as a Piano MIDI input.

// Number of chromatic bars per piano block (Do to Do+ inclusive).
inline constexpr int kPianoRollBarsPerBlock = 13;
// Sentinel for "no note".
inline constexpr int kPianoRollNoNote = -1;

struct PianoRollGeometry {
    // Display-only strip (first row of ten).
    juce::Rectangle<float> displayRow;
    // Upper piano block (Do+ to Do++) and lower block (Do to Do+).
    juce::Rectangle<float> upperBlock;
    juce::Rectangle<float> lowerBlock;
    // One rect per chromatic bar, left to right. The display bars
    // use the same columns as the lower block so the rows line up.
    std::array<juce::Rectangle<float>, kPianoRollBarsPerBlock>
        displayBars;
    std::array<juce::Rectangle<float>, kPianoRollBarsPerBlock>
        upperBars;
    std::array<juce::Rectangle<float>, kPianoRollBarsPerBlock>
        lowerBars;
};

// Compute the layout inside a panel rectangle.
PianoRollGeometry computePianoRollGeometry(
    const juce::Rectangle<float>& panelBounds);

// True when chromatic index `i` (0 = Do) is a sharp/black key.
[[nodiscard]] inline bool pianoRollIsSharp(int i)
{
    return i == 1 || i == 3 || i == 6 || i == 8 || i == 10;
}

// Kind of interaction hit within the piano roll.
enum class PianoRollHitKind {
    kNone = 0,
    // Display strip: informational only, never interactive. Its
    // bars align with the lower block's columns.
    kDisplay,
    // A bar in the lower block (current octave Do to Do+); `midi`
    // is baseMidi + barIndex.
    kLowerBar,
    // A bar in the upper block (Do+ to Do++); `midi` is
    // baseMidi + 12 + barIndex.
    kUpperBar,
};

struct PianoRollHitResult {
    PianoRollHitKind kind{PianoRollHitKind::kNone};
    int barIndex{-1};
    int midi{kPianoRollNoNote};
};

// Hit-test a pointer position in panel-local coordinates.
PianoRollHitResult hitTestPianoRoll(const PianoRollGeometry& geom,
                                    juce::Point<float> localPos,
                                    int baseMidi);

// Visual state driving the view colours.
struct PianoRollVisualState {
    // Currently held (sustained) note, kPianoRollNoNote when idle;
    // lights up its bar on the piano blocks.
    int heldMidi{kPianoRollNoNote};
    // The Oscillator's active note (its current pitch). The display
    // row marks the bar with the same note name red, ignoring the
    // octave; kPianoRollNoNote when unknown.
    int activeMidi{kPianoRollNoNote};
};

// Paint the piano-roll view inside the given panel rectangle.
void paintPianoRollView(juce::Graphics& g,
                        const juce::Rectangle<float>& panelBounds,
                        int baseMidi,
                        const PianoRollVisualState& state);