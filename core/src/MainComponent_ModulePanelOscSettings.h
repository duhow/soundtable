#pragma once

#include <juce_graphics/juce_graphics.h>

#include "core/AudioModules.h"

// Helpers to render and interact with the Bite/Sweep view inside the
// module detail panel of Oscillator tangibles (the cog tab that
// otherwise reads "Module settings coming soon").
//
// The view shows exactly two slider rows, top to bottom:
//   1. Bite  (0.0 to 1.0)
//   2. Sweep (0.0 to 1.0)
// Both default to 0. Each slider is a full-row rectangle: the title
// sits inside on the left and the numeric readout (one decimal)
// inside on the right, matching the Suboscillators slider rows.

struct ModuleOscSettingsGeometry {
    juce::Rectangle<float> biteRow;
    juce::Rectangle<float> sweepRow;
};

// Compute the layout of the Bite/Sweep view inside a panel
// rectangle: the panel divides into five equal parts and the two
// slider rows occupy parts 2 and 4, leaving them centred with equal
// spacing (parts 1, 3 and 5 stay empty). The rows are inset
// horizontally from the panel edge so the 0.0/1.0 value markers
// stay inside the panel border.
ModuleOscSettingsGeometry computeModuleOscSettingsGeometry(
    const juce::Rectangle<float>& panelBounds);

// Kind of interaction hit within the Bite/Sweep view.
enum class ModuleOscSettingsHitKind {
    kNone = 0,
    // Bite slider; `value01` is the normalised pointer position
    // across the full row in [0,1].
    kBite,
    // Sweep slider; same mapping as the bite row.
    kSweep,
};

// Result of hit-testing a pointer position against the view.
struct ModuleOscSettingsHitResult {
    ModuleOscSettingsHitKind kind{ModuleOscSettingsHitKind::kNone};
    float value01{0.0F};
};

// Hit-test a pointer position in panel-local coordinates against the
// Bite/Sweep view.
ModuleOscSettingsHitResult hitTestModuleOscSettings(
    const juce::Rectangle<float>& panelBounds,
    juce::Point<float> localPos);

// Apply a pointer value to one Bite/Sweep slider. `sliderIndex`:
// 0 = bite, 1 = sweep. Values snap to one decimal so the readout
// matches the audible value.
void applyModuleOscSettingsSliderValue(
    soundtable::OscillatorModule& module, int sliderIndex,
    float value01);

// Paint the Bite/Sweep view inside the given panel rectangle.
void paintModuleOscSettingsView(
    juce::Graphics& g,
    const juce::Rectangle<float>& panelBounds,
    const soundtable::OscillatorModule& module);