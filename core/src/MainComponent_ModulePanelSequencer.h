#pragma once

#include <array>

#include <juce_graphics/juce_graphics.h>

#include "core/AudioModules.h"

// Helpers to render and interact with the Sequencer module's bar
// panels: the Monophonic Pitch view (tab_bars) and the Volume view
// (volume icon). Both draw the 16 sequence steps as vertical bars.
//
// Pitch view: bipolar slide bars — the value runs from the centre
// to the top (+12) or to the bottom (-12), in semitones relative to
// the generator's base note, snapped to whole semitones. A flat 0
// would draw nothing, so the zero position renders as a +0.5 stub
// to stay visible. The volume view instead fills from the bottom.
//
// Volume view: bars fill from the bottom with each step's velocity
// in [0, 1]; there is no centre start.
//
// The bars have no track background: only the value column is
// coloured, white for steps selected on the module's outer circle
// and grey for unselected ones.

inline constexpr int kSequencerPanelBars =
    soundtable::SequencerPreset::kNumSteps;

// Radius of the 16-slot selection ring drawn on a Sequencer node's
// outer circle (shared by paint and hit-testing).
inline constexpr float kSequencerRingRadius = 36.0F;

enum class SequencerPanelKind {
    kPitch = 0,
    kVolume,
};

struct SequencerBarsGeometry {
    // One rect per step, left to right, filling the panel.
    std::array<juce::Rectangle<float>, kSequencerPanelBars> bars;
};

// Compute the layout of the bar view inside a panel rectangle.
SequencerBarsGeometry computeSequencerBarsGeometry(
    const juce::Rectangle<float>& panelBounds);

// Hit-test a pointer position in panel-local coordinates.
int hitTestSequencerBars(const SequencerBarsGeometry& geom,
                         juce::Point<float> localPos);

// Apply a pointer drag to one bar. `localPos` is the pointer in
// panel-local coordinates and `bar` the hit bar rectangle: pitch
// values map across the bar's height from its centre (integer
// semitones) and volume values from its bottom edge ([0, 1]).
void applySequencerBarDrag(soundtable::SequencerModule& module,
                           SequencerPanelKind kind, int stepIndex,
                           juce::Point<float> localPos,
                           const juce::Rectangle<float>& bar);

// Paint the pitch or volume view inside the given panel rectangle.
void paintSequencerBarsView(juce::Graphics& g,
                            const juce::Rectangle<float>& panelBounds,
                            const soundtable::SequencerModule& module,
                            SequencerPanelKind kind);