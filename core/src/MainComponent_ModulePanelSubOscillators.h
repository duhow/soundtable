#pragma once

#include <array>
#include <functional>

#include <juce_graphics/juce_graphics.h>

#include "core/AudioModules.h"

// Helpers to render and interact with the per-module Suboscillators
// view inside the module detail panel of Oscillator tangibles.
//
// The panel layers up to kMaxSubOscillators additional oscillators on
// top of the main waveform. Its layout, top to bottom:
//   1. A selector row: one cell per sub-oscillator filling the whole
//      row (the select element is resizable, dividing itself into as
//      many cells as there are sub-oscillators) plus a tonalizer
//      button on the right. Red is reserved for the selector cells:
//      the selected cell is light red while the sub-oscillator
//      sounds and dark red while silent; the other cells are light
//      grey when sounding and dark grey when silent.
//   2. A waveform row with the four shapes available to a
//      sub-oscillator: sine, triangle, square and random, drawn with
//      the shared oscillator atlas icons. The current shape of the
//      selected sub-oscillator is highlighted neutrally.
//   3-5. Amplitude (0.0 to 1.0), detune (-20.0 to 20.0 cents) and
//      transpose (-24 to 24 semitones) sliders. Each slider is a
//      full-row rectangle: the title sits inside on the left and the
//      numeric readout inside on the right. Amplitude and detune
//      readouts keep one decimal; transpose is an integer.

struct ModuleSubOscillatorGeometry {
    juce::Rectangle<float> contentBounds;
    juce::Rectangle<float> selectorRow;
    std::array<juce::Rectangle<float>,
               soundtable::OscillatorModule::kMaxSubOscillators>
        selectorCells;
    juce::Rectangle<float> tonalizerButton;
    juce::Rectangle<float> waveformRow;
    std::array<juce::Rectangle<float>, 4> waveformCells;
    // Each slider row doubles as its slider rectangle: the pointer
    // value maps across the full row width.
    juce::Rectangle<float> amplitudeRow;
    juce::Rectangle<float> detuneRow;
    juce::Rectangle<float> transposeRow;
};

// Compute the layout of the sub-oscillator view inside a panel
// rectangle. All rows span the full panel width; the slider tracks
// reserve space on the right for the numeric readouts.
ModuleSubOscillatorGeometry computeModuleSubOscillatorGeometry(
    const juce::Rectangle<float>& panelBounds);

// Kind of interaction hit within the sub-oscillator view.
enum class ModuleSubOscillatorHitKind {
    kNone = 0,
    // Selector cell; `index` is the sub-oscillator being selected.
    kSelectorCell,
    // Tonalizer button on the right of the selector row.
    kTonalizer,
    // Waveform shape button; `index` is 0..3
    // (sine, triangle, square, random).
    kWaveform,
    // Amplitude, detune or transpose slider; `value01` is the
    // normalised pointer position across the full row in [0,1].
    kAmplitudeSlider,
    kDetuneSlider,
    kTransposeSlider,
};

// Result of hit-testing a pointer position against the view.
struct ModuleSubOscillatorHitResult {
    ModuleSubOscillatorHitKind kind{ModuleSubOscillatorHitKind::kNone};
    int index{-1};
    float value01{0.0F};
};

// Hit-test a pointer position in panel-local coordinates against the
// sub-oscillator view.
ModuleSubOscillatorHitResult hitTestModuleSubOscillators(
    const juce::Rectangle<float>& panelBounds,
    juce::Point<float> localPos);

// Apply a pointer value to one sub-oscillator slider. `sliderIndex`:
// 0 = amplitude [0.0, 1.0], 1 = detune [-20.0, 20.0] cents,
// 2 = transpose [-24, 24] semitones. `value01` is the normalised
// position across the slider row. Amplitude and detune are snapped
// to one decimal so the readout matches the audible value; transpose
// is an integer.
void applyModuleSubOscillatorSliderValue(
    soundtable::OscillatorModule& module, int subIndex, int sliderIndex,
    float value01);

// Paint the sub-oscillator view inside the given panel rectangle.
// `selectedSubOscillator` selects which sub-oscillator the selector
// highlights and which one the sliders below edit; it is clamped to
// the valid range.
void paintModuleSubOscillatorView(
    juce::Graphics& g,
    const juce::Rectangle<float>& panelBounds,
    const soundtable::OscillatorModule& module,
    int selectedSubOscillator,
    bool atlasLoaded,
    const std::function<juce::Image(const std::string&, int, int)>&
        getCachedIcon);
