#include "MainComponent_ModulePanelSequencer.h"
#include "core/AudioModules.h"

#include <cassert>
#include <cmath>

namespace {

using soundtable::SequencerModule;

// Demo preset and panel accessors: clamping and selection semantics.
void checkModel()
{
    SequencerModule seq("seq1");

    // The fresh module carries the C-major demo preset: the first
    // seven steps selected, the rest off. Volume defaults to unity
    // for every step unless explicitly defined, even unselected.
    assert(seq.step_enabled(0));
    assert(seq.step_enabled(6));
    assert(!seq.step_enabled(7));
    assert(seq.step_velocity(0) == 1.0F);
    assert(seq.step_velocity(7) == 1.0F);
    assert(seq.step_pitch_offset(0) == 0);

    // Pitch offsets clamp to the +/-12 semitone range.
    seq.set_step_pitch_offset(0, 20);
    assert(seq.step_pitch_offset(0) == 12);
    seq.set_step_pitch_offset(0, -20);
    assert(seq.step_pitch_offset(0) == -12);

    // Velocities clamp to [0, 1].
    seq.set_step_velocity(0, 1.5F);
    assert(seq.step_velocity(0) == 1.0F);
    seq.set_step_velocity(0, -0.5F);
    assert(seq.step_velocity(0) == 0.0F);

    // Selection is independent of volume: deselecting keeps the
    // step's velocity untouched.
    seq.set_step_velocity(0, 0.5F);
    seq.set_step_enabled(0, false);
    assert(!seq.step_enabled(0));
    assert(seq.step_velocity(0) == 0.5F);
    seq.set_step_enabled(0, true);
    assert(seq.step_velocity(0) == 0.5F);

    // Out-of-range indices are ignored.
    seq.set_step_pitch_offset(16, 5);
    seq.set_step_velocity(-1, 0.5F);
    assert(seq.step_pitch_offset(16) == 0);
}

// Monophonic mode exposes the Pitch tab; the Volume tab is always
// present and Settings stays last.
void checkTabs()
{
    SequencerModule seq("seq1");

    const auto* monoTabs = &seq.supported_settings_tabs();
    assert(monoTabs->size() == 3);
    assert((*monoTabs)[0].kind ==
           soundtable::AudioModule::SettingsTabKind::kSequencerPitch);
    assert((*monoTabs)[0].icon_id == "tab_bars");
    assert((*monoTabs)[1].kind ==
           soundtable::AudioModule::SettingsTabKind::kSequencerVolume);
    assert((*monoTabs)[1].icon_id == "volume");
    assert((*monoTabs)[2].kind ==
           soundtable::AudioModule::SettingsTabKind::kSettings);

    seq.set_mode("tenori");
    const auto* polyTabs = &seq.supported_settings_tabs();
    assert(polyTabs->size() == 2);
    assert((*polyTabs)[0].kind ==
           soundtable::AudioModule::SettingsTabKind::kSequencerVolume);
    assert((*polyTabs)[1].kind ==
           soundtable::AudioModule::SettingsTabKind::kSettings);
}

// Sixteen uniform bars; drags map to semitones from the centre and
// velocities from the bottom edge.
void checkBars()
{
    const juce::Rectangle<float> panel(0.0F, 0.0F, 320.0F, 80.0F);
    const auto geom = computeSequencerBarsGeometry(panel);

    for (int i = 0; i < kSequencerPanelBars; ++i) {
        assert(geom.bars[i].getWidth() > 0.0F);
        assert(std::fabs(geom.bars[i].getWidth() -
                         geom.bars[0].getWidth()) < 0.01F);
    }

    SequencerModule seq("seq1");

    // Upper half of a bar: positive semitones snapped to integers.
    const auto& bar = geom.bars[3];
    applySequencerBarDrag(seq, SequencerPanelKind::kPitch, 3,
                          {bar.getCentreX(),
                           bar.getCentreY() - bar.getHeight() * 0.25F},
                          bar);
    assert(seq.step_pitch_offset(3) == 6);

    applySequencerBarDrag(seq, SequencerPanelKind::kPitch, 3,
                          {bar.getCentreX(),
                           bar.getCentreY() + bar.getHeight() * 0.25F},
                          bar);
    assert(seq.step_pitch_offset(3) == -6);

    // Extremes of the unipolar scale: bottom edge empties, top edge
    // fills; the base note (0) is the half bar in between.
    applySequencerBarDrag(seq, SequencerPanelKind::kPitch, 3,
                          {bar.getCentreX(), bar.getBottom() - 0.5F},
                          bar);
    assert(seq.step_pitch_offset(3) == -12);
    applySequencerBarDrag(seq, SequencerPanelKind::kPitch, 3,
                          {bar.getCentreX(), bar.getY() + 0.5F}, bar);
    assert(seq.step_pitch_offset(3) == 12);
    applySequencerBarDrag(seq, SequencerPanelKind::kPitch, 3,
                          {bar.getCentreX(), bar.getCentreY()}, bar);
    assert(seq.step_pitch_offset(3) == 0);

    // Volume fills from the bottom.
    applySequencerBarDrag(seq, SequencerPanelKind::kVolume, 5,
                          {bar.getCentreX(),
                           bar.getBottom() - bar.getHeight() * 0.25F},
                          bar);
    assert(std::fabs(seq.step_velocity(5) - 0.25F) < 0.01F);

    assert(hitTestSequencerBars(geom,
                                {geom.bars[7].getCentreX(),
                                 geom.bars[7].getCentreY()}) == 7);
    assert(hitTestSequencerBars(geom, {-5.0F, 5.0F}) == -1);
}

}  // namespace

int main()
{
    checkModel();
    checkTabs();
    checkBars();
    return 0;
}