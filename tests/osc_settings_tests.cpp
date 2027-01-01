#include "TableProject.h"
#include "MainComponent_ModulePanelOscSettings.h"
#include "core/AudioModules.h"
#include "core/ReactableRtpLoader.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <memory>

namespace {

using soundtable::OscillatorModule;
using soundtable::Scene;

// Model behaviour: bite and sweep default to zero and clamp to
// [0, 1] through the generic parameter store.
void checkModel()
{
    OscillatorModule osc("osc1");

    assert(osc.bite() == 0.0F);
    assert(osc.sweep() == 0.0F);
    assert(osc.default_parameter_value("bite") == 0.0F);
    assert(osc.default_parameter_value("sweep") == 0.0F);

    osc.set_bite(1.5F);
    assert(osc.bite() == 1.0F);
    osc.set_bite(-0.5F);
    assert(osc.bite() == 0.0F);
    osc.set_sweep(0.7F);
    assert(std::fabs(osc.sweep() - 0.7F) < 1.0e-4F);
    osc.set_sweep(std::numeric_limits<float>::quiet_NaN());
    assert(osc.sweep() == 0.0F);
}

// Slider mapping: both sliders snap to one decimal so the readout
// matches the audible value, and extremes stay inside [0, 1].
void checkSliderMapping()
{
    OscillatorModule osc("osc1");

    applyModuleOscSettingsSliderValue(osc, 0, 0.75F);
    assert(std::fabs(osc.bite() - 0.8F) < 1.0e-4F);

    applyModuleOscSettingsSliderValue(osc, 1, 0.25F);
    assert(std::fabs(osc.sweep() - 0.3F) < 1.0e-4F);

    applyModuleOscSettingsSliderValue(osc, 0, 2.0F);
    assert(osc.bite() == 1.0F);
    applyModuleOscSettingsSliderValue(osc, 1, -1.0F);
    assert(osc.sweep() == 0.0F);
}

// Hit-testing maps a pointer across a slider row in [0, 1].
void checkHitTest()
{
    const juce::Rectangle<float> panel(0.0F, 0.0F, 200.0F, 60.0F);
    const auto geom = computeModuleOscSettingsGeometry(panel);

    // The sliders sit in parts 2 and 4 of a five-part division,
    // centred with equal spacing between them.
    const float part = panel.getHeight() / 5.0F;
    assert(std::fabs(geom.biteRow.getY() - part) < 2.0F);
    assert(std::fabs(geom.sweepRow.getY() - 3.0F * part) < 2.0F);

    // Both rows are inset from the panel edges so the markers at
    // 0.0 and 1.0 stay inside the border.
    assert(geom.biteRow.getX() > panel.getX());
    assert(geom.biteRow.getRight() < panel.getRight());
    assert(geom.sweepRow.getX() > panel.getX());
    assert(geom.sweepRow.getRight() < panel.getRight());

    const auto biteHit = hitTestModuleOscSettings(
        panel, {geom.biteRow.getX() + 0.5F, geom.biteRow.getCentreY()});
    assert(biteHit.kind == ModuleOscSettingsHitKind::kBite);
    assert(biteHit.value01 >= 0.0F && biteHit.value01 < 0.01F);

    const auto biteRight = hitTestModuleOscSettings(
        panel, {geom.biteRow.getRight() - 0.5F,
                geom.biteRow.getCentreY()});
    assert(biteRight.kind == ModuleOscSettingsHitKind::kBite);
    assert(biteRight.value01 > 0.99F);

    const auto sweepHit = hitTestModuleOscSettings(
        panel, {geom.sweepRow.getCentreX(), geom.sweepRow.getCentreY()});
    assert(sweepHit.kind == ModuleOscSettingsHitKind::kSweep);
    assert(std::fabs(sweepHit.value01 - 0.5F) < 1.0e-2F);

    const auto outside = hitTestModuleOscSettings(panel, {-5.0F, 5.0F});
    assert(outside.kind == ModuleOscSettingsHitKind::kNone);
}

// The settings survive a table save/load round-trip through the
// generic parameter attributes. A new table places its Oscillator
// tangibles at the standard fiducial ids 46 and 47.
void checkRoundTrip(const juce::File& dir)
{
    Scene scene;
    soundtable::ui::TableProject project;
    project.createNew(scene, 120.0F);

    auto* osc = dynamic_cast<OscillatorModule*>(scene.FindModule("46"));
    assert(osc != nullptr);
    osc->set_bite(0.7F);
    osc->set_sweep(0.4F);

    const auto output = dir.getChildFile("Settings.rtp");
    assert(project.save(output, scene, false,
                        [](const auto&) { return false; }));

    Scene restored;
    assert(soundtable::LoadReactablePatchFromFile(
        output.getFullPathName().toStdString(), restored, nullptr, nullptr));

    auto* restoredOsc =
        dynamic_cast<OscillatorModule*>(restored.FindModule("46"));
    assert(restoredOsc != nullptr);
    assert(std::fabs(restoredOsc->bite() - 0.7F) < 1.0e-4F);
    assert(std::fabs(restoredOsc->sweep() - 0.4F) < 1.0e-4F);
}

}  // namespace

int main()
{
    checkModel();
    checkSliderMapping();
    checkHitTest();

    const juce::TemporaryFile temporary;
    const auto& dir = temporary.getFile();
    assert(dir.createDirectory().wasOk());
    checkRoundTrip(dir);

    return 0;
}