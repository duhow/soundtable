#include "TableProject.h"
#include "MainComponent_ModulePanelSubOscillators.h"
#include "core/AudioModules.h"
#include "core/ReactableRtpLoader.h"

#include <cassert>
#include <cmath>
#include <memory>

namespace {

using soundtable::AudioModule;
using soundtable::OscillatorModule;
using soundtable::Scene;

// Model behaviour: defaults, clamping and parameter classification
// without touching the UI layer.
void checkModel()
{
    OscillatorModule osc("osc1");

    // Fresh sub-oscillators are silent, neutral and untuned.
    for (int i = 0; i < OscillatorModule::kMaxSubOscillators; ++i) {
        assert(osc.sub_waveform(i) == 0);
        assert(osc.sub_amplitude(i) == 0.0F);
        assert(osc.sub_detune(i) == 0.0F);
        assert(osc.sub_transpose(i) == 0);
    }
    assert(!osc.sub_tonalizer());

    // Defaults agree with the generic parameter defaults.
    assert(osc.default_parameter_value("sub0_amp") == 0.0F);
    assert(osc.default_parameter_value("sub1_detune") == 0.0F);
    assert(osc.default_parameter_value("sub_tonalizer") == 0.0F);

    // Values outside the supported ranges are clamped.
    osc.set_sub_amplitude(0, 1.5F);
    assert(osc.sub_amplitude(0) == 1.0F);
    osc.set_sub_amplitude(0, -0.5F);
    assert(osc.sub_amplitude(0) == 0.0F);
    osc.set_sub_detune(0, 25.0F);
    assert(osc.sub_detune(0) == 20.0F);
    osc.set_sub_detune(0, -25.0F);
    assert(osc.sub_detune(0) == -20.0F);
    osc.set_sub_transpose(0, 30);
    assert(osc.sub_transpose(0) == 24);
    osc.set_sub_transpose(0, -30);
    assert(osc.sub_transpose(0) == -24);
    osc.set_sub_waveform(0, 7);
    assert(osc.sub_waveform(0) == 3);

    // Out-of-range indices are ignored instead of corrupting state.
    osc.set_sub_amplitude(OscillatorModule::kMaxSubOscillators, 1.0F);
    assert(osc.sub_amplitude(OscillatorModule::kMaxSubOscillators) == 0.0F);
    assert(osc.sub_amplitude(-1) == 0.0F);

    osc.set_sub_tonalizer(true);
    assert(osc.sub_tonalizer());
    osc.set_sub_tonalizer(false);
    assert(!osc.sub_tonalizer());

    // Parameter classification used by default_parameter_value.
    assert(OscillatorModule::is_sub_parameter("sub0_wave"));
    assert(OscillatorModule::is_sub_parameter("sub1_amp"));
    assert(OscillatorModule::is_sub_parameter("sub0_detune"));
    assert(OscillatorModule::is_sub_parameter("sub1_transpose"));
    assert(OscillatorModule::is_sub_parameter("sub_tonalizer"));
    assert(!OscillatorModule::is_sub_parameter("freq"));
    assert(!OscillatorModule::is_sub_parameter("gain"));
    assert(!OscillatorModule::is_sub_parameter("attack"));
    assert(!OscillatorModule::is_sub_parameter("sub0_bogus"));
    assert(!OscillatorModule::is_sub_parameter("subt0_amp"));

    // Envelope stays first; Suboscillators and the Piano roll sit
    // between Envelope and Settings.
    const auto& tabs = osc.supported_settings_tabs();
    assert(tabs.size() == 4);
    assert(tabs[0].kind == AudioModule::SettingsTabKind::kEnvelope);
    assert(tabs[0].icon_id == "tab_envelope");
    assert(tabs[1].kind == AudioModule::SettingsTabKind::kSuboscillators);
    assert(tabs[1].icon_id == "tab_suboscillator");
    assert(tabs[2].kind == AudioModule::SettingsTabKind::kPianoRoll);
    assert(tabs[2].icon_id == "sampleplay");
    assert(tabs[3].kind == AudioModule::SettingsTabKind::kSettings);
}

// Slider mapping: amplitude and detune snap to one decimal, transpose
// stays integral.
void checkSliderMapping()
{
    OscillatorModule osc("osc1");

    applyModuleSubOscillatorSliderValue(osc, 0, 0, 0.75F);
    assert(osc.sub_amplitude(0) == 0.8F);

    applyModuleSubOscillatorSliderValue(osc, 1, 1, 0.9F);
    assert(std::fabs(osc.sub_detune(1) - 16.0F) < 1.0e-3F);

    applyModuleSubOscillatorSliderValue(osc, 1, 2, 0.75F);
    assert(osc.sub_transpose(1) == 12);

    // Extremes stay inside the supported ranges.
    applyModuleSubOscillatorSliderValue(osc, 0, 0, 2.0F);
    assert(osc.sub_amplitude(0) == 1.0F);
    applyModuleSubOscillatorSliderValue(osc, 0, 1, -1.0F);
    assert(osc.sub_detune(0) == -20.0F);
    applyModuleSubOscillatorSliderValue(osc, 0, 2, -1.0F);
    assert(osc.sub_transpose(0) == -24);
}

// The sub-oscillator state survives a table save/load round-trip
// through the generic parameter attributes. A new table places its
// Oscillator tangibles at the standard fiducial ids 46 and 47.
void checkRoundTrip(const juce::File& dir)
{
    Scene scene;
    soundtable::ui::TableProject project;
    project.createNew(scene, 120.0F);

    auto* osc = dynamic_cast<OscillatorModule*>(scene.FindModule("46"));
    assert(osc != nullptr);
    osc->set_sub_amplitude(0, 0.7F);
    osc->set_sub_detune(0, -3.5F);
    osc->set_sub_transpose(0, -12);
    osc->set_sub_waveform(0, 2);
    osc->set_sub_amplitude(1, 0.3F);
    osc->set_sub_transpose(1, 7);
    osc->set_sub_waveform(1, 3);
    osc->set_sub_tonalizer(true);

    const auto output = dir.getChildFile("Subs.rtp");
    assert(project.save(output, scene, false,
                        [](const auto&) { return false; }));

    Scene restored;
    assert(soundtable::LoadReactablePatchFromFile(
        output.getFullPathName().toStdString(), restored, nullptr, nullptr));

    auto* restoredOsc =
        dynamic_cast<OscillatorModule*>(restored.FindModule("46"));
    assert(restoredOsc != nullptr);
    assert(std::fabs(restoredOsc->sub_amplitude(0) - 0.7F) < 1.0e-4F);
    assert(std::fabs(restoredOsc->sub_detune(0) + 3.5F) < 1.0e-4F);
    assert(restoredOsc->sub_transpose(0) == -12);
    assert(restoredOsc->sub_waveform(0) == 2);
    assert(std::fabs(restoredOsc->sub_amplitude(1) - 0.3F) < 1.0e-4F);
    assert(restoredOsc->sub_transpose(1) == 7);
    assert(restoredOsc->sub_waveform(1) == 3);
    assert(restoredOsc->sub_tonalizer());
}

}  // namespace

int main()
{
    checkModel();
    checkSliderMapping();

    const juce::TemporaryFile temporary;
    const auto& dir = temporary.getFile();
    assert(dir.createDirectory().wasOk());
    checkRoundTrip(dir);

    return 0;
}
