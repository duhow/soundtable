// Regression probe for the Envelope (ADSR) panel sustain helpers and
// the shared sustain derivation: the Sustain bar must be editable on
// freshly created modules, whose envelope points start out empty, and
// a sustain dragged down to 0 must read as silence instead of being
// lifted back up to the envelope peak.

#include "MainComponent_ModulePanelEnvelope.h"
#include "core/AudioModules.h"

#include <cassert>

namespace {

using soundtable::Envelope;
using soundtable::EnvelopeSustainAnalysis;
using soundtable::OscillatorModule;
using soundtable::analyseEnvelopeSustain;

// A fresh module carries empty envelope points. The sustain edit must
// seed the canonical ADSR shape and land the dragged level on the
// plateau control points.
void checkFreshModuleSustain()
{
    OscillatorModule osc("osc1");
    auto& env = osc.mutable_envelope();
    assert(env.points_x.empty());
    assert(env.points_y.empty());

    applyEnvelopeSustainLevel(env, 0.42F);

    assert(env.points_x.size() == 5U);
    assert(env.points_y.size() == 5U);
    assert(env.points_y[0] == 0.0F);
    assert(env.points_y[1] == 1.0F);
    assert(env.points_y[2] == 0.42F);
    assert(env.points_y[3] == 0.42F);
    assert(env.points_y[4] == 0.0F);
}

// An envelope that already carries a full point set keeps its shape:
// only the plateau control points change.
void checkExistingPoints()
{
    Envelope env;
    env.points_x = {0.0F, 0.25F, 0.5F, 0.75F, 1.0F};
    env.points_y = {0.0F, 1.0F, 0.8F, 0.8F, 0.0F};

    applyEnvelopeSustainLevel(env, 0.25F);

    assert(env.points_x.size() == 5U);
    assert(env.points_y.size() == 5U);
    assert(env.points_y[2] == 0.25F);
    assert(env.points_y[3] == 0.25F);
    assert(env.points_y[0] == 0.0F);
    assert(env.points_y[1] == 1.0F);
    assert(env.points_y[4] == 0.0F);
}

// The right-hand preset button and the sustain seeding share the same
// canonical shape, with the canonical 0.75 sustain plateau.
void checkCanonicalPresetShape()
{
    Envelope env;
    applyCanonicalEnvelopePoints(env);

    assert(env.points_x.size() == 5U);
    assert(env.points_y.size() == 5U);
    assert(env.points_x[0] == 0.0F);
    assert(env.points_x[4] == 1.0F);
    assert(env.points_y[1] == 1.0F);
    assert(env.points_y[2] == 0.75F);
    assert(env.points_y[3] == 0.75F);
    assert(env.points_y[4] == 0.0F);
}

// A zero-level plateau reads as sustain 0 (silence) instead of being
// lifted back up to the envelope peak: the Sustain bar dragged to 0
// must actually stop the oscillator.
void checkZeroPlateauIsSustain()
{
    Envelope env;
    env.points_x = {0.0F, 0.266667F, 0.533333F, 0.733333F, 1.0F};
    env.points_y = {0.0F, 1.0F, 0.0F, 0.0F, 0.0F};

    const EnvelopeSustainAnalysis analysis = analyseEnvelopeSustain(env);
    assert(analysis.hasSustainPlateau);
    assert(analysis.sustainLevel == 0.0F);
}

// The same zero plateau in the shape used by the bundled Loopdemo
// patch (oscillator id 47): the trailing zero run is wide enough to
// count as a sustain plateau.
void checkLoopdemoZeroPlateau()
{
    Envelope env;
    env.points_x = {0.0F, 0.0F, 0.8F, 1.0F, 1.0F};
    env.points_y = {0.0F, 1.0F, 0.0F, 0.0F, 0.0F};

    const EnvelopeSustainAnalysis analysis = analyseEnvelopeSustain(env);
    assert(analysis.hasSustainPlateau);
    assert(analysis.sustainLevel == 0.0F);
}

// A positive plateau keeps its level, as before.
void checkPositivePlateau()
{
    Envelope env;
    env.points_x = {0.0F, 0.266667F, 0.533333F, 0.733333F, 1.0F};
    env.points_y = {0.0F, 1.0F, 0.75F, 0.75F, 0.0F};

    const EnvelopeSustainAnalysis analysis = analyseEnvelopeSustain(env);
    assert(analysis.hasSustainPlateau);
    assert(analysis.sustainLevel == 0.75F);
}

// Without any flat segment the envelope stays one-shot: the peak
// level is the reference and the plateau flag stays false, so
// `duration` keeps governing the decay.
void checkOneShotFallback()
{
    Envelope env;
    env.points_x = {0.0F, 0.5F, 1.0F};
    env.points_y = {0.0F, 1.0F, 0.0F};

    const EnvelopeSustainAnalysis analysis = analyseEnvelopeSustain(env);
    assert(!analysis.hasSustainPlateau);
    assert(analysis.sustainLevel == 1.0F);
}

// Empty or mismatched points keep the transparent default.
void checkEmptyEnvelope()
{
    Envelope env;
    const EnvelopeSustainAnalysis empty = analyseEnvelopeSustain(env);
    assert(!empty.hasSustainPlateau);
    assert(empty.sustainLevel == 1.0F);

    env.points_y = {0.0F, 1.0F, 0.0F};  // No points_x: mismatch.
    const EnvelopeSustainAnalysis mismatched =
        analyseEnvelopeSustain(env);
    assert(!mismatched.hasSustainPlateau);
    assert(mismatched.sustainLevel == 1.0F);
}

}  // namespace

int main()
{
    checkFreshModuleSustain();
    checkExistingPoints();
    checkCanonicalPresetShape();
    checkZeroPlateauIsSustain();
    checkLoopdemoZeroPlateau();
    checkPositivePlateau();
    checkOneShotFallback();
    checkEmptyEnvelope();
    return 0;
}