#pragma once

#include <juce_gui_extra/juce_gui_extra.h>

// Simple LookAndFeel that, when a bundled TTF is present, forces
// JUCE to use that typeface as the default sans-serif font. This
// avoids querying all system fonts via fontconfig on startup.
//
// The font file is not part of the repository on purpose (see
// DEPENDENCIES.md / licensing). At runtime we look for a
// "soundtable-default.ttf" file next to the resources so that the
// application only needs to open that single file instead of
// scanning /usr/share/fonts.

class SoundtableLookAndFeel : public juce::LookAndFeel_V4 {
public:
    SoundtableLookAndFeel();

private:
    // Picks the first installed sans-serif family from a candidate
    // list as the default typeface name. If none is installed the
    // name is left unset so JUCE falls back to its own platform
    // default instead of forcing a missing family (which would
    // resolve to a null typeface and render all text invisible).
    void applySansSerifFallback();

    juce::Typeface::Ptr embeddedTypeface_;
};
