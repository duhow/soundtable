#include "SoundtableLookAndFeel.h"
#include "ResourceManager.h"

namespace {

// Sans-serif families tried, in order of preference, when no
// bundled TTF is available. JUCE resolves family names by exact
// match against the fonts it can scan on this system, so a
// hardcoded name that is not installed (e.g. "DejaVu Sans" on
// distros shipping Noto/Liberation instead) resolves to a null
// typeface and every drawText becomes invisible.
constexpr const char* kSansSerifFallbackFamilies[] = {
    "DejaVu Sans",
    "Liberation Sans",
    "Noto Sans",
    "Droid Sans",
    "Verdana",
    "Arial",
};

// Try to locate an optional bundled TTF that the user can drop
// into the project without changing code. We intentionally do not
// ship any third-party font in the repo; this loader is purely
// best-effort.
[[nodiscard]] juce::File findEmbeddedFontFile()
{
    // The LookAndFeel is constructed before SoundtableApplication::
    // initialise() runs, so the resource manager may not be
    // initialised yet. initialize() is idempotent, and Main.cpp
    // calls it again right after startup.
    soundtable::ResourceManager::getInstance().initialize();

    const juce::File candidates[] = {
        // Preferred location: user resource directory managed by
        // ResourceManager, typically
        // ~/.local/share/soundtable/Resources/default.ttf.
        soundtable::ResourceManager::getInstance()
            .getResourceFile("Resources/default.ttf"),

        // Development-time fallbacks next to the repository or binary.
        juce::File::getSpecialLocation(
            juce::File::currentApplicationFile)
            .getParentDirectory()
            .getParentDirectory()
            .getChildFile("resources/default.ttf"),
    };

    for (const auto& file : candidates) {
        if (file.existsAsFile()) {
            return file;
        }
    }

    return {};
}

}  // namespace

void SoundtableLookAndFeel::applySansSerifFallback()
{
    const auto availableFamilies = juce::Font::findAllTypefaceNames();

    for (const auto* family : kSansSerifFallbackFamilies) {
        if (availableFamilies.contains(family)) {
            setDefaultSansSerifTypefaceName(family);
            return;
        }
    }

    // No candidate family is installed: leave the default name
    // empty so LookAndFeel::getTypefaceForFont defers to
    // Font::getDefaultTypefaceForFont() (JUCE's own platform
    // default) instead of forcing a missing family.
}

SoundtableLookAndFeel::SoundtableLookAndFeel()
{
    const auto fontFile = findEmbeddedFontFile();
    if (!fontFile.existsAsFile()) {
        // No bundled font found: fall back to the first installed
        // sans-serif family from the candidate list. Fontconfig
        // will resolve this name without needing to scan every
        // file in /usr/share/fonts.
        applySansSerifFallback();
        return;
    }

    juce::FileInputStream input(fontFile);
    if (!input.openedOk()) {
        return;
    }

    juce::MemoryBlock data;
    if (!input.readIntoMemoryBlock(data)) {
        return;
    }

    if (data.getSize() == 0) {
        return;
    }

    embeddedTypeface_ = juce::Typeface::createSystemTypefaceFor(
        data.getData(), static_cast<size_t>(data.getSize()));

    if (embeddedTypeface_ != nullptr) {
        // Force JUCE to use this typeface as the default sans serif
        // font, avoiding a full fontconfig scan over the system
        // font directories.
        setDefaultSansSerifTypeface(embeddedTypeface_);
    } else {
        // If the embedded font could not be created for any reason,
        // still provide a deterministic sans-serif fallback.
        applySansSerifFallback();
    }
}
