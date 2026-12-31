// Regression probes for the shared procedural paint helpers
// (drawProceduralModuleIcon / fillTriangleArrow / paintDashedConnection): they pin the
// extraction contract — which icon ids draw, the brightness-driven
// tint direction, the style-dependent effect dots, and that the
// arrow helper fills exactly the triangle through its three points.

#include <cassert>
#include <cstdlib>

#include <juce_graphics/juce_graphics.h>

#include "MainComponentHelpers.h"
#include "ResourceManager.h"

using namespace soundtable::ui;

namespace {

constexpr int kSize = 64;

juce::Image renderIcon(const std::string& iconId,
                       const juce::Colour& body,
                       const ProceduralIconStyle& style)
{
    juce::Image img(juce::Image::ARGB, kSize, kSize, true);
    {
        juce::Graphics g(img);
        g.fillAll(body);
        drawProceduralModuleIcon(g, iconId, 32.0F, 32.0F, 12.0F, body,
                                 style);
    }
    return img;
}

int countPixels(const juce::Image& img,
                bool (*pred)(const juce::Colour&))
{
    int n = 0;
    for (int y = 0; y < kSize; ++y) {
        for (int x = 0; x < kSize; ++x) {
            if (pred(img.getPixelAt(x, y)))
                ++n;
        }
    }
    return n;
}

bool brighterThan(const juce::Colour& c, int threshold)
{
    return c.getAlpha() > 0 &&
           (c.getRed() + c.getGreen() + c.getBlue()) / 3.0F >
               static_cast<float>(threshold);
}

bool darkerThan(const juce::Colour& c, int threshold)
{
    return c.getAlpha() > 0 &&
           (c.getRed() + c.getGreen() + c.getBlue()) / 3.0F <
               static_cast<float>(threshold);
}

}  // namespace

// Helper return contract — true only for the shared icon ids.
void testReturnContract()
{
    juce::Image img(juce::Image::ARGB, kSize, kSize, true);
    juce::Graphics g(img);
    assert(drawProceduralModuleIcon(g, "oscillator", 32, 32, 12,
                                    juce::Colours::black));
    assert(drawProceduralModuleIcon(g, "oscillator_sine", 32, 32, 12,
                                    juce::Colours::black));
    assert(drawProceduralModuleIcon(g, "filter", 32, 32, 12,
                                    juce::Colours::black));
    assert(drawProceduralModuleIcon(g, "effect", 32, 32, 12,
                                    juce::Colours::black));
    assert(!drawProceduralModuleIcon(g, "sampler", 32, 32, 12,
                                     juce::Colours::black));
    assert(!drawProceduralModuleIcon(g, "controller", 32, 32, 12,
                                     juce::Colours::black));
    assert(!drawProceduralModuleIcon(g, "unknown_id", 32, 32, 12,
                                     juce::Colours::black));
}

// Tint direction — dark stroke on bright bodies, light on dark ones.
void testTintByBrightness()
{
    const auto onWhite = renderIcon("filter", juce::Colours::white, {});
    const auto onBlack = renderIcon("filter", juce::Colours::black, {});
    assert(countPixels(onWhite,
                       [](const juce::Colour& p) {
                           return darkerThan(p, 100);
                       }) > 0);
    assert(countPixels(onBlack,
                       [](const juce::Colour& p) {
                           return brighterThan(p, 150);
                       }) > 0);
}

// Effect dots appear only with effectWithDots = true (node style).
void testEffectDotsOnlyWithStyle()
{
    const ProceduralIconStyle nodeStyle{24, 1.6F, 1.5F, true};
    const int plain = countPixels(
        renderIcon("effect", juce::Colours::black, {}),
        [](const juce::Colour& p) { return brighterThan(p, 150); });
    const int dotted = countPixels(
        renderIcon("effect", juce::Colours::black, nodeStyle),
        [](const juce::Colour& p) { return brighterThan(p, 150); });
    assert(dotted > plain);
}

// Wave and filter strokes are drawn for both default and node styles.
void testWaveAndFilterStrokePresent()
{
    const ProceduralIconStyle nodeStyle{24, 1.6F, 1.5F, true};
    for (const std::string id : {"oscillator", "filter"}) {
        assert(countPixels(
                   renderIcon(id, juce::Colours::black, {}),
                   [](const juce::Colour& p) {
                       return brighterThan(p, 150);
                   }) > 0);
        assert(countPixels(
                   renderIcon(id, juce::Colours::black, nodeStyle),
                   [](const juce::Colour& p) {
                       return brighterThan(p, 150);
                   }) > 0);
    }
}

// Arrow helper fills the triangle through the three points only.
void testFillTriangleArrow()
{
    juce::Image img(juce::Image::ARGB, 32, 32, true);
    {
        juce::Graphics g(img);
        fillTriangleArrow(g, juce::Point<float>(4.0F, 4.0F),
                          juce::Point<float>(28.0F, 16.0F),
                          juce::Point<float>(4.0F, 28.0F),
                          juce::Colours::red);
    }
    const auto inside = img.getPixelAt(8, 16);
    const auto outside = img.getPixelAt(28, 4);
    assert(inside.getRed() > 200 && inside.getGreen() < 60);
    assert(outside.getAlpha() == 0 || outside.getRed() < 60);
}

// Compare the reused batched path against the original per-dash renderer.
void testDashedConnectionMatchesPreviousStyle()
{
    const juce::Line<float> cases[] = {
        {4.0F, 8.5F, 56.0F, 8.5F},  // Ends partway through a dash.
        {4.0F, 8.5F, 42.0F, 8.5F},  // Ends in a gap.
        {58.3F, 6.1F, 3.4F, 52.8F}, // Reverse diagonal.
        {12.0F, 15.0F, 12.0F, 18.5F},
        {12.0F, 15.0F, 12.0F, 15.0F},
    };
    juce::Path scratch;
    for (const auto& line : cases) {
        juce::Image expected(juce::Image::ARGB, kSize, kSize, true);
        juce::Image actual(juce::Image::ARGB, kSize, kSize, true);
        const auto colour = juce::Colours::red.withAlpha(0.6F);
        {
            juce::Graphics legacy(expected);
            const float pattern[] = {6.0F, 4.0F};
            legacy.setColour(colour);
            legacy.drawDashedLine(line, pattern, 2, 1.2F);
            juce::Graphics batched(actual);
            batched.setColour(colour);
            paintDashedConnection(batched, line, scratch);
        }
        for (int y = 0; y < kSize; ++y) {
            for (int x = 0; x < kSize; ++x) {
                assert(actual.getPixelAt(x, y) == expected.getPixelAt(x, y));
            }
        }
    }
}

void testResourceZipContainment()
{
    const juce::File tempRoot = juce::File::getSpecialLocation(
                                   juce::File::tempDirectory)
                                    .getChildFile("soundtable-resource-containment");
    tempRoot.deleteRecursively();
    assert(tempRoot.createDirectory().wasOk());
    const juce::File dataHome = tempRoot.getChildFile("data");
    assert(dataHome.createDirectory().wasOk());

    const juce::String previousCwd =
        juce::File::getCurrentWorkingDirectory().getFullPathName();
    const char* previousXdg = std::getenv("XDG_DATA_HOME");
    const juce::String previousXdgValue =
        previousXdg != nullptr ? juce::String(previousXdg) : juce::String();

    assert(dataHome.setAsCurrentWorkingDirectory());
    setenv("XDG_DATA_HOME", dataHome.getFullPathName().toRawUTF8(), 1);

    const juce::File payload = tempRoot.getChildFile("payload.txt");
    assert(payload.replaceWithText("resource"));
    {
        const juce::File zip = dataHome.getChildFile("reactableresources.zip");
        juce::ZipFile::Builder builder;
        builder.addFile(payload, 0, "ok.txt");
        builder.addFile(payload, 0, "../escape.txt");
        builder.addFile(payload, 0, "sub/../../out.txt");
        auto stream = zip.createOutputStream();
        assert(stream != nullptr && builder.writeToStream(*stream, nullptr));
    }

    assert(soundtable::ResourceManager::getInstance().initialize());
    const juce::File resourceDir = dataHome.getChildFile("soundtable");
    assert(resourceDir.getChildFile("ok.txt").existsAsFile());
    assert(!dataHome.getChildFile("escape.txt").exists());
    assert(!tempRoot.getChildFile("out.txt").exists());

    if (previousXdg != nullptr) {
        setenv("XDG_DATA_HOME", previousXdgValue.toRawUTF8(), 1);
    } else {
        unsetenv("XDG_DATA_HOME");
    }
    assert(juce::File(previousCwd).setAsCurrentWorkingDirectory());
    tempRoot.deleteRecursively();
}

int main()
{
    testReturnContract();
    testTintByBrightness();
    testEffectDotsOnlyWithStyle();
    testWaveAndFilterStrokePresent();
    testFillTriangleArrow();
    testDashedConnectionMatchesPreviousStyle();
    testResourceZipContainment();
    return 0;
}
