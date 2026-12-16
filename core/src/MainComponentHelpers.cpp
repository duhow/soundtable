#include "MainComponentHelpers.h"

#include <algorithm>
#include <cmath>

#include "ResourceManager.h"

namespace soundtable::ui {

juce::Colour colourFromArgb(const std::uint32_t argb)
{
    // JUCE almacena internamente los colores como ARGB en un `uint32`,
    // por lo que podemos pasar directamente nuestro valor `0xAARRGGBB`
    // al constructor que acepta un entero en ese formato.
    return juce::Colour(static_cast<juce::uint32>(argb));
}

std::string makeConnectionKey(const soundtable::Connection& c)
{
    std::string key;
    key.reserve(c.from_module_id.size() + c.from_port_name.size() +
                c.to_module_id.size() + c.to_port_name.size() + 4U);
    key.append(c.from_module_id)
        .append(1U, ':')
        .append(c.from_port_name)
        .append(1U, '>')
        .append(c.to_module_id)
        .append(1U, ':')
        .append(c.to_port_name);
    return key;
}

std::string makeObjectPairKey(std::int64_t a, std::int64_t b)
{
    if (a > b) {
        std::swap(a, b);
    }
    std::string key;
    key.reserve(32U);
    key.append(std::to_string(a)).append(1U, '>').append(
        std::to_string(b));
    return key;
}

std::string makeModulePairKey(const std::string& fromId,
                              const std::string& toId)
{
    std::string key;
    key.reserve(fromId.size() + toId.size() + 1U);
    key.append(fromId).append(1U, '>').append(toId);
    return key;
}

std::string makeModulePairKey(const soundtable::Connection& conn)
{
    std::string key;
    key.reserve(conn.from_module_id.size() + conn.to_module_id.size() + 1U);
    key.append(conn.from_module_id).append(1U, '>').append(conn.to_module_id);
    return key;
}

bool isConnectionGeometricallyActive(const soundtable::ObjectInstance& fromObj,
                                     const soundtable::ObjectInstance& toObj)
{
    // ObjectInstance positions are expressed in a centre-origin table
    // coordinate system where the table centre is (0,0) and the table
    // border lies at radius 1. Work directly in that space so geometric
    // tests remain independent of the current component size.

    const float fromDx = fromObj.x();
    const float fromDy = fromObj.y();
    const float toDx = toObj.x();
    const float toDy = toObj.y();

    // Ignore degenerate cases extremely close to the table centre to
    // avoid noisy angle estimates.
    if (std::abs(fromDx) < 1.0e-4F && std::abs(fromDy) < 1.0e-4F) {
        return false;
    }
    if (std::abs(toDx) < 1.0e-4F && std::abs(toDy) < 1.0e-4F) {
        return false;
    }

    const float fromAngle = std::atan2(fromDy, fromDx);
    const float toAngle = std::atan2(toDy, toDx);

    float diff = toAngle - fromAngle;
    const float pi = juce::MathConstants<float>::pi;
    const float twoPi = juce::MathConstants<float>::twoPi;
    while (diff > pi) {
        diff -= twoPi;
    }
    while (diff < -pi) {
        diff += twoPi;
    }

    // Use a 120º cone (60º half-angle) around the centre so that
    // modules only form a dynamic connection when they are reasonably
    // aligned in direction, not across the whole quadrant.
    const float halfCone = juce::degreesToRadians(60.0F);
    return std::abs(diff) <= halfCone;
}

juce::File loadFile(const juce::String& relativePath)
{
    // First, try to load from the user resource directory (XDG-based).
    // Callers pass paths like "Resources/default.rtp", "Samples/foo.wav",
    // etc., which are resolved relative to the ResourceManager root
    // (typically $XDG_DATA_HOME/soundtable or $HOME/.local/share/soundtable).
    const ResourceManager& resourceMgr = ResourceManager::getInstance();
    if (resourceMgr.isInitialized()) {
        const juce::File userResourceFile =
            resourceMgr.getResourceFile(relativePath);
        if (userResourceFile.existsAsFile()) {
            return userResourceFile;
        }
    }

    // Fallback: search in predefined locations relative to cwd and executable.
    // Maintain backward compatibility with legacy layouts where resources
    // lived under a com.reactable/ subtree next to the executable or repo.
    juce::File candidates[10];
    int candidateCount = 0;

    const juce::File cwd = juce::File::getCurrentWorkingDirectory();
    candidates[candidateCount++] = cwd.getChildFile(relativePath);
    candidates[candidateCount++] =
        cwd.getChildFile("../" + relativePath);
    candidates[candidateCount++] =
        cwd.getChildFile("../../" + relativePath);
    candidates[candidateCount++] =
        cwd.getChildFile("com.reactable/" + relativePath);

    const juce::File exeDir = juce::File::getSpecialLocation(
                                      juce::File::currentExecutableFile)
                                      .getParentDirectory();
    candidates[candidateCount++] = exeDir.getChildFile(relativePath);
    candidates[candidateCount++] =
        exeDir.getChildFile("../" + relativePath);
    candidates[candidateCount++] =
        exeDir.getChildFile("../../" + relativePath);
    candidates[candidateCount++] =
        exeDir.getParentDirectory().getChildFile(relativePath);
    candidates[candidateCount++] = exeDir.getParentDirectory().getChildFile(
        "../" + relativePath);

    for (int i = 0; i < candidateCount; ++i) {
        const juce::File& f = candidates[i];
        if (f.existsAsFile()) {
            return f;
        }
    }

    return juce::File();
}

bool lineSegmentsIntersect(const juce::Point<float>& p1,
                          const juce::Point<float>& p2,
                          const juce::Point<float>& q1,
                          const juce::Point<float>& q2,
                          float threshold)
{
    // Check if segment p1->p2 is close to segment q1->q2 by computing
    // the minimum distance between the two segments.
    const auto segmentPointDistance = [](const juce::Point<float>& p,
                                         const juce::Point<float>& a,
                                         const juce::Point<float>& b) {
        const auto ap = p - a;
        const auto ab = b - a;
        const float abLengthSq = ab.x * ab.x + ab.y * ab.y;
        if (abLengthSq < 1e-6F) {
            return ap.getDistanceFrom(juce::Point<float>(0.0F, 0.0F));
        }
        const float t = juce::jlimit(
            0.0F, 1.0F,
            (ap.x * ab.x + ap.y * ab.y) / abLengthSq);
        const auto closest = a + ab * t;
        return p.getDistanceFrom(closest);
    };

    // Check both endpoints of each segment against the other segment.
    const float d1 = segmentPointDistance(p1, q1, q2);
    const float d2 = segmentPointDistance(p2, q1, q2);
    const float d3 = segmentPointDistance(q1, p1, p2);
    const float d4 = segmentPointDistance(q2, p1, p2);

    const float minDist = std::min({d1, d2, d3, d4});
    return minDist <= threshold;
}

bool generateConnectionFromModules(
    const AudioModule& moduleA,
    const AudioModule& moduleB,
    bool isHardlink,
    Connection& outConnection)
{
    std::string fromId;
    std::string toId;

    if (moduleA.CanConnectTo(moduleB)) {
      fromId = moduleA.id();
      toId = moduleB.id();
    } else if (moduleB.CanConnectTo(moduleA)) {
      fromId = moduleB.id();
      toId = moduleA.id();
    } else {
      return false;
    }

    Connection conn{fromId, "out", toId, "in", isHardlink};
    outConnection = conn;
    return true;
}

juce::Colour proceduralIconTint(const juce::Colour& bodyColour)
{
    // Dynamically tint based on brightness.
    return bodyColour.getBrightness() > 0.6F
               ? juce::Colour::fromRGB(0x20, 0x20, 0x20)
               : juce::Colours::white;
}

bool drawProceduralModuleIcon(juce::Graphics& g,
                              const std::string& iconId,
                              const float cx,
                              const float cy,
                              const float iconRadius,
                              const juce::Colour& bodyColour,
                              const ProceduralIconStyle& style)
{
    const bool isOscillatorIcon =
        (iconId == "oscillator" || iconId.rfind("oscillator_", 0) == 0);

    if (!isOscillatorIcon && iconId != "filter" && iconId != "effect")
        return false;

    g.setColour(proceduralIconTint(bodyColour).withAlpha(0.9F));

    const float left = cx - iconRadius;
    const float right = cx + iconRadius;
    const float top = cy - iconRadius * 0.5F;
    const float midY = cy;
    const float bottom = cy + iconRadius * 0.5F;

    if (isOscillatorIcon) {
        juce::Path wave;
        const int segments = style.waveSegments;
        for (int i = 0; i <= segments; ++i) {
            const float t = static_cast<float>(i) /
                            static_cast<float>(segments);
            const float x = juce::jmap(t, 0.0F, 1.0F, left, right);
            const float s = std::sin(t * juce::MathConstants<float>::twoPi);
            const float y = midY - s * iconRadius * 0.4F;
            if (i == 0) {
                wave.startNewSubPath(x, y);
            } else {
                wave.lineTo(x, y);
            }
        }
        g.strokePath(wave, juce::PathStrokeType(style.strokeThickness));
    } else if (iconId == "filter") {
        juce::Path curve;
        curve.startNewSubPath(left, bottom);
        curve.quadraticTo({cx, top}, {right, midY});
        g.strokePath(curve, juce::PathStrokeType(style.strokeThickness));
    } else {  // "effect"
        const float r = iconRadius * 0.6F;
        g.drawEllipse(cx - r, cy - r, r * 2.0F, r * 2.0F,
                      style.effectStrokeThickness);
        if (style.effectWithDots) {
            for (int i = 0; i < 3; ++i) {
                const float a = juce::MathConstants<float>::twoPi *
                                static_cast<float>(i) / 3.0F;
                const float ex = cx + r * std::cos(a);
                const float ey = cy + r * std::sin(a);
                g.fillEllipse(ex - 2.0F, ey - 2.0F, 4.0F, 4.0F);
            }
        }
    }
    return true;
}

void fillTriangleArrow(juce::Graphics& g,
                       const juce::Point<float>& a,
                       const juce::Point<float>& b,
                       const juce::Point<float>& c,
                       const juce::Colour& colour)
{
    juce::Path tri;
    tri.startNewSubPath(a.x, a.y);
    tri.lineTo(b.x, b.y);
    tri.lineTo(c.x, c.y);
    tri.closeSubPath();

    g.setColour(colour);
    g.fillPath(tri);
}

}  // namespace soundtable::ui
