#include "core/SpatialRoutingGeometry.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "core/AudioModules.h"

namespace soundtable {

namespace {
constexpr float kPi = std::numbers::pi_v<float>;

bool hasDirection(float x, float y)
{
    return std::abs(x) >= 1.0e-4F || std::abs(y) >= 1.0e-4F;
}
}  // namespace

bool isConnectionGeometricallyActive(const ObjectInstance& from, const ObjectInstance& to)
{
    // Both positions are relative to the table centre. Reject near-centre
    // objects, where a small movement would produce a large angle change.
    if (!hasDirection(from.x(), from.y()) || !hasDirection(to.x(), to.y())) {
        return false;
    }

    const auto fromAngle = std::atan2(from.y(), from.x());
    const auto toAngle = std::atan2(to.y(), to.x());
    float angleDifference = toAngle - fromAngle;
    if (angleDifference > kPi) {
        angleDifference -= 2.0F * kPi;
    } else if (angleDifference < -kPi) {
        angleDifference += 2.0F * kPi;
    }

    // The automatic routing cone spans 120 degrees around the source bearing.
    constexpr float halfCone = 60.0F * (kPi / 180.0F);
    return std::abs(angleDifference) <= halfCone;
}

float moduleControlRotation(const ObjectInstance& source, const Scene& scene,
                            std::span<const AudioGraph::Edge> edges)
{
    if (source.docked() || !source.inside_music_area()) {
        return 0.0F;
    }

    const float masterRotation = std::atan2(source.y(), source.x()) - kPi / 2.0F;
    const ObjectInstance* destination = nullptr;
    bool hasOutput = false;
    for (const auto& edge : edges) {
        if (edge.from_module_id != source.logical_id()) {
            continue;
        }
        const ObjectInstance* target = nullptr;
        if (edge.to_module_id != MASTER_OUTPUT_ID) {
            const auto& objects = scene.objects();
            const auto it = std::ranges::find_if(objects, [&](const auto& entry) {
                return entry.second.logical_id() == edge.to_module_id;
            });
            if (it == objects.end() || it->second.docked() || !it->second.inside_music_area() ||
                (!edge.is_hardlink && !isConnectionGeometricallyActive(source, it->second))) {
                continue;
            }
            target = &it->second;
        }
        if (hasOutput) {
            return masterRotation;
        }
        hasOutput = true;
        destination = target;
    }

    if (destination == nullptr) {
        return masterRotation;
    }
    // Local up points along negative y, so use the reversed vector
    // with the same angle convention as the Master radial.
    const float dx = source.x() - destination->x();
    const float dy = source.y() - destination->y();
    return hasDirection(dx, dy) ? std::atan2(dy, dx) - kPi / 2.0F : masterRotation;
}

}  // namespace soundtable
