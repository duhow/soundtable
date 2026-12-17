#pragma once

#include <span>

#include "core/AudioGraph.h"

namespace soundtable {

bool isConnectionGeometricallyActive(const ObjectInstance& from, const ObjectInstance& to);

// Rotates a module's local up axis towards its single spatial output. The
// table centre remains the reference for Master, no output, or multiple outputs.
float moduleControlRotation(const ObjectInstance& source, const Scene& scene,
                            std::span<const AudioGraph::Edge> edges);

}  // namespace soundtable
