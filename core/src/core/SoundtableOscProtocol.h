#pragma once

namespace soundtable::osc {

// Object arguments: signed tracking ID, logical module ID, normalised
// camera X/Y, and angle in degrees. The receiver maps X/Y from [0, 1]
// to [-1, 1] and converts the angle to radians, without clamping.
inline constexpr char kObjectAddress[] = "/soundtable/object";
inline constexpr char kObjectTypeTags[] = ",isfff";
inline constexpr int kObjectArgumentCount = sizeof(kObjectTypeTags) - 2;

// Remove takes one signed tracking ID and docks its module if present.
inline constexpr char kRemoveAddress[] = "/soundtable/remove";
inline constexpr char kRemoveTypeTags[] = ",i";
inline constexpr int kRemoveArgumentCount = sizeof(kRemoveTypeTags) - 2;

// The receiver accepts extra arguments after each required prefix.

}  // namespace soundtable::osc
