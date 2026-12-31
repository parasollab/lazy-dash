#pragma once

#include "lazydash/scene/Scene.h"
#include "lazydash/smart/Smart.h"

#include <string>

namespace lazydash::smart {

/// Replays a solution and checks it at every timestep, on both validity levels and
/// without anything that the planner remembered: arms against the scene, themselves,
/// each other and the resting objects (a hand may touch an object, and the hand that has
/// it, only close to where it can grasp it), objects at rest against the scene and each
/// other, speed and joint limits, that objects move only in a hand, and that they end at
/// a goal. Returns the first problem, or an empty string.
std::string verify(const Scene &scene, const SmartParams &params, const SmartResult &result);

} // namespace lazydash::smart
