#pragma once

#include "core/Scene.h"
#include "dash/Dash.h"

#include <string>

namespace lazydash::dash {

/// The statistics of a run as one JSON object. Keys that Lazy-DaSH has as well
/// (`success`, `planning_time`, `makespan`, ...) mean the same.
std::string statsJson(const DashResult &result, const DashParams &params);

/// A run in the format of solutionJson, for the same viewers.
std::string resultJson(const Scene &scene, const DashResult &result, const DashParams &params, int stride = 1);

} // namespace lazydash::dash
