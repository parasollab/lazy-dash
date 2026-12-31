#pragma once

#include "lazydash/dash/Dash.h"
#include "lazydash/scene/Scene.h"

#include <string>

namespace lazydash::dash {

/// The statistics of a run as one JSON object. Keys that Lazy-DaSH has as well
/// (`success`, `planning_time`, `makespan`, ...) mean the same.
std::string statsJson(const DashResult &result, const DashParams &params);

/// A run in the format of lazydash::resultJson, for the same viewers.
std::string resultJson(const Scene &scene, const DashResult &result, const DashParams &params, int stride = 1);

} // namespace lazydash::dash
