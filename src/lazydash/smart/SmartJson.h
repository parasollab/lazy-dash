#pragma once

#include "lazydash/scene/Scene.h"
#include "lazydash/smart/Smart.h"

#include <string>

namespace lazydash::smart {

/// The statistics of a run as one JSON object. Keys that Lazy-DaSH has as well
/// (`success`, `planning_time`, `makespan`, ...) mean the same, but times are s of CPU time.
std::string statsJson(const SmartResult &result);

/// A run in the format of lazydash::resultJson, for the same viewers.
std::string resultJson(const Scene &scene, const SmartResult &result, int stride = 1);

} // namespace lazydash::smart
