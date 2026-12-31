#pragma once

#include "lazydash/planning/LazyDash.h"
#include "lazydash/scene/Scene.h"

#include <string>

namespace lazydash {

/// Write a run as CoMotion viewer `*_result.json` plus a `lazydash` block (success,
/// statistics, task plan, log). The robots' URDFs are named relative to the repository, which
/// viewer/serve.py serves; `stride` keeps every stride-th timestep.
std::string resultJson(const Scene &scene, const LazyDashResult &result, int stride = 1);

/// Only the statistics, as one JSON object (for benchmark logs).
std::string statsJson(const LazyDashResult &result);

} // namespace lazydash
