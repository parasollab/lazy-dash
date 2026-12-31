#pragma once

#include "core/Scene.h"
#include "core/Solution.h"
#include "lazydash/LazyDash.h"

#include <string>

namespace lazydash {

/// Write a solution as CoMotion viewer `*_result.json` plus a `lazydash` block (the
/// statistics in `stats`, a JSON object, then task plan, log and timeline). The robots' URDFs are
/// named relative to the repository, which interface/viewer/serve.py serves; `stride` keeps every
/// stride-th timestep.
std::string solutionJson(const Scene &scene, const Solution &solution, const std::string &planner,
                         const std::string &stats, int stride = 1);

/// A run of Lazy-DaSH in this format.
std::string resultJson(const Scene &scene, const LazyDashResult &result, int stride = 1);

/// Only the statistics, as one JSON object (for benchmark logs).
std::string statsJson(const LazyDashResult &result);

} // namespace lazydash
