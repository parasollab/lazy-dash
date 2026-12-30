#pragma once

#include "lazydash/dash/Dash.h"
#include "lazydash/dash/Histories.h"
#include "lazydash/dash/MotionHypergraph.h"
#include "lazydash/dash/MotionPlan.h"
#include "lazydash/dash/ScheduledCbs.h"
#include "lazydash/planning/LazyDash.h"
#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"

#include <string>

namespace lazydash::dash {

/// Writes a solution into `result` in Lazy-DaSH's terms (plan, dense paths, timeline), after
/// checking it with Lazy-DaSH's conflict detection, which shares no code with
/// `BodyConflicts`: exact meshes, every timestep, all bodies. Returns what is wrong with it,
/// or an empty string.
std::string exportPlan(const MotionHypergraph &hm, const BodyModels &models, const MeshVerifier &mesh,
                       const TaskPlan &plan, const TimedMotions &motions, const DashParams &params,
                       LazyDashResult &result);

} // namespace lazydash::dash
