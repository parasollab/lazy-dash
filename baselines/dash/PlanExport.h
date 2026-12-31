#pragma once

#include "core/Solution.h"
#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "dash/Dash.h"
#include "dash/conflict/ScheduledCbs.h"
#include "dash/hypergraph/ExtendedHypergraph.h"
#include "dash/hypergraph/MotionHypergraph.h"

#include <string>

namespace lazydash::dash {

/// Writes a task plan and its motions into `result` (plan, dense paths, timeline), after
/// checking them with Lazy-DaSH's conflict detection, which shares no code with
/// `BodyConflicts`: exact meshes, every timestep, all bodies. Returns what is wrong with it,
/// or an empty string.
std::string exportPlan(const MotionHypergraph &hm, const BodyModels &models, const MeshVerifier &mesh,
                       const TaskPlan &plan, const TimedMotions &motions, const DashParams &params,
                       Solution &result);

} // namespace lazydash::dash
