#pragma once

#include "core/Scene.h"
#include "core/Solution.h"
#include "core/motion/LazyRoadmap.h"
#include "lazydash/conflict/MotionConflictResolution.h"
#include "lazydash/query/TaskQuery.h"
#include "lazydash/schedule/TimedSchedule.h"

#include <cstdint>

namespace lazydash {

struct LazyDashParams {
    std::uint64_t seed = 1;
    double time_limit = 300.0;       // s, whole run
    int max_outer = 200;             // task iterations (layer 1)
    int max_inner = 30;              // motion iterations per S_T (layers 3-4)
    double lift_growth = 2.0;        // budget growth per lift of tentative C_T
    int max_move_outs = 6;           // task-space expansion: move-out poses per object, rest poses per arm
    std::size_t resolution = 128;    // timesteps per second of the schedule
    double vmax = 1.0;               // rad/s per joint
    DurationParams durations;        // task-query duration estimates
    RoadmapParams roadmap;
    MotionConflictParams motion_conflicts;
    TaskQueryBudget task;
    bool verbose = false;            // stream progress to stderr
};

/// Statistics of a run; clocks in seconds.
struct LazyDashStats {
    int outer_iterations = 0, inner_iterations = 0;
    int task_constraints = 0, tentative_lifted = 0, motion_constraints = 0;
    int known_failure_repeats = 0; // layer-3/4 failures that added nothing to C_T
    int move_outs = 0;             // move-out poses added to H_T
    int ht_vertices = 0, ht_arcs = 0;      // H_T
    std::size_t hte_expansions = 0;        // H_TE vertices expanded, summed over queries
    int hm_vertices = 0, hm_arcs = 0;      // H_M of the final S_T
    std::size_t roadmap_vertices = 0;
    int hh = 0, hv = 0, timing_fixes = 0, arc_repairs = 0, mesh_conflicts = 0;
    double task_construction = 0, motion_construction = 0; // H_T; the lazy roadmaps
    double task_query = 0, motion_query = 0;               // the searches in them, without collision checks
    double task_conflicts = 0, conflict_resolution = 0;
    double scene_checks = 0; // in conflict_resolution: checking the motions found against the scene
    double total = 0;
    std::size_t makespan = 0;              // timesteps
};

struct LazyDashResult : Solution {
    LazyDashStats stats;
};

/// Lazy-DaSH (Alg. 1): task query, task conflict detection, motion query and
/// conflict resolution, with their loops. Each loop has a budget; every failure
/// adds a scoped constraint or grows a representation.
class LazyDash {
public:
    explicit LazyDash(const Scene &scene, LazyDashParams params = {});
    LazyDashResult solve();

private:
    const Scene &scene_;
    LazyDashParams params_;
};

} // namespace lazydash
