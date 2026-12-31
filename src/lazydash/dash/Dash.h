#pragma once

#include "lazydash/dash/MotionHypergraph.h"
#include "lazydash/dash/ScheduledCbs.h"
#include "lazydash/planning/LazyDash.h"
#include "lazydash/scene/Scene.h"

#include <cstdint>

namespace lazydash::dash {

struct DashParams {
    /// Greedy-MM-DaSH: the greedy query, first solution. Otherwise MM-DaSH: Next-Best
    /// Search with the A*-like query, optimal for the representation (paper, Sec. VIII-A).
    bool greedy = false;
    /// Greedy-MM-DaSH asks for another task plan as long as each failure gives a new scheduling
    /// constraint, before it lets the representation grow. Otherwise it makes a single attempt
    /// per representation (see Dash).
    bool retry = true;
    std::uint64_t seed = 1;
    double time_limit = 1000.0; // s, whole run
    /// Bodies must not come closer than Lazy-DaSH's planning padding, on top of not colliding.
    bool margin = false;
    /// GB that a task query may take, roughly. What it explores can grow exponentially with the
    /// objects; a run that needs more fails.
    double query_memory = 8;
    RepresentationParams representation;
    CbsParams cbs;
    bool verbose = false; // progress to stderr
};

struct DashStats {
    // Seconds. The paper reports `construction` and everything after it separately.
    double construction = 0; // of the first representation that contains a solution
    double expansion = 0;    // of it later on
    double query = 0, conflict_resolution = 0, verification = 0, total = 0;
    double first_solution = 0;    // when the first solution was found
    std::size_t first_makespan = 0, makespan = 0; // timesteps
    double lower_bound = 0;       // MM-DaSH: of the cost in this representation
    int rounds = 0;               // of construction
    int ht_vertices = 0, ht_arcs = 0, hm_vertices = 0, hm_arcs = 0;
    std::size_t roadmap_nodes = 0;
    int move_outs = 0;            // sampled move-out poses
    int task_plans = 0;           // S_opt tried
    int hte_arcs = 0;             // H_TE hyperarcs explored, or histories of the greedy query
    int constraints = 0;          // scheduling constraints
    int cbs_nodes = 0, conflicts = 0, gave_up = 0;
};

struct DashResult {
    DashStats stats;
    /// The plan in the form Lazy-DaSH's results have, for the viewers and scripts.
    LazyDashResult plan;
};

/// DaSH (Motes et al., "Hypergraph-Based Multi-robot Task and Motion Planning", T-RO 2023)
/// for multi-manipulator rearrangement, the method that Lazy-DaSH extends. It builds the
/// whole decoupled representation first: every transition sampled, every move planned.
///
/// MM-DaSH then runs Next-Best Search (Alg. 5): it takes the cheapest task plan, ignoring
/// collisions between bodies (a lower bound), and resolves its conflicts with scheduled CBS-MP
/// (an upper bound), until the bounds meet. If no task plan works, the representation grows.
/// Greedy-MM-DaSH returns the first task plan of the greedy query whose conflicts it can resolve.
///
/// The only feedback is the paper's: scheduling constraints from pairs of motions or resting
/// bodies that exclude each other, for good. What the paper leaves open or does differently:
/// - Greedy-MM-DaSH asks for further task plans of the same representation as long as each
///   failure gives a new constraint, like the authors' code in PPL. The Shelving times in
///   Fig. 13b look like that: it is as fast as MM-DaSH there. The paper's text (Sec. IV-F5 and
///   VIII-A) lets the representation grow after a single attempt: turn DashParams::retry off.
/// - Every pair has a resting body in it. The paper also names pairs of motions, but one of two
///   motions can always wait here until the other is over.
/// - An arm does not move twice in a row, as in PPL, except in the greedy query after it had to
///   make way. Roadmaps are PRM* with at least 10 neighbours per vertex, and every round tries
///   to join the components that are left.
/// - An object may have to be put down in between, as in Stocking or Lab inspection. For that, every growth
///   of the representation also samples move-out poses for every object, without a reason to
///   pick one (see RepresentationParams::move_outs). PPL samples them in the first round too, if
///   asked to (`numUnactuatedSamples`, 0 by default).
/// - The queries only look for monotone plans (see Histories::monotone); otherwise one without
///   a solution would never end.
/// - Conflict resolution gives up on a task plan after very many nodes (see CbsParams). It
///   checks the exact meshes of all arms and blocks, idle ones included.
/// - A query that needs too much memory ends the run (see DashParams::query_memory).
/// - Moves take as long as Lazy-DaSH's by default (see RepresentationParams::paper_durations).
/// - Two steps cost less than in PPL, with the same outcome: one search of a roadmap gives all
///   moves into a pose, instead of one query per pair of poses, and the A*-like query does not copy
///   the weights of all vertices for every hyperarc. So construction grows more slowly with the
///   number of objects than in the papers.
class Dash {
public:
    explicit Dash(const Scene &scene, DashParams params = {}) : scene_(scene), params_(params) {}
    DashResult solve();

private:
    const Scene &scene_;
    DashParams params_;
};

} // namespace lazydash::dash
