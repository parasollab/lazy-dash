#pragma once

#include "lazydash/planning/LazyDash.h"
#include "lazydash/scene/Scene.h"
#include "lazydash/smart/ArmRoadmap.h"
#include "lazydash/smart/Mapf.h"
#include "lazydash/smart/ModeGraph.h"

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace lazydash::smart {

struct SmartParams {
    std::uint64_t seed = 1;
    Guidance guidance = Guidance::Smart; // or one of the paper's comparison points
    double time_limit = 300.0;    // s of CPU time, whole run
    bool improve = false;         // go on after the first solution, until the time limit
    double goal_bias = 0.5;       // select_mode: fraction that takes a mode with the most progress
    double arm_bias = 0.8;        // extend, when it explores: fraction of the arms that follow H
    double sample_fraction = 0.02; // of the later expansions of a mode that add transitions
    int transition_samples = 5;   // per action, as in the paper
    ArmRoadmapParams roadmap;
    bool verbose = false;         // stream progress to stderr
};

struct SmartStats {
    int iterations = 0;
    int modes = 0;                // τ's: sequences of actions in the tree
    std::size_t tree_vertices = 0;
    std::size_t transitions = 0;  // sampled
    std::size_t roadmap_edges_checked = 0, motion_pairs_checked = 0;
    int mapf_queries = 0, mapf_programs = 0;
    int banned_edges = 0;         // of the mode graph: actions that turned out to be impossible
    int steps = 0;                // of the solution; the paper calls this the number of actions
    int actions = 0;              // picks, places and handoffs in them
    // All times are s of CPU time.
    double construction = 0.0;    // models, mode graph, the arms' roadmaps
    double mapf = 0.0;
    double sampling = 0.0;        // of transitions, with their collision checks
    double checks = 0.0;          // all collision checks
    double first_solution = 0.0;
    std::size_t first_makespan = 0;
};

/// An action of the solution, timed (timesteps).
struct TimedAction {
    ActionType type = ActionType::Pick;
    int object = -1;
    int arm = -1, grasp = -1;     // the arm that picks or places, or the giver
    int arm2 = -1, grasp2 = -1;   // the receiver of a handoff
    int step = 0;                 // actions of one step start together
    std::size_t start = 0, exchange = 0, end = 0; // the object changes hands at `exchange`
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity(); // of the object, picked or placed
};

struct SmartResult : LazyDashResult {
    SmartStats smart;
    std::vector<TimedAction> actions;
};

/// SMART (Shome and Bekris, "Synchronized Multi-Arm Rearrangement Guided by Mode
/// Graphs with Capacity Constraints", WAFR 2020), a baseline for Lazy-DaSH: a tree over
/// the arms' configurations and the objects' modes, grown in the implicit tensor product
/// of the arms' roadmaps as in dRRT*, and guided by multi-agent path finding (MAPF) for
/// the objects on a mode graph with capacities.
///
/// As in the paper, an object must not be in the way of an action on another one
/// (Condition 3: tabletop scenes, not shelves or stacks). An object at its goal counts as
/// done, so scenes in which one is to be picked up and put back (Lab inspection) are refused.
///
/// The cost of a solution is its makespan. The arms start each motion in the tree together
/// and wait for the last one, which counts. The paper defines the cost as the longest path
/// of an arm, but reports durations that grow with the number of steps also if most arms
/// wait; the implementation in PPL (reference/smart-ppl) adds up the longest motions, too.
///
/// Choices where the paper leaves something open, and differences from it:
/// - It gives no value for arm_bias. With 0.8, durations are like those in the paper; with
///   0.5, as in PPL, they are longer.
/// - T_max = r k steps can be too few (two arms and two objects may need 6). If there is
///   no solution, the integer program is repeated with twice as many, up to three times.
/// - Every integer program is solved to the end (with HiGHS), since the paper mentions no
///   limit. That can take minutes with more objects than the four in the paper.
/// - Placement regions of the scene are divided by the arms that reach them. A start or
///   goal outside of them is a region of its own.
/// - Sequential takes the objects in the order of the scene; Greedy gives the next move
///   to as many objects as can move together, in that order.
/// - Each run builds the roadmaps and checks all of their edges before the search, and its
///   time includes that, as in the DaSH paper. The SMART paper does not say if its times do.
/// - A mode is known by the transitions that led to it, so reaching one again does not
///   make a new one.
/// - Actions for which no transition can be found with any grasp (handoffs through a wall) are
///   not in the mode graph: the paper assumes that its edges are feasible. MAPF knows nothing
///   about grasps, so H can contain an action that is impossible with the current one.
/// - The arms head for the transitions in H. Another step is taken only if the arms happen
///   to be there, which is rare: when they also head for other steps, Greedy does not get
///   stuck as it does in the paper (Fig. 6).
/// - Grasps with an approach offset (those of the UR5e scenes) get a short approach and
///   retreat at each transition; the arms of a step start them together.
class Smart {
public:
    explicit Smart(const Scene &scene, SmartParams params = {});
    SmartResult solve();

private:
    const Scene &scene_;
    SmartParams params_;
};

} // namespace lazydash::smart
