#pragma once

#include "dash/conflict/BodyConflicts.h"
#include "dash/constraint/SchedulingConstraints.h"
#include "dash/hypergraph/ExtendedHypergraph.h"
#include "dash/motion/Sipp.h"
#include "dash/schedule/MotionSchedule.h"

#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace lazydash::dash {

struct CbsParams {
    /// Give up on a task plan after this many nodes, and after as many more each time that
    /// happens, so that no plan is out of reach for good. What MM-DaSH returns then is not
    /// certain to be optimal. 0: never. Few task plans need more than 100 nodes, but some
    /// would branch without end. PPL gives up by chance, in the paper's experiments after
    /// about 40 nodes.
    int max_nodes = 10'000;
};

/// The motions of a motion plan's tasks, timed.
struct TimedMotions {
    std::vector<Step> start;                             // per task
    std::vector<std::shared_ptr<const TimedPath>> paths; // per task, relative to its start
    Step makespan = 0;

    Step end(int task) const {
        return start[static_cast<std::size_t>(task)] + paths[static_cast<std::size_t>(task)]->steps;
    }
};

/// DaSH's conflict resolution: the scheduled variant of CBS-MP (paper, Sec. IV-E).
/// Conflict-based search over the motion tasks of a schedule: every task starts when the
/// tasks it depends on have ended and follows its fastest path in the roadmap under its
/// constraints; the earliest conflict is resolved by branching on constraints for either
/// side. Nodes are ordered by makespan, so the first one without conflicts is optimal.
///
/// The constraints are those of CBS in continuous time: a motion may not start while it
/// would run into the other one, an arm in the way may not wait there, and an arm or
/// block that stays where it is has to arrive later. The two sides of a branching are
/// chosen such that motions which break both constraints always collide, so no solution is
/// lost.
class ScheduledCbs {
public:
    enum class Outcome {
        Solved,
        Exclusive,  // two bodies are in each other's way for good, whatever the timing
        Infeasible, // no solution below the upper bound
        GaveUp,
        OutOfTime
    };
    struct Result {
        Outcome outcome = Outcome::Infeasible;
        std::optional<TimedMotions> motions;
        std::optional<std::pair<Occupant, Occupant>> pair; // if they are Exclusive
        bool bounded = false; // Infeasible: some nodes were only too expensive
        int nodes = 0;
        int conflicts = 0; // branched on
    };

    ScheduledCbs(const MotionHypergraph &hm, BodyConflicts &conflicts, CbsParams params)
        : hm_(hm), conflicts_(conflicts), params_(params) {}

    /// Motions with a makespan below `upper_bound`.
    Result solve(const MotionSchedule &plan, Step upper_bound, Clock::time_point deadline);
    int timesGivenUp() const { return given_up_; }

private:
    /// An arm between two events: on an edge, or standing at a node.
    struct Leg {
        BodyConflicts::Arm arm;
        Step start = 0, end = kNever;
        int task = -1;                 // on its way or waiting within this task, or
        int arrived = -1, leaves = -1; // standing between two tasks (-1: none)

        bool moving() const { return arm.edge >= 0; }
    };
    struct Conflict {
        Step time = kNever;
        Leg a, b;
        int rest = -1; // of the motion plan; then `b` is unused
    };
    struct Node {
        std::vector<std::shared_ptr<const MotionLimits>> limits; // per task, may be null
        TimedMotions motions;
        Conflict first;
        int conflicts = 0;
        int id = 0;
    };
    /// One more limit for one task.
    struct Limit {
        int task = -1;
        int edge = -1, node = -1;
        Interval blocked;
        Step earliest_end = 0;
    };
    /// A resting object, or an arm between two tasks: from the end of one until another one
    /// begins, at the earliest `until` under the limits of the node.
    struct Stay {
        int brought_by = -1, ended_by = -1; // -1: none
        Step until = kNever;
    };

    std::vector<Leg> timeline(const TimedMotions &m, int robot) const;
    void findConflicts(Node &node);
    void compare(const std::vector<Leg> &a, const std::vector<Leg> &b, Node &node);
    void compare(const std::vector<Leg> &a, int rest, Node &node);
    static void note(Node &node, Conflict c);

    static Stay stay(const TimedMotions &m, const Leg &between_tasks);
    static Stay stay(const TimedMotions &m, const Rest &rest);
    /// The ways out of a conflict.
    std::vector<Limit> waysOut(const Node &node, const Conflict &c);
    /// Whether the mover can get past a body that never leaves, on any path of its roadmap.
    bool canAvoid(const Leg &mover, const Conflict &c);

    std::optional<Node> child(const Node &parent, const Limit &limit) const;
    Occupant occupant(const Leg &leg) const;

    const MotionHypergraph &hm_;
    BodyConflicts &conflicts_;
    CbsParams params_;
    const MotionSchedule *plan_ = nullptr;
    std::vector<std::shared_ptr<const TimedPath>> shortest_;
    int given_up_ = 0;
};

} // namespace lazydash::dash
