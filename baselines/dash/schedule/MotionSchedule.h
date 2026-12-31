#pragma once

#include "dash/hypergraph/ExtendedHypergraph.h"
#include "dash/hypergraph/MotionHypergraph.h"

#include <cstdint>
#include <vector>

namespace lazydash::dash {

/// One motion of one arm in a task plan: a move, or a straight stage of a transition.
struct MotionTask {
    int firing = -1; // in the task plan
    int arc = -1;    // of H_M
    int stage = -1;  // 0 or 1 of a transition, -1 for a move
    int robot = -1;
    const Roadmap *roadmap = nullptr;
    int start = -1, goal = -1;  // nodes
    std::vector<int> after;     // tasks that have to end before this one starts
    int previous = -1, next = -1; // tasks of the same arm
    int rest_vertex = -1;       // H_M vertex at which the arm waits for its next task
};

/// An object at rest: at an H_M vertex, from the end of one task to the end of another.
struct Rest {
    int object = -1, vertex = -1;
    int placed = -1; // -1: there from the outset
    int taken = -1;  // -1: stays for good
};

/// The scheduled multi-robot motion planning problem of a task plan: motion tasks with
/// precedence constraints. A pick or place grasps or releases its block at the end of
/// stage 0; in a handoff the receiver closes in (0), then the giver backs off (1).
class MotionSchedule {
public:
    MotionSchedule(const MotionHypergraph &hm, const TaskPlan &plan);

    const std::vector<MotionTask> &tasks() const { return tasks_; } // in a topological order
    const MotionTask &task(int t) const { return tasks_[static_cast<std::size_t>(t)]; }
    int size() const { return static_cast<int>(tasks_.size()); }
    const std::vector<Rest> &rests() const { return rests_; }
    int robots() const { return static_cast<int>(first_.size()); }
    int first(int robot) const { return first_[static_cast<std::size_t>(robot)]; } // -1: no task
    int startVertex(int robot) const { return start_vertex_[static_cast<std::size_t>(robot)]; }

    /// Whether `task` has to wait, directly or not, for the end of `other`.
    bool dependsOn(int task, int other) const {
        return (ancestors_[static_cast<std::size_t>(task)][static_cast<std::size_t>(other) / 64] >> (other % 64)) & 1u;
    }

private:
    std::vector<MotionTask> tasks_;
    std::vector<Rest> rests_;
    std::vector<int> first_, start_vertex_;
    std::vector<std::vector<std::uint64_t>> ancestors_;
};

} // namespace lazydash::dash
