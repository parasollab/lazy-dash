#pragma once

#include "lazydash/dash/Roadmap.h"

#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace lazydash::dash {

/// Timesteps [from, to).
struct Interval {
    Step from = 0, to = 0;

    bool operator==(const Interval &) const = default;
};

/// What conflict resolution forbids one motion task (times are absolute).
struct MotionLimits {
    std::vector<std::pair<int, Interval>> edges; // directed edge: may not start within
    std::vector<std::pair<int, Interval>> nodes; // node: the arm may not be there within
    Step earliest_end = 0;                       // may not reach its goal before

    bool operator==(const MotionLimits &) const = default;
};

/// A path along roadmap edges, with waits at nodes in between.
struct TimedPath {
    struct Leg {
        int edge = -1;
        Step start = 0; // relative to the start of the path
    };
    std::vector<Leg> legs;
    Step steps = 0; // until it reaches the goal
};

/// The path from `start` at time `from` that reaches `goal` first within the limits: safe
/// interval path planning (SIPP), an A* search over (node, time interval in which the arm
/// may be there). None if there is no such path.
std::optional<TimedPath> sipp(const Roadmap &roadmap, int start, int goal, Step from, const MotionLimits &limits);

/// The shortest path without limits.
std::optional<TimedPath> shortestPath(const Roadmap &roadmap, int start, int goal);

} // namespace lazydash::dash
