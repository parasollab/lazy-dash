#pragma once

#include "comotion/planning/Path.h"

#include <cstddef>
#include <string>
#include <vector>

namespace lazydash {

/// One timed segment of an arm in a solution (for Gantt charts).
struct TimelineEntry {
    int robot = -1;
    std::size_t start = 0, end = 0; // timesteps
    bool stage = false;             // a transition stage (else a move)
    std::string action;             // the step's transition: pick, place, handover or step aside. DaSH: also
                                    // move away, after an arm's last transition; SMART: also move
    int object = -1;                // the step's object, if any
    bool holding = false;           // the arm carries an object during the segment
    int step = -1;                  // the step of the task plan
};

/// What a planner returns: whether it solved the scene, the task plan and the paths over time.
struct Solution {
    bool success = false;
    std::string failure;                    // why, when not successful
    std::vector<std::string> log;
    std::vector<std::string> task_plan;     // one transition per line
    std::vector<comotion::Path> robot_paths;  // per arm, dense over [0, makespan]
    std::vector<comotion::Path> object_paths; // per object, dense positions
    std::vector<TimelineEntry> timeline;      // every arm segment, timed
    std::size_t resolution = 128;             // timesteps per second of the paths
};

} // namespace lazydash
