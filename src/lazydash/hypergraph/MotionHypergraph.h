#pragma once

#include "core/Hypergraph.h"

#include <vector>

namespace lazydash {

/// A vertex of H_M: v_M = <v_T, q>, per H_TE vertex of S_T (`te`) with the arm
/// configuration at that point.
struct MotionVertex {
    int te = -1;
    int element = -1;
    int robot = -1;
    std::vector<double> q;
};

/// A hyperarc of H_M: E^comp (bookkeeping), E^tran (one transition of S_T,
/// its stage segments) or E^move (one arm's move segment).
struct MotionArc {
    enum class Kind { Composition, Transition, Move };
    Kind kind = Kind::Composition;
    int step = -1;
    std::vector<int> segments; // ids into MotionSchedule::segments
};

/// The motion hypergraph H_M of one S_T. MotionQuery builds it while it plans the moves.
using MotionHypergraph = Hypergraph<MotionVertex, MotionArc>;

} // namespace lazydash
