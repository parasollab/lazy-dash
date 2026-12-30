#pragma once

#include "lazydash/hypergraph/Hypergraph.h"

#include <functional>
#include <string>

namespace lazydash::dash {

/// A task space element of the decoupled representation: a robot alone (`object` -1),
/// an object alone wherever it rests (`robot` -1), or a robot holding an object.
struct Element {
    int robot = -1, object = -1, grasp = -1;

    bool holding() const { return robot >= 0 && object >= 0; }
};

enum class Action { Pick, Place, Handoff };

/// A transition hyperarc of H_T. Handoff: from `robot`, `grasp` to `robot2`, `grasp2`.
struct ActionArc {
    Action action = Action::Pick;
    int object = -1;
    int robot = -1, grasp = -1;
    int robot2 = -1, grasp2 = -1;
};

/// DaSH's task space hypergraph H_T for multi-manipulator rearrangement, decoupled (no
/// composition hyperarcs) and complete from the start: with one grasp, n robots and m
/// objects give mn + m + n elements and mn^2 + mn transitions (paper, Sec. VII and Fig. 2).
/// Unlike Lazy-DaSH's, its object elements carry no location.
class TaskSpace {
public:
    using Graph = Hypergraph<Element, ActionArc>;
    /// Whether a block held with the first grasp can be taken over with the second.
    using GraspPair = std::function<bool(int, int)>;

    /// `handoffs` false leaves handoffs out of the allowed transitions.
    TaskSpace(int robots, int objects, int grasps, const GraspPair &compatible, bool handoffs = true);

    const Graph &graph() const { return graph_; }
    int robots() const { return robots_; }
    int objects() const { return objects_; }

    int robot(int r) const { return r; }
    int object(int o) const { return robots_ + o; }
    int holding(int r, int o, int g) const { return robots_ + objects_ + (r * objects_ + o) * grasps_ + g; }

    std::string describe(int element) const;

private:
    int robots_, objects_, grasps_;
    Graph graph_;
};

} // namespace lazydash::dash
