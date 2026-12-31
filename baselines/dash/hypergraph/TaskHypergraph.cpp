#include "dash/hypergraph/TaskHypergraph.h"

namespace lazydash::dash {

TaskHypergraph::TaskHypergraph(int robots, int objects, int grasps, const GraspPair &compatible, bool handoffs)
    : robots_(robots), objects_(objects), grasps_(grasps) {
    for (int r = 0; r < robots; ++r)
        graph_.addVertex({r, -1, -1});
    for (int o = 0; o < objects; ++o)
        graph_.addVertex({-1, o, -1});
    for (int r = 0; r < robots; ++r)
        for (int o = 0; o < objects; ++o)
            for (int g = 0; g < grasps; ++g)
                graph_.addVertex({r, o, g});

    for (int o = 0; o < objects; ++o)
        for (int r = 0; r < robots; ++r)
            for (int g = 0; g < grasps; ++g) {
                const int held = holding(r, o, g);
                graph_.addArc({robot(r), object(o)}, {held}, {Action::Pick, o, r, g});
                graph_.addArc({held}, {robot(r), object(o)}, {Action::Place, o, r, g});
                for (int r2 = 0; handoffs && r2 < robots; ++r2)
                    for (int g2 = 0; r2 != r && g2 < grasps; ++g2)
                        if (compatible(g, g2))
                            graph_.addArc({held, robot(r2)}, {robot(r), holding(r2, o, g2)},
                                          {Action::Handoff, o, r, g, r2, g2});
            }
}

std::string TaskHypergraph::describe(int element) const {
    const auto &e = graph_.vertex(element);
    std::string s;
    if (e.robot >= 0)
        s = "r" + std::to_string(e.robot);
    if (e.object >= 0)
        s += (s.empty() ? "o" : "+o") + std::to_string(e.object);
    if (e.grasp >= 0)
        s += "/g" + std::to_string(e.grasp);
    return s;
}

} // namespace lazydash::dash
