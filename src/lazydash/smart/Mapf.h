#pragma once

#include "lazydash/smart/ModeGraph.h"

#include <map>
#include <optional>
#include <vector>

namespace lazydash::smart {

/// The vertex of the mode graph that each object occupies: a multi-modal state.
using ModalState = std::vector<int>;

/// An object moves along an edge of the mode graph.
struct Action {
    int object = -1, edge = -1;
    auto operator<=>(const Action &) const = default;
};
using Step = std::vector<Action>; // actions that take place together, sorted

/// The strategies that the paper compares.
enum class Guidance {
    Smart,      // MAPF for all objects
    Sequential, // MAPF for the first object that is not at its goal, in the scene's order
    Greedy,     // MAPF for every object on its own; conflicts are left to the search
};

/// The guidance H for a multi-modal state.
struct Plan {
    std::vector<Step> steps; // Greedy: may conflict with each other from the second one on
    int left = 0;            // steps left until every object is at its goal
};

struct MapfParams {
    double time_limit = 2.0;     // s per integer program; then the best plan known is used
    int max_variables = 30000;   // of a larger one, too
};

/// Multi-agent path finding for the objects on the mode graph (Section 5): an integer
/// program for a multi-commodity flow in the time-expanded graph. At every step at most
/// F(m) objects are at a vertex m, and at most F(m) move over its in- and out-edges. It
/// minimizes the maximum over the objects of the distance moved, weighted by the time
/// step.
class Mapf {
public:
    struct Stats {
        int queries = 0, programs = 0;
        int unproven = 0; // programs that were stopped before the end, or were too large
        double seconds = 0.0;
    };

    Mapf(const ModeGraph &graph, Guidance guidance, MapfParams params = {});

    /// H for `state`; none if some object cannot get to its goal.
    const std::optional<Plan> &solve(const ModalState &state);
    /// No plan contains this action from now on.
    void ban(const Action &action);
    bool banned(const Action &action) const { return banned_[index(action.object, action.edge)] != 0; }
    bool atGoal(const ModalState &state) const { return state == graph_.goals(); }
    /// Whether these actions can take place together in `state`.
    bool allowed(const ModalState &state, const Step &step) const;
    ModalState apply(ModalState state, const Step &step) const;
    const Stats &stats() const { return stats_; }

private:
    using Paths = std::vector<std::vector<int>>; // per object, its edge at every step (-1: stays)
    struct Known {
        Paths paths;
        double cost = 0.0;
    };
    struct Path {
        std::vector<int> edges;
        double cost = 0.0;
    };
    /// How many objects are at each vertex, and how many move over its edges, per step.
    struct Traffic {
        Traffic(int horizon, int vertices);
        std::size_t at(int t, int v) const { return static_cast<std::size_t>(t * vertices + v); }
        int horizon, vertices;
        std::vector<int> there, moving;
    };
    std::optional<Plan> compute(const ModalState &state);
    std::optional<Path> cheapest(int object, int start, const Traffic &others) const;
    std::size_t index(int object, int edge) const {
        return static_cast<std::size_t>(object * graph_.numEdges() + edge);
    }
    std::optional<Paths> solveTogether(const ModalState &state);
    std::optional<Known> prioritized(const ModalState &state, int horizon) const;
    std::optional<Paths> program(const ModalState &state, int horizon, const Known *known);
    static std::vector<Step> asSteps(const Paths &paths);

    const ModeGraph &graph_;
    const Guidance guidance_;
    const MapfParams params_;
    std::vector<char> banned_; // per object and edge
    std::map<ModalState, std::optional<Plan>> known_;
    std::map<ModalState, Paths> hints_; // what is left of an earlier solution
    Stats stats_;
};

} // namespace lazydash::smart
