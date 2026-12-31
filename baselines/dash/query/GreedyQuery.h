#pragma once

#include "dash/constraint/SchedulingConstraints.h"
#include "dash/hypergraph/ExtendedHypergraph.h"

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <unordered_set>
#include <vector>

namespace lazydash::dash {

/// Greedy-MM-DaSH's task query (paper, Sec. IV-F4): it extends one transition history by one
/// transition at a time, with the moves that lead to it, and backtracks when none is left. The
/// transition whose heads have the lowest cost-to-go comes first. As in PPL, an object that is
/// at a goal stays there, and a history that was reached before in another order is dropped.
///
/// An arc waits for every arc fired before it that ends a constrained occupancy, and is not
/// available while a body still occupies a constrained vertex. If that body is an idle arm,
/// moving it away is a further option.
class GreedyQuery {
public:
    GreedyQuery(const MotionHypergraph &hm, const SchedulingConstraints &constraints,
                std::size_t max_memory = std::numeric_limits<std::size_t>::max());

    /// None if there is no monotone plan, or if the search ran into a limit.
    std::optional<TaskPlan> run(Clock::time_point deadline);
    bool limited() const { return limited_; }
    /// Transition histories explored so far.
    int explored() const { return static_cast<int>(known_.size()) + 1; }

private:
    /// A transition history that is being extended.
    struct State {
        std::vector<int> last;  // fired arc of each body
        int fired = 0;          // number of fired arcs when it was reached
        std::vector<int> asked; // arms that were asked to make way
    };
    /// One way to extend a state: moves of up to two arms, then a transition (-1: none).
    struct Child {
        int state = -1;
        std::array<int, 2> moves{-1, -1};
        int transition = -1;
        Step cost_to_go = 0, end = 0;
    };
    enum class Fate { Fired, Blocked, BlockedByArm };

    /// The new state, or -1 if the child is blocked or known. Forgets what came after its parent.
    int apply(const Child &child);
    /// Appends the children of a state to the stack, best one last.
    void pushChildren(int state);
    /// Fires `arc` in the state with frontier `state`.
    Fate fire(int arc, std::vector<int> &state);
    void pushYields(int state, int arm_vertex);
    bool done(const std::vector<int> &state) const;
    int vertexOf(const std::vector<int> &state, int body) const {
        return histories_.vertexAfter(state[static_cast<std::size_t>(body)], body);
    }
    std::size_t memory() const; // bytes, roughly

    const MotionHypergraph &hm_;
    const SchedulingConstraints &constraints_;
    std::size_t max_memory_;
    ExtendedHypergraph histories_;
    std::vector<State> states_;               // from the first one to the current one
    std::unordered_set<std::uint64_t> known_; // signatures of all states so far
    std::vector<Child> stack_;
    int blocking_vertex_ = -1; // of the last BlockedByArm
    bool limited_ = false;
};

} // namespace lazydash::dash
