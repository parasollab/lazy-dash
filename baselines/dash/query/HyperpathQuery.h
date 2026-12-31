#pragma once

#include "dash/constraint/SchedulingConstraints.h"
#include "dash/hypergraph/ExtendedHypergraph.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lazydash::dash {

/// DaSH's A*-like search of the transition-extended hypergraph H_TE (paper, Alg. 4). `next`
/// returns the source-to-sink hyperpaths one by one, cheapest first, where the cost is the
/// makespan of the schedule if bodies never collide. So each is a lower bound on the cost of
/// every plan that has not been returned yet.
///
/// A partial hyperpath is ordered by the end of its last arc plus the cost-to-go of that
/// arc's heads. The paper's text gives an arm alone a cost-to-go of 0. Like PPL, this gives an
/// arm that has just moved that of the transitions it can go on with, but only as long as there
/// are no scheduling constraints: with them, an arm may also move just to make way. An arc may
/// then also wait for fired arcs that end a constrained occupancy ("scheduling vertices" in its
/// tail set).
class HyperpathQuery {
public:
    /// Plans whose signature is in `returned` are skipped. Those that `next` returns are
    /// added to it, so that a query with more constraints can take over from this one.
    /// The search ends when it takes about `max_memory` bytes.
    HyperpathQuery(const MotionHypergraph &hm, const SchedulingConstraints &constraints,
                   std::unordered_set<std::uint64_t> &returned,
                   std::size_t max_memory = std::numeric_limits<std::size_t>::max());

    /// None if there is no other plan, or if time or memory ran out (then it is `limited`).
    std::optional<TaskPlan> next(Clock::time_point deadline);
    bool limited() const { return limited_; }
    /// Vertices of H_TE hyperarcs explored so far.
    int explored() const { return histories_.size(); }

private:
    struct Candidate {
        Step bound = 0, end = 0;
        int arc = -1;
        std::array<int, 2> producers{-1, -1};
        int after = -1; // index in `after_`

        /// Lowest bound first; among equals the one that got furthest.
        bool operator<(const Candidate &o) const {
            return bound != o.bound ? bound > o.bound : end != o.end ? end < o.end : arc > o.arc;
        }
    };
    /// Explored arcs of one robot that know the same of another robot, moved the same objects
    /// without it knowing, and (goal placements only) have the same objects at goals.
    struct Meeting {
        std::uint64_t moved = 0, at_goal = 0;
        std::vector<int> fired;
    };
    /// A plan's last goal placements, at most one per robot.
    using GoalPlacements = std::vector<int>;

    std::size_t memory() const;
    int explore(const Candidate &c);
    void expand(int fired);
    /// Files `fired` under `place`: an H_M vertex that `own` reached by it, or `goalsOf(own)`.
    void file(int place, int own, int fired, std::uint64_t at_goal = 0);
    int goalsOf(int robot) const { return hm_.graph().numVertices() + robot; }
    /// The objects that `robot` was the last to move in the history of `fired`, after `since`.
    std::uint64_t moved(int fired, int robot, int since) const;
    /// Calls `visit` for the arcs that `other` filed under `place` and that may fit together
    /// with `fired`, the last thing that `robot` did: those whose histories know `robot` no
    /// further than that, but as far as `other` already did for `fired`.
    template <class Visit> void forEachMeeting(int place, int other, int fired, int robot, Visit &&visit) const;
    /// Queues `arc` for these producers of its tail, waiting for `forced` too if given, in
    /// every order that the constraints allow with respect to explored arcs.
    void consider(int arc, std::array<int, 2> producers, int forced = -1);
    void order(int arc, std::array<int, 2> producers, const std::vector<int> &joined, std::vector<int> &after,
               const std::vector<int> &candidates, std::size_t first);
    void queue(int arc, std::array<int, 2> producers, const std::vector<int> &after);
    bool producersLast(int arc, std::array<int, 2> producers, std::span<const int> joined) const;
    bool blocked(int arc, std::span<const int> joined) const;
    /// Explored arcs that end an occupancy constrained with `arc` or its heads.
    std::vector<int> releases(int arc, int before) const;
    /// Arcs for which the explored arc `fired` is such a release.
    std::vector<int> released(int fired) const;

    std::uint64_t atGoal(std::span<const int> joined) const;
    void collectPlans(int fired);
    void collectPlans(GoalPlacements &chosen, const std::vector<int> &joined, int next_robot);

    const MotionHypergraph &hm_;
    const SchedulingConstraints &constraints_;
    std::unordered_set<std::uint64_t> &returned_;
    std::size_t max_memory_;
    ExtendedHypergraph histories_;
    std::uint64_t all_objects_;
    std::priority_queue<Candidate> open_;
    std::vector<std::vector<int>> after_;
    std::vector<std::vector<int>> reached_;   // H_M vertex -> explored arcs with that head
    std::unordered_map<std::uint64_t, std::vector<Meeting>> meetings_; // see `file`
    std::vector<std::vector<int>> instances_; // H_M arc -> explored instances
    std::vector<std::uint64_t> brought_;      // per robot: objects at goals after any placement
    std::vector<GoalPlacements> found_;       // plans to return, all of the same cost
    std::vector<int> scratch_;
    bool limited_ = false;
};

} // namespace lazydash::dash
