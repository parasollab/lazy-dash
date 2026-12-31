#pragma once

#include "lazydash/constraint/TaskConstraints.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/query/TaskHeuristic.h"
#include "lazydash/schedule/TaskSchedule.h"
#include "lazydash/transition/TransitionDuration.h"

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace lazydash {

struct TaskQueryBudget {
    std::size_t max_expansions = 20000; // LazyDash doubles it each time a query runs out of it
    double time_limit = 60.0; // seconds
    /// Nonzero: seed for breaking exact ties of the greedy order randomly.
    std::uint64_t perturbation = 0;
};

struct TaskQueryStats {
    std::size_t expansions = 0;
    std::size_t backtracks = 0;
    double seconds = 0.0;
};

/// The task query (layer 1): greedy search with backtracking over H_TE under
/// the task constraints C_T, as limited discrepancy search in a list-schedule
/// order of estimated time. Each frontier state is visited once.
class TaskQuery {
public:
    /// `durations` estimates when each candidate would run (the greedy order).
    TaskQuery(const TaskHypergraph &hg, const TaskHeuristic &h, const TransitionDuration &durations);

    /// S_T, or nothing when H_T is exhausted under C_T (or the budget ends).
    std::optional<TaskSchedule> query(const TaskConstraints &constraints,
                                      const TaskQueryBudget &budget = {});

    const TaskQueryStats &stats() const { return stats_; }
    /// True if the last query failed because the budget ran out.
    bool budgetExhausted() const { return budget_exhausted_; }
    /// The arcs that C_T forbade in every state of the last query.
    const std::vector<char> &banned() const { return banned_; }

private:
    struct Choice {
        std::vector<int> candidates;
        std::size_t next = 0;
        int used = 0;         // discrepancies taken on the path to this choice
        bool started = false; // a candidate before `next` was no dead end
    };

    void reset();
    /// What each arc waits for under C_T, once per query (for deadEnd).
    void collectConditions(const TaskConstraints &constraints);
    /// True if some object cannot reach its goal from this frontier in any order: not even if
    /// nothing were used up, so that arms and objects stay everywhere they could get to.
    bool deadEnd() const;
    /// Arcs that C_T forbids in every state: C_f(pre, post) with pre in the
    /// arc's tail and post in its head.
    std::vector<char> bannedArcs(const TaskConstraints &constraints) const;
    int addVertex(int element, int producer, std::vector<std::uint64_t> history);
    std::uint64_t keyOf(const TEVertex &v) const;
    void putOnFrontier(int te);
    void takeFromFrontier(int te);
    void fire(int arc);
    void undo();
    bool goalsReached() const;
    std::vector<int> candidates(const TaskConstraints &constraints) const;
    /// `arc` puts its object back where it was, or in a hand that has held it since it last rested (a
    /// round trip, offered only in the last round). From a move-out it may come back the way it went.
    bool isReturn(int arc) const;
    /// The arm of StepAside `arc` holds back a transition that could be next, and is not where `arc` leads.
    bool inTheWay(int arc) const;
    /// The H_TE vertices of `object` from the frontier back to where it last rested (move-out or start).
    std::vector<int> sinceRest(int object) const;
    std::vector<std::uint64_t> mergedHistory(const std::vector<int> &tail_te) const;
    /// Estimated finish of `arc` fired now, starting no earlier than `not_before`.
    double finishTime(int arc, double not_before) const;
    const TEVertex &onFrontier(int element) const {
        return schedule_.vertices[static_cast<std::size_t>(te_on_element_[static_cast<std::size_t>(element)])];
    }
    /// Whether H_TE vertex `v` is the `pre` that C_f `c` is about.
    static bool isPre(const TaskConstraint &c, const TEVertex &v) {
        return v.element == c.pre && (c.from < 0 || v.arc == c.from);
    }

    const TaskHypergraph &hg_;
    const TaskHeuristic &base_h_;
    std::optional<TaskHeuristic> query_h_; // with this query's banned arcs removed
    const TaskHeuristic *h_ptr_ = nullptr;
    double h(int element) const { return (*h_ptr_)(element); }
    const TransitionDuration &durations_;
    std::optional<TaskHeuristic> time_h_; // time-to-go (s), this query's banned arcs removed
    std::size_t words_ = 0;
    std::vector<std::uint64_t> element_salt_;

    TaskSchedule schedule_;
    const TaskConstraints *constraints_ = nullptr; // of the running query
    std::vector<int> te_on_element_;   // element -> H_TE vertex on the frontier, or -1
    std::vector<int> tail_on_frontier_; // arc -> number of tail elements on the frontier
    std::uint64_t frontier_key_ = 0;
    bool key_histories_ = true; // state key includes histories (only C_h reads them)
    bool key_arms_ = false;     // state key includes what each arm did last (for C_f with `from`)
    bool allow_returns_ = true;  // candidates include round trips (isReturn)
    std::vector<char> banned_;   // bannedArcs of this query
    std::vector<int> where_;     // object -> its element on the frontier
    std::vector<int> conditions_; // arc -> how many tail elements and goals it needs first
    std::vector<std::vector<int>> goals_first_; // goal(B) -> each goal(A) out of A's reach once B is there
    std::vector<std::vector<int>> opens_;       // goal(A) -> the arcs that need A there first
    std::vector<std::vector<std::pair<int, int>>> holds_back_; // element -> (C_f, arc it blocks) while on the frontier
    TaskQueryStats stats_;
    bool budget_exhausted_ = false;
    std::uint64_t perturbation_ = 0;
};

} // namespace lazydash
