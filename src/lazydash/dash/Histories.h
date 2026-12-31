#pragma once

#include "lazydash/dash/MotionHypergraph.h"

#include <array>
#include <cstdint>
#include <map>
#include <span>
#include <unordered_map>
#include <vector>

namespace lazydash::dash {

/// What occupies space in a schedule: a body standing at an H_M vertex, or a motion of H_M.
struct Occupant {
    bool vertex = false;
    int id = -1;

    auto operator<=>(const Occupant &) const = default;
};

/// Pairs that conflict resolution found impossible at the same time (paper, Sec. IV-D4):
/// one must be over before the other begins. DaSH's only feedback to the task query. They
/// stay with their vertices and hyperarcs when the representation grows.
class SchedulingConstraints {
public:
    /// False if the pair is known already.
    bool add(Occupant a, Occupant b);
    const std::vector<Occupant> &with(Occupant o) const;
    int size() const { return size_; }

private:
    std::map<Occupant, std::vector<Occupant>> partners_;
    int size_ = 0;
};

/// An optimistic schedule: a source-to-sink hyperpath of H_TE as H_M hyperarcs in an order
/// that respects their dependencies, without the source and sink arcs.
struct TaskPlan {
    struct Firing {
        int arc = -1;
        std::vector<int> after; // firings that end before this one starts
    };
    std::vector<Firing> firings;
    Step cost = 0; // its makespan if no two bodies collide
};

/// The explored part of the transition-extended hypergraph H_TE. A fired arc is an H_M
/// hyperarc with its transition history; its heads are the transition-extended vertices.
///
/// Every body (robots first, then objects) goes through a chain of fired arcs, so a history
/// is stored as its frontier: the last fired arc of each body. Two histories fit into one
/// schedule if for every body one chain continues the other; then no vertex is left twice.
class Histories {
public:
    explicit Histories(const MotionHypergraph &hm);

    int numBodies() const { return robots_ + objects_; }
    int robotBody(int r) const { return r; }
    int objectBody(int o) const { return robots_ + o; }
    /// Bodies of an H_M arc or vertex (unused entries -1).
    const std::array<int, 3> &bodies(int arc) const { return arc_bodies_[static_cast<std::size_t>(arc)]; }
    std::array<int, 2> vertexBodies(int vertex) const;

    /// Fired arc 0 is the source's: every body at its start.
    static constexpr int kSource = 0;
    int size() const { return static_cast<int>(fired_.size()); }
    int arc(int fired) const { return fired_[static_cast<std::size_t>(fired)].arc; }
    /// Weight of its heads: when it ends if nothing collides.
    Step end(int fired) const { return fired_[static_cast<std::size_t>(fired)].end; }
    /// Identifies the history, whatever order its arcs were fired in.
    std::uint64_t hash(int fired) const { return fired_[static_cast<std::size_t>(fired)].hash; }
    std::span<const int> frontier(int fired) const {
        return {frontiers_.data() + static_cast<std::size_t>(fired) * static_cast<std::size_t>(numBodies()),
                static_cast<std::size_t>(numBodies())};
    }
    /// Where fired arc `fired` leaves `body`: one of its head vertices.
    int vertexAfter(int fired, int body) const;
    /// The fired arc that `body` went through before `fired`.
    int previous(int fired, int body) const;
    /// Whether `a` is `b` or in its history.
    bool includes(int b, int a) const { return contains(frontier(b), a); }

    /// Whether `fired` is part of the joined history `frontier`.
    bool contains(std::span<const int> frontier, int fired) const;

    /// Joins the history of `fired` into `frontier`. False if they do not fit together.
    bool join(std::span<int> frontier, int fired) const;
    /// False if `arc` returns its object to a pose that it has left before, or to a hand and
    /// grasp that it has left since it last rested, takes it off its last goal, or picks it up
    /// where the same arm has just put it down. The queries only look for plans without such
    /// arcs, which are finitely many; PPL has a similar rule.
    bool monotone(std::span<const int> frontier, int arc) const;
    /// Fires `arc` once `producers` (of its tail vertices) and `after` have ended.
    /// `frontier` is their joined history.
    int fire(int arc, std::span<const int> frontier, std::span<const int> producers, std::span<const int> after = {});
    /// Forgets the fired arcs from `size` on.
    void shrink(int size);

    /// Every fired arc of the joined history `frontier`, without the source, in firing order.
    std::vector<int> all(std::span<const int> frontier) const;
    /// Identifies the joined history `frontier`, whatever order its arcs were fired in.
    std::uint64_t signature(std::span<const int> frontier) const;
    /// Whether every constrained pair in the joined history is ordered.
    bool ordered(std::span<const int> frontier, const SchedulingConstraints &constraints) const;
    TaskPlan plan(std::span<const int> frontier) const;

private:
    struct Fired {
        int arc;
        Step end;
        std::array<int, 3> previous; // per body of the arc
        std::uint64_t hash;
    };

    const MotionHypergraph &hm_;
    int robots_, objects_;
    std::vector<std::array<int, 3>> arc_bodies_;
    std::vector<int> start_vertex_; // per body
    std::vector<int> goals_;        // per object: how many it has
    std::vector<Fired> fired_;
    std::vector<int> frontiers_; // numBodies() entries per fired arc
    std::unordered_map<int, std::vector<int>> after_;
    mutable std::vector<int> seen_; // scratch of all(): fired arc -> last visit
    mutable int visit_ = 0;
};

} // namespace lazydash::dash
