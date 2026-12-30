#pragma once

#include <cstdint>
#include <memory>
#include <vector>

namespace lazydash::dash {

/// Timesteps, absolute or relative; `kNever` is later than any schedule.
using Step = int;
inline constexpr Step kNever = 1 << 29;

/// The body a roadmap moves: an arm, hand free or carrying a block with grasp `holding`.
/// During a transition stage its gripper (closing with `contact_grasp`) may touch
/// `contact_object` at rest, or the block and hand of `contact_robot`, which holds the
/// block with `other_grasp`.
struct ArmState {
    int robot = -1, holding = -1;
    int contact_object = -1, contact_robot = -1, contact_grasp = -1, other_grasp = -1;

    auto operator<=>(const ArmState &) const = default;
};

/// Numbers for nodes and edges that are unique over all roadmaps of a run. A node or edge
/// copied into another roadmap of the same arm state keeps its number, so that whatever is
/// known about its geometry holds for the copy too.
class GeometryIds {
public:
    int next() { return next_++; }

private:
    int next_ = 0;
};

/// A roadmap over the configuration space of one arm state. Its edges are valid straight
/// joint motions, checked by the caller, and their costs are durations in timesteps.
/// Edges come in pairs: `e ^ 1` is `e` backwards.
class Roadmap {
public:
    using Config = std::vector<double>;
    struct Edge {
        int from = -1, to = -1;
        Step steps = 0;
        int geometry = -1; // the same for both directions
    };

    Roadmap(ArmState state, GeometryIds &ids) : state_(state), ids_(ids) {}

    const ArmState &state() const { return state_; }
    int numNodes() const { return static_cast<int>(nodes_.size()); }
    int numEdges() const { return static_cast<int>(edges_.size()) / 2; }
    const Config &node(int v) const { return nodes_[static_cast<std::size_t>(v)]; }
    const Edge &edge(int e) const { return edges_[static_cast<std::size_t>(e)]; }
    /// Edges that leave `v`.
    const std::vector<int> &out(int v) const { return out_[static_cast<std::size_t>(v)]; }

    /// `geometry`: the number of the node or edge this one is a copy of.
    int addNode(Config q, int geometry = -1);
    int findNode(const Config &q) const; // -1 if absent
    int geometry(int node) const { return geometry_[static_cast<std::size_t>(node)]; }
    /// Both directions; returns the one from a to b.
    int addEdge(int a, int b, Step steps, int geometry = -1);
    bool adjacent(int a, int b) const;
    /// The `k` nodes nearest to node `v`, itself excluded, nearest first.
    std::vector<int> nearest(int v, int k) const;
    /// Component of every node (numbered from 0).
    std::vector<int> components() const;

    /// Configuration `step` timesteps into edge `e`.
    Config along(int e, Step step) const;
    /// Duration of the shortest path from every node to `goal` (kNever if there is none).
    /// Remembered until the roadmap changes.
    const std::vector<Step> &stepsTo(int goal) const;

    static double distance(const Config &a, const Config &b);

private:
    ArmState state_;
    GeometryIds &ids_;
    std::vector<Config> nodes_;
    std::vector<int> geometry_; // per node
    std::vector<Edge> edges_;
    std::vector<std::vector<int>> out_;
    mutable std::vector<std::shared_ptr<const std::vector<Step>>> steps_to_;
};

} // namespace lazydash::dash
