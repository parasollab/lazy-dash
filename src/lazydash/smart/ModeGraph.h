#pragma once

#include "lazydash/task/Capabilities.h"

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace lazydash::smart {

enum class ActionType { Pick, Place, Handoff };

/// A placement region: resting places that the same arms can reach.
struct Region {
    std::vector<int> arms;
    std::vector<Eigen::Vector3d> places; // samples of it
    int surface = -1;                    // placement region of the scene (-1: a single start or goal)
    int object = -1;                     // only this one is put down there in between (-1: any)
};

/// An edge of the mode graph, i.e. an action on an object.
struct ModeEdge {
    int from = -1, to = -1;
    ActionType type = ActionType::Pick;
    double cost = 0.0; // m, between region centroids and the arms' bases
};

/// The object-centric mode graph G of SMART (Definition 1). Its vertices are the arms
/// (0, 1, ...), then the placement regions; its edges are picks, places and handoffs.
/// An object is always at one vertex, and a vertex holds as many as its capacity.
class ModeGraph {
public:
    /// Divides the placement regions of the scene by the arms that reach them. A start or
    /// goal outside of them is a region of its own. Throws if no arm reaches one.
    static ModeGraph build(const Capabilities &capabilities);

    int numArms() const { return arms_; }
    int numObjects() const { return static_cast<int>(starts_.size()); }
    int numVertices() const { return static_cast<int>(capacity_.size()); }
    bool isArm(int v) const { return v < arms_; }
    const Region &region(int v) const { return regions_[static_cast<std::size_t>(v - arms_)]; }
    int capacity(int v) const { return capacity_[static_cast<std::size_t>(v)]; }

    int numEdges() const { return static_cast<int>(edges_.size()); }
    const ModeEdge &edge(int e) const { return edges_[static_cast<std::size_t>(e)]; }
    const std::vector<int> &out(int v) const { return out_[static_cast<std::size_t>(v)]; }

    /// The regions of the objects' starts and goals.
    const std::vector<int> &starts() const { return starts_; }
    const std::vector<int> &goals() const { return goals_; }
    std::string describe(int e) const;

private:
    int arms_ = 0;
    std::vector<Region> regions_;
    std::vector<int> capacity_;
    std::vector<ModeEdge> edges_;
    std::vector<std::vector<int>> out_;
    std::vector<int> starts_, goals_;
};

} // namespace lazydash::smart
