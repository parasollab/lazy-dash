#pragma once

#include "lazydash/smart/MotionChecks.h"

#include <cstddef>
#include <cstdint>
#include <map>
#include <tuple>
#include <vector>

namespace lazydash::smart {

struct ArmRoadmapParams {
    int samples = 200;            // uniform valid samples; transitions are added to them
    std::size_t resolution = 128; // timesteps per second
    double vmax = 1.0;            // rad/s

    /// Duration of a straight motion, in timesteps (at least 1).
    std::size_t steps(const std::vector<double> &a, const std::vector<double> &b) const;
};

/// The PRM* roadmap of one arm. The tensor roadmap is the product of those of all arms.
/// Whether an edge is valid is known for each hand state (empty, or a grasp) on its own:
/// after checkAll, or for the edges to transitions added later, once they are used.
class ArmRoadmap {
public:
    using Config = std::vector<double>;
    static constexpr double kUnreachable = 1e18;

    /// `arrangements`: sets of spots at which objects rest; other calls name one of them.
    ArmRoadmap(int arm, const Scene &scene, MotionChecks &checks, const std::vector<std::vector<int>> &arrangements,
               std::uint64_t seed, ArmRoadmapParams params);

    /// Adds the configuration of a transition, and joins it to its nearest neighbours
    /// among the samples and among the other transitions. Near it, the hand may touch
    /// the object at `spot`, or the other arm of `handoff`.
    int add(const Config &q, int spot = -1, int handoff = -1);
    int size() const { return static_cast<int>(vertices_.size()); }
    const ArmRoadmapParams &params() const { return params_; }
    const Config &config(int v) const { return vertices_[static_cast<std::size_t>(v)].q; }
    int spot(int v) const { return vertices_[static_cast<std::size_t>(v)].spot; }
    int handoff(int v) const { return vertices_[static_cast<std::size_t>(v)].handoff; }

    /// The vertices next to `v`, and the duration of the way there.
    struct Link {
        int to = -1, edge = -1;
        std::size_t steps = 0;
    };
    const std::vector<Link> &links(int v) const { return vertices_[static_cast<std::size_t>(v)].links; }
    /// The duration of the way between two vertices next to each other.
    std::size_t steps(int a, int b) const { return a == b ? 0 : steps_[static_cast<std::size_t>(edge(a, b))]; }

    /// The motion from a vertex to one next to it, or holding still (for MotionChecks).
    int motion(int grasp, int from, int to);
    /// Whether that motion stays clear of the scene and of the resting objects.
    bool usable(int grasp, int from, int to, int arrangement);
    /// Checks all edges so far against the scene, for every hand state, until this CPU time.
    void checkAll(double end);
    /// Whether an edge is known to be unusable.
    bool closed(int grasp, int edge, int arrangement) const;
    /// The shortest path over the edges not known to be unusable. The next call can
    /// invalidate the result.
    struct Route {
        double steps = kUnreachable;
        std::vector<int> path; // empty if there is none
        int vertices = -1;     // of the roadmap when it was searched for
    };
    const Route &route(int grasp, int from, int to, int arrangement);
    /// Timesteps of the straight way between two vertices.
    double estimate(int from, int to) const;

    std::size_t edgesChecked() const { return checked_; }

private:
    struct Vertex {
        Config q;
        int spot, handoff;
        std::vector<Link> links;
    };
    enum class Status : unsigned char { Unknown, Valid, Invalid };
    struct Use { // of an edge, or of a vertex to hold still at, with one hand state
        int forward = -1, backward = -1; // motions
        Status status = Status::Unknown;
        std::vector<int> blocked;        // spots whose objects are in the way
    };
    struct Label { // of a vertex in a search
        int search = -1, before = -1;
        double steps = 0.0, to_go = 0.0;
    };
    int edge(int a, int b) const;
    void join(int v, int first, int last);
    std::size_t useIndex(int grasp, int element) const {
        return static_cast<std::size_t>(element) * hands_ + static_cast<std::size_t>(grasp + 1);
    }
    Use &use(int grasp, int from, int to);
    bool clearOfScene(int grasp, int from, int to);
    void search(Route &route, int grasp, int from, int to, int arrangement);
    std::vector<MotionChecks::Phase> phases(int grasp, int from, int to) const;

    const int arm_;
    MotionChecks &checks_;
    const std::vector<std::vector<int>> &arrangements_;
    const ArmRoadmapParams params_;
    const std::size_t hands_; // hand states
    int samples_ = 0;
    std::vector<Vertex> vertices_;
    std::vector<std::pair<int, int>> edges_;
    std::vector<std::size_t> steps_; // per edge
    std::vector<Use> edge_uses_, vertex_uses_;
    std::map<std::tuple<int, int, int, int>, Route> routes_; // (grasp, from, to, arrangement)
    std::vector<Label> labels_;
    int search_ = 0;
    std::size_t checked_ = 0;
};

} // namespace lazydash::smart
