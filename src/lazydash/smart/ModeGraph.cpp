#include "lazydash/smart/ModeGraph.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace lazydash::smart {

namespace {

constexpr double kSpacing = 0.1; // m, between the samples of a surface

/// Values from lo to hi, at most kSpacing apart.
std::vector<double> range(double lo, double hi) {
    const int n = static_cast<int>(std::ceil((hi - lo) / kSpacing - 1e-9));
    std::vector<double> out{lo};
    for (int i = 1; i <= n; ++i)
        out.push_back(lo + (hi - lo) * i / n);
    return out;
}

/// Whether a grasp holds an object at `pose` from above.
bool overhead(const GraspSet &grasps, int g, const Eigen::Isometry3d &pose) {
    return grasps.eePose(static_cast<std::size_t>(g), pose).linear().col(2).z() < -0.7;
}

/// The arms that can hold an object at one of these poses; on a surface, from above.
std::vector<int> reaching(const Capabilities &capabilities, const std::vector<Eigen::Isometry3d> &poses,
                          bool surface) {
    std::vector<int> arms;
    for (int r = 0; r < capabilities.numRobots(); ++r)
        if (std::any_of(poses.begin(), poses.end(), [&](const auto &pose) {
                for (int g = 0; g < capabilities.numGrasps(); ++g)
                    if ((!surface || overhead(capabilities.graspSet(r), g, pose)) && capabilities.canHold(r, g, pose))
                        return true;
                return false;
            }))
            arms.push_back(r);
    return arms;
}

/// How many objects fit at places of a region: a greedy packing.
int fitting(const std::vector<Eigen::Vector3d> &places, double distance) {
    std::vector<Eigen::Vector3d> taken;
    for (const auto &p : places)
        if (std::all_of(taken.begin(), taken.end(), [&](const auto &q) { return (p - q).norm() >= distance; }))
            taken.push_back(p);
    return static_cast<int>(taken.size());
}

} // namespace

ModeGraph ModeGraph::build(const Capabilities &capabilities) {
    const Scene &scene = capabilities.scene();
    ModeGraph g;
    g.arms_ = capabilities.numRobots();

    std::map<std::pair<int, std::vector<int>>, int> index; // (surface, arms) -> region
    for (int s = 0; s < static_cast<int>(scene.placement_regions.size()); ++s) {
        const auto &area = scene.placement_regions[static_cast<std::size_t>(s)];
        const double z = area.min.z();
        for (const double x : range(area.min.x(), area.max.x()))
            for (const double y : range(area.min.y(), area.max.y())) {
                const auto pose = poseFromRpy({x, y, z}, {0.0, 0.0, area.yaw_min});
                auto arms = reaching(capabilities, {pose}, true);
                if (arms.empty())
                    continue;
                const auto [it, fresh] =
                    index.try_emplace({s, arms}, static_cast<int>(g.regions_.size()));
                if (fresh)
                    g.regions_.push_back({std::move(arms), {}, s});
                g.regions_[static_cast<std::size_t>(it->second)].places.push_back(pose.translation());
            }
    }
    /// The region of a start or goal, given its poses; a new one if `alone`.
    const auto regionOf = [&](const ObjectSpec &object, const std::vector<Eigen::Isometry3d> &poses, bool alone) {
        const Eigen::Vector3d p = poses.front().translation();
        for (int s = 0; s < static_cast<int>(scene.placement_regions.size()) && !alone; ++s) {
            const auto &area = scene.placement_regions[static_cast<std::size_t>(s)];
            if (((p - area.min).array() < -1e-3).any() || ((p - area.max).array() > 1e-3).any())
                continue;
            if (const auto it = index.find({s, reaching(capabilities, poses, true)}); it != index.end())
                return it->second;
        }
        auto arms = reaching(capabilities, poses, false);
        if (arms.empty())
            throw std::runtime_error("SMART: no arm reaches a start or goal of " + object.name);
        for (int i = 0; i < static_cast<int>(g.regions_.size()); ++i)
            if (const auto &r = g.regions_[static_cast<std::size_t>(i)];
                r.surface < 0 && (r.places.front() - p).norm() < 1e-6)
                return i;
        g.regions_.push_back({std::move(arms), {p}, -1});
        return static_cast<int>(g.regions_.size()) - 1;
    };
    for (const auto &object : scene.objects) {
        const int goal = regionOf(object, object.goals, false);
        int start = regionOf(object, {object.start}, false);
        // MAPF only moves an object to another region.
        if (start == goal && (object.start.translation() - object.goals.front().translation()).norm() > 1e-6)
            start = regionOf(object, {object.start}, true);
        g.starts_.push_back(g.arms_ + start);
        g.goals_.push_back(g.arms_ + goal);
    }

    double radius = 0.0;
    for (const auto &object : scene.objects)
        radius = std::max(radius, object.collision_radius);
    std::vector<Eigen::Vector3d> position;
    for (const auto &arm : scene.arms) {
        position.push_back(arm.base.position);
        g.capacity_.push_back(1);
    }
    for (const auto &region : g.regions_) {
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (const auto &p : region.places)
            sum += p;
        position.push_back(sum / static_cast<double>(region.places.size()));
        const int v = static_cast<int>(g.capacity_.size());
        g.capacity_.push_back(static_cast<int>(
            std::max({static_cast<std::ptrdiff_t>(fitting(region.places, 2.0 * (radius + scene.params.planning_padding))),
                      std::count(g.starts_.begin(), g.starts_.end(), v), std::count(g.goals_.begin(), g.goals_.end(), v)})));
    }

    g.out_.resize(g.capacity_.size());
    g.in_.resize(g.capacity_.size());
    const auto connect = [&](int from, int to, ActionType type) {
        const int e = g.numEdges();
        g.edges_.push_back({from, to, type,
                            (position[static_cast<std::size_t>(from)] - position[static_cast<std::size_t>(to)]).norm()});
        g.out_[static_cast<std::size_t>(from)].push_back(e);
        g.in_[static_cast<std::size_t>(to)].push_back(e);
    };
    for (int v = g.arms_; v < g.numVertices(); ++v)
        for (const int arm : g.region(v).arms) {
            connect(v, arm, ActionType::Pick);
            connect(arm, v, ActionType::Place);
        }
    for (int a = 0; a < g.arms_; ++a)
        for (int b = 0; b < g.arms_; ++b)
            if (capabilities.canHandOver(a, b))
                connect(a, b, ActionType::Handoff);
    return g;
}

std::string ModeGraph::describe(int e) const {
    const auto &x = edge(e);
    const std::string from = std::to_string(x.from), to = std::to_string(x.to);
    switch (x.type) {
    case ActionType::Pick:
        return "arm " + to + " picks from region " + std::to_string(x.from - arms_);
    case ActionType::Place:
        return "arm " + from + " places in region " + std::to_string(x.to - arms_);
    default:
        return "arm " + from + " hands over to arm " + to;
    }
}

} // namespace lazydash::smart
