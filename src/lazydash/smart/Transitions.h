#pragma once

#include "lazydash/smart/ArmRoadmap.h"
#include "lazydash/smart/Mapf.h"
#include "lazydash/smart/ModeGraph.h"
#include "lazydash/smart/MotionChecks.h"
#include "lazydash/task/Capabilities.h"

#include "comotion/collision/CollisionChecker.h"

#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <vector>

namespace lazydash::smart {

/// Where an object rests or can rest: a pose in a region.
struct Placement {
    int region = -1; // vertex of the mode graph
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    int spot = -1;   // of MotionChecks; poses at one position share it
};

/// A grounded action, i.e. a transition between two modes. As in the paper it takes place
/// at one configuration of each arm, unless the grasps of the scene have an approach
/// motion: then each arm goes from a vertex of its roadmap along its stage motion to
/// another one. Pick: approach, lift. Place: lower, retreat. Handoff: the receiver
/// approaches the giver, which holds still; then the giver backs off.
struct Transition {
    int placement = -1; // picked from or placed at (-1: a handoff)
    struct Side {
        int arm = -1;
        int grasp_before = -1, grasp_after = -1; // hand states
        int before = -1, after = -1;             // roadmap vertices
        int stage = -1;                          // the motion in between (-1: none)
    };
    std::vector<Side> sides;  // the arm of a pick or place; giver and receiver
    std::size_t exchange = 0; // timesteps until the object changes hands
    std::size_t steps = 0;    // duration
};

/// The transition sampler of SMART: grasps, IK solutions and object poses at random. The
/// configurations are added to the arms' roadmaps. Samples are shared by all modes in
/// which an action has the same arms, grasp and object pose.
class Transitions {
public:
    Transitions(const ModeGraph &graph, const Capabilities &capabilities, MotionChecks &checks,
                std::vector<ArmRoadmap> &roadmaps, std::uint64_t seed);

    const Placement &placement(int id) const { return placements_[static_cast<std::size_t>(id)]; }
    int start(int object) const { return starts_[static_cast<std::size_t>(object)]; }
    int spot(int placement) const { return this->placement(placement).spot; }
    /// Whether an object at this place is where it has to go.
    bool atGoal(int object, int placement) const;

    const Transition &operator[](int id) const { return transitions_[static_cast<std::size_t>(id)]; }
    /// The state that an action depends on: where the object rests, or how it is held.
    struct Context {
        int placement = -1, grasp = -1;
        const std::vector<int> *occupied = nullptr; // spots
        int arrangement = -1;                       // their number
    };
    /// The transitions sampled so far for an action.
    const std::vector<int> &of(const Action &action, const Context &context) { return samples(action, context).ids; }
    /// Samples transitions until there are `count`. False if there are none; it is not
    /// tried again then.
    bool sample(const Action &action, const Context &context, std::size_t count);

    std::size_t size() const { return transitions_.size(); }
    double seconds() const { return seconds_; } // spent on sampling

private:
    /// Configurations of an arm that holds an object at a pose, and before or after that.
    struct Anchor {
        ArmRoadmap::Config grasp, approach;
    };
    using Key = std::array<int, 6>;
    struct Samples {
        std::vector<int> ids;
        bool failed = false;
    };
    Samples &samples(const Action &action, const Context &context);
    int addPlacement(int region, const Eigen::Isometry3d &pose);
    std::optional<Anchor> hold(int arm, int grasp, const Eigen::Isometry3d &pose);
    bool approaches(int arm, int grasp) const;
    std::optional<int> pick(int arm, int placement);
    std::optional<int> place(int object, int arm, int grasp, int region, const std::vector<int> &occupied);
    std::optional<int> handOver(int giver, int grasp, int receiver);
    Eigen::Isometry3d handoverPose(int giver, int grasp, int receiver);
    std::optional<int> accept(Transition t, const std::vector<Anchor> &anchors);
    double uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng_); }
    template <class T> const T &any(const std::vector<T> &x) {
        return x[std::uniform_int_distribution<std::size_t>(0, x.size() - 1)(rng_)];
    }

    const ModeGraph &graph_;
    const Capabilities &capabilities_;
    const Scene &scene_;
    MotionChecks &checks_;
    std::vector<ArmRoadmap> &roadmaps_;
    std::vector<UrIk> ik_;
    comotion::CollisionChecker checker_; // of one arm and the static scene
    std::mt19937_64 rng_;
    std::vector<Placement> placements_;
    std::vector<int> starts_;
    std::vector<std::vector<int>> goals_;
    std::vector<Transition> transitions_;
    std::map<Key, Samples> samples_;
    double seconds_ = 0.0;
};

} // namespace lazydash::smart
