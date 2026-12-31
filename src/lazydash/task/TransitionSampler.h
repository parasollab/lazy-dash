#pragma once

#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"
#include "lazydash/task/Capabilities.h"
#include "lazydash/task/TaskHypergraph.h"

#include "comotion/collision/CollisionChecker.h"

#include <Eigen/Geometry>
#include <cstdint>
#include <map>
#include <optional>
#include <tuple>
#include <random>
#include <vector>

namespace lazydash {

/// The anchors of a transition's E^tran hyperarc: approach and grasp
/// configurations for each arm, sampled by layer 2 and reused by layer 3.
struct TransitionAnchors {
    int arc = -1;
    TransitionType type = TransitionType::Pick;
    int object = -1;
    Eigen::Isometry3d object_pose = Eigen::Isometry3d::Identity();
    int robot = -1, grasp = -1; // pick/place robot, or handover giver
    std::vector<double> q_approach, q_grasp;
    int robot2 = -1, grasp2 = -1; // handover receiver
    std::vector<double> q2_approach, q2_grasp;

    /// Anchors not tied to a start or goal pose can be resampled (handovers).
    bool resampleable() const { return type == TransitionType::Handover; }
    bool sameConfigs(const TransitionAnchors &other) const {
        return q_approach == other.q_approach && q_grasp == other.q_grasp && q2_approach == other.q2_approach &&
               q2_grasp == other.q2_grasp;
    }
};

/// A random pose at which an arm can hand an object over to another one: around the middle
/// between their bases, mostly with the giver's tool towards the receiver.
Eigen::Isometry3d sampleHandoverPose(const Scene &scene, const GraspSet &grasps, int giver, int grasp, int receiver,
                                     std::mt19937_64 &rng);

/// Samples anchors for the transitions of S_T whose configurations and
/// straight stage motions are valid against the static scene and the arms.
/// Collisions with resting objects are left to layer 2.
class TransitionSampler {
public:
    TransitionSampler(const TaskHypergraph &hg, const Capabilities &caps, const BodyModels &models,
                      const MeshVerifier &mesh, std::uint64_t seed);

    std::optional<TransitionAnchors> sample(int arc);
    /// Every anchor of a pick or place: one per valid IK branch, in the order
    /// `sample` would try them.
    std::vector<TransitionAnchors> pickPlaceBranches(int arc);

    /// Multiplies the handover pose budget; grown when tentative constraints
    /// are lifted.
    void setBudgetScale(double scale) { budget_scale_ = scale; }

    /// Whether `robot` at `q` (carrying with `holding_grasp` if >= 0) is clear
    /// of `object` resting at `position`.
    bool clearOfObject(int robot, int holding_grasp, const std::vector<double> &q, int object,
                       const Eigen::Vector3d &position) const;

    /// A stable move-out pose for `object`, clear of the static scene and of `occupied`, where an
    /// arm that gets hold of it in H_T can put it down. From the scene's placement regions, else from
    /// any static surface in the planning area. None if `attempts` samples of each fail.
    /// With `reached` (TaskHypergraph::reachable), one where it goes on: put down in a hand it reaches,
    /// picked up in one it does not.
    std::optional<Eigen::Isometry3d> sampleMoveOut(int object, const std::vector<Eigen::Vector3d> &occupied,
                                                   const std::vector<char> *reached = nullptr,
                                                   int attempts = 1000);

    /// A configuration of `robot`, hand free, clear of the static scene and of every place in H_T
    /// where an object can rest, or none.
    std::optional<std::vector<double>> sampleRestPose(int robot, int attempts = 1000);

private:
    /// A pose of `object` on a static surface within reach of one of `arms`, or none (one sample).
    std::optional<Eigen::Isometry3d> samplePlanningArea(int object, const std::vector<int> &arms);
    /// Whether an arm and grasp in which H_T can have `object` has pick/place anchors at `pose`,
    /// and with `reached` also one that is not `reached`.
    bool canPark(int object, const Eigen::Isometry3d &pose, const std::vector<char> *reached);
    /// Whether H_T, or `reached` if given, has `object` in this hand.
    bool canHave(int robot, int object, int grasp, const std::vector<char> *reached) const;
    /// The valid pick/place anchors in branch order, at most `limit` of them.
    std::vector<TransitionAnchors> pickPlace(int arc, std::size_t limit);
    std::optional<TransitionAnchors> sampleHandover(int arc);
    /// (approach, grasp) IK pairs on one branch with valid straight stage motions.
    std::vector<std::pair<std::vector<double>, std::vector<double>>>
    stagePairs(int robot, int grasp, const Eigen::Isometry3d &object_pose);
    bool lineValid(const comotion::RobotModel &model, const comotion::RobotModel &mesh_model,
                   const std::vector<double> &a, const std::vector<double> &b) const;
    bool pairLineValid(const comotion::RobotModel &moving, const std::vector<double> &a,
                       const std::vector<double> &b, const comotion::RobotModel &fixed,
                       const std::vector<double> &q_fixed,
                       const comotion::CollisionChecker &checker) const;

    const TaskHypergraph &hg_;
    const Capabilities &caps_;
    const BodyModels &models_;
    const MeshVerifier &mesh_;
    comotion::CollisionChecker spheres_;
    std::mt19937_64 rng_;
    std::mt19937_64 move_out_rng_; // own stream: move-outs leave anchor sampling unchanged
    std::vector<std::pair<double, double>> rest_gaps_; // stability: surface height, given poses' gap over it
    double budget_scale_ = 1.0;
    // Handover failures per (giver, grasp, receiver, grasp) and the budget
    // scale they failed at, which a retry adds to; shared by all objects (one collision sphere).
    std::map<std::tuple<int, int, int, int>, double> handover_failed_;
};

} // namespace lazydash
