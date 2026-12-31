#pragma once

#include "core/Scene.h"
#include "core/robot/ArmIk.h"
#include "core/robot/GraspSet.h"

#include "comotion/collision/CollisionChecker.h"
#include "comotion/robot/RobotModel.h"

#include <Eigen/Geometry>
#include <map>
#include <memory>
#include <random>
#include <tuple>
#include <vector>

namespace lazydash {

/// Context-free capability checks that admit transitions into H_T: reach
/// (base distance), hold (a static-scene-valid IK solution at grasp and
/// approach), and handover (bases close enough, opposite-face grasps).
class Capabilities {
public:
    Capabilities(const Scene &scene, std::vector<std::shared_ptr<comotion::RobotModel>> arms);

    int numRobots() const { return static_cast<int>(arms_.size()); }
    int numGrasps() const { return static_cast<int>(scene_.grasps.size()); }

    bool reaches(int robot, const Eigen::Vector3d &point) const;
    bool canHold(int robot, int grasp, const Eigen::Isometry3d &object_pose) const;
    bool canHandOver(int giver, int receiver) const;
    /// Grasps whose approach axes are opposite in the object frame.
    bool compatibleGrasps(int giver_grasp, int receiver_grasp) const;

    /// All IK branches of `robot` holding the object with `grasp` at `stage`
    /// that are valid against the static scene and the bases of the other arms.
    std::vector<std::vector<double>> holdConfigs(int robot, int grasp,
                                                 const Eigen::Isometry3d &object_pose,
                                                 GraspSet::Stage stage) const;

    const Scene &scene() const { return scene_; }
    const comotion::RobotModel &arm(int robot) const { return *arms_.at(static_cast<std::size_t>(robot)); }
    const std::shared_ptr<comotion::RobotModel> &armPtr(int robot) const {
        return arms_.at(static_cast<std::size_t>(robot));
    }
    const GraspSet &graspSet(int robot) const { return grasp_sets_.at(static_cast<std::size_t>(robot)); }
    double baseDistance(int a, int b) const;

private:
    const Scene &scene_;
    std::vector<std::shared_ptr<comotion::RobotModel>> arms_;
    std::vector<ArmIk> ik_;
    std::vector<GraspSet> grasp_sets_;
    std::vector<comotion::CollisionChecker> checkers_; // per arm
    std::vector<Eigen::Vector3d> approach_in_object_; // per grasp
    // (robot, grasp, quantized pose) -> result
    mutable std::map<std::tuple<int, int, std::vector<long>>, bool> hold_cache_;
};

/// A random pose at which an arm can hand an object over to another one: around the middle
/// between their bases, mostly with the giver's tool towards the receiver.
Eigen::Isometry3d sampleHandoverPose(const Scene &scene, const GraspSet &grasps, int giver, int grasp, int receiver,
                                     std::mt19937_64 &rng);

} // namespace lazydash
