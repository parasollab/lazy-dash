#pragma once

#include "comotion/robot/RobotModel.h"

#include <Eigen/Core>
#include <memory>
#include <string>

namespace lazydash {

/// Planar base placement: position plus rotation about world z.
struct BasePose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw = 0.0;
};

/// The robot types of a scene. Each has its files in src/core/robot/models/<type>.
inline constexpr const char *kUr5eType = "ur5e_hande";
inline constexpr const char *kGantryType = "gantry_hande";
inline constexpr const char *kIiwaType = "iiwa14_suction";

/// Which collision geometry of a robot to load.
enum class RobotGeometry {
    /// <type>_spherized.urdf: inscribed spheres for the Spheres backend (planning).
    Spheres,
    /// <type>.urdf: convex meshes for the Fcl backend (verification).
    Meshes,
};

/// The files of a robot model.
struct Ur5eResources {
    std::string spherized_urdf;
    std::string mesh_urdf;
    std::string srdf;

    static Ur5eResources fromDirectory(const std::string &dir);
    /// Those of the UR5e in this source tree.
    static Ur5eResources defaults();
};

/// Links that hold the grasped objects.
inline constexpr const char *kUr5eGripperLink = "robotiq_hande_base_link";
inline constexpr const char *kSuctionToolLink = "suction_tool";

/// Load a UR5e + Hand-e arm at the given base. Planning with it needs the Spheres
/// (or Fcl) backend; there is no UR5e VAMP kernel.
std::shared_ptr<comotion::RobotModel>
makeUr5e(const BasePose &base, RobotGeometry geometry = RobotGeometry::Spheres,
         const Ur5eResources &resources = Ur5eResources::defaults());

/// Load a 3-axis gantry with the same Hand-e, and its link names, plus an inspection tool.
std::shared_ptr<comotion::RobotModel>
makeGantry(const BasePose &base, RobotGeometry geometry = RobotGeometry::Spheres);

/// Load a KUKA iiwa 14 with a suction tool.
std::shared_ptr<comotion::RobotModel>
makeIiwa14(const BasePose &base, RobotGeometry geometry = RobotGeometry::Spheres);

} // namespace lazydash
