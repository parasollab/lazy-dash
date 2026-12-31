#include "core/Scene.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lazydash {

Eigen::Isometry3d poseFromRpy(const Eigen::Vector3d &position, const Eigen::Vector3d &rpy) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = position;
    T.linear() = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
                     .toRotationMatrix();
    return T;
}

std::vector<std::shared_ptr<comotion::RobotModel>>
Scene::makeArms(RobotGeometry geometry) const {
    std::vector<std::shared_ptr<comotion::RobotModel>> out;
    for (const auto &arm : arms) {
        out.push_back(arm.type == kGantryType ? makeGantry(arm.base, geometry)
                      : arm.type == kIiwaType ? makeIiwa14(arm.base, geometry)
                                               : makeUr5e(arm.base, geometry));
        if (geometry == RobotGeometry::Spheres)
            out.back()->setCollisionPadding(params.planning_padding);
    }
    return out;
}

std::shared_ptr<comotion::RobotModel> Scene::makeObject(std::size_t i) const {
    return lazydash::makeObject(objects.at(i).collision_radius, workspace_min, workspace_max);
}

GraspSet Scene::graspSet(const comotion::RobotModel &arm) const {
    if (arm.linkIndex(kSuctionToolLink) >= 0)
        return GraspSet(arm, grasps, kSuctionToolLink, {}, {kSuctionToolLink});
    return GraspSet(arm, grasps, kUr5eGripperLink, {"left_finger", "right_finger"},
                    {"wrist_3_link", kUr5eGripperLink, "left_finger", "right_finger"});
}

void Scene::applyObstacles(comotion::CollisionChecker &checker) const {
    checker.setObstacles(spheres);
    checker.setCylinderObstacles(cylinders);
}

double Scene::surfaceBelow(const Eigen::Vector3d &p) const {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    double top = -kInf;
    // The vertical line is inside an obstacle from `lo` to `hi` (heights over p).
    const auto consider = [&](double lo, double hi) {
        if (lo <= 0.0 && lo <= hi)
            top = std::max(top, p.z() + std::min(hi, 0.0));
    };
    for (const auto &s : spheres) {
        const Eigen::Vector3d rel = s.center - p;
        const double h2 = s.radius * s.radius - rel.head<2>().squaredNorm();
        if (h2 >= 0.0)
            consider(rel.z() - std::sqrt(h2), rel.z() + std::sqrt(h2));
    }
    for (const auto &c : cylinders) {
        // The line p + t z is inside the side while a t^2 + 2 b t + d <= 0, and between the ends
        // while |along + t axis.z| <= half_height.
        const Eigen::Vector3d rel = p - c.center;
        const double along = rel.dot(c.axis), slope = c.axis.z();
        const Eigen::Vector3d across = rel - along * c.axis, dir = Eigen::Vector3d::UnitZ() - slope * c.axis;
        const double a = dir.squaredNorm(), b = across.dot(dir), d = across.squaredNorm() - c.radius * c.radius;
        double lo = -kInf, hi = kInf;
        if (a > 1e-12) {
            const double root = b * b - a * d;
            if (root < 0.0)
                continue;
            lo = (-b - std::sqrt(root)) / a;
            hi = (-b + std::sqrt(root)) / a;
        } else if (d > 0.0) {
            continue;
        }
        if (std::abs(slope) > 1e-12) {
            const double u = (-c.half_height - along) / slope, v = (c.half_height - along) / slope;
            lo = std::max(lo, std::min(u, v));
            hi = std::min(hi, std::max(u, v));
        } else if (std::abs(along) > c.half_height) {
            continue;
        }
        consider(lo, hi);
    }
    return top;
}

} // namespace lazydash
