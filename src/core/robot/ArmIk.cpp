#include "core/robot/ArmIk.h"

#include "core/robot/IiwaIk.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace lazydash {

namespace {

constexpr double kEps = 1e-10;
constexpr int kElbowAngles = 16; // of an iiwa, in `solve`

/// One standard DH link: Rz(theta) Tz(d) Tx(a) Rx(alpha).
Eigen::Isometry3d dhLink(double theta, double d, double a, double alpha) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.rotate(Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()));
    T.translate(Eigen::Vector3d(a, 0.0, d)); // Tz(d) Tx(a) commute
    T.rotate(Eigen::AngleAxisd(alpha, Eigen::Vector3d::UnitX()));
    return T;
}

std::vector<Eigen::Isometry3d> dhLinks(const UrDh &dh, const std::vector<double> &q) {
    return {dhLink(q[0], dh.d1, 0.0, M_PI / 2), dhLink(q[1], 0.0, dh.a2, 0.0),
            dhLink(q[2], 0.0, dh.a3, 0.0),      dhLink(q[3], dh.d4, 0.0, M_PI / 2),
            dhLink(q[4], dh.d5, 0.0, -M_PI / 2), dhLink(q[5], dh.d6, 0.0, 0.0)};
}

Eigen::Isometry3d asIsometry(const Eigen::Affine3d &T) { return Eigen::Isometry3d(T.matrix()); }

/// Clamp-free acos that reports out-of-range arguments (beyond rounding).
bool safeAcos(double c, double &out) {
    if (c > 1.0 + 1e-9 || c < -1.0 - 1e-9)
        return false;
    out = std::acos(std::clamp(c, -1.0, 1.0));
    return true;
}

} // namespace

ArmIk::ArmIk(std::shared_ptr<const comotion::RobotModel> arm, UrDh dh)
    : arm_(std::move(arm)), dh_(dh) {
    if (arm_->numJoints() != 6 && arm_->numJoints() != 3 && arm_->numJoints() != 7)
        throw std::invalid_argument("ArmIk: expected a 6-joint UR arm, a 7-joint iiwa or a 3-axis gantry");
    for (int i = 0; i < arm_->numJoints(); ++i) {
        lower_.push_back(arm_->jointLower(i));
        upper_.push_back(arm_->jointUpper(i));
    }
    if (arm_->numJoints() == 3)
        return;
    const std::string name = arm_->numJoints() == 7 ? "iiwa_link_0" : "base";
    if (arm_->linkIndex(name) < 0)
        throw std::invalid_argument("ArmIk: the model has no `" + name + "` link");
    world_T_base_ = linkPose(std::vector<double>(lower_.size(), 0.0), name);
}

void ArmIk::setJointLimits(std::vector<double> lower, std::vector<double> upper) {
    if (lower.size() != lower_.size() || upper.size() != upper_.size())
        throw std::invalid_argument("ArmIk: limits need one entry per joint");
    lower_ = std::move(lower);
    upper_ = std::move(upper);
}

Eigen::Isometry3d ArmIk::dhForward(const UrDh &dh, const std::vector<double> &q) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    for (const auto &A : dhLinks(dh, q))
        T = T * A;
    return T;
}

Eigen::Isometry3d ArmIk::linkPose(const std::vector<double> &q, const std::string &link) const {
    const int index = arm_->linkIndex(link);
    if (index < 0)
        throw std::invalid_argument("ArmIk: unknown link " + link);
    return asIsometry(arm_->getLinkTransforms(q)[static_cast<std::size_t>(index)]);
}

Eigen::Isometry3d ArmIk::toolToLink(const std::string &link) const {
    if (link == "tool0")
        return Eigen::Isometry3d::Identity();
    const std::vector<double> zero(lower_.size(), 0.0);
    return linkPose(zero, "tool0").inverse() * linkPose(zero, link);
}

std::vector<std::vector<double>> ArmIk::solveIiwa(const Eigen::Isometry3d &world_T_link, const std::string &link,
                                                  double elbow) const {
    auto solutions = iiwaIk(world_T_base_.inverse() * world_T_link * toolToLink(link).inverse(), elbow);
    std::erase_if(solutions, [&](const std::vector<double> &q) {
        for (std::size_t i = 0; i < q.size(); ++i)
            if (q[i] < lower_[i] || q[i] > upper_[i])
                return true;
        return false;
    });
    return solutions;
}

std::vector<std::vector<double>> ArmIk::solveGantry(const Eigen::Isometry3d &world_T_link,
                                                    const std::string &link) const {
    const Eigen::Isometry3d at_zero = linkPose({0.0, 0.0, 0.0}, link);
    if (!at_zero.linear().isApprox(world_T_link.linear(), 1e-3))
        return {};
    Eigen::Matrix3d axes; // the link's motion per joint
    for (int i = 0; i < 3; ++i) {
        std::vector<double> unit(3, 0.0);
        unit[static_cast<std::size_t>(i)] = 1.0;
        axes.col(i) = linkPose(unit, link).translation() - at_zero.translation();
    }
    const Eigen::Vector3d q = axes.inverse() * (world_T_link.translation() - at_zero.translation());
    for (int i = 0; i < 3; ++i)
        if (q[i] < lower_[static_cast<std::size_t>(i)] - 1e-9 || q[i] > upper_[static_cast<std::size_t>(i)] + 1e-9)
            return {};
    return {{q.x(), q.y(), q.z()}};
}

std::vector<std::vector<double>> ArmIk::solve(const Eigen::Isometry3d &world_T_link,
                                              const std::string &link,
                                              const std::vector<double> *reference) const {
    if (arm_->numJoints() == 3)
        return solveGantry(world_T_link, link);
    if (arm_->numJoints() == 7) {
        std::vector<std::vector<double>> all;
        for (int i = 0; i < kElbowAngles; ++i)
            for (auto &q : solveIiwa(world_T_link, link, 2.0 * M_PI * i / kElbowAngles))
                all.push_back(std::move(q));
        return all;
    }
    // Target of the DH chain: tool0 in the DH base frame.
    const Eigen::Isometry3d T =
        world_T_base_.inverse() * world_T_link * toolToLink(link).inverse();
    const Eigen::Matrix3d R = T.linear();
    const Eigen::Vector3d p06 = T.translation();
    const Eigen::Vector3d p05 = p06 - dh_.d6 * R.col(2);

    std::vector<std::vector<double>> solutions;
    // theta1: frame 5's origin lies d4 off the arm plane along z1 = (s1, -c1, 0).
    const double rho = std::hypot(p05.x(), p05.y());
    if (rho < std::abs(dh_.d4) - 1e-12)
        return solutions;
    const double phi = std::atan2(p05.y(), p05.x());
    const double offset = std::asin(std::clamp(dh_.d4 / rho, -1.0, 1.0));
    for (double theta1 : {phi + offset, phi + M_PI - offset}) {
        const double s1 = std::sin(theta1), c1 = std::cos(theta1);
        // theta5: z1 . p06 = d4 + d6 cos(theta5).
        double acos5;
        if (!safeAcos((p06.x() * s1 - p06.y() * c1 - dh_.d4) / dh_.d6, acos5))
            continue;
        for (double theta5 : {acos5, -acos5}) {
            const double s5 = std::sin(theta5);
            // theta6: z1 seen from frame 6 is (s5 c6, -s5 s6, c5).
            double theta6 = 0.0; // wrist singularity (s5 = 0): theta6 is free
            if (std::abs(s5) > kEps)
                theta6 = std::atan2((-R(0, 1) * s1 + R(1, 1) * c1) / s5,
                                    (R(0, 0) * s1 - R(1, 0) * c1) / s5);
            // Planar 3R problem for joints 2-4 in frame 1.
            const auto A = dhLinks(dh_, {theta1, 0, 0, 0, theta5, theta6});
            const Eigen::Isometry3d T14 = A[0].inverse() * T * A[5].inverse() * A[4].inverse();
            const double x = T14.translation().x(), y = T14.translation().y();
            double acos3;
            if (!safeAcos((x * x + y * y - dh_.a2 * dh_.a2 - dh_.a3 * dh_.a3) /
                              (2.0 * dh_.a2 * dh_.a3),
                          acos3))
                continue;
            for (double theta3 : {acos3, -acos3}) {
                const double theta2 = std::atan2(y, x) - std::atan2(dh_.a3 * std::sin(theta3),
                                                                     dh_.a2 + dh_.a3 * std::cos(theta3));
                // R14 = Rz(theta2 + theta3 + theta4) Rx(pi/2).
                const double theta234 = std::atan2(T14.linear()(1, 0), T14.linear()(0, 0));
                std::vector<double> q = {theta1, theta2, theta3, theta234 - theta2 - theta3,
                                         theta5, theta6};
                bool within = true;
                for (std::size_t i = 0; i < 6 && within; ++i) {
                    // Among the 2 pi equivalents within limits, the closest to the reference.
                    const double base = std::remainder(q[i], 2.0 * M_PI); // (-pi, pi]
                    const double ref = reference ? (*reference)[i] : 0.0;
                    within = false;
                    for (double v : {base - 2.0 * M_PI, base, base + 2.0 * M_PI}) {
                        if (v < lower_[i] - 1e-9 || v > upper_[i] + 1e-9)
                            continue;
                        if (!within || std::abs(v - ref) < std::abs(q[i] - ref))
                            q[i] = v;
                        within = true;
                    }
                }
                if (within)
                    solutions.push_back(std::move(q));
            }
        }
    }
    return solutions;
}

} // namespace lazydash
