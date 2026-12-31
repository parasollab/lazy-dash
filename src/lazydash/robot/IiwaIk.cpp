#include "lazydash/robot/IiwaIk.h"

#include <algorithm>
#include <cmath>

namespace lazydash {

namespace {

constexpr double kBaseShoulder = 0.36, kUpperArm = 0.42, kForearm = 0.40, kWristFlange = 0.126;

Eigen::Matrix3d rotZ(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
Eigen::Matrix3d rotY(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitY()).toRotationMatrix(); }

} // namespace

Eigen::Isometry3d iiwaForward(const std::vector<double> &q) {
    const Eigen::Matrix3d upper = rotZ(q[0]) * rotY(q[1]), fore = upper * rotZ(q[2]) * rotY(-q[3]);
    const Eigen::Matrix3d flange = fore * rotZ(q[4]) * rotY(q[5]) * rotZ(q[6]);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = flange;
    T.translation() = Eigen::Vector3d(0.0, 0.0, kBaseShoulder) + kUpperArm * upper.col(2) + kForearm * fore.col(2) +
                      kWristFlange * flange.col(2);
    return T;
}

std::vector<std::vector<double>> iiwaIk(const Eigen::Isometry3d &base_T_flange, double elbow) {
    const Eigen::Matrix3d R = base_T_flange.linear();
    const Eigen::Vector3d wrist = // from the shoulder
        base_T_flange.translation() - kWristFlange * R.col(2) - Eigen::Vector3d(0.0, 0.0, kBaseShoulder);
    const double d = wrist.norm();
    if (d >= kUpperArm + kForearm || d <= kUpperArm - kForearm + 1e-9)
        return {};
    // The elbow lies on a circle about the line from shoulder to wrist.
    const Eigen::Vector3d n = wrist / d;
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ() - n.z() * n;
    up = up.norm() > 1e-6 ? up.normalized() : Eigen::Vector3d::UnitX();
    const double along = (kUpperArm * kUpperArm - kForearm * kForearm + d * d) / (2.0 * d);
    const double radius = std::sqrt(std::max(0.0, kUpperArm * kUpperArm - along * along));
    const Eigen::Vector3d elbow_at =
        along * n + radius * (std::cos(elbow) * up + std::sin(elbow) * n.cross(up));

    const Eigen::Vector3d u = elbow_at / kUpperArm;
    const double q2 = std::acos(std::clamp(u.z(), -1.0, 1.0));
    const double q4 = std::acos(std::clamp((d * d - kUpperArm * kUpperArm - kForearm * kForearm) /
                                               (2.0 * kUpperArm * kForearm), -1.0, 1.0));
    std::vector<std::vector<double>> solutions;
    for (const double s2 : {1.0, -1.0}) {
        const double q1 = std::atan2(s2 * u.y(), s2 * u.x());
        const Eigen::Matrix3d upper = rotZ(q1) * rotY(s2 * q2);
        const Eigen::Vector3d f = upper.transpose() * (wrist - elbow_at) / kForearm;
        for (const double s4 : {1.0, -1.0}) {
            const double q3 = std::atan2(-s4 * f.y(), -s4 * f.x());
            const Eigen::Matrix3d M = (upper * rotZ(q3) * rotY(-s4 * q4)).transpose() * R;
            const double q6 = std::acos(std::clamp(M(2, 2), -1.0, 1.0));
            for (const double s6 : {1.0, -1.0})
                solutions.push_back({q1, s2 * q2, q3, s4 * q4, std::atan2(s6 * M(1, 2), s6 * M(0, 2)), s6 * q6,
                                     std::atan2(s6 * M(2, 1), -s6 * M(2, 0))});
        }
    }
    return solutions;
}

} // namespace lazydash
