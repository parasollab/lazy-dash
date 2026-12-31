#include "core/collision/MeshVerifier.h"

#include <algorithm>
#include <cmath>

namespace lazydash {

MeshVerifier::MeshVerifier(const Scene &scene)
    : checker_(comotion::CollisionChecker::Backend::Fcl) {
    scene.applyObstacles(checker_);
}

int MeshVerifier::checksFor(const std::vector<double> &a, const std::vector<double> &b, double step) {
    double span = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        span = std::max(span, std::abs(a[i] - b[i]));
    return std::max(1, static_cast<int>(std::ceil(span / step)));
}

bool MeshVerifier::pathValid(const comotion::RobotModel &robot, const comotion::Path &path,
                             double step) const {
    return firstInvalidSegment(robot, path, step) < 0;
}

int MeshVerifier::firstInvalidSegment(const comotion::RobotModel &robot,
                                      const comotion::Path &path, double step) const {
    if (path.size() == 1)
        return checker_.isValidSingleFull(robot, path[0]) ? -1 : 0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i)
        if (!checker_.isMotionValid(robot, path[i], path[i + 1], checksFor(path[i], path[i + 1], step)))
            return static_cast<int>(i);
    return -1;
}

} // namespace lazydash
