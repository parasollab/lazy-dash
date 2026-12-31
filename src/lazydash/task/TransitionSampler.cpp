#include "lazydash/task/TransitionSampler.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lazydash {

namespace {

double maxJointDiff(const std::vector<double> &a, const std::vector<double> &b) {
    double d = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        d = std::max(d, std::abs(a[i] - b[i]));
    return d;
}

/// Same-branch IK solutions for poses 7 cm apart differ by much less than this.
constexpr double kSameBranch = 1.0;

/// Probability that a sample tries IK branches nearest the start configuration first.
constexpr double kNearestBranchFirst = 0.9;

/// A surface is flat within this (boxes are rows of cylinders).
constexpr double kFlat = 0.004;

/// Blocks float up to this much where their collision spheres are larger than they are.
constexpr double kMaxRestGap = 0.06;

/// Half the vertical extent of a box of `size` in orientation `R`.
double halfHeight(const Eigen::Vector3d &size, const Eigen::Matrix3d &R) {
    return 0.5 * R.row(2).cwiseAbs().dot(size);
}

/// How high a box of `size` at `pose` is over the static scene, if that is flat below every corner
/// and no corner is inside it.
std::optional<double> gapBelow(const Scene &scene, const Eigen::Vector3d &size, const Eigen::Isometry3d &pose) {
    const double surface = scene.surfaceBelow(pose.translation());
    for (int i = 0; i < 8; ++i) {
        const Eigen::Vector3d side(i & 1 ? 0.5 : -0.5, i & 2 ? 0.5 : -0.5, i & 4 ? 0.5 : -0.5);
        if (!(std::abs(scene.surfaceBelow(pose * side.cwiseProduct(size)) - surface) <= kFlat))
            return std::nullopt; // also where there is no surface at all
    }
    return pose.translation().z() - halfHeight(size, pose.linear()) - surface;
}

/// (surface height, gap) for each surface of the static scene on which given starts and goals rest.
std::vector<std::pair<double, double>> restGaps(const Scene &scene) {
    std::vector<std::pair<double, double>> gaps;
    std::vector<std::pair<std::size_t, Eigen::Isometry3d>> given;
    for (std::size_t o = 0; o < scene.objects.size(); ++o) {
        given.emplace_back(o, scene.objects[o].start);
        for (const auto &goal : scene.objects[o].goals)
            given.emplace_back(o, goal);
    }
    for (const auto &[o, pose] : given) {
        const double width = 2 * scene.objects[o].collision_radius;
        bool stacked = false;
        for (const auto &[other, below] : given) {
            const Eigen::Vector3d d = pose.translation() - below.translation();
            stacked = stacked || (other != o && d.head<2>().norm() < width && d.z() > 0.5 * width);
        }
        const double surface = scene.surfaceBelow(pose.translation());
        const auto gap = stacked ? std::nullopt : gapBelow(scene, scene.objects[o].size, pose);
        if (gap && *gap <= kMaxRestGap &&
            std::none_of(gaps.begin(), gaps.end(), [&](const auto &g) { return std::abs(g.first - surface) <= kFlat; }))
            gaps.emplace_back(surface, *gap);
    }
    return gaps;
}

} // namespace

TransitionSampler::TransitionSampler(const TaskHypergraph &hg, const Capabilities &caps,
                                     const BodyModels &models, const MeshVerifier &mesh,
                                     std::uint64_t seed)
    : hg_(hg), caps_(caps), models_(models), mesh_(mesh),
      spheres_(comotion::CollisionChecker::Backend::Spheres), rng_(seed), move_out_rng_(seed ^ 0x6d6f76656f7574ull),
      rest_gaps_(restGaps(models.scene())) {
    models_.scene().applyObstacles(spheres_);
}

bool TransitionSampler::lineValid(const comotion::RobotModel &model,
                                  const comotion::RobotModel &mesh_model,
                                  const std::vector<double> &a,
                                  const std::vector<double> &b) const {
    return spheres_.isMotionValid(model, a, b, MeshVerifier::checksFor(a, b)) &&
           mesh_.pathValid(mesh_model, {a, b});
}

bool TransitionSampler::pairLineValid(const comotion::RobotModel &moving,
                                      const std::vector<double> &a, const std::vector<double> &b,
                                      const comotion::RobotModel &fixed,
                                      const std::vector<double> &q_fixed,
                                      const comotion::CollisionChecker &checker) const {
    const int checks = MeshVerifier::checksFor(a, b);
    std::vector<double> q(a.size());
    for (int i = 0; i <= checks; ++i) {
        const double t = static_cast<double>(i) / checks;
        for (std::size_t j = 0; j < q.size(); ++j)
            q[j] = a[j] + t * (b[j] - a[j]);
        if (!checker.isValidPair(moving, q, fixed, q_fixed))
            return false;
    }
    return true;
}

std::vector<std::pair<std::vector<double>, std::vector<double>>>
TransitionSampler::stagePairs(int robot, int grasp, const Eigen::Isometry3d &object_pose) {
    auto approach = caps_.holdConfigs(robot, grasp, object_pose, GraspSet::Stage::Approach);
    const auto at_grasp = caps_.holdConfigs(robot, grasp, object_pose, GraspSet::Stage::Grasp);
    std::vector<std::pair<std::vector<double>, std::vector<double>>> pairs;
    for (auto &a : approach) {
        const std::vector<double> *best = nullptr;
        for (const auto &g : at_grasp)
            if (maxJointDiff(a, g) < kSameBranch && (!best || maxJointDiff(a, g) < maxJointDiff(a, *best)))
                best = &g;
        if (best)
            pairs.emplace_back(std::move(a), *best);
    }
    // Mostly nearest the start configuration first (short moves between
    // anchors), otherwise random so every branch stays possible.
    std::shuffle(pairs.begin(), pairs.end(), rng_);
    if (std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < kNearestBranchFirst) {
        const auto &home = models_.scene().arms.at(static_cast<std::size_t>(robot)).start;
        const auto dist = [&](const std::vector<double> &q) {
            double d = 0.0;
            for (std::size_t j = 0; j < q.size(); ++j)
                d += (q[j] - home[j]) * (q[j] - home[j]);
            return d;
        };
        std::stable_sort(pairs.begin(), pairs.end(),
                         [&](const auto &x, const auto &y) { return dist(x.first) < dist(y.first); });
    }
    return pairs;
}

std::optional<TransitionAnchors> TransitionSampler::sample(int arc) {
    const auto type = hg_.graph().arc(arc).data.type;
    if (type == TransitionType::Pick || type == TransitionType::Place) {
        auto first = pickPlace(arc, 1);
        if (first.empty())
            return std::nullopt;
        return std::move(first.front());
    }
    if (type == TransitionType::Handover)
        return sampleHandover(arc);
    if (type == TransitionType::StepAside) {
        const auto &t = hg_.graph().arc(arc).data;
        TransitionAnchors out;
        out.arc = arc;
        out.type = type;
        out.robot = t.robot;
        out.q_approach = out.q_grasp = hg_.restPose(t.pose);
        return out;
    }
    return std::nullopt;
}

std::vector<TransitionAnchors> TransitionSampler::pickPlaceBranches(int arc) {
    return pickPlace(arc, std::numeric_limits<std::size_t>::max());
}

std::vector<TransitionAnchors> TransitionSampler::pickPlace(int arc, std::size_t limit) {
    const auto &t = hg_.graph().arc(arc).data;
    TransitionAnchors out;
    out.arc = arc;
    out.type = t.type;
    out.object = t.object;
    out.robot = t.robot;
    out.grasp = t.grasp;
    out.object_pose = hg_.locations()[static_cast<std::size_t>(t.location)].poses[static_cast<std::size_t>(t.pose)];
    const auto &bare = *models_.arm(t.robot);
    const auto &bare_mesh = *models_.armMesh(t.robot);
    const auto held = models_.holding(t.robot, t.grasp);
    const auto held_mesh = models_.holdingMesh(t.robot, t.grasp);
    std::vector<TransitionAnchors> found;
    for (auto &[a, g] : stagePairs(t.robot, t.grasp, out.object_pose)) {
        if (found.size() >= limit)
            break;
        // Pick: approach hand free, lift holding. Place: descend holding, retreat hand free.
        const bool free_ok = lineValid(bare, bare_mesh, a, g);
        const bool held_ok = lineValid(*held, *held_mesh, g, a);
        if (free_ok && held_ok) {
            out.q_approach = a;
            out.q_grasp = g;
            found.push_back(out);
        }
    }
    return found;
}

Eigen::Isometry3d sampleHandoverPose(const Scene &scene, const GraspSet &grasps, int giver, int grasp, int receiver,
                                     std::mt19937_64 &rng) {
    const auto &p = scene.params;
    const Eigen::Vector3d b1 = scene.arms[static_cast<std::size_t>(giver)].base.position;
    const Eigen::Vector3d b2 = scene.arms[static_cast<std::size_t>(receiver)].base.position;
    std::uniform_real_distribution<double> unit(0.0, 1.0), sym(-1.0, 1.0);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = 0.5 * (b1 + b2) +
                         Eigen::Vector3d(p.handover_xy_half_width * sym(rng), p.handover_xy_half_width * sym(rng),
                                         p.handover_z_min + (p.handover_z_max - p.handover_z_min) * unit(rng));
    if (unit(rng) < 0.1) { // anywhere in SO(3), so every orientation stays possible
        Eigen::Quaterniond q(Eigen::Vector4d(sym(rng), sym(rng), sym(rng), sym(rng)));
        pose.linear() = q.normalized().toRotationMatrix();
        return pose;
    }
    // Mostly: the giver's tool points from the giver toward the receiver, tilted up to 30 degrees.
    Eigen::Vector3d d = b2 - b1;
    d.z() = 0.0;
    d.normalize();
    Eigen::Vector3d tilt_axis = Eigen::Vector3d(sym(rng), sym(rng), sym(rng)).cross(d);
    if (tilt_axis.norm() > 1e-6)
        d = Eigen::AngleAxisd(0.52 * unit(rng), tilt_axis.normalized()) * d;
    const Eigen::Vector3d a1 = grasps.grasp(static_cast<std::size_t>(grasp)).ee_T_object.inverse().linear() *
                               Eigen::Vector3d::UnitZ();
    const Eigen::Matrix3d align = Eigen::Quaterniond::FromTwoVectors(a1, d).toRotationMatrix();
    pose.linear() = Eigen::AngleAxisd(M_PI * sym(rng), d).toRotationMatrix() * align;
    return pose;
}

std::optional<TransitionAnchors> TransitionSampler::sampleHandover(int arc) {
    const auto &t = hg_.graph().arc(arc).data;
    const auto key = std::make_tuple(t.robot, t.grasp, t.robot2, t.grasp2);
    const auto failed = handover_failed_.find(key);
    const double tried = failed == handover_failed_.end() ? 0.0 : failed->second;
    if (tried >= budget_scale_)
        return std::nullopt; // already failed at this budget
    TransitionAnchors out;
    out.arc = arc;
    out.type = t.type;
    out.object = t.object;
    out.robot = t.robot;
    out.grasp = t.grasp;
    out.robot2 = t.robot2;
    out.grasp2 = t.grasp2;
    const auto &giver = *models_.arm(t.robot);
    const auto &giver_mesh = *models_.armMesh(t.robot);
    const auto &receiver = *models_.arm(t.robot2);
    const auto &receiver_mesh = *models_.armMesh(t.robot2);
    const auto giver_held = models_.holding(t.robot, t.grasp);
    const auto giver_held_mesh = models_.holdingMesh(t.robot, t.grasp);
    const auto receiver_held = models_.holding(t.robot2, t.grasp2);
    const auto receiver_held_mesh = models_.holdingMesh(t.robot2, t.grasp2);
    const auto &receiver_grasp = models_.graspSet(t.robot2).grasp(static_cast<std::size_t>(t.grasp2));
    const auto &giver_grasp = models_.graspSet(t.robot).grasp(static_cast<std::size_t>(t.grasp));

    // Exchange contacts: the receiver's gripper may touch the giver's held
    // object while closing, the giver's the receiver's while backing off.
    comotion::RobotModel receiver_c(receiver), receiver_mesh_c(receiver_mesh);
    allowExchangeContact(receiver_c, receiver_grasp, *giver_held, giver_grasp);
    allowExchangeContact(receiver_mesh_c, receiver_grasp, *giver_held_mesh, giver_grasp);
    comotion::RobotModel giver_c(giver), giver_mesh_c(giver_mesh);
    allowExchangeContact(giver_c, giver_grasp, *receiver_held, receiver_grasp);
    allowExchangeContact(giver_mesh_c, giver_grasp, *receiver_held_mesh, receiver_grasp);

    // Checks run cheapest first: object pose, sphere checks, then mesh checks
    // (each stage pair at most once).
    const auto &object = *models_.object(t.object);
    const int attempts = static_cast<int>(models_.scene().params.handover_attempts * (budget_scale_ - tried));
    for (int attempt = 0; attempt < attempts; ++attempt) {
        out.object_pose =
            sampleHandoverPose(models_.scene(), models_.graspSet(t.robot), t.robot, t.grasp, t.robot2, rng_);
        const Eigen::Vector3d at = out.object_pose.translation();
        // No robot_range test here: IK decides whether both arms reach.
        if (!spheres_.isValidSingle(object, {at.x(), at.y(), at.z()}))
            continue;
        auto giver_pairs = stagePairs(t.robot, t.grasp, out.object_pose);
        std::erase_if(giver_pairs, [&](const auto &p) {
            return !spheres_.isValidSingleFull(*giver_held, p.second) ||
                   !spheres_.isMotionValid(giver, p.second, p.first, MeshVerifier::checksFor(p.second, p.first));
        });
        if (giver_pairs.empty())
            continue;
        auto receiver_pairs = stagePairs(t.robot2, t.grasp2, out.object_pose);
        std::erase_if(receiver_pairs, [&](const auto &p) {
            return !spheres_.isValidSingleFull(*receiver_held, p.second) ||
                   !spheres_.isMotionValid(receiver, p.first, p.second, MeshVerifier::checksFor(p.first, p.second));
        });
        // Mesh verdicts per stage pair: -1 unknown, 0 invalid, 1 valid.
        std::vector<signed char> giver_mesh_ok(giver_pairs.size(), -1), receiver_mesh_ok(receiver_pairs.size(), -1);
        for (std::size_t i = 0; i < giver_pairs.size(); ++i) {
            const auto &[g_back, g_hold] = giver_pairs[i];
            for (std::size_t j = 0; j < receiver_pairs.size() && giver_mesh_ok[i] != 0; ++j) {
                const auto &[r_app, r_grasp] = receiver_pairs[j];
                if (receiver_mesh_ok[j] == 0)
                    continue;
                // The receiver approaches the giver holding still; then the
                // giver backs off from the receiver holding still.
                if (!pairLineValid(receiver_c, r_app, r_grasp, *giver_held, g_hold, spheres_) ||
                    !pairLineValid(giver_c, g_hold, g_back, *receiver_held, r_grasp, spheres_))
                    continue;
                if (giver_mesh_ok[i] < 0)
                    giver_mesh_ok[i] = mesh_.pathValid(*giver_held_mesh, {g_hold}) &&
                                       mesh_.pathValid(giver_mesh, {g_hold, g_back});
                if (!giver_mesh_ok[i])
                    break;
                if (receiver_mesh_ok[j] < 0)
                    receiver_mesh_ok[j] = mesh_.pathValid(receiver_mesh, {r_app, r_grasp}) &&
                                          mesh_.pathValid(*receiver_held_mesh, {r_grasp});
                if (!receiver_mesh_ok[j])
                    continue;
                if (!pairLineValid(receiver_mesh_c, r_app, r_grasp, *giver_held_mesh, g_hold, mesh_.checker()) ||
                    !pairLineValid(giver_mesh_c, g_hold, g_back, *receiver_held_mesh, r_grasp, mesh_.checker()))
                    continue;
                out.q_grasp = g_hold;
                out.q_approach = g_back;
                out.q2_approach = r_app;
                out.q2_grasp = r_grasp;
                handover_failed_.erase(key);
                return out;
            }
        }
    }
    handover_failed_[key] = budget_scale_;
    return std::nullopt;
}

std::optional<Eigen::Isometry3d> TransitionSampler::sampleMoveOut(int object,
                                                                  const std::vector<Eigen::Vector3d> &occupied,
                                                                  const std::vector<char> *reached, int attempts) {
    const auto &scene = models_.scene();
    std::vector<const PlacementRegion *> regions;
    for (const auto &r : scene.placement_regions)
        if (r.object == object)
            regions.push_back(&r);
    if (regions.empty()) // no region of its own: the shared ones
        for (const auto &r : scene.placement_regions)
            if (r.object < 0)
                regions.push_back(&r);
    if (regions.empty()) // nor shared ones: any of them
        for (const auto &r : scene.placement_regions)
            regions.push_back(&r);
    std::vector<int> arms; // that H_T can have holding the object
    for (int r = 0; r < caps_.numRobots(); ++r)
        for (int g = 0; g < caps_.numGrasps(); ++g)
            if (canHave(r, object, g, reached) && (arms.empty() || arms.back() != r))
                arms.push_back(r);
    if (arms.empty())
        return std::nullopt;
    const auto &body = *models_.object(object);
    const double radius = scene.objects[static_cast<std::size_t>(object)].collision_radius;
    double diagonal = 0.0; // of the largest object: that far apart, none touch, however they are turned
    for (const auto &o : scene.objects)
        diagonal = std::max(diagonal, o.size.norm());
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const auto fits = [&](const Eigen::Isometry3d &pose) {
        const Eigen::Vector3d p = pose.translation();
        return spheres_.isValidSingle(body, {p.x(), p.y(), p.z()}) && canPark(object, pose, reached);
    };
    const auto vacant = [&](const Eigen::Isometry3d &pose, double clearance) {
        return std::all_of(occupied.begin(), occupied.end(),
                           [&](const Eigen::Vector3d &q) { return (q - pose.translation()).norm() >= clearance; });
    };
    for (int attempt = 0; attempt < attempts && !regions.empty(); ++attempt) {
        const auto &region = *regions[static_cast<std::size_t>(move_out_rng_() % regions.size())];
        Eigen::Vector3d p;
        for (int k = 0; k < 3; ++k)
            p[k] = region.min[k] + (region.max[k] - region.min[k]) * unit(move_out_rng_);
        const double yaw = region.yaw_min + (region.yaw_max - region.yaw_min) * unit(move_out_rng_);
        if (const auto pose = poseFromRpy(p, Eigen::Vector3d(0.0, 0.0, yaw));
            vacant(pose, 2 * radius + 0.01) && fits(pose))
            return pose;
    }
    if (!reached) {
        for (int attempt = 0; attempt < attempts; ++attempt)
            if (const auto pose = samplePlanningArea(object, arms); pose && vacant(*pose, diagonal + 0.01) && fits(*pose))
                return pose;
        return std::nullopt;
    }
    // Two arms have to reach it, so there are few places. Without a vacant one it shares one with other
    // objects; layer 2 finds the order.
    std::optional<Eigen::Isometry3d> shared;
    for (int attempt = 0; attempt < 30 * attempts; ++attempt)
        if (const auto pose = samplePlanningArea(object, arms)) {
            const bool alone = vacant(*pose, diagonal + 0.01);
            if ((alone || !shared) && fits(*pose)) {
                if (alone)
                    return pose;
                shared = pose;
            }
        }
    return shared;
}

bool TransitionSampler::canHave(int robot, int object, int grasp, const std::vector<char> *reached) const {
    const int held = hg_.findElement({ElementKind::RobotObject, robot, object, grasp});
    return held >= 0 && (!reached || (*reached)[static_cast<std::size_t>(held)]);
}

bool TransitionSampler::canPark(int object, const Eigen::Isometry3d &pose, const std::vector<char> *reached) {
    const auto holding = [&](bool has) { // the hands that can hold it there: which have it, or which do not
        std::vector<std::pair<int, int>> hands;
        for (int r = 0; r < caps_.numRobots(); ++r)
            for (int g = 0; g < caps_.numGrasps(); ++g)
                if (canHave(r, object, g, reached) == has && caps_.canHold(r, g, pose))
                    hands.emplace_back(r, g);
        return hands;
    };
    const auto down = holding(true);
    if (down.empty())
        return false;
    const auto onward = reached ? holding(false) : down;
    const auto anchored = [&](const std::pair<int, int> &hand) { // anchors, not only IK
        const auto [r, g] = hand;
        const auto held = models_.holding(r, g);
        const auto held_mesh = models_.holdingMesh(r, g);
        const auto pairs = stagePairs(r, g, pose);
        return std::any_of(pairs.begin(), pairs.end(), [&, r = r](const auto &p) {
            return lineValid(*models_.arm(r), *models_.armMesh(r), p.first, p.second) &&
                   lineValid(*held, *held_mesh, p.second, p.first);
        });
    };
    return !onward.empty() && std::any_of(down.begin(), down.end(), anchored) &&
           (!reached || std::any_of(onward.begin(), onward.end(), anchored));
}

std::optional<Eigen::Isometry3d> TransitionSampler::samplePlanningArea(int object, const std::vector<int> &arms) {
    const auto &scene = models_.scene();
    const auto &spec = scene.objects[static_cast<std::size_t>(object)];
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const auto any = [&](std::size_t n) { return static_cast<std::size_t>(move_out_rng_() % n); };
    // Within reach of an arm, on the first surface below a random height.
    const Eigen::Vector3d base = scene.arms[static_cast<std::size_t>(arms[any(arms.size())])].base.position;
    const double reach = scene.params.robot_range * std::sqrt(unit(move_out_rng_)), angle = 2 * M_PI * unit(move_out_rng_);
    const double height = scene.workspace_max.z() - scene.workspace_min.z();
    Eigen::Vector3d p(base.x() + reach * std::cos(angle), base.y() + reach * std::sin(angle),
                      scene.workspace_min.z() + height * unit(move_out_rng_));
    const double surface = scene.surfaceBelow(p);
    // As at its start or a goal, half of the time turned about the vertical (a gantry cannot do that),
    // and as high over the surface as the given poses are over the surface at the nearest height.
    const std::size_t k = any(spec.goals.size() + 1);
    const double yaw = any(2) ? 2 * M_PI * unit(move_out_rng_) : 0.0;
    double gap = 0.0, nearest = std::numeric_limits<double>::infinity();
    for (const auto &[given, over] : rest_gaps_)
        if (std::abs(given - surface) < nearest) {
            nearest = std::abs(given - surface);
            gap = over;
        }
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                    (k == 0 ? spec.start : spec.goals[k - 1]).linear();
    p.z() = surface + gap + halfHeight(spec.size, pose.linear());
    pose.translation() = p;
    if ((p.array() < scene.workspace_min.array()).any() || (p.array() > scene.workspace_max.array()).any() ||
        !gapBelow(scene, spec.size, pose))
        return std::nullopt;
    return pose;
}

std::optional<std::vector<double>> TransitionSampler::sampleRestPose(int robot, int attempts) {
    const auto &spec = models_.scene().arms[static_cast<std::size_t>(robot)];
    std::uniform_real_distribution<double> turn(-M_PI, M_PI);
    std::vector<double> q(spec.start.size());
    for (int attempt = 0; attempt < attempts; ++attempt) {
        for (std::size_t j = 0; j < q.size(); ++j)
            q[j] = std::clamp(spec.start[j] + turn(move_out_rng_), spec.lower[j], spec.upper[j]);
        if (spheres_.isValidSingleFull(*models_.arm(robot), q) && mesh_.pathValid(*models_.armMesh(robot), {q}) &&
            std::all_of(hg_.locations().begin(), hg_.locations().end(), [&](const Location &loc) {
                return clearOfObject(robot, -1, q, loc.object, loc.poses.front().translation());
            }))
            return q;
    }
    return std::nullopt;
}

bool TransitionSampler::clearOfObject(int robot, int holding_grasp, const std::vector<double> &q,
                                      int object, const Eigen::Vector3d &position) const {
    const std::vector<double> at{position.x(), position.y(), position.z()};
    const auto &obj = *models_.object(object);
    const std::shared_ptr<const comotion::RobotModel> planning =
        holding_grasp < 0 ? models_.arm(robot) : models_.holding(robot, holding_grasp);
    const std::shared_ptr<const comotion::RobotModel> verification =
        holding_grasp < 0 ? models_.armMesh(robot) : models_.holdingMesh(robot, holding_grasp);
    return spheres_.isValidPair(*planning, q, obj, at) && mesh_.checker().isValidPair(*verification, q, obj, at);
}

} // namespace lazydash
