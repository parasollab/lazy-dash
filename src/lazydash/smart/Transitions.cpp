#include "lazydash/smart/Transitions.h"

#include "lazydash/smart/Stopwatch.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>

namespace lazydash::smart {

namespace {

constexpr int kAttempts = 200;          // per sample of a pick or place
constexpr double kSameBranch = 1.0;     // rad: IK solutions for a grasp and its approach differ by less
constexpr double kTilt = 0.52;          // rad: of a handoff from the line between the arms
constexpr double kAnyDirection = 0.1;   // of the handoffs have any orientation

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

} // namespace

Transitions::Transitions(const ModeGraph &graph, const Capabilities &capabilities, MotionChecks &checks,
                         std::vector<ArmRoadmap> &roadmaps, std::uint64_t seed)
    : graph_(graph), capabilities_(capabilities), scene_(capabilities.scene()), checks_(checks), roadmaps_(roadmaps),
      checker_(comotion::CollisionChecker::Backend::Spheres), rng_(seed) {
    scene_.applyObstacles(checker_);
    for (int r = 0; r < graph.numArms(); ++r) {
        ik_.emplace_back(capabilities.armPtr(r));
        ik_.back().setJointLimits(scene_.arms[idx(r)].lower, scene_.arms[idx(r)].upper);
    }
    for (int o = 0; o < graph.numObjects(); ++o) {
        const auto &object = scene_.objects[idx(o)];
        starts_.push_back(addPlacement(graph.starts()[idx(o)], object.start));
        goals_.emplace_back();
        for (const auto &pose : object.goals)
            goals_.back().push_back(addPlacement(graph.goals()[idx(o)], pose));
    }
}

int Transitions::addPlacement(int region, const Eigen::Isometry3d &pose) {
    int spot = -1;
    for (const auto &p : placements_)
        if ((p.pose.translation() - pose.translation()).norm() < 1e-9)
            spot = p.spot;
    placements_.push_back({region, pose, spot >= 0 ? spot : checks_.addSpot(pose.translation())});
    return static_cast<int>(placements_.size()) - 1;
}

bool Transitions::atGoal(int object, int placement) const {
    const auto &goals = goals_[idx(object)];
    return placement >= 0 && std::any_of(goals.begin(), goals.end(), [&](int g) { return spot(g) == spot(placement); });
}

Transitions::Samples &Transitions::samples(const Action &action, const Context &context) {
    const auto &e = graph_.edge(action.edge);
    switch (e.type) {
    case ActionType::Pick:
        return samples_[{0, e.to, context.placement, -1, -1, -1}];
    case ActionType::Handoff:
        return samples_[{1, e.from, context.grasp, e.to, -1, -1}];
    default: // at a goal, or anywhere in a region that is free now
        return e.to == graph_.goals()[idx(action.object)]
                   ? samples_[{2, e.from, context.grasp, spot(goals_[idx(action.object)].front()), -1, -1}]
                   : samples_[{3, e.from, context.grasp, e.to, context.arrangement, action.object}];
    }
}

bool Transitions::sample(const Action &action, const Context &context, std::size_t count) {
    const Stopwatch watch(seconds_);
    const auto &e = graph_.edge(action.edge);
    auto &[ids, failed] = samples(action, context);
    while (ids.size() < count && !failed) {
        const auto id = e.type == ActionType::Pick ? pick(e.to, context.placement)
                        : e.type == ActionType::Handoff
                            ? handOver(e.from, context.grasp, e.to)
                            : place(action.object, e.from, context.grasp, e.to, *context.occupied);
        if (id)
            ids.push_back(*id);
        else
            failed = true;
    }
    return !ids.empty();
}

bool Transitions::approaches(int arm, int grasp) const {
    const auto &grasps = capabilities_.graspSet(arm);
    const auto pose = Eigen::Isometry3d::Identity();
    return !grasps.eePose(idx(grasp), pose, GraspSet::Stage::Grasp)
                .isApprox(grasps.eePose(idx(grasp), pose, GraspSet::Stage::Approach), 1e-9);
}

/// A random IK solution that is valid by itself.
std::optional<Transitions::Anchor> Transitions::hold(int arm, int grasp, const Eigen::Isometry3d &pose) {
    const auto &grasps = capabilities_.graspSet(arm);
    const auto &model = capabilities_.arm(arm);
    const auto solve = [&](GraspSet::Stage stage) {
        const auto target = grasps.eePose(idx(grasp), pose, stage);
        return model.numJoints() == 7 ? ik_[idx(arm)].solveIiwa(target, grasps.eeLink(), uniform(-M_PI, M_PI))
                                      : ik_[idx(arm)].solve(target, grasps.eeLink());
    };
    auto at_grasp = solve(GraspSet::Stage::Grasp);
    std::shuffle(at_grasp.begin(), at_grasp.end(), rng_);
    const bool approach = approaches(arm, grasp);
    const auto before = approach ? solve(GraspSet::Stage::Approach) : std::vector<ArmRoadmap::Config>{};
    for (const auto &q : at_grasp) {
        Anchor a{q, q};
        if (approach) { // the solution on the same branch
            double best = kSameBranch;
            for (const auto &p : before) {
                double d = 0.0;
                for (std::size_t j = 0; j < q.size(); ++j)
                    d = std::max(d, std::abs(p[j] - q[j]));
                if (d < best) {
                    best = d;
                    a.approach = p;
                }
            }
            if (best >= kSameBranch)
                continue;
        }
        if (checker_.isValidSingleFull(model, q))
            return a;
    }
    return std::nullopt;
}

std::optional<int> Transitions::pick(int arm, int placement) {
    std::vector<int> grasps(scene_.grasps.size());
    std::iota(grasps.begin(), grasps.end(), 0);
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        const int g = any(grasps);
        const auto a = hold(arm, g, this->placement(placement).pose);
        if (!a)
            continue;
        Transition t{placement, {{arm, -1, g}}, 0, 0};
        if (const auto id = accept(std::move(t), {*a}))
            return id;
    }
    return std::nullopt;
}

/// At a goal of the object, or if this is not its goal region, at a free place in it.
std::optional<int> Transitions::place(int object, int arm, int grasp, int region, const std::vector<int> &occupied) {
    const bool goal = region == graph_.goals()[idx(object)];
    const double distance =
        2.0 * (scene_.objects[idx(object)].collision_radius + scene_.params.planning_padding);
    std::vector<Eigen::Vector3d> free; // places in the region
    if (!goal)
        std::copy_if(graph_.region(region).places.begin(), graph_.region(region).places.end(), std::back_inserter(free),
                     [&](const auto &p) {
                         return std::all_of(occupied.begin(), occupied.end(),
                                            [&](int spot) { return (checks_.spot(spot) - p).norm() >= distance; });
                     });
    if (!goal && free.empty())
        return std::nullopt;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        const int target = any(goals_[idx(object)]);
        Eigen::Isometry3d pose = placement(target).pose;
        if (!goal) {
            pose.translation() = any(free);
            if (attempt % 2 == 0)
                pose.linear() = scene_.objects[idx(object)].start.linear();
        }
        const auto a = hold(arm, grasp, pose);
        if (!a)
            continue;
        Transition t{goal ? target : addPlacement(region, pose), {{arm, grasp, -1}}, 0, 0};
        if (const auto id = accept(std::move(t), {*a}))
            return id;
    }
    return std::nullopt;
}

/// Near the middle between the bases, mostly with the giver's tool towards the receiver.
Eigen::Isometry3d Transitions::handoverPose(int giver, int grasp, int receiver) {
    const auto &p = scene_.params;
    const Eigen::Vector3d a = scene_.arms[idx(giver)].base.position, b = scene_.arms[idx(receiver)].base.position;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = 0.5 * (a + b) + Eigen::Vector3d(uniform(-1.0, 1.0) * p.handover_xy_half_width,
                                                         uniform(-1.0, 1.0) * p.handover_xy_half_width,
                                                         uniform(p.handover_z_min, p.handover_z_max));
    const auto direction = [&] {
        std::normal_distribution<double> normal;
        return Eigen::Vector3d(normal(rng_), normal(rng_), normal(rng_)).normalized();
    };
    Eigen::Vector3d tool = direction();
    if (uniform(0.0, 1.0) >= kAnyDirection) {
        const Eigen::Vector3d across = Eigen::Vector3d(b.x() - a.x(), b.y() - a.y(), 0.0).normalized();
        tool = Eigen::AngleAxisd(uniform(0.0, kTilt), across.cross(tool).normalized()) * across;
    }
    const Eigen::Vector3d approach =
        capabilities_.graspSet(giver).grasp(idx(grasp)).ee_T_object.inverse().linear() * Eigen::Vector3d::UnitZ();
    pose.linear() = Eigen::AngleAxisd(uniform(-M_PI, M_PI), tool).toRotationMatrix() *
                    Eigen::Quaterniond::FromTwoVectors(approach, tool).toRotationMatrix();
    return pose;
}

std::optional<int> Transitions::handOver(int giver, int grasp, int receiver) {
    std::vector<int> grasps;
    for (int g = 0; g < capabilities_.numGrasps(); ++g)
        if (capabilities_.compatibleGrasps(grasp, g))
            grasps.push_back(g);
    if (grasps.empty())
        return std::nullopt;
    for (int attempt = 0; attempt < scene_.params.handover_attempts; ++attempt) {
        const auto pose = handoverPose(giver, grasp, receiver);
        const int g = any(grasps);
        const auto a = hold(giver, grasp, pose);
        const auto b = a ? hold(receiver, g, pose) : std::nullopt;
        if (!b)
            continue;
        Transition t{-1, {{giver, grasp, -1}, {receiver, -1, g}}, 0, 0};
        if (const auto id = accept(std::move(t), {*a, *b}))
            return id;
    }
    return std::nullopt;
}

/// Adds a transition at these configurations if it passes all checks.
std::optional<int> Transitions::accept(Transition t, const std::vector<Anchor> &anchors) {
    using Phase = MotionChecks::Phase;
    const bool handoff = t.placement < 0, staged = approaches(t.sides[0].arm, std::max(t.sides[0].grasp_before, t.sides[0].grasp_after));
    const int id = static_cast<int>(transitions_.size()), spot = handoff ? -1 : this->spot(t.placement);
    const auto steps = [&](std::size_t side) {
        const auto &a = anchors[side];
        return ArmRoadmapParams{}.steps(a.approach, a.grasp);
    };
    /// The configurations before and after the transition, held still; and the stage motion.
    struct Trial {
        ArmRoadmap::Config before, after;
        std::vector<Phase> stage;
    };
    std::vector<Trial> trials;
    for (std::size_t s = 0; s < t.sides.size(); ++s) {
        const auto &[q, away] = anchors[s];
        const int g0 = t.sides[s].grasp_before, g1 = t.sides[s].grasp_after, h = handoff ? id : -1;
        if (!staged) {
            trials.push_back({q, q, {}});
        } else if (!handoff) { // to the object and back
            trials.push_back({away, away, {{g0, away, q, steps(0), spot, -1}, {g1, q, away, steps(0), spot, -1}}});
        } else if (s == 0) { // gives: holds still, then backs off
            trials.push_back({q, away, {{g0, q, q, steps(1), -1, h}, {g1, q, away, steps(0), -1, h, true}}});
        } else { // takes: approaches, then holds still
            trials.push_back({away, q, {{g0, away, q, steps(1), -1, h}, {g1, q, q, steps(0), -1, h}}});
        }
    }
    t.exchange = !staged ? 0 : handoff ? steps(1) : steps(0);
    t.steps = !staged ? 0 : handoff ? steps(1) + steps(0) : 2 * steps(0);
    std::array<std::vector<int>, 3> motions; // before, after, stage; per side
    for (std::size_t s = 0; s < trials.size(); ++s) {
        const auto &side = t.sides[s];
        const auto still = [&](int grasp, const ArmRoadmap::Config &q) {
            return checks_.addMotion(side.arm, {{grasp, q, q, 0, staged || grasp >= 0 ? -1 : spot,
                                                 staged || !handoff ? -1 : id}});
        };
        motions[0].push_back(still(side.grasp_before, trials[s].before));
        motions[1].push_back(still(side.grasp_after, trials[s].after));
        if (staged)
            motions[2].push_back(checks_.addMotion(side.arm, trials[s].stage));
    }
    for (const auto &together : motions) {
        for (const int m : together)
            if (!checks_.clearOfScene(m))
                return std::nullopt;
        if (together.size() == 2 && !checks_.clear(together[0], together[1]))
            return std::nullopt;
    }
    if (!handoff) { // the object where it rests: before a pick, during the stage, after a place
        const bool picked = t.sides[0].grasp_before < 0;
        if (!checks_.clearOfSpot(motions[picked ? 0 : 1][0], spot) || (staged && !checks_.clearOfSpot(motions[2][0], spot)))
            return std::nullopt;
    }
    for (std::size_t s = 0; s < trials.size(); ++s) {
        auto &side = t.sides[s];
        auto &roadmap = roadmaps_[idx(side.arm)];
        side.before = roadmap.add(trials[s].before, staged ? -1 : spot, staged || !handoff ? -1 : id);
        side.after = roadmap.add(trials[s].after, staged ? -1 : spot, staged || !handoff ? -1 : id);
        side.stage = staged ? motions[2][s] : -1;
    }
    transitions_.push_back(std::move(t));
    return id;
}

} // namespace lazydash::smart
