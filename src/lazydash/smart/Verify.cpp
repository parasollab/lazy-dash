#include "lazydash/smart/Verify.h"

#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"

#include "comotion/collision/CollisionChecker.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace lazydash::smart {

namespace {

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

constexpr std::size_t kChunk = 128; // timesteps
constexpr unsigned kThreads = 8;
/// Bodies whose collision spheres are farther apart than this do not touch, nor do
/// their meshes (which reach a few cm further than the spheres).
constexpr double kFar = 0.2; // m

/// An empty hand may touch an object that it can grasp where it is, and the arm that holds
/// it, for this many timesteps of its motion (and of that arm's) before and after.
constexpr std::size_t kContact = 32;

/// What an arm holds and may touch during an interval of the solution.
struct HandState {
    int grasp = -1;
    int object = -1;                           // held
    std::vector<std::pair<int, int>> touches;  // (grasp of the empty hand, resting object)
    std::vector<std::pair<int, int>> partners; // (grasp of the empty hand, arm)
};

/// Timesteps [begin, end] in which no object changes hands and no contact rule changes.
struct Interval {
    std::size_t begin = 0, end = 0;
    std::vector<HandState> hands;      // per arm
    std::vector<int> holder;           // per object: arm, or -1
    std::vector<Eigen::Vector3d> rest; // per object: where it rests
};

template <class... Parts> std::string message(const Parts &...parts) {
    std::ostringstream s;
    (s << ... << parts);
    return s.str();
}

/// Collision checks of one thread, with its own models and checkers.
class Checker {
public:
    Checker(const Scene &scene, const SmartResult &result)
        : result_(result), models_(scene), mesh_(scene), spheres_(comotion::CollisionChecker::Backend::Spheres) {
        scene.applyObstacles(spheres_);
    }
    /// The first problem in an interval, with its timestep.
    std::pair<std::size_t, std::string> check(const Interval &i) const {
        const int R = static_cast<int>(i.hands.size()), O = static_cast<int>(i.rest.size());
        const std::array bodies{this->bodies(i, false), this->bodies(i, true)};
        std::vector<Boxes> around(idx(R));
        for (std::size_t t = i.begin; t <= i.end; ++t) {
            for (int r = 0; r < R; ++r)
                around[idx(r)] = boxes(*bodies[0][idx(r)], result_.robot_paths[idx(r)][t]);
            for (const bool level : {false, true}) {
                const auto &checker = level ? mesh_.checker() : spheres_;
                const auto problem = [&](const auto &...parts) {
                    return std::pair(t, message(parts..., " at t=", t, level ? " (meshes)" : ""));
                };
                for (int r = 0; r < R; ++r) {
                    const auto &body = *bodies[level][idx(r)];
                    const auto &q = result_.robot_paths[idx(r)][t];
                    if (!checker.isValidSingleFull(body, q))
                        return problem("r", r, " collides with the scene or itself");
                    for (int s = r + 1; s < R; ++s)
                        if (near(around[idx(r)], around[idx(s)]) &&
                            !checker.isValidPair(body, q, *bodies[level][idx(s)], result_.robot_paths[idx(s)][t]))
                            return problem("r", r, " and r", s, " collide");
                    for (int o = 0; o < O; ++o)
                        if (const auto &p = i.rest[idx(o)];
                            i.holder[idx(o)] < 0 && near(around[idx(r)], {Eigen::AlignedBox3d(p)}) &&
                            !checker.isValidPair(body, q, *models_.object(o), {p.x(), p.y(), p.z()}))
                            return problem("r", r, " collides with o", o);
                }
            }
        }
        return {static_cast<std::size_t>(-1), ""};
    }

private:
    using Boxes = std::vector<Eigen::AlignedBox3d>;
    /// Around the collision spheres of each link.
    static Boxes boxes(const comotion::RobotModel &body, const std::vector<double> &q) {
        Boxes links(body.links().size());
        for (const auto &s : body.getCollisionSpheres(q)) {
            const Eigen::Vector3d r = Eigen::Vector3d::Constant(s.radius);
            links[idx(s.link_index)].extend(Eigen::AlignedBox3d(s.center - r, s.center + r));
        }
        std::erase_if(links, [](const auto &b) { return b.isEmpty(); });
        return links;
    }
    static bool near(const Boxes &a, const Boxes &b) {
        for (const auto &x : a)
            for (const auto &y : b)
                if (x.exteriorDistance(y) < kFar)
                    return true;
        return false;
    }
    /// The arms with what they hold and the contact rules of their actions.
    std::vector<std::shared_ptr<const comotion::RobotModel>> bodies(const Interval &i, bool level) const {
        std::vector<std::shared_ptr<const comotion::RobotModel>> held;
        for (int r = 0; r < static_cast<int>(i.hands.size()); ++r) {
            const int g = i.hands[idx(r)].grasp;
            if (g < 0)
                held.push_back(level ? models_.armMesh(r) : models_.arm(r));
            else
                held.push_back(level ? models_.holdingMesh(r, g) : models_.holding(r, g));
        }
        auto bodies = held;
        for (int r = 0; r < static_cast<int>(i.hands.size()); ++r) {
            const auto &h = i.hands[idx(r)];
            if (h.touches.empty() && h.partners.empty())
                continue;
            auto copy = std::make_shared<comotion::RobotModel>(*held[idx(r)]);
            const auto grasp = [&](int arm, int g) { return models_.graspSet(arm).grasp(idx(g)); };
            for (const auto &[g, object] : h.touches)
                allowGraspContact(*copy, grasp(r, g), *models_.object(object));
            for (const auto &[g, arm] : h.partners)
                allowExchangeContact(*copy, grasp(r, g), *held[idx(arm)], grasp(arm, i.hands[idx(arm)].grasp));
            bodies[idx(r)] = std::move(copy);
        }
        return bodies;
    }

    const SmartResult &result_;
    const BodyModels models_;
    const MeshVerifier mesh_;
    comotion::CollisionChecker spheres_;
};

/// An empty hand may touch an object, and the arm that holds it, in these timesteps.
struct Contact {
    int arm = -1, grasp = -1, object = -1;
    std::size_t first = 0, last = 0;
};

/// The states of the hands and objects after the exchanges up to timestep `t`; or what is
/// wrong with these.
struct State {
    std::vector<HandState> hands;
    std::vector<int> holder;
    std::vector<Eigen::Vector3d> rest;
    std::string problem;

    State(const Scene &scene, const SmartResult &result, std::size_t t)
        : hands(scene.arms.size()), holder(scene.objects.size(), -1) {
        for (const auto &o : scene.objects)
            rest.push_back(o.start.translation());
        for (const auto &a : result.actions) { // in the order of their exchange
            if (t < a.exchange)
                break;
            auto &first = hands[idx(a.arm)];
            int &where = holder[idx(a.object)];
            const bool pick = a.type == ActionType::Pick, handoff = a.type == ActionType::Handoff;
            const bool possible = pick ? where < 0 && first.grasp < 0 &&
                                             (rest[idx(a.object)] - a.pose.translation()).norm() < 1e-6
                                       : where == a.arm && first.grasp == a.grasp &&
                                             (!handoff || hands[idx(a.arm2)].grasp < 0);
            if (!possible) {
                problem = message(pick ? "pick" : handoff ? "handoff" : "place", " of o", a.object,
                                  " at t=", a.exchange, " is not possible");
                break;
            }
            first = pick ? HandState{a.grasp, a.object, {}, {}} : HandState{};
            if (handoff)
                hands[idx(a.arm2)] = {a.grasp2, a.object, {}, {}};
            else if (!pick)
                rest[idx(a.object)] = a.pose.translation();
            where = pick ? a.arm : handoff ? a.arm2 : -1;
        }
    }
};

/// When which hand may touch an object: during the stage motions of its actions, and
/// close to configurations where it could grasp the object.
std::vector<Contact> contacts(const Scene &scene, const BodyModels &models, const SmartResult &result) {
    const int R = static_cast<int>(scene.arms.size()), O = static_cast<int>(scene.objects.size());
    const std::size_t end = result.stats.makespan;
    std::vector<Contact> out;
    std::vector<std::size_t> exchanges{0, end + 1};
    for (const auto &a : result.actions) {
        exchanges.push_back(a.exchange);
        if (a.start == a.end)
            continue;
        if (a.type != ActionType::Place)
            out.push_back({a.arm2 < 0 ? a.arm : a.arm2, a.arm2 < 0 ? a.grasp : a.grasp2, a.object, a.start, a.exchange});
        if (a.type != ActionType::Pick)
            out.push_back({a.arm, a.grasp, a.object, a.exchange, a.end});
    }
    std::sort(exchanges.begin(), exchanges.end());
    /// The first or last timestep that is no more than kContact timesteps of motion from `t`.
    const auto reach = [&](int arm, std::size_t t, bool back) {
        const auto &path = result.robot_paths[idx(arm)];
        for (std::size_t moved = 0; back ? t > 0 : t < end; back ? --t : ++t)
            if (path[t] != path[back ? t - 1 : t + 1] && ++moved > kContact)
                break;
        return t;
    };
    const auto graspable = [&](const State &now, std::size_t t) {
        for (int r = 0; r < R; ++r) {
            if (now.hands[idx(r)].grasp >= 0)
                continue;
            const auto &arm = *models.arm(r);
            const auto &grasps = models.graspSet(r);
            const Eigen::Affine3d hand =
                arm.getLinkTransforms(result.robot_paths[idx(r)][t])[idx(arm.linkIndex(grasps.eeLink()))];
            for (int o = 0; o < O; ++o) {
                const auto &p = result.object_paths[idx(o)][t];
                const Eigen::Vector3d there = hand.inverse() * Eigen::Vector3d(p[0], p[1], p[2]);
                std::size_t g = 0;
                while (g < grasps.size() && (grasps.grasp(g).ee_T_object.translation() - there).norm() > 1e-4)
                    ++g;
                if (g == grasps.size())
                    continue;
                Contact c{r, static_cast<int>(g), o, reach(r, t, true), reach(r, t, false)};
                if (const int other = now.holder[idx(o)]; other >= 0) {
                    c.first = std::max(c.first, reach(other, t, true));
                    c.last = std::min(c.last, reach(other, t, false));
                }
                out.push_back(c);
            }
        }
    };
    for (std::size_t t = 0; t <= end; ++t) {
        const bool exchange = std::binary_search(exchanges.begin(), exchanges.end(), t);
        const auto &paths = result.robot_paths;
        if (t > 0 && !exchange && std::all_of(paths.begin(), paths.end(), [&](const auto &p) { return p[t] == p[t - 1]; }))
            continue; // as before
        graspable(State(scene, result, t), t);
        if (t > 0 && exchange)
            graspable(State(scene, result, t - 1), t); // before it
    }
    return out;
}

} // namespace

std::string verify(const Scene &scene, const SmartParams &params, const SmartResult &result) {
    const int R = static_cast<int>(scene.arms.size()), O = static_cast<int>(scene.objects.size());
    const auto fail = [](const auto &...parts) { return message(parts...); };
    if (!result.success)
        return "no solution";
    const std::size_t end = result.stats.makespan;
    if (result.robot_paths.size() != idx(R) || result.object_paths.size() != idx(O))
        return "paths are missing";
    for (const auto &path : result.robot_paths)
        if (path.size() != end + 1)
            return fail("an arm path has ", path.size(), " points for a makespan of ", end);
    for (const auto &path : result.object_paths)
        if (path.size() != end + 1)
            return fail("an object path has ", path.size(), " points for a makespan of ", end);

    // Limits and start.
    const double fastest = params.roadmap.vmax / static_cast<double>(params.roadmap.resolution);
    for (int r = 0; r < R; ++r) {
        const auto &path = result.robot_paths[idx(r)];
        const auto &spec = scene.arms[idx(r)];
        for (std::size_t t = 0; t <= end; ++t) {
            double d = 0.0;
            for (std::size_t j = 0; j < path[t].size(); ++j) {
                if (path[t][j] < spec.lower[j] - 1e-9 || path[t][j] > spec.upper[j] + 1e-9)
                    return fail("r", r, " leaves its joint limits at t=", t);
                const double from = t == 0 ? spec.start[j] : path[t - 1][j];
                d += (path[t][j] - from) * (path[t][j] - from);
            }
            // Durations are rounded to timesteps: a short motion may be up to 1.5 times as fast.
            if (std::sqrt(d) > (t == 0 ? 1e-9 : 1.5 * fastest + 1e-9))
                return fail("r", r, " moves ", std::sqrt(d), " rad at t=", t);
        }
    }

    // Replay the actions: hand states and resting objects over time.
    const BodyModels models(scene);
    comotion::CollisionChecker surroundings(comotion::CollisionChecker::Backend::Spheres);
    scene.applyObstacles(surroundings);
    if (!std::is_sorted(result.actions.begin(), result.actions.end(),
                        [](const auto &a, const auto &b) { return a.exchange < b.exchange; }))
        return "the actions are not in order";
    std::vector<Interval> intervals;
    std::vector<std::size_t> times{0, end + 1};
    const auto touching = contacts(scene, models, result);
    for (const auto &c : touching)
        times.insert(times.end(), {c.first, c.last + 1});
    for (const auto &a : result.actions)
        times.push_back(a.exchange);
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());

    for (std::size_t k = 0; k + 1 < times.size() && times[k] <= end; ++k) {
        const std::size_t t0 = times[k], t1 = std::min(times[k + 1] - 1, end);
        State now(scene, result, t0);
        if (!now.problem.empty())
            return now.problem;
        for (const auto &a : result.actions)
            if (const auto &p = a.pose.translation();
                a.type == ActionType::Place && a.exchange == t0 &&
                !surroundings.isValidSingle(*models.object(a.object), {p.x(), p.y(), p.z()}))
                return fail("o", a.object, " is put down inside the scene at t=", t0);
        for (const auto &c : touching)
            if (auto &hand = now.hands[idx(c.arm)]; t0 >= c.first && t0 <= c.last && hand.grasp < 0) {
                if (const int other = now.holder[idx(c.object)]; other >= 0)
                    hand.partners.emplace_back(c.grasp, other);
                else
                    hand.touches.emplace_back(c.grasp, c.object);
            }
        const Interval interval{t0, t1, now.hands, now.holder, now.rest};
        const auto &[begin_, end_, hands, holder, rest] = interval;

        for (int o = 0; o < O; ++o)
            for (int p = 0; p < o; ++p)
                if (holder[idx(o)] < 0 && holder[idx(p)] < 0 &&
                    (rest[idx(o)] - rest[idx(p)]).norm() <
                        scene.objects[idx(o)].collision_radius + scene.objects[idx(p)].collision_radius - 1e-9)
                    return fail("o", p, " and o", o, " rest at the same place at t=", t0);
        for (std::size_t t = t0; t <= t1; ++t)
            for (int o = 0; o < O; ++o) {
                const auto point = [](const std::vector<double> &c) { return Eigen::Vector3d(c[0], c[1], c[2]); };
                const auto &path = result.object_paths[idx(o)];
                Eigen::Vector3d expected = rest[idx(o)];
                if (const int r = holder[idx(o)]; r >= 0) {
                    const auto &q = result.robot_paths[idx(r)][t];
                    expected = point(models.formation(r, hands[idx(r)].grasp).followerConfig(q));
                }
                if ((point(path[t]) - expected).norm() > 1e-6)
                    return fail("o", o, " is not where it should be at t=", t);
                if (t > 0 && (point(path[t]) - point(path[t - 1])).norm() > 0.05) // when it changes hands
                    return fail("o", o, " jumps at t=", t);
                if (t == end) {
                    const auto &goals = scene.objects[idx(o)].goals;
                    if (holder[idx(o)] >= 0 || std::none_of(goals.begin(), goals.end(), [&](const auto &g) {
                            return (g.translation() - rest[idx(o)]).norm() < 1e-6;
                        }))
                        return fail("o", o, " does not end at a goal");
                }
            }
        for (std::size_t t = t0; t <= t1; t += kChunk) { // split for the threads
            intervals.push_back(interval);
            intervals.back().begin = t;
            intervals.back().end = std::min(t + kChunk - 1, t1);
        }
    }

    // Collisions, in parallel, at the lowest priority: planners that run (and measure
    // their time) at the same time go first.
    std::atomic<std::size_t> next{0};
    std::mutex mutex;
    std::pair<std::size_t, std::string> first(static_cast<std::size_t>(-1), "");
    const auto work = [&] {
        [[maybe_unused]] const int priority = nice(19); // of this thread only (Linux)
        const Checker checker(scene, result);
        for (std::size_t i = next++; i < intervals.size(); i = next++)
            if (auto found = checker.check(intervals[i]); !found.second.empty()) {
                const std::lock_guard lock(mutex);
                first = std::min(first, std::move(found));
            }
    };
    std::vector<std::thread> threads;
    for (unsigned i = 0; i < std::clamp(std::thread::hardware_concurrency() / 2, 1u, kThreads); ++i)
        threads.emplace_back(work);
    for (auto &thread : threads)
        thread.join();
    return first.second;
}

} // namespace lazydash::smart
