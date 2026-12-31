// For the tests of DaSH: scenes, and brute-force searches to compare its results with.
#pragma once

#include "core/Scene.h"
#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "core/robot/Formation.h"
#include "dash/hypergraph/ExtendedHypergraph.h"
#include "dash/hypergraph/MotionHypergraph.h"
#include "dash/schedule/MotionSchedule.h"
#include "json/SceneJson.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace lazydash::dash::reference {

using ArcKind = MotionHypergraph::Arc::Kind;

inline const auto kForever = Clock::now() + std::chrono::hours(1);
inline const SchedulingConstraints kNone; // the queries keep a reference

inline std::string testScene(const std::string &name) {
    return (std::filesystem::path(LAZYDASH_TEST_SCENES) / (name + ".json")).string();
}

/// A scene with its motion hypergraph, grown until it contains a solution, for `rounds` at least.
struct World {
    Scene scene;
    BodyModels models;
    MeshVerifier mesh;
    MotionHypergraph hm;

    explicit World(Scene s, std::uint64_t seed = 1, RepresentationParams params = {}, int rounds = 1)
        : scene(std::move(s)), models(scene), mesh(scene), hm(scene, models, mesh, params, seed) {
        do
            hm.expand(kForever);
        while (hm.rounds() < rounds || (!hm.containsSolution() && hm.rounds() < 4));
    }
    explicit World(const std::string &name) : World(loadScene(testScene(name))) {}
};

/// Two arms and two blocks that start and end in the middle between them, no handoffs.
inline Scene crowded(std::uint64_t seed) {
    Scene scene = loadScene(testScene("dash-cross-2objects"));
    scene.params.handover_max_base_distance = 0;
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> x(-0.12, 0.12), y(-0.25, 0.25), yaw(-3.1, 3.1);
    std::vector<Eigen::Vector3d> taken;
    const auto draw = [&] {
        for (;;) {
            const Eigen::Vector3d p(x(rng), y(rng), 0.52);
            if (std::all_of(taken.begin(), taken.end(), [&](const auto &q) { return (p - q).norm() > 0.1; })) {
                taken.push_back(p);
                return poseFromRpy(p, {0, 0, yaw(rng)});
            }
        }
    };
    for (auto &o : scene.objects) {
        o.start = draw();
        o.goals = {draw()};
    }
    return scene;
}

/// Worlds in which objects have move-out poses too: some arms and blocks of `crowded`, with a
/// surface to put blocks down on, or one container of Lab inspection.
inline World withMoveOuts(int arms, int blocks, int rounds, std::uint64_t seed = 1, RepresentationParams params = {}) {
    Scene scene = crowded(seed);
    scene.arms.resize(static_cast<std::size_t>(arms));
    scene.objects.resize(static_cast<std::size_t>(blocks));
    scene.placement_regions = {{{-0.15, -0.35, 0.52}, {0.15, 0.35, 0.52}, -3.1, 3.1, -1}};
    return World(std::move(scene), seed, params, rounds);
}
inline Scene lab() {
    return loadScene((std::filesystem::path(LAZYDASH_SCENES) / "extra" / "lab" /
                      "lab-inspection-2containers.json").string());
}
inline World oneContainer(int rounds) {
    Scene scene = lab();
    scene.objects.resize(2);
    return World(std::move(scene), 1, {}, rounds);
}

/// Every monotone plan of H_M, found by brute force: its cost by a hash of its arcs and
/// their order. Constrained arcs wait for each other in every possible order.
class AllPlans {
public:
    explicit AllPlans(const MotionHypergraph &hm, const SchedulingConstraints &constraints = kNone)
        : hm_(hm), g_(hm.graph()), constraints_(constraints) {
        State s;
        for (int v : g_.arc(hm.sourceArc()).head)
            s.at[v] = {};
        extend(s);
    }
    std::vector<Step> costs() const {
        std::vector<Step> out;
        for (const auto &[plan, cost] : plans_)
            out.push_back(cost);
        std::sort(out.begin(), out.end());
        return out;
    }

private:
    struct Done { // a fired arc, named by its whole history
        std::string name;
        Step end = 0;
        bool move = false;
        bool operator==(const Done &) const = default;
    };
    struct State {
        std::map<int, Done> at;                 // occupied vertex -> what put a body there
        std::map<int, std::set<int>> been;      // object -> its former poses, and hands since the last one
        std::map<std::string, Step> placements; // at goals
        std::map<Occupant, Done> over;          // constrained occupancies that have ended, by what
    };

    void extend(const State &s) {
        std::string key;
        for (const auto &[v, d] : s.at)
            key += std::to_string(v) + ":" + d.name + ";";
        for (const auto &[o, d] : s.over)
            key += std::to_string(o.vertex) + "," + std::to_string(o.id) + ":" + d.name + ";";
        if (!known_.insert(std::hash<std::string>{}(key)).second)
            return;
        if (static_cast<int>(s.placements.size()) == hm_.taskHypergraph().objects()) {
            std::string plan;
            Step cost = 0;
            for (const auto &[name, end] : s.placements) {
                plan += name + "|";
                cost = std::max(cost, end);
            }
            plans_.emplace(std::hash<std::string>{}(plan), cost);
        }
        for (int a = 0; a < g_.numArcs(); ++a) {
            const auto &arc = g_.arc(a);
            const bool move = arc.data.kind == ArcKind::Move;
            if (!move && arc.data.kind != ArcKind::Transition)
                continue;
            if (!std::all_of(arc.tail.begin(), arc.tail.end(), [&](int t) { return s.at.count(t) > 0; }))
                continue;
            if (move && s.at.at(arc.tail[0]).move)
                continue;
            State next = s;
            Done d{std::to_string(a) + "(", 0, move};
            std::set<std::string> inputs;
            bool monotone = true;
            for (int t : arc.tail) {
                inputs.insert(s.at.at(t).name);
                d.end = std::max(d.end, s.at.at(t).end);
                monotone = monotone && !hm_.isGoal(t); // each object has one goal: it stays
                if (const auto &v = g_.vertex(t); v.object >= 0 && !move)
                    next.been[v.object].insert(v.robot >= 0 ? -1 - v.element : t);
                if (g_.vertex(t).pose > 0 && s.at.at(arc.tail[0]).name == s.at.at(arc.tail[1]).name)
                    monotone = false; // the same arm has just put it down there
                next.at.erase(t);
            }
            bool blocked = false;
            const auto respect = [&](Occupant o) {
                for (const auto &p : constraints_.with(o)) {
                    blocked = blocked || (p.vertex && next.at.count(p.id) > 0);
                    if (const auto it = s.over.find(p); it != s.over.end()) {
                        d.end = std::max(d.end, it->second.end);
                        inputs.insert("after " + it->second.name);
                    }
                }
            };
            respect({false, a});
            for (int h : arc.head)
                respect({true, h});
            if (blocked)
                continue;
            for (const auto &i : inputs)
                d.name += i + ",";
            d.name = std::to_string(std::hash<std::string>{}(d.name + ")"));
            d.end += arc.data.cost;
            for (int h : arc.head) {
                const auto &v = g_.vertex(h);
                if (v.object >= 0 && !move && next.been[v.object].count(v.robot >= 0 ? -1 - v.element : h))
                    monotone = false;
                if (v.pose >= 0)
                    std::erase_if(next.been[v.object], [](int hand) { return hand < 0; });
                next.at[h] = d;
                if (hm_.isGoal(h))
                    next.placements[d.name] = d.end;
            }
            if (!constraints_.with({false, a}).empty())
                next.over[{false, a}] = d;
            for (int t : arc.tail)
                if (!constraints_.with({true, t}).empty())
                    next.over[{true, t}] = d;
            if (monotone)
                extend(next);
        }
    }

    const MotionHypergraph &hm_;
    const MotionHypergraph::Graph &g_;
    const SchedulingConstraints &constraints_;
    std::unordered_set<std::size_t> known_;
    std::map<std::size_t, Step> plans_;
};

/// Whether one of every constrained pair in the plan is over before the other begins, whatever
/// delays there are.
inline bool respected(const MotionHypergraph &hm, const TaskPlan &plan, const SchedulingConstraints &constraints) {
    const auto &g = hm.graph();
    struct Use {
        Occupant what;
        int from, to; // firings that begin and end it; -1: before all of them, never
    };
    std::vector<Use> uses;
    std::map<int, int> arrived; // occupied vertex -> firing
    for (int v : g.arc(hm.sourceArc()).head)
        arrived[v] = -1;
    std::vector<std::set<int>> before; // of each firing: those that have ended when it starts
    for (int f = 0; f < static_cast<int>(plan.firings.size()); ++f) {
        const auto &firing = plan.firings[static_cast<std::size_t>(f)];
        std::set<int> all(firing.after.begin(), firing.after.end());
        for (int p : firing.after)
            all.insert(before[static_cast<std::size_t>(p)].begin(), before[static_cast<std::size_t>(p)].end());
        before.push_back(std::move(all));
        uses.push_back({{false, firing.arc}, f, f});
        for (int t : g.arc(firing.arc).tail) {
            if (!arrived.count(t))
                return false; // nothing is there
            uses.push_back({{true, t}, arrived.at(t), f});
            arrived.erase(t);
        }
        for (int h : g.arc(firing.arc).head)
            arrived[h] = f;
    }
    for (const auto &[v, f] : arrived)
        uses.push_back({{true, v}, f, -1});
    const auto over = [&](const Use &x, const Use &y) { // before y begins
        return x.to >= 0 && y.from >= 0 &&
               ((x.what.vertex && x.to == y.from) || before[static_cast<std::size_t>(y.from)].count(x.to) > 0);
    };
    for (const auto &x : uses)
        for (const auto &y : uses) {
            const auto &partners = constraints.with(x.what);
            if (std::find(partners.begin(), partners.end(), y.what) != partners.end() && !over(x, y) && !over(y, x))
                return false;
        }
    return true;
}

/// Whether two arms can do a motion plan's tasks within `limit` timesteps: breadth first
/// over the joint states of both arms, one timestep after the other, with exact collision
/// checks. Shares no code with `ScheduledCbs` and `BodyConflicts`.
class JointSearch {
public:
    JointSearch(const World &w, const MotionSchedule &plan) : w_(w), plan_(plan) {
        tail_.assign(static_cast<std::size_t>(plan.size()), 0);
        for (int t = plan.size() - 1; t >= 0; --t)
            for (int later = t + 1; later < plan.size(); ++later) {
                const auto &after = plan.task(later).after;
                if (std::find(after.begin(), after.end(), t) != after.end())
                    tail_[at(t)] = std::max(tail_[at(t)], shortest(later, plan.task(later).start) + tail_[at(later)]);
            }
    }

    bool within(Step limit) {
        std::vector<Joint> layer{{begin(plan_.first(0)), begin(plan_.first(1))}}, next;
        for (Step now = 0; now <= limit && !layer.empty(); ++now) {
            next.clear();
            for (const auto &j : layer) {
                if (j[0].task < 0 && j[1].task < 0 && clear(j, j))
                    return true; // both stay there from now on
                for (const Place &a : choices(j, 0))
                    for (const Place &b : choices(j, 1)) {
                        const Joint k{advance(a), advance(b)};
                        if (now + 1 + rest(k[0]) <= limit && now + 1 + rest(k[1]) <= limit && clear(j, {a, b}))
                            next.push_back(k);
                    }
            }
            std::sort(next.begin(), next.end());
            next.erase(std::unique(next.begin(), next.end()), next.end());
            layer.swap(next);
        }
        return false;
    }

private:
    struct Place {
        int task = -1; // under way or next; -1: all done
        int node = -1, edge = -1;
        Step k = 0; // steps into the edge
        auto operator<=>(const Place &) const = default;
    };
    using Joint = std::array<Place, 2>;

    static std::size_t at(int i) { return static_cast<std::size_t>(i); }
    Place begin(int task) const { return {task, task < 0 ? -1 : plan_.task(task).start, -1, 0}; }
    Step shortest(int task, int node) const {
        const auto &t = plan_.task(task);
        return t.roadmap->stepsTo(t.goal)[at(node)];
    }
    Step rest(const Place &p) const {
        if (p.task < 0)
            return 0;
        if (p.edge < 0)
            return shortest(p.task, p.node) + tail_[at(p.task)];
        const auto &e = plan_.task(p.task).roadmap->edge(p.edge);
        return e.steps - p.k + shortest(p.task, e.to) + tail_[at(p.task)];
    }
    bool finished(const Joint &j, int task) const {
        const int now = j[at(plan_.task(task).robot)].task;
        return now < 0 || task < now; // tasks of an arm are numbered in order
    }
    bool ready(const Joint &j, int task) const {
        const auto &after = plan_.task(task).after;
        return std::all_of(after.begin(), after.end(), [&](int t) { return finished(j, t); });
    }
    std::vector<Place> choices(const Joint &j, int r) const {
        const Place &p = j[at(r)];
        std::vector<Place> out{p};
        if (p.task >= 0 && p.edge < 0 && ready(j, p.task))
            for (int e : plan_.task(p.task).roadmap->out(p.node))
                out.push_back({p.task, -1, e, 0});
        return out;
    }
    Place advance(Place p) const {
        if (p.edge < 0)
            return p;
        const auto &task = plan_.task(p.task);
        const auto &e = task.roadmap->edge(p.edge);
        if (++p.k < e.steps)
            return p;
        return e.to == task.goal ? begin(task.next) : Place{p.task, e.to, -1, 0};
    }

    struct Body {
        std::shared_ptr<const comotion::RobotModel> model;
        std::vector<double> q;
    };
    /// `waiting`: the task cannot start yet, so the arm still is as the one before left it.
    Body body(int r, const Place &p, bool waiting) {
        const Roadmap *map = nullptr;
        int node = p.node;
        if (p.task >= 0 && !waiting) {
            map = plan_.task(p.task).roadmap;
        } else {
            const int previous = p.task >= 0 ? plan_.task(p.task).previous : last(r);
            const int vertex = previous < 0 ? plan_.startVertex(r) : plan_.task(previous).rest_vertex;
            map = &w_.hm.roadmap(vertex);
            node = w_.hm.graph().vertex(vertex).node;
        }
        const auto &s = map->state();
        auto &model = models_[s];
        if (!model) {
            const auto plain = [&](int arm, int g) -> std::shared_ptr<const comotion::RobotModel> {
                return g < 0 ? w_.models.armMesh(arm) : w_.models.holdingMesh(arm, g);
            };
            auto m = std::make_shared<comotion::RobotModel>(*plain(s.robot, s.holding));
            if (s.contact_object >= 0)
                allowGraspContact(*m, w_.models.graspSet(s.robot).grasp(at(s.contact_grasp)),
                                  *w_.models.object(s.contact_object));
            else if (s.contact_robot >= 0)
                allowExchangeContact(*m, w_.models.graspSet(s.robot).grasp(at(s.contact_grasp)),
                                     *plain(s.contact_robot, s.other_grasp),
                                     w_.models.graspSet(s.contact_robot).grasp(at(s.other_grasp)));
            model = m;
        }
        return {model, p.edge >= 0 ? map->along(p.edge, p.k) : map->node(node)};
    }
    int last(int r) const {
        int t = plan_.first(r);
        while (t >= 0 && plan_.task(t).next >= 0)
            t = plan_.task(t).next;
        return t;
    }
    bool clear(const Joint &j, const Joint &now) {
        bool waiting[2];
        std::uint64_t name[2]; // of what the arm does
        for (int r = 0; r < 2; ++r) {
            const auto &p = now[at(r)];
            waiting[r] = p.task >= 0 && !ready(j, p.task);
            name[r] = (static_cast<std::uint64_t>(p.task + 1) << 1 | waiting[r]) << 24 |
                      static_cast<std::uint64_t>(p.edge < 0 ? 2 * (p.node + 1) : 2 * p.edge + 1) << 12 |
                      static_cast<std::uint64_t>(p.k);
        }
        const auto [pair, fresh] = arms_.try_emplace({name[0], name[1]}, true);
        if (fresh)
            pair->second = valid(body(0, now[0], waiting[0]), body(1, now[1], waiting[1]));
        if (!pair->second)
            return false;
        for (std::size_t i = 0; i < plan_.rests().size(); ++i) {
            const auto &rest = plan_.rests()[i];
            if ((rest.placed >= 0 && !finished(j, rest.placed)) || (rest.taken >= 0 && finished(j, rest.taken)))
                continue;
            for (int r = 0; r < 2; ++r) {
                const auto [arm, unknown] = objects_.try_emplace({r, name[r], i}, true);
                if (unknown) {
                    const Eigen::Vector3d p = w_.hm.position(rest.vertex);
                    arm->second = valid(body(r, now[at(r)], waiting[r]),
                                        {w_.models.object(rest.object), {p.x(), p.y(), p.z()}});
                }
                if (!arm->second)
                    return false;
            }
        }
        return true;
    }
    bool valid(const Body &x, const Body &y) const {
        return w_.mesh.checker().isValidPair(*x.model, x.q, *y.model, y.q);
    }

    const World &w_;
    const MotionSchedule &plan_;
    std::vector<Step> tail_; // least time from the end of a task to that of the last one
    std::map<ArmState, std::shared_ptr<const comotion::RobotModel>> models_;
    std::map<std::pair<std::uint64_t, std::uint64_t>, bool> arms_;
    std::map<std::tuple<int, std::uint64_t, std::size_t>, bool> objects_;
};

} // namespace lazydash::dash::reference
