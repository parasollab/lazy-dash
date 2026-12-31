// DaSH, the baseline: its representation, task queries, conflict resolution and whole loop.
#include "dash_reference.h"

#include "core/Scene.h"
#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "dash/Dash.h"
#include "dash/conflict/BodyConflicts.h"
#include "dash/conflict/ScheduledCbs.h"
#include "dash/motion/Sipp.h"
#include "dash/query/GreedyQuery.h"
#include "dash/query/HyperpathQuery.h"
#include "dash/schedule/MotionSchedule.h"
#include "json/SceneJson.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <numbers>
#include <random>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace lazydash;
using namespace lazydash::dash;
using namespace lazydash::dash::reference;

namespace {

/// A line of nodes 0 - 1 - 2 with a detour 0 - 3 - 2, all edges 10 steps but 1 - 2, 5 steps.
struct Diamond {
    GeometryIds ids;
    Roadmap map{ArmState{}, ids};
    int e01, e12, e03, e32;
    Diamond() {
        for (double x : {0.0, 1.0, 2.0, 3.0})
            map.addNode({x});
        e01 = map.addEdge(0, 1, 10);
        e12 = map.addEdge(1, 2, 5);
        e03 = map.addEdge(0, 3, 10);
        e32 = map.addEdge(3, 2, 10);
    }
};

} // namespace

/// Whether firing `a` of the plan ends before firing `b` starts, whatever delays there are.
bool before(const TaskPlan &plan, int a, int b) {
    std::set<int> done{b};
    for (int i = b; i >= 0; --i)
        if (done.count(i))
            done.insert(plan.firings[static_cast<std::size_t>(i)].after.begin(),
                        plan.firings[static_cast<std::size_t>(i)].after.end());
    return done.count(a) > 0;
}

TEST_CASE("DaSH's task space has the sizes of the paper's Fig. 2") {
    const auto any = [](int, int) { return true; };
    const auto [robots, objects, vertices, arcs] = GENERATE(
        std::array{2, 4, 14, 24}, std::array{2, 8, 26, 48}, std::array{4, 4, 24, 80}, std::array{4, 8, 44, 160});
    const dash::TaskHypergraph ht(robots, objects, 1, any);
    CHECK(ht.graph().numVertices() == vertices);
    CHECK(ht.graph().numArcs() == arcs);
}

TEST_CASE("SIPP waits, takes detours and arrives late as its limits demand") {
    const Diamond d;
    const auto steps = [&](const MotionLimits &limits, Step from = 0) {
        const auto path = sipp(d.map, 0, 2, from, limits);
        return path ? path->steps : -1;
    };
    CHECK(steps({}) == 15);
    CHECK(shortestPath(d.map, 0, 2)->steps == 15);
    CHECK(steps({{{d.e01, {0, 3}}}, {}, 0}) == 18);              // starts late
    CHECK(steps({{{d.e01, {0, 3}}}, {}, 0}, 2) == 16);           // times are absolute
    CHECK(steps({{{d.e01, {0, 30}}}, {}, 0}) == 20);             // detour
    CHECK(steps({{{d.e12, {10, 14}}}, {}, 0}) == 19);            // waits at 1
    CHECK(steps({{{d.e12, {10, 14}}}, {{1, {11, 13}}}, 0}) == 19);  // or not: it may arrive later
    CHECK(steps({{}, {}, 40}) == 40);
    CHECK(steps({{{d.e01, {0, kNever}}, {d.e03, {0, kNever}}}, {}, 0}) == -1);
    CHECK(steps({{{d.e01, {0, 5}}, {d.e03, {0, 5}}}, {{0, {2, 4}}}, 0}) == -1); // may neither stay nor go
}

TEST_CASE("The paper's durations count how far a held block travels and turns") {
    const Scene scene = loadScene(testScene("dash-cross-2objects"));
    const BodyModels models(scene);
    const MeshVerifier mesh(scene);
    RepresentationParams paper;
    paper.paper_durations = true;
    const MotionHypergraph ours(scene, models, mesh, {}, 1), theirs(scene, models, mesh, paper, 1);
    const auto &from = scene.arms[0].start; // the tool points down, the block is on its axis
    const Eigen::Vector3d block = models.formation(0, 0).followerPose(from).translation() - scene.arms[0].base.position;
    const auto steps = [](double radians) { return static_cast<Step>(std::lround(128 * radians)); };
    for (const double angle : {0.1, 0.5, -1.2})
        for (const int joint : {0, 5}) { // the pan and the last joint, which turn the block's yaw as much
            CAPTURE(angle, joint);
            auto to = from;
            to[static_cast<std::size_t>(joint)] += angle;
            const double travel = joint == 0 ? 2 * std::hypot(block.x(), block.y()) * std::sin(std::abs(angle) / 2) : 0.0;
            CHECK(ours.duration({0, 0}, from, to) == steps(std::abs(angle)));
            CHECK(theirs.duration({0, -1}, from, to) == steps(std::abs(angle)));
            CHECK(std::abs(theirs.duration({0, 0}, from, to) -
                           steps(std::max(std::sqrt(2.0) * std::abs(angle), std::numbers::pi * travel))) <= 1);
        }
}

TEST_CASE("DaSH's A*-like query returns every plan of the representation, cheapest first") {
    const auto [name, move_outs] =
        GENERATE(std::pair{"dash-cross-2objects", 0}, std::pair{"dash-shelving-4objects", 0},
                 std::pair{"dash-rand-4objects", 0}, std::pair{"one arm, two blocks", 2},
                 std::pair{"two arms, one block", 1}, std::pair{"one container", 4});
    CAPTURE(name);
    const std::string which = name;
    const World w = which == "one arm, two blocks"   ? withMoveOuts(1, 2, 2)
                    : which == "two arms, one block" ? withMoveOuts(2, 1, 2)
                    : which == "one container"       ? oneContainer(3)
                                                     : World(which);
    CHECK(w.hm.moveOuts() == move_outs);
    std::vector<Step> found;
    std::unordered_set<std::uint64_t> returned;
    HyperpathQuery query(w.hm, kNone, returned);
    while (const auto plan = query.next(kForever)) {
        found.push_back(plan->cost);
        // The cost is the length of the longest chain of its arcs.
        std::vector<Step> end;
        for (const auto &f : plan->firings) {
            Step start = 0;
            for (int p : f.after)
                start = std::max(start, end[static_cast<std::size_t>(p)]);
            end.push_back(start + w.hm.graph().arc(f.arc).data.cost);
        }
        REQUIRE(*std::max_element(end.begin(), end.end()) == plan->cost);
    }
    CHECK_FALSE(query.limited());
    CHECK(std::is_sorted(found.begin(), found.end()));
    CHECK(found == AllPlans(w.hm).costs());
    CHECK(returned.size() == found.size());
    if (move_outs > 0)
        CHECK(found.size() > 10);

    // The greedy query returns one of them.
    const auto greedy = GreedyQuery(w.hm, kNone).run(kForever);
    REQUIRE(greedy);
    CHECK(std::binary_search(found.begin(), found.end(), greedy->cost));

    // A query that takes over goes on with the next one.
    std::unordered_set<std::uint64_t> some;
    HyperpathQuery first(w.hm, kNone, some);
    const auto half = found.size() / 2;
    for (std::size_t i = 0; i < half; ++i)
        CHECK(first.next(kForever)->cost == found[i]);
    if (half < found.size())
        CHECK(HyperpathQuery(w.hm, kNone, some).next(kForever)->cost == found[half]);
}

TEST_CASE("DaSH's queries find a plan whenever there is one that respects the constraints") {
    // Random constraints between transitions and resting objects, or arms that stand somewhere
    // with an empty hand, of small worlds in which move-out poses are often the only way.
    const int world = GENERATE(0, 1, 2);
    const bool arms = GENERATE(false, true);
    if (world == 0 && arms)
        return; // one arm is never in its own way
    const World w = world == 0 ? withMoveOuts(1, 2, 2) : world == 1 ? withMoveOuts(2, 2, 2) : oneContainer(3);
    const auto &g = w.hm.graph();
    const ExtendedHypergraph histories(w.hm);
    const auto shareBody = [&](Occupant a, Occupant b) { // then they never meet
        const auto bodies = [&](Occupant o) {
            std::vector<int> found;
            for (int body = 0; body < histories.numBodies(); ++body) {
                const auto at = o.vertex ? histories.vertexBodies(o.id) : std::array<int, 2>{-1, -1};
                const auto by = o.vertex ? std::array<int, 3>{-1, -1, -1} : histories.bodies(o.id);
                if (std::count(at.begin(), at.end(), body) + std::count(by.begin(), by.end(), body) > 0)
                    found.push_back(body);
            }
            return found;
        };
        const auto x = bodies(a), y = bodies(b);
        return std::find_first_of(x.begin(), x.end(), y.begin(), y.end()) != x.end();
    };
    std::vector<Occupant> arcs, rests;
    for (int a = 0; a < g.numArcs(); ++a)
        if (g.arc(a).data.kind == ArcKind::Transition)
            arcs.push_back({false, a});
    for (int v = 0; v < g.numVertices(); ++v)
        if (arms ? g.vertex(v).kind == MotionHypergraph::Vertex::Kind::Robot : g.vertex(v).pose >= 0)
            rests.push_back({true, v});
    const auto &starts = g.arc(w.hm.sourceArc()).head;
    const auto atStart = [&](Occupant o) {
        return o.vertex && std::find(starts.begin(), starts.end(), o.id) != starts.end();
    };
    std::mt19937_64 rng(1);
    const auto any = [&](const std::vector<Occupant> &from) { return from[rng() % from.size()]; };
    int possible = 0, impossible = 0, parked = 0;
    for (int i = 0; i < (world != 1 ? 120 : arms ? 15 : 40); ++i) {
        SchedulingConstraints constraints;
        for (std::uint64_t n = 1 + rng() % (2 * arcs.size()); n > 0; --n) {
            const Occupant a = any(rng() % 8 ? arcs : rests), b = any(rng() % 8 ? rests : arcs);
            if (!shareBody(a, b) && !(atStart(a) && atStart(b)))
                constraints.add(a, b);
        }
        CAPTURE(world, arms, i, constraints.size());
        const auto costs = AllPlans(w.hm, constraints).costs();
        (costs.empty() ? impossible : possible)++;
        std::unordered_set<std::uint64_t> returned;
        const auto best = HyperpathQuery(w.hm, constraints, returned).next(kForever);
        REQUIRE(best.has_value() == !costs.empty());
        const auto greedy = GreedyQuery(w.hm, constraints).run(kForever);
        REQUIRE(greedy.has_value() == !costs.empty());
        if (!best)
            continue;
        CHECK(best->cost == costs.front());
        CHECK(respected(w.hm, *best, constraints));
        if (!arms) // an arm that made way may move twice in a row, which the reference leaves out
            CHECK(std::binary_search(costs.begin(), costs.end(), greedy->cost));
        CHECK(respected(w.hm, *greedy, constraints));
        parked += std::any_of(best->firings.begin(), best->firings.end(), [&](const auto &f) {
            const int v = g.arc(f.arc).head.back();
            return g.vertex(v).pose > 0 && !w.hm.isGoal(v);
        });
    }
    CAPTURE(possible, impossible, parked);
    CHECK(possible >= 5);
    CHECK((arms || impossible >= 5)); // arms can make way
    CHECK((arms || world == 1 || parked >= 3)); // two arms always find another way
}

TEST_CASE("Both of DaSH's queries respect scheduling constraints") {
    World w("dash-shelving-4objects");
    std::unordered_set<std::uint64_t> returned;
    const auto plan = HyperpathQuery(w.hm, kNone, returned).next(kForever);
    REQUIRE(plan);
    // Take two transitions of different arms that the plan leaves unordered.
    const auto ordered = [&](const TaskPlan &p, int x, int y) { // arcs, if both are there
        int a = -1, b = -1;
        for (int i = 0; i < static_cast<int>(p.firings.size()); ++i) {
            a = p.firings[static_cast<std::size_t>(i)].arc == x ? i : a;
            b = p.firings[static_cast<std::size_t>(i)].arc == y ? i : b;
        }
        return a < 0 || b < 0 || before(p, a, b) || before(p, b, a);
    };
    int tried = 0;
    for (const auto &f : plan->firings)
        for (const auto &h : plan->firings) {
            if (f.arc >= h.arc || ordered(*plan, f.arc, h.arc))
                continue;
            CAPTURE(w.hm.describe(f.arc), w.hm.describe(h.arc));
            SchedulingConstraints constraints;
            REQUIRE(constraints.add({false, f.arc}, {false, h.arc}));
            CHECK_FALSE(constraints.add({false, h.arc}, {false, f.arc}));
            std::unordered_set<std::uint64_t> none;
            const auto other = HyperpathQuery(w.hm, constraints, none).next(kForever);
            REQUIRE(other);
            CHECK(other->cost >= plan->cost);
            CHECK(ordered(*other, f.arc, h.arc));
            const auto greedy = GreedyQuery(w.hm, constraints).run(kForever);
            REQUIRE(greedy);
            CHECK(ordered(*greedy, f.arc, h.arc));
            ++tried;
        }
    CHECK(tried > 0);
}

TEST_CASE("DaSH's queries put objects on their goals in an order that constraints allow") {
    // Random pairs of objects: the first cannot be put on its goal while the second is on
    // its own. This can be done if some order of the objects suits all pairs.
    World w("dash-rand-4objects");
    const auto &g = w.hm.graph();
    std::map<int, std::vector<int>> placements;
    std::map<int, int> goals;
    for (int a = 0; a < g.numArcs(); ++a)
        for (int h : g.arc(a).head)
            if (w.hm.isGoal(h) && g.arc(a).data.kind == ArcKind::Transition) {
                placements[g.vertex(h).object].push_back(a);
                goals[g.vertex(h).object] = h;
            }
    REQUIRE(goals.size() == 4);
    std::mt19937_64 rng(1);
    int possible = 0, impossible = 0;
    for (int i = 0; i < 80; ++i) {
        std::vector<std::pair<int, int>> pairs;
        SchedulingConstraints constraints;
        for (std::uint64_t n = 1 + rng() % 5; pairs.size() < n;) {
            const int first = static_cast<int>(rng() % 4), second = static_cast<int>(rng() % 4);
            if (first == second)
                continue;
            pairs.emplace_back(first, second);
            for (int a : placements[first])
                constraints.add({false, a}, {true, goals[second]});
        }
        std::vector<int> order{0, 1, 2, 3}; // object -> position
        bool can = false;
        do
            can = can || std::all_of(pairs.begin(), pairs.end(), [&](const auto &p) {
                return order[static_cast<std::size_t>(p.first)] < order[static_cast<std::size_t>(p.second)];
            });
        while (std::next_permutation(order.begin(), order.end()));
        CAPTURE(i, pairs, can);
        (can ? possible : impossible)++;

        const auto respected = [&](const TaskPlan &plan) {
            std::map<int, int> placed; // object -> firing
            for (int f = 0; f < static_cast<int>(plan.firings.size()); ++f)
                for (int h : g.arc(plan.firings[static_cast<std::size_t>(f)].arc).head)
                    if (w.hm.isGoal(h))
                        placed[g.vertex(h).object] = f;
            return std::all_of(pairs.begin(), pairs.end(), [&](const auto &p) {
                return before(plan, placed.at(p.first), placed.at(p.second));
            });
        };
        const auto greedy = GreedyQuery(w.hm, constraints).run(kForever);
        CHECK(greedy.has_value() == can);
        CHECK((!greedy || respected(*greedy)));
        if (i >= 40)
            continue;
        std::unordered_set<std::uint64_t> returned;
        const auto best = HyperpathQuery(w.hm, constraints, returned).next(kForever);
        CHECK(best.has_value() == can);
        CHECK((!best || respected(*best)));
        CHECK((!best || !greedy || best->cost <= greedy->cost));
    }
    CHECK(possible >= 20);
    CHECK(impossible >= 20);
}

TEST_CASE("DaSH's conflict geometry agrees with checking every timestep") {
    const bool margin = GENERATE(false, true);
    CAPTURE(margin);
    World w("dash-cross-2objects");
    BodyConflicts conflicts(w.hm, w.models, w.mesh, margin);
    const auto &g = w.hm.graph();
    // Where the arms meet: the configurations before and after handoffs.
    std::vector<int> vertices[2];
    for (int i = 0; i < g.numArcs(); ++i)
        if (g.arc(i).data.kind == ArcKind::Transition && g.arc(i).tail.size() == 2 && g.arc(i).head.size() == 2)
            for (const auto &side : {g.arc(i).tail, g.arc(i).head})
                if (g.vertex(side[0]).robot >= 0 && g.vertex(side[1]).robot >= 0)
                    for (int v : side)
                        vertices[g.vertex(v).robot].push_back(v);
    using Model = std::shared_ptr<const comotion::RobotModel>;
    const auto mesh = [&](const ArmState &s) {
        return s.holding < 0 ? Model(w.models.armMesh(s.robot)) : w.models.holdingMesh(s.robot, s.holding);
    };
    const auto spheres = [&](const ArmState &s) {
        return s.holding < 0 ? Model(w.models.arm(s.robot)) : w.models.holding(s.robot, s.holding);
    };
    const comotion::CollisionChecker planning(comotion::CollisionChecker::Backend::Spheres);
    std::mt19937 rng(7);
    const auto pick = [&](int n) { return std::uniform_int_distribution<int>(0, n - 1)(rng); };
    int collisions = 0, only_close = 0;
    for (int trial = 0; trial < 400; ++trial) {
        const auto draw = [&](int robot) {
            return vertices[robot][static_cast<std::size_t>(pick(static_cast<int>(vertices[robot].size())))];
        };
        const int va = draw(0), vb = draw(1);
        const auto &ma = w.hm.roadmap(va), &mb = w.hm.roadmap(vb);
        const auto &out_a = ma.out(g.vertex(va).node), &out_b = mb.out(g.vertex(vb).node);
        if (out_a.empty() || out_b.empty())
            continue;
        // Both leave there, or one arrives, at about the same time.
        BodyConflicts::Arm a{&ma, out_a[static_cast<std::size_t>(pick(static_cast<int>(out_a.size())))], -1};
        const BodyConflicts::Arm b{&mb, out_b[static_cast<std::size_t>(pick(static_cast<int>(out_b.size())))], -1};
        const BodyConflicts::Arm still{&mb, -1, g.vertex(vb).node};
        const Step sa = ma.edge(a.edge).steps, sb = mb.edge(b.edge).steps;
        Step offset = pick(61) - 30;
        if (trial % 2) {
            a.edge ^= 1;
            offset += sa;
        }
        const auto model_a = mesh(ma.state()), model_b = mesh(mb.state());
        const auto wide_a = spheres(ma.state()), wide_b = spheres(mb.state());
        const auto collide = [&](const std::vector<double> &qa, const std::vector<double> &qb) {
            const bool hit = !w.mesh.checker().isValidPair(*model_a, qa, *model_b, qb);
            const bool close = margin && !planning.isValidPair(*wide_a, qa, *wide_b, qb);
            only_close += close && !hit;
            return hit || close;
        };
        const auto first = [&](Step shift) { // of a collision, b starting `shift` after a
            for (Step k = std::max(0, shift); k < std::min(sa, shift + sb); ++k)
                if (collide(ma.along(a.edge, k), mb.along(b.edge, k - shift)))
                    return k;
            return -1;
        };
        const Step hit = conflicts.meeting(a, b, offset);
        REQUIRE(hit == first(offset));
        if (hit >= 0) {
            ++collisions;
            const Step delay = conflicts.delayPast(a, b, offset, hit);
            CHECK(first(offset - delay) == -1);
            CHECK(first(offset - delay + 1) >= 0);
            CHECK(first(offset - delay / 2) >= 0);
        }
        std::vector<Interval> touching;
        for (Step k = 0; k <= sa; ++k)
            if (collide(ma.along(a.edge, k), mb.node(still.node))) {
                if (touching.empty() || touching.back().to < k)
                    touching.push_back({k, k});
                touching.back().to = k + 1;
            }
        CHECK(conflicts.touching(a, still) == touching);
        std::vector<Interval> backwards;
        for (auto it = touching.rbegin(); it != touching.rend(); ++it)
            backwards.push_back({sa + 1 - it->to, sa + 1 - it->from});
        CHECK(conflicts.touching({&ma, a.edge ^ 1, -1}, still) == backwards);
    }
    CHECK(collisions > 10);
    CHECK((only_close > 0) == margin); // the margin makes a difference
}

/// Resolves the conflicts of a task plan and compares the makespan with the joint search.
void checkOptimal(const World &w, BodyConflicts &conflicts, const TaskPlan &plan, int &delayed, int &exclusive) {
    const dash::MotionSchedule tasks(w.hm, plan);
    const auto result = ScheduledCbs(w.hm, conflicts, {.max_nodes = 0})
                            .solve(tasks, kNever, Clock::now() + std::chrono::seconds(5));
    if (result.outcome == ScheduledCbs::Outcome::OutOfTime)
        return;
    CAPTURE(plan.cost, result.nodes, static_cast<int>(result.outcome));
    JointSearch reference(w, tasks);
    if (result.motions) {
        CAPTURE(result.motions->makespan);
        CHECK(reference.within(result.motions->makespan));
        CHECK_FALSE(reference.within(result.motions->makespan - 1));
        delayed += result.motions->makespan > plan.cost;
    } else {
        CHECK(result.outcome == ScheduledCbs::Outcome::Exclusive);
        CHECK_FALSE(reference.within(plan.cost + 25));
        ++exclusive;
    }
}

TEST_CASE("DaSH's conflict resolution is optimal for its task plan and roadmaps") {
    // Scenes whose cheapest task plans need delays or cannot be carried out; few samples and
    // long timesteps keep the joint search small.
    RepresentationParams small;
    small.roadmap_samples = 5;
    small.resolution = 5;
    int delayed = 0, exclusive = 0;
    for (std::uint64_t seed : {17,  18,  43,  44,  51,  90,  92,  126, 130, 164, 246, 248, 257, 323, 324,
                               325, 380, 406, 410, 414, 419, 442, 452, 453, 482, 496, 530, 536, 539}) {
        World w(crowded(seed), seed, small);
        if (!w.hm.containsSolution())
            continue;
        BodyConflicts conflicts(w.hm, w.models, w.mesh, false);
        std::unordered_set<std::uint64_t> returned;
        HyperpathQuery query(w.hm, kNone, returned);
        for (int i = 0; i < 2; ++i) {
            CAPTURE(seed, i);
            if (const auto plan = query.next(kForever))
                checkOptimal(w, conflicts, *plan, delayed, exclusive);
        }
    }
    CHECK(delayed >= 15);
    CHECK(exclusive >= 5);
}

TEST_CASE("DaSH's conflict resolution is optimal when a block is put down in between") {
    RepresentationParams small;
    small.roadmap_samples = 5;
    small.resolution = 5;
    int delayed = 0, exclusive = 0;
    for (std::uint64_t seed : {13, 18, 24}) {
        CAPTURE(seed);
        const World w = withMoveOuts(2, 2, 2, seed, small);
        const auto parks = [&](const TaskPlan &plan) {
            return std::any_of(plan.firings.begin(), plan.firings.end(), [&](const auto &f) {
                const int v = w.hm.graph().arc(f.arc).head.back();
                return w.hm.graph().vertex(v).pose > 0 && !w.hm.isGoal(v);
            });
        };
        std::unordered_set<std::uint64_t> returned;
        HyperpathQuery query(w.hm, kNone, returned);
        auto plan = query.next(kForever);
        while (plan && !parks(*plan))
            plan = query.next(kForever);
        REQUIRE(plan);
        BodyConflicts conflicts(w.hm, w.models, w.mesh, false);
        checkOptimal(w, conflicts, *plan, delayed, exclusive);
    }
    CHECK(delayed == 2);
    CHECK(exclusive == 1);
}

TEST_CASE("DaSH's conflict resolution gives up on a task plan, later each time") {
    RepresentationParams small;
    small.roadmap_samples = 5;
    small.resolution = 5;
    int hard = 0, extended = 0;
    for (std::uint64_t seed : {17, 18, 43, 44, 51, 90}) {
        CAPTURE(seed);
        World w(crowded(seed), seed, small);
        BodyConflicts conflicts(w.hm, w.models, w.mesh, false);
        std::unordered_set<std::uint64_t> returned;
        const auto plan = HyperpathQuery(w.hm, kNone, returned).next(kForever);
        REQUIRE(plan);
        const dash::MotionSchedule tasks(w.hm, *plan);
        const auto best = ScheduledCbs(w.hm, conflicts, {.max_nodes = 0}).solve(tasks, kNever, kForever);
        ScheduledCbs limited(w.hm, conflicts, {.max_nodes = 1});
        for (int attempt = 1;; ++attempt) {
            CAPTURE(attempt, best.nodes);
            const auto result = limited.solve(tasks, kNever, kForever);
            if (result.outcome == ScheduledCbs::Outcome::GaveUp) {
                REQUIRE(attempt < best.nodes);
                CHECK(result.nodes == attempt + 1);
                CHECK_FALSE(result.motions);
                hard += attempt == 1;
                continue;
            }
            CHECK(result.outcome == best.outcome);
            CHECK(result.nodes == best.nodes);
            CHECK((result.motions ? result.motions->makespan : 0) == (best.motions ? best.motions->makespan : 0));
            CHECK(limited.timesGivenUp() == attempt - 1);
            break;
        }

        // MM-DaSH goes on with the next plan and no longer claims to be optimal.
        DashParams params;
        params.seed = seed;
        params.representation = small;
        const auto optimal = Dash(w.scene, params).solve();
        params.cbs.max_nodes = 1;
        const auto hasty = Dash(w.scene, params).solve();
        CHECK(optimal.stats.lower_bound == optimal.stats.makespan);
        CHECK(hasty.plan.success);
        if (hasty.stats.rounds == optimal.stats.rounds) {
            CHECK(hasty.stats.makespan >= optimal.stats.makespan);
            CHECK(hasty.stats.lower_bound <= optimal.stats.makespan);
        }

        // Greedy-MM-DaSH goes on with a larger representation.
        params.greedy = true;
        const auto greedy = Dash(w.scene, params).solve();
        CHECK(greedy.plan.success);
        if (greedy.stats.gave_up > 0) {
            CHECK(greedy.stats.rounds > w.hm.rounds());
            ++extended;
        }
    }
    CHECK(hard > 0);
    CHECK(extended > 0);
}

TEST_CASE("DaSH fails when a query needs too much memory") {
    DashParams params;
    params.greedy = GENERATE(false, true);
    params.representation.roadmap_samples = 5;
    params.query_memory = 0;
    const auto scene = crowded(17);
    const auto result = Dash(scene, params).solve();
    CHECK_FALSE(result.plan.success);
    CHECK(result.plan.failure == "memory limit");
    params.query_memory = 1;
    CHECK(Dash(scene, params).solve().plan.success);
}

TEST_CASE("DaSH's representation grows when no task plan is left, or after a single attempt if asked to") {
    // Every task plan of the shelf fails until the blocks behind go first.
    const auto scene = loadScene(testScene("dash-shelving-4objects"));
    const auto run = [&](DashParams params) {
        const auto r = Dash(scene, params).solve();
        int plans = 0, constraints = 0, most = 0, rounds = 0; // per round, and in all
        for (const auto &line : r.plan.log) {
            if (line.starts_with("representation:")) {
                ++rounds;
                plans = 0;
            }
            most = std::max(most, plans += line.starts_with("task plan "));
            constraints += line.starts_with("scheduling constraint:");
        }
        CHECK(rounds == r.stats.rounds);
        CHECK(constraints == r.stats.constraints); // they last
        return std::pair{r, most};
    };
    DashParams params;
    params.time_limit = 100;
    const auto [optimal, optimal_plans] = run(params);
    CHECK(optimal.plan.success);
    CHECK(optimal_plans > 1);
    params.greedy = true;
    const auto [greedy, greedy_plans] = run(params);
    CHECK(greedy.plan.success);
    CHECK(greedy_plans > 1);
    CHECK(greedy.stats.task_plans == greedy.stats.constraints + 1);
    params.retry = false;
    params.time_limit = 8; // a few rounds; a busy machine needs longer
    auto single = run(params);
    while (single.first.stats.rounds < 2 && params.time_limit < 100) {
        params.time_limit *= 2;
        single = run(params);
    }
    CHECK(single.first.stats.rounds >= 2);
    CHECK(single.second == 1);
}

TEST_CASE("DaSH puts objects down in between at sampled poses, which only its H_M knows") {
    // One container of Lab inspection: its lid has to be off while the specimen is inspected.
    Scene scene = lab();
    scene.objects.resize(2);
    DashParams params;
    params.greedy = GENERATE(false, true);
    CAPTURE(params.greedy);
    const auto with = Dash(scene, params).solve();
    CHECK(with.plan.failure == "");
    REQUIRE(with.plan.success);
    CHECK(with.stats.rounds >= 2);
    CHECK(with.stats.move_outs == 2 * (with.stats.rounds - 1)); // one per object and round after the first

    params.representation.move_outs = 0;
    params.time_limit = 5;
    const auto without = Dash(scene, params).solve();
    CHECK_FALSE(without.plan.success);
    CHECK(without.stats.move_outs == 0);
    CHECK(without.stats.ht_vertices == with.stats.ht_vertices);
    CHECK(without.stats.ht_arcs == with.stats.ht_arcs);

    const World w = oneContainer(3);
    const auto &g = w.hm.graph();
    int joined = 0;
    for (int v = 0; v < g.numVertices(); ++v) {
        const auto &x = g.vertex(v);
        if (x.pose <= 0 || x.goal)
            continue;
        CHECK(x.element == w.hm.taskHypergraph().object(x.object)); // the same element as at its start
        const auto p = w.hm.position(v);
        CHECK(std::any_of(scene.placement_regions.begin(), scene.placement_regions.end(), [&](const auto &region) {
            return (region.object < 0 || region.object == x.object) && p.x() >= region.min.x() - 1e-9 &&
                   p.x() <= region.max.x() + 1e-9 && p.y() >= region.min.y() - 1e-9 && p.y() <= region.max.y() + 1e-9;
        }));
        joined += !g.inArcs(v).empty() && !g.outArcs(v).empty();
    }
    CHECK(joined >= 2); // to the arms
}

TEST_CASE("DaSH samples no move-out poses in a scene without regions for them") {
    World w("dash-cross-2objects");
    for (int i = 0; i < 2; ++i)
        w.hm.expand(kForever);
    CHECK(w.hm.rounds() >= 3);
    CHECK(w.hm.moveOuts() == 0);
}

TEST_CASE("DaSH solves small problems, MM-DaSH at most at the cost of Greedy-MM-DaSH") {
    const auto [name, paper_durations, margin] = GENERATE(table<const char *, bool, bool>({
        {"dash-cross-2objects", false, false},
        {"dash-cross-2objects", true, false},
        {"dash-cross-2objects", false, true},
        {"dash-shelving-4objects", false, false},
        {"dash-rand-4objects", false, false},
    }));
    CAPTURE(name, paper_durations, margin);
    const auto scene = loadScene(testScene(name));
    DashParams params;
    params.time_limit = 100;
    params.representation.paper_durations = paper_durations;
    params.margin = margin;
    const auto optimal = Dash(scene, params).solve();
    params.greedy = true;
    const auto greedy = Dash(scene, params).solve();
    for (const auto *r : {&optimal, &greedy}) {
        CHECK(r->plan.failure == "");
        REQUIRE(r->plan.success); // verified on the meshes by Lazy-DaSH's conflict detection
        CHECK(r->plan.robot_paths.size() == scene.arms.size());
        CHECK(r->plan.object_paths.size() == scene.objects.size());
        CHECK(r->plan.robot_paths[0].size() == r->stats.makespan + 1);
    }
    if (optimal.stats.rounds == greedy.stats.rounds) // the same representation
        CHECK(optimal.stats.makespan <= greedy.stats.makespan);
    CHECK(optimal.stats.makespan <= optimal.stats.first_makespan);
    CHECK(greedy.stats.makespan == greedy.stats.first_makespan);
}
