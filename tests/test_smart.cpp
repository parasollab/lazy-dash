// SMART, the baseline planner (src/lazydash/smart).
#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"
#include "lazydash/scene/Scene.h"
#include "lazydash/smart/Mapf.h"
#include "lazydash/smart/ModeGraph.h"
#include "lazydash/smart/MotionChecks.h"
#include "lazydash/smart/Smart.h"
#include "lazydash/smart/SmartJson.h"
#include "lazydash/smart/Transitions.h"
#include "lazydash/smart/Verify.h"
#include "lazydash/task/Capabilities.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace lazydash;
using namespace lazydash::smart;

namespace {

const std::string kScenes = LAZYDASH_RESOURCE_DIR "/scenes", kTestScenes = LAZYDASH_TEST_SCENES;

/// One of the benchmark scenes of the SMART paper (python -m lazydash.scenarios smart).
Scene paperScene(const std::string &name) { return Scene::load(kScenes + "/smart/" + name + ".json"); }

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

/// Small roadmaps: checking all of their edges takes most of the time.
SmartParams small() {
    SmartParams params;
    params.roadmap.samples = 50;
    return params;
}

/// Solves a scene and replays the solution.
SmartResult solved(const Scene &scene, SmartParams params = small()) {
    const auto result = Smart(scene, params).solve();
    INFO(result.failure);
    REQUIRE(result.success);
    REQUIRE(verify(scene, params, result) == "");
    return result;
}

struct World {
    Scene scene;
    Capabilities capabilities;
    ModeGraph graph;
    explicit World(Scene s)
        : scene(std::move(s)), capabilities(scene, scene.makeArms()), graph(ModeGraph::build(capabilities)) {}
};

/// The costs of the objects in a plan: distances weighted by the time step, as in the paper.
std::vector<double> costs(const ModeGraph &graph, const std::vector<Step> &steps) {
    std::vector<double> cost(idx(graph.numObjects()), 0.0);
    for (std::size_t t = 0; t < steps.size(); ++t)
        for (const auto &a : steps[t])
            cost[idx(a.object)] += static_cast<double>(t + 1) * graph.edge(a.edge).cost;
    return cost;
}

/// The least maximum cost of two objects from `start`, by enumeration of all joint plans of up to `horizon` steps.
double leastMaximum(const Mapf &mapf, const ModeGraph &graph, const ModalState &start, int horizon) {
    using Pair = std::array<double, 2>;
    std::map<ModalState, std::vector<Pair>> now{{start, {{0.0, 0.0}}}};
    for (int t = 1; t <= horizon; ++t) {
        auto next = now; // both may stay
        for (const auto &[state, known] : now) {
            std::vector<Step> steps{{}};
            for (int o = 0; o < 2; ++o) {
                const auto shorter = steps;
                for (const auto &step : shorter)
                    for (const int e : graph.out(state[idx(o)])) {
                        steps.push_back(step);
                        steps.back().push_back({o, e});
                    }
            }
            for (const auto &step : steps) {
                if (step.empty() || !mapf.allowed(state, step))
                    continue;
                auto &there = next[mapf.apply(state, step)];
                for (Pair cost : known) {
                    for (const auto &a : step)
                        cost[idx(a.object)] += t * graph.edge(a.edge).cost;
                    if (std::any_of(there.begin(), there.end(),
                                    [&](const Pair &x) { return x[0] <= cost[0] && x[1] <= cost[1]; }))
                        continue;
                    std::erase_if(there, [&](const Pair &x) { return cost[0] <= x[0] && cost[1] <= x[1]; });
                    there.push_back(cost);
                }
            }
        }
        now = std::move(next);
    }
    double least = std::numeric_limits<double>::max();
    for (const auto &cost : now[graph.goals()])
        least = std::min(least, std::max(cost[0], cost[1]));
    return least;
}

} // namespace

TEST_CASE("SMART mode graph: the same arms reach all of a region (Conditions 1 and 2)") {
    const World w(paperScene("side-4x4-00"));
    const auto &g = w.graph;
    REQUIRE(g.numArms() == 4);
    REQUIRE(g.numObjects() == 4);
    for (int v = g.numArms(); v < g.numVertices(); ++v) {
        const auto &region = g.region(v);
        CHECK(g.capacity(v) >= 1);
        for (const auto &p : region.places)
            for (int r = 0; r < g.numArms(); ++r) {
                bool reached = false; // from above
                for (int k = 0; k < w.capabilities.numGrasps(); ++k) {
                    const auto pose = poseFromRpy(p, {0.0, 0.0, 0.0});
                    const auto tool = w.capabilities.graspSet(r).eePose(idx(k), pose);
                    reached |= tool.linear().col(2).z() < -0.7 && w.capabilities.canHold(r, k, pose);
                }
                REQUIRE(reached == (std::count(region.arms.begin(), region.arms.end(), r) > 0));
            }
        CHECK(g.out(v).size() == region.arms.size());
    }
    for (int r = 0; r < g.numArms(); ++r)
        CHECK(g.capacity(r) == 1);
    for (int o = 0; o < g.numObjects(); ++o) { // from table to table
        CHECK_FALSE(g.isArm(g.starts()[idx(o)]));
        CHECK(g.region(g.starts()[idx(o)]).surface != g.region(g.goals()[idx(o)]).surface);
    }
    for (int e = 0; e < g.numEdges(); ++e)
        CHECK(g.edge(e).cost > 0.0);
}

TEST_CASE("SMART MAPF: the integer program finds the least maximum cost") {
    const std::string name = GENERATE("switch-2x2-00", "swap");
    INFO(name);
    const World w(paperScene(name));
    Mapf mapf(w.graph, Guidance::Smart);
    const auto plan = mapf.solve(w.graph.starts());
    REQUIRE(plan);
    // Full hands cannot pass each other: 6 steps; the swap takes 8, as in the paper.
    const std::size_t steps = name == "swap" ? 8 : 6;
    CHECK(plan->steps.size() == steps);
    // The least maximum from every state on the way: that of the rest of the plan, or less.
    auto state = w.graph.starts();
    for (std::size_t t = 0;; ++t) {
        INFO("after " << t << " steps");
        const auto rest = mapf.solve(state);
        REQUIRE(rest);
        const auto cost = costs(w.graph, rest->steps);
        const double least = leastMaximum(mapf, w.graph, state, static_cast<int>(steps) + 2);
        CHECK(std::abs(std::max(cost[0], cost[1]) - least) < 1e-4);
        if (t == plan->steps.size())
            break;
        REQUIRE_FALSE(plan->steps[t].empty());
        REQUIRE(mapf.allowed(state, plan->steps[t]));
        state = mapf.apply(state, plan->steps[t]);
    }
    CHECK(mapf.atGoal(state));
}

TEST_CASE("SMART MAPF: an integer program ends with the run") {
    auto params = small();
    params.time_limit = 4.0;
    const auto result = Smart(Scene::load(kScenes + "/paper/sorting-4robots-6objects.json"), params).solve();
    CHECK(result.failure == "time limit"); // in the first program, or before it
    CHECK(result.smart.mapf_programs <= 1);
    CHECK(result.stats.total < 10.0);
}

TEST_CASE("SMART puts an object down only in regions that are there for it") {
    auto scene = paperScene("swap");
    for (auto &region : scene.placement_regions)
        region.object = 0;
    const World w(scene);
    const Mapf mapf(w.graph, Guidance::Smart);
    int places = 0;
    for (int e = 0; e < w.graph.numEdges(); ++e) {
        const int to = w.graph.edge(e).to;
        CHECK_FALSE(mapf.banned({0, e}));
        CHECK(mapf.banned({1, e}) == (!w.graph.isArm(to) && to != w.graph.goals()[1] && w.graph.region(to).surface >= 0));
        places += mapf.banned({1, e});
    }
    CHECK(places > 0);
}

TEST_CASE("SMART plans no handoffs through a wall") {
    auto scene = paperScene("switch-2x2-00"); // two arms, one on each side of y = 0
    for (double x = -1.4; x < 0.8; x += 0.15)
        scene.cylinders.push_back({{x, 0.0, 1.2}, {0.0, 0.0, 1.0}, 0.12, 1.2});
    const auto result = Smart(scene, small()).solve();
    CHECK_FALSE(result.success);
    CHECK(result.failure == "no mode is left to expand"); // at once, not after trying them
    CHECK(result.smart.iterations == 0);
    CHECK(result.log == std::vector<std::string>{"arm 0 hands over to arm 1: impossible",
                                                 "arm 1 hands over to arm 0: impossible"});
}

TEST_CASE("SMART MAPF: an action that was ruled out is not planned again") {
    const World w(paperScene("side-4x4-00"));
    Mapf mapf(w.graph, Guidance::Smart);
    const auto plan = mapf.solve(w.graph.starts());
    REQUIRE(plan);
    const Action first = plan->steps.front().front();
    mapf.ban(first);
    CHECK_FALSE(mapf.allowed(w.graph.starts(), {first}));
    if (const auto other = mapf.solve(w.graph.starts())) // there may be no other arm for it
        for (const auto &step : other->steps)
            CHECK(std::count(step.begin(), step.end(), first) == 0);
}

TEST_CASE("SMART's comparison points: one object after another, and every object for itself") {
    const World w(paperScene("side-4x4-00"));
    Mapf sequential(w.graph, Guidance::Sequential);
    auto state = w.graph.starts();
    std::vector<int> order;
    int steps = 0;
    for (auto plan = sequential.solve(state); plan->left > 0; plan = sequential.solve(state), ++steps) {
        REQUIRE(plan->steps.front().size() == 1);
        REQUIRE(sequential.allowed(state, plan->steps.front()));
        if (const int o = plan->steps.front().front().object; order.empty() || order.back() != o)
            order.push_back(o);
        state = sequential.apply(state, plan->steps.front());
    }
    CHECK(sequential.atGoal(state));
    CHECK(order == std::vector<int>{0, 1, 2, 3});
    CHECK(steps == 12); // pick, handoff, place

    // Two cubes that trade tables: both arms take one, and neither can give it to the other.
    const World two(paperScene("switch-2x2-00"));
    Mapf greedy(two.graph, Guidance::Greedy);
    const auto both = greedy.solve(two.graph.starts());
    REQUIRE(both);
    REQUIRE(both->steps.front().size() == 2);
    const auto stuck = greedy.solve(greedy.apply(two.graph.starts(), both->steps.front()));
    REQUIRE(stuck);
    CHECK(stuck->steps.front().empty());
    CHECK(stuck->left == 4);
}

TEST_CASE("SMART motion checks: motions that they accept are valid at every timestep") {
    int clear[3] = {0, 0, 0}, valid[3] = {0, 0, 0}, all[3] = {0, 0, 0}; // against the scene, each other, objects
    const auto count = [&](int kind, bool verdict, bool reference) {
        if (verdict)
            REQUIRE(reference);
        clear[kind] += verdict;
        valid[kind] += reference;
        ++all[kind];
    };
    for (const std::string name : {"/paper/shelf-wall-2robots-4objects.json", "/paper/sorting-4robots-4objects.json",
                                   "/extra/lab/lab-inspection-4containers.json", "smart"}) {
        INFO(name);
        const auto scene = name == "smart" ? paperScene("side-4x4-00") : Scene::load(kScenes + name);
        const BodyModels models(scene);
        const MeshVerifier mesh(scene);
        comotion::CollisionChecker spheres(comotion::CollisionChecker::Backend::Spheres);
        scene.applyObstacles(spheres);
        MotionChecks checks(models, mesh);
        // Short motions of two arms at full speed, some near their start, empty-handed or not.
        std::mt19937 rng(3);
        std::vector<int> motions[2], spots;
        for (int k = 0; k < 80; ++k) {
            const auto &spec = scene.arms[idx(k % 2)];
            std::vector<double> from = spec.start, to(from.size());
            for (std::size_t j = 0; j < from.size(); ++j) {
                if (k % 4 > 0)
                    from[j] = std::uniform_real_distribution<double>(spec.lower[j], spec.upper[j])(rng);
                const double range = 0.2 * std::min(spec.upper[j] - spec.lower[j], 1.2);
                to[j] = std::clamp(from[j] + std::uniform_real_distribution<double>(-range, range)(rng), spec.lower[j],
                                   spec.upper[j]);
            }
            motions[k % 2].push_back(
                checks.addMotion(k % 2, {{k % 8 < 4 ? -1 : 0, from, to, ArmRoadmapParams{}.steps(from, to)}}));
        }
        std::uniform_real_distribution<double> offset(-0.4, 0.4);
        for (int k = 0; k < 8; ++k) // where links often come by
            spots.push_back(checks.addSpot(scene.arms[idx(k % 2)].base.position +
                                           Eigen::Vector3d(offset(rng), offset(rng), std::abs(offset(rng)))));
        // The references: every timestep, all obstacles, both levels.
        const auto body = [&](const MotionChecks::Motion &m, bool exact) {
            const int grasp = m.phases[0].grasp;
            return grasp < 0 ? (exact ? models.armMesh(m.arm) : models.arm(m.arm))
                             : (exact ? models.holdingMesh(m.arm, grasp) : models.holding(m.arm, grasp));
        };
        const auto always = [&](std::size_t steps, const auto &holds) { // holds(checker, exact, t)
            for (bool exact : {false, true})
                for (std::size_t t = 0; t <= steps; ++t)
                    if (!holds(exact ? mesh.checker() : spheres, exact, t))
                        return false;
            return true;
        };
        for (const auto &ids : motions)
            for (int id : ids) {
                const auto &m = checks.motion(id);
                count(0, checks.clearOfScene(id), always(m.steps, [&](const auto &checker, bool exact, std::size_t t) {
                          return checker.isValidSingleFull(*body(m, exact), MotionChecks::configAt(m, t));
                      }));
                for (int spot : spots) {
                    const auto p = checks.spot(spot);
                    count(2, checks.clearOfSpot(id, spot),
                          always(m.steps, [&](const auto &checker, bool exact, std::size_t t) {
                              return checker.isValidPair(*body(m, exact), MotionChecks::configAt(m, t),
                                                         *models.object(0), {p.x(), p.y(), p.z()});
                          }));
                }
            }
        for (std::size_t k = 0; k < motions[0].size(); ++k)
            for (std::size_t l = k % 5; l < motions[1].size(); l += 5) {
                const auto &a = checks.motion(motions[0][k]), &b = checks.motion(motions[1][l]);
                count(1, checks.clear(motions[0][k], motions[1][l]),
                      always(std::max(a.steps, b.steps), [&](const auto &checker, bool exact, std::size_t t) {
                          return checker.isValidPair(*body(a, exact), MotionChecks::configAt(a, t), *body(b, exact),
                                                     MotionChecks::configAt(b, t));
                      }));
            }
    }
    for (int kind = 0; kind < 3; ++kind) {
        INFO("kind " << kind << ": " << clear[kind] << " accepted, " << valid[kind] << " valid, of " << all[kind]);
        CHECK(valid[kind] > 20);
        CHECK(all[kind] - valid[kind] > 20);
        CHECK(clear[kind] > 0.95 * valid[kind]); // the margins cost little
    }
}

TEST_CASE("SMART: at a handoff the hands may touch if one of them has the object") {
    const World w(paperScene("switch-2x2-00"));
    const BodyModels models(w.scene);
    const MeshVerifier mesh(w.scene);
    MotionChecks checks(models, mesh);
    const std::vector<std::vector<int>> arrangements{{}};
    std::vector<ArmRoadmap> roadmaps;
    for (int r = 0; r < 2; ++r)
        roadmaps.emplace_back(r, w.scene, checks, arrangements, 1, ArmRoadmapParams{});
    Transitions transitions(w.graph, w.capabilities, checks, roadmaps, 1);
    int handoff = -1;
    for (const int e : w.graph.out(0))
        if (w.graph.edge(e).type == ActionType::Handoff)
            handoff = e;
    REQUIRE(handoff >= 0);
    int found = 0;
    for (int grasp = 0; grasp < w.capabilities.numGrasps(); ++grasp) {
        const Transitions::Context context{-1, grasp, &arrangements[0], 0};
        if (!transitions.sample({0, handoff}, context, 3))
            continue;
        for (const int id : transitions.of({0, handoff}, context)) {
            const auto &gives = transitions[id].sides[0], &takes = transitions[id].sides[1];
            const auto still = [&](const auto &side, int hand) {
                return roadmaps[idx(side.arm)].motion(hand, side.before, side.before);
            };
            const int full = still(gives, gives.grasp_before), empty = still(gives, -1);
            const int full2 = still(takes, takes.grasp_after), empty2 = still(takes, -1);
            CHECK(checks.clear(full, empty2));  // before
            CHECK(checks.clear(empty, full2));  // after
            CHECK_FALSE(checks.clear(full, full2)); // two objects in one place
            ++found;
        }
    }
    CHECK(found > 0);
}

TEST_CASE("SMART does not claim a scene in which an object is to be picked up and put back") {
    for (const std::string name : {"swap", "lab"}) {
        INFO(name);
        auto scene = name == "swap" ? paperScene("swap") : Scene::load(kScenes + "/extra/lab/lab-inspection-2containers.json");
        if (name == "swap")
            scene.objects[1].goals = {scene.objects[1].start};
        const auto result = Smart(scene).solve();
        CHECK_FALSE(result.success);
        CHECK(result.failure.find("put back") != std::string::npos);
    }
}

TEST_CASE("SMART solves the setups of its paper in synchronized steps") {
    const std::string name = GENERATE("swap", "switch-2x2-00", "side-4x4-00");
    INFO(name);
    const auto scene = paperScene(name);
    const auto result = solved(scene);
    CHECK(result.smart.steps >= (name == "swap" ? 8 : name == "switch-2x2-00" ? 6 : 5));
    if (name != "switch-2x2-00") // there, only one of the arms can have a cube
        CHECK(result.smart.actions > result.smart.steps); // arms work in parallel
    // The actions of a step start together, one per arm, and no step begins before the last one ended.
    std::map<int, std::size_t> start, end;
    std::set<std::pair<int, int>> arms;
    for (const auto &a : result.actions) {
        CHECK(start.try_emplace(a.step, a.start).first->second == a.start);
        end[a.step] = std::max(end[a.step], a.end);
        CHECK(arms.insert({a.step, a.arm}).second);
        if (a.arm2 >= 0)
            CHECK(arms.insert({a.step, a.arm2}).second);
    }
    REQUIRE(static_cast<int>(start.size()) == result.smart.steps);
    for (int step = 1; step < result.smart.steps; ++step)
        CHECK(start[step] >= end[step - 1]);
    CHECK(end[result.smart.steps - 1] == result.stats.makespan);
}

TEST_CASE("SMART solves tabletop scenes of Lazy-DaSH, with meshes and approach motions") {
    const auto scene = Scene::load(kScenes + "/paper/sorting-2robots-2objects.json");
    const auto result = solved(scene);
    CHECK(result.smart.actions >= 2 * static_cast<int>(scene.objects.size()));
}

TEST_CASE("SMART reaches far for blocks whose spheres are 3 mm above the table, as in the scene builder") {
    auto scene = Scene::load(kTestScenes + "/tower-moves.json");
    for (int o = 0; o < 2; ++o) { // away from the other arm
        const auto at = [&](double x, double y) {
            return Eigen::Isometry3d(Eigen::Translation3d(o == 0 ? -x : x, y, 0.704));
        };
        scene.objects[idx(o)].start = at(1.37, -0.4);
        scene.objects[idx(o)].goals = {at(1.36, 0.28)};
    }
    solved(scene);
}

TEST_CASE("SMART with the guidance of its comparison points") {
    auto params = small();
    params.guidance = Guidance::Sequential;
    CHECK(solved(paperScene("side-4x4-00"), params).smart.steps == 12);
    params.guidance = Guidance::Greedy;
    CHECK(solved(paperScene("side-4x4-00"), params).smart.steps < 12);
    params.time_limit = 2.0;
    CHECK(Smart(paperScene("switch-2x2-00"), params).solve().failure == "time limit"); // stuck, as in the paper
}

TEST_CASE("SMART: same seed, same solution; the replay notices changes to it") {
    const auto scene = paperScene("switch-2x2-00");
    const auto result = solved(scene), again = solved(scene);
    REQUIRE(again.stats.makespan == result.stats.makespan);
    for (std::size_t r = 0; r < scene.arms.size(); ++r)
        for (std::size_t t = 0; t <= result.stats.makespan; ++t)
            REQUIRE(again.robot_paths[r][t] == result.robot_paths[r][t]);

    const auto problem = [&](const auto &change) {
        auto changed = result;
        change(changed);
        return verify(scene, {}, changed);
    };
    const auto &first = result.actions.front();
    CHECK(problem([](auto &) {}) == "");
    CHECK(problem([&](auto &r) { r.actions.erase(r.actions.begin()); }) != "");
    CHECK(problem([&](auto &r) { r.actions.pop_back(); }) != "");
    CHECK(problem([&](auto &r) { r.object_paths[0][r.stats.makespan][2] += 0.01; }) != "");
    CHECK(problem([&](auto &r) { r.robot_paths[0][first.end][0] += 0.1; }) != "");
    CHECK(problem([&](auto &r) { // the arm stays where it picked, and the object leaves without it
              auto &path = r.robot_paths[idx(first.arm)];
              for (std::size_t t = first.exchange; t <= r.stats.makespan; ++t)
                  path[t] = path[first.exchange];
          }) != "");
    CHECK(problem([](auto &r) { r.success = false; }) != "");
}

TEST_CASE("SMART: going on after the first solution makes it better, or keeps it") {
    const auto scene = paperScene("switch-2x2-00");
    auto params = small();
    params.improve = true;
    params.time_limit = 3.0;
    const auto result = solved(scene, params);
    CHECK(result.stats.makespan < result.smart.first_makespan);
    CHECK(result.smart.first_makespan == solved(scene).stats.makespan);
}

TEST_CASE("SMART: results have the format of the runner and the viewers") {
    const auto scene = paperScene("switch-2x2-00");
    const auto result = solved(scene);
    const auto stats = nlohmann::json::parse(statsJson(result));
    for (const char *key : {"success", "planning_time", "makespan"})
        CHECK(stats.contains(key));
    const auto doc = nlohmann::json::parse(resultJson(scene, result, 4));
    CHECK(doc["robots"].size() == scene.arms.size() + scene.objects.size());
    const auto &run = doc["lazydash"];
    CHECK(run["stats"] == stats);
    CHECK(run["task_plan"].size() == result.actions.size());
    int stages = 0;
    for (const auto &entry : run["timeline"]) {
        CHECK(entry["end"].get<std::size_t>() <= result.stats.makespan);
        stages += entry["kind"] == "stage";
    }
    CHECK(stages > 0);
}
