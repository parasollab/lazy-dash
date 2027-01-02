// The timed schedule under D, layer 4, and the whole planning loop.
#include "core/Scene.h"
#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "core/robot/Capabilities.h"
#include "json/SceneJson.h"
#include "lazydash/LazyDash.h"
#include "lazydash/conflict/MotionConflictResolution.h"
#include "lazydash/conflict/TaskConflictDetection.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/query/MotionQuery.h"
#include "lazydash/query/TaskHeuristic.h"
#include "lazydash/query/TaskQuery.h"
#include "lazydash/schedule/TimedSchedule.h"
#include "lazydash/transition/TransitionSampler.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <string>
#include <utility>

using namespace lazydash;

namespace {

const auto kScenes = std::filesystem::path(LAZYDASH_SCENES);
const auto kTestScenes = std::filesystem::path(LAZYDASH_TEST_SCENES);

bool same(const std::vector<double> &a, const std::vector<double> &b, double tol = 1e-6) {
    for (std::size_t i = 0; i < a.size(); ++i)
        if (std::abs(a[i] - b[i]) > tol)
            return false;
    return true;
}

struct Optimistic {
    Scene scene;
    BodyModels models;
    Capabilities caps;
    TaskHypergraph hg;
    TaskHeuristic h;
    TransitionDuration durations;
    MeshVerifier mesh;
    TransitionSampler sampler;
    TaskConflictDetection layer2;
    MotionQuery layer3;
    TaskSchedule st;
    MotionSchedule sm;

    explicit Optimistic(const std::string &file)
        : scene(loadScene((kScenes / file).string())), models(scene), caps(scene, scene.makeArms()),
          hg(TaskHypergraph::build(caps)), h(hg), durations(caps, hg), mesh(scene), sampler(hg, caps, models, mesh, 1),
          layer2(hg, sampler, models), layer3(hg, models, mesh) {
        TaskQuery search(hg, h, durations);
        st = *search.query({});
        const auto l2 = layer2.run(st);
        REQUIRE(l2.valid());
        auto l3 = layer3.plan(st, l2, {});
        REQUIRE(l3.schedule.has_value());
        sm = *l3.schedule;
    }
};

/// Two arms too far apart for a handover. They can pass a block on where both reach, on the table.
Scene farApart() {
    auto scene = loadScene((kTestScenes / "tower-moves.json").string());
    scene.arms[0].base.position.x() = -0.82;
    scene.arms[1].base.position.x() = 0.82;
    scene.placement_regions.clear();
    return scene;
}

} // namespace

TEST_CASE("The timed schedule respects D: order per arm and handover barriers") {
    Optimistic o("paper/sorting-4robots-4objects.json");
    TimedSchedule ts(o.sm, o.st, o.hg, o.models);
    const auto &segs = ts.segments();
    for (const auto &list : ts.byRobot())
        for (std::size_t k = 1; k < list.size(); ++k)
            CHECK(segs[static_cast<std::size_t>(list[k])].start >= segs[static_cast<std::size_t>(list[k - 1])].end());
    int handovers = 0;
    for (std::size_t s = 0; s < o.st.steps.size(); ++s) {
        const auto &t = o.hg.graph().arc(o.st.steps[s].arc).data;
        if (t.type != TransitionType::Handover)
            continue;
        ++handovers;
        int approach = -1, backoff = -1;
        for (std::size_t i = 0; i < segs.size(); ++i)
            if (segs[i].seg.kind == MotionSegment::Kind::Stage && segs[i].seg.step == static_cast<int>(s))
                (segs[i].seg.stage == 0 ? approach : backoff) = static_cast<int>(i);
        REQUIRE(approach >= 0);
        REQUIRE(backoff >= 0);
        const auto &A = segs[static_cast<std::size_t>(approach)];
        const auto &B = segs[static_cast<std::size_t>(backoff)];
        // The giver holds still at the exchange while the receiver approaches.
        CHECK(ts.segmentAt(t.robot, A.start) < 0);
        CHECK(same(ts.robotConfigAt(t.robot, A.start), B.path.front()));
        CHECK(B.start >= A.end());
        // The object passes from the giver to the receiver when the receiver closes.
        CHECK(ts.objectAt(t.object, A.end() - 1).robot == t.robot);
        CHECK(ts.objectAt(t.object, A.end()).robot == t.robot2);
    }
    CHECK(handovers > 0);
    // Every object ends at a goal, at rest.
    for (int obj = 0; obj < ts.numObjects(); ++obj) {
        const auto end = ts.objectAt(obj, ts.makespan());
        CHECK_FALSE(end.carried);
        CHECK(end.element == o.hg.goalElement(obj));
    }
    // A delay re-times every dependent segment.
    const std::size_t before = ts.makespan();
    ts.segments()[1].delay += 100;
    ts.retime();
    CHECK(ts.makespan() >= before);
    CHECK(ts.makespan() <= before + 100);

    // An ordering of C_f (TaskStep::after) between steps of different arms
    // is part of D: the later step's segments start after the earlier's end.
    int j = -1, k = -1;
    for (std::size_t s = 1; s + 1 < o.st.steps.size() && k < 0; ++s) {
        const int r = o.hg.graph().arc(o.st.steps[s].arc).data.robot;
        if (j < 0)
            j = static_cast<int>(s);
        else if (r != o.hg.graph().arc(o.st.steps[static_cast<std::size_t>(j)].arc).data.robot)
            k = static_cast<int>(s);
    }
    REQUIRE(k > j);
    TaskSchedule ordered = o.st;
    ordered.steps[static_cast<std::size_t>(k)].after.push_back(j);
    TimedSchedule tso(o.sm, ordered, o.hg, o.models);
    std::size_t end_j = 0;
    for (const auto &s : tso.segments())
        if (s.seg.step == j)
            end_j = std::max(end_j, s.end());
    int checked = 0;
    for (const auto &s : tso.segments())
        if (s.seg.step == k) {
            CHECK(s.start >= end_j);
            ++checked;
        }
    CHECK(checked > 0);
}

TEST_CASE("An arm picks up an object only after the other arm has put it down") {
    const auto scene = loadScene((kTestScenes / "cross-arm-pick.json").string());
    int crossed = 0;
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
        INFO("seed " << seed);
        LazyDashParams params;
        params.seed = seed;
        const auto result = LazyDash(scene, params).solve();
        REQUIRE(result.success);
        for (const auto &place : result.timeline)
            for (const auto &pick : result.timeline)
                if (place.action == "place" && pick.action == "pick" && pick.object == place.object &&
                    pick.robot != place.robot && pick.step > place.step) {
                    ++crossed;
                    CHECK(pick.start >= place.end);
                }
    }
    CHECK(crossed > 0);
}

TEST_CASE("A tower that keeps its order is moved by putting the upper block aside") {
    // The upper block blocks the pick of the lower one from its start and the place from its goal.
    // Neither arm can hold it meanwhile: each reaches one of the towers, and handovers take both.
    auto scene = loadScene((kTestScenes / "tower-moves.json").string());
    for (const bool spots : {true, false}) { // on a parking spot of the scene, or anywhere on the table
        if (!spots)
            scene.placement_regions.clear();
        for (std::uint64_t seed = 1; seed <= 3; ++seed) {
            INFO("spots " << spots << ", seed " << seed);
            LazyDashParams params;
            params.seed = seed;
            const auto result = LazyDash(scene, params).solve();
            REQUIRE(result.success);
            CHECK(result.stats.move_outs > 0);
        }
    }
    LazyDashParams params;
    params.max_move_outs = 0; // it may not be put aside: no plan, and no search until the time limit
    const auto result = LazyDash(scene, params).solve();
    CHECK_FALSE(result.success);
    CHECK(result.failure == "H_T exhausted under C_T");
}

TEST_CASE("Two arms build one tower, each bringing a block from its own side") {
    // The arm that places the lower block stops in the way of the other one. That holds after this
    // place only: the plans in which the arm does something else next, or is not there yet, stay open.
    auto scene = loadScene((kTestScenes / "tower-moves.json").string());
    const auto at = [](double x, double y, double z) {
        return Eigen::Isometry3d(Eigen::Translation3d(x, y, z));
    };
    scene.objects[0].start = at(-0.7, 0.45, 0.704);
    scene.objects[0].goals = {at(0.0, 0.05, 0.704)};
    scene.objects[1].start = at(0.7, 0.45, 0.704);
    scene.objects[1].goals = {at(0.0, 0.05, 0.742)};
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        INFO("seed " << seed);
        LazyDashParams params;
        params.seed = seed;
        CHECK(LazyDash(scene, params).solve().success);
    }
}

TEST_CASE("A block is put down halfway, and the arm that did it makes way for the other one") {
    auto scene = farApart();
    scene.objects.resize(1);
    int aside = 0;
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        INFO("seed " << seed);
        LazyDashParams params;
        params.seed = seed;
        params.time_limit = 60;
        const auto result = LazyDash(scene, params).solve();
        REQUIRE(result.success);
        CHECK(result.stats.move_outs > 0);
        for (const auto &e : result.timeline)
            if (e.action == "step aside") {
                ++aside;
                CHECK(e.object == -1);
                CHECK_FALSE(e.holding);
            }
    }
    CHECK(aside > 0);
    scene.objects[0].goals = {Eigen::Isometry3d(Eigen::Translation3d(0.82, 0.05, 0.704))}; // at the foot of an arm
    CHECK(LazyDash(scene).solve().failure == "H_T exhausted under C_T");
}

TEST_CASE("A task query that has used up its budget enlarges H_T, as a failed one does") {
    // Four blocks cross. The arm that has put down the last one is in the way and has nothing else to do:
    // the proof takes more than 10 000 expansions, a plan in which it can step aside few.
    auto scene = farApart();
    const ObjectSpec block = scene.objects[0];
    scene.objects.clear();
    for (const auto &[x, y] : {std::pair{0.9, 0.45}, {0.6, 0.5}, {0.9, -0.45}, {0.6, -0.5}}) {
        scene.objects.push_back(block);
        scene.objects.back().name = "block_" + std::to_string(scene.objects.size());
        scene.objects.back().start = Eigen::Translation3d(-x, y, 0.704);
        scene.objects.back().goals = {Eigen::Isometry3d(Eigen::Translation3d(x, y, 0.704))};
    }
    LazyDashParams params;
    params.task.max_expansions = 1000;
    params.time_limit = 60;
    const auto result = LazyDash(scene, params).solve();
    REQUIRE(result.success);
    CHECK(result.stats.hte_expansions < 5000);
}

TEST_CASE("After a change the conflict scan may resume where the schedule changed") {
    Optimistic o("paper/sorting-4robots-4objects.json");
    TimedSchedule before(o.sm, o.st, o.hg, o.models);
    MotionConflictResolution layer4(o.hg, o.st, o.models, o.mesh);
    const auto clean = layer4.resolve(before).clean;
    CHECK(before.sameUntil(before) > before.makespan());
    int found = 0;
    for (std::size_t i = 0; i < before.segments().size(); ++i) {
        INFO("segment " << i);
        auto after = before;
        after.segments()[i].delay += 150;
        after.retime();
        const auto same_until = after.sameUntil(before);
        CHECK(same_until == before.segments()[i].start);
        for (int r = 0; r < before.numRobots(); ++r)
            for (std::size_t t = 0; t <= same_until; t += 50)
                CHECK(same(after.robotConfigAt(r, t), before.robotConfigAt(r, t)));
        const auto all = layer4.firstConflict(after, false);
        const auto rest = layer4.firstConflict(after, false, std::min(clean.spheres, same_until));
        REQUIRE(all.has_value() == rest.has_value());
        if (all) {
            ++found;
            CHECK(all->t == rest->t);
            CHECK(all->arm_a == rest->arm_a);
            CHECK(all->arm_b == rest->arm_b);
            CHECK(all->object == rest->object);
        }
    }
    CHECK(found > 0);
}

TEST_CASE("Layer 4 resolves the optimistic schedule into a valid one, or feeds back") {
    Optimistic o("paper/sorting-4robots-4objects.json");
    TimedSchedule ts(o.sm, o.st, o.hg, o.models);
    MotionConflictResolution layer4(o.hg, o.st, o.models, o.mesh);
    const auto r = layer4.resolve(ts);
    WARN("layer 4: valid " << r.valid << ", h-h " << r.hh << ", h-v " << r.hv << ", waits " << r.timing_fixes
         << ", ARC " << r.arc_repairs << ", mesh conflicts " << r.mesh_conflicts << ", C_M " << r.cm.size()
         << ", C_T " << r.ct.size() << ", " << r.seconds << " s");
    CHECK((r.valid || !r.cm.empty() || !r.ct.empty()));
    if (r.valid) {
        CHECK_FALSE(layer4.firstConflict(ts, false).has_value());
        CHECK_FALSE(layer4.firstConflict(ts, true).has_value());
    }
}

TEST_CASE("Lazy-DaSH solves small scenes end to end, verified on meshes") {
    for (const auto &path : {kScenes / "paper" / "sorting-4robots-4objects.json",
                             kTestScenes / "sorting-4robots-4objects-s0.json", kTestScenes / "wall-2walls-4objects-s0.json"}) {
        const auto file = path.filename().string();
        INFO(file);
        const auto scene = loadScene(path.string());
        LazyDashParams params;
        params.time_limit = 600;
        LazyDash planner(scene, params);
        const auto result = planner.solve();
        const auto &s = result.stats;
        std::string log;
        for (std::size_t i = 0; i < result.log.size() && i < 40; ++i)
            log += "  " + result.log[i] + "\n";
        WARN(file << ": success " << result.success << " (" << result.failure << "), makespan "
             << s.makespan << ", outer " << s.outer_iterations << ", inner " << s.inner_iterations
             << ", C_T " << s.task_constraints << ", C_M " << s.motion_constraints << ", h-h " << s.hh
             << ", h-v " << s.hv << ", waits " << s.timing_fixes << ", ARC " << s.arc_repairs
             << ", mesh conflicts " << s.mesh_conflicts << "\n  H_T " << s.ht_vertices << "/" << s.ht_arcs
             << ", H_M " << s.hm_vertices << "/" << s.hm_arcs << ", roadmap vertices " << s.roadmap_vertices
             << "\n  clocks: construction " << s.task_construction << " s task, " << s.motion_construction
             << " s motion, query " << s.task_query << " s task, " << s.motion_query << " s motion, task conflicts "
             << s.task_conflicts << " s, resolution " << s.conflict_resolution << " s (" << s.scene_checks
             << " s of it against the scene), total " << s.total << " s\n" << log);
        REQUIRE(result.success);
        // No time counts twice, and collision checks do not count as motion query.
        CHECK(s.task_construction + s.motion_construction + s.task_query + s.motion_query + s.task_conflicts +
                  s.conflict_resolution <= s.total);
        CHECK(s.motion_query > 0.0);
        CHECK(s.motion_query < s.scene_checks);
        CHECK(s.scene_checks < s.conflict_resolution);
        // The arms' paths once more on meshes, all at once. Hands may touch: they hand blocks over.
        const MeshVerifier mesh(scene);
        const BodyModels models(scene);
        std::vector<const comotion::RobotModel *> arms;
        for (int a = 0; a < models.numRobots(); ++a) {
            for (int b = 0; b < models.numRobots(); ++b)
                if (a != b)
                    allowExchangeContact(*models.armMesh(a), models.graspSet(a).grasp(0), *models.armMesh(b),
                                         models.graspSet(b).grasp(0));
            arms.push_back(models.armMesh(a).get());
        }
        CHECK_FALSE(mesh.checker().findFirstCompositePathConflict(result.robot_paths, arms, {}).has_value());
        for (const auto &path : result.robot_paths)
            CHECK(path.arrival_timestep() == s.makespan);
        for (std::size_t o = 0; o < result.object_paths.size(); ++o) {
            const auto &end = result.object_paths[o].back();
            bool at_goal = false;
            for (const auto &g : scene.objects[o].goals)
                at_goal = at_goal || (g.translation() - Eigen::Vector3d(end[0], end[1], end[2])).norm() < 1e-6;
            CHECK(at_goal);
        }
    }
}
