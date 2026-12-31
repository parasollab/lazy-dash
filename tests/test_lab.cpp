// Lab inspection: 3-axis gantries, and lids that must be parked while a tool inspects
// what they cover. It uses the planner's ordinary picks, places and move-outs.
#include "lazydash/planning/LazyDash.h"
#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/UrIk.h"
#include "lazydash/scene/Scene.h"
#include "lazydash/task/Capabilities.h"

#include "comotion/collision/CollisionChecker.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <tuple>
#include <vector>

using namespace lazydash;
using Catch::Matchers::WithinAbs;
using comotion::CollisionChecker;

namespace {

Scene lab(int containers) {
    return Scene::load((std::filesystem::path(LAZYDASH_RESOURCE_DIR) / "scenes" / "extra" / "lab" /
                        ("lab-inspection-" + std::to_string(containers) + "containers.json")).string());
}

Eigen::Vector3d point(const std::vector<double> &p) { return {p[0], p[1], p[2]}; }

// Objects come in pairs: lid k is object 2k, the specimen it covers 2k + 1.
bool isLid(std::size_t object) { return object % 2 == 0; }

// The sanitization zone is a set of spots; without them, the whole deck.
bool inZone(const Scene &scene, const Eigen::Vector3d &p) {
    if (scene.placement_regions.empty())
        return std::abs(p.z() - 0.038 / 2) < 1e-6;
    return std::any_of(scene.placement_regions.begin(), scene.placement_regions.end(), [&](const auto &spot) {
        return (p.array() >= spot.min.array() - 1e-6).all() && (p.array() <= spot.max.array() + 1e-6).all();
    });
}

} // namespace

TEST_CASE("Gantry IK inverts the model's FK for both base orientations") {
    const auto scene = lab(2);
    const auto arms = scene.makeArms();
    REQUIRE(arms.size() == 2);
    const std::vector<double> q{0.4, -0.2, 0.15};
    for (std::size_t r = 0; r < arms.size(); ++r) {
        UrIk ik(arms[r]);
        ik.setJointLimits(scene.arms[r].lower, scene.arms[r].upper);
        // At joint values (x, y, z) the grasp centre, 0.15 m below the flange, is at (x, y, z).
        const double side = r == 0 ? 1.0 : -1.0;
        const Eigen::Vector3d grasp = ik.linkPose(q, "flange") * Eigen::Vector3d(0.15, 0.0, 0.0);
        CHECK((grasp - Eigen::Vector3d(side * (q[0] - 0.55), side * q[1], q[2])).norm() < 1e-9);
        for (const char *link : {"flange", "robotiq_hande_base_link", "inspection_tip"}) {
            const auto target = ik.linkPose(q, link);
            const auto found = ik.solve(target, link);
            REQUIRE(found.size() == 1);
            for (std::size_t i = 0; i < 3; ++i)
                CHECK_THAT(found[0][i], WithinAbs(q[i], 1e-9));
            // No rotation axis: no solution for a turned target. Nor for one out of the limits.
            CHECK(ik.solve(target * Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()), link).empty());
            Eigen::Isometry3d high = target;
            high.translation().z() += 0.2;
            CHECK(ik.solve(high, link).empty());
        }
    }
}

TEST_CASE("Lab inspection: the gripper takes only lids, only the tool reaches specimens, each gantry has its own containers") {
    const auto scene = lab(6);
    const Capabilities caps(scene, scene.makeArms());
    REQUIRE(scene.placement_regions.size() >= scene.objects.size() / 2); // a spot for every lid
    for (std::size_t o = 0; o < scene.objects.size(); ++o) {
        const auto &object = scene.objects[o];
        CHECK((object.goals.at(0).translation() - object.start.translation()).norm() < 1e-9); // ends where it starts
        for (int r = 0; r < 2; ++r) {
            const bool own = (object.start.translation().x() < 0) == (r == 0);
            bool gripper = false, tool = false;
            std::vector<bool> parks(scene.placement_regions.size(), false);
            for (int g = 0; g < caps.numGrasps(); ++g) {
                const bool with_tool = scene.grasps[static_cast<std::size_t>(g)].link == "inspection_tip";
                (with_tool ? tool : gripper) |= caps.canHold(r, g, object.start);
                for (std::size_t s = 0; s < parks.size(); ++s) {
                    const auto &spot = scene.placement_regions[s];
                    const bool here = caps.canHold(r, g, poseFromRpy(spot.min, Eigen::Vector3d::Zero())) &&
                                      caps.canHold(r, g, poseFromRpy(spot.max, Eigen::Vector3d::Zero()));
                    CHECK_FALSE((here && with_tool)); // the tool cannot park anything
                    parks[s] = parks[s] || here;
                }
            }
            CHECK(gripper == (own && isLid(o)));
            CHECK((tool || !own || isLid(o)));
            CHECK((own || !tool));
            CHECK(std::all_of(parks.begin(), parks.end(), [](bool p) { return p; })); // both share the whole zone
        }
    }
}

TEST_CASE("Lab inspection: a lid fits on any spot next to parked lids, with the fingers open") {
    // The planner sees a lid as the sphere inside it, so the spots have to keep the real shapes apart.
    const auto scene = lab(6);
    const double lid = 0.038 / 2, finger_x = 0.024, finger_y = 0.05; // half sizes
    const auto &spots = scene.placement_regions;
    for (std::size_t a = 0; a < spots.size(); ++a) {
        CHECK((spots[a].max - spots[a].min).maxCoeff() < lid); // room for one lid only
        for (std::size_t b = a + 1; b < spots.size(); ++b) {
            const Eigen::Vector3d gap = (spots[a].min - spots[b].max).cwiseMax(spots[b].min - spots[a].max);
            CHECK((gap.x() > finger_x + lid || gap.y() > finger_y + lid));
        }
    }
}

TEST_CASE("Lab inspection: every specimen is inspected while its lid is parked, and every lid goes back") {
    // The last one without the scene's parking spots: anywhere on the deck.
    for (const auto &[containers, seed, spots] :
         {std::tuple{2, 1, true}, {4, 1, true}, {6, 1, true}, {6, 2, true}, {4, 1, false}}) {
        INFO(containers << " containers, seed " << seed << ", spots " << spots);
        auto scene = lab(containers);
        if (!spots)
            scene.placement_regions.clear();
        LazyDashParams params;
        params.seed = static_cast<std::uint64_t>(seed);
        params.time_limit = 60;
        const auto result = LazyDash(scene, params).solve();
        REQUIRE(result.success);
        CHECK(result.stats.move_outs == containers);
        CHECK(result.task_plan.size() == 6u * static_cast<std::size_t>(containers) + 2u); // plus source and sink

        const std::size_t T = result.stats.makespan;
        const auto at = [&](std::size_t o, std::size_t t) { return point(result.object_paths[o][t]); };
        const auto home = [&](std::size_t o, std::size_t t) {
            return (at(o, t) - scene.objects[o].start.translation()).norm() < 1e-6;
        };
        for (std::size_t o = 0; o < scene.objects.size(); ++o) {
            CHECK(home(o, T));
            bool moved = false;
            for (std::size_t t = 1; t <= T; ++t) {
                // No jump from hand to hand: 1 m/s at 128 steps/s, with waypoint times rounded to whole steps.
                REQUIRE((at(o, t) - at(o, t - 1)).cwiseAbs().maxCoeff() < 2.0 / 128);
                moved = moved || !home(o, t);
                if (isLid(o) || home(o, t))
                    continue;
                REQUIRE(inZone(scene, at(o - 1, t)));
            }
            CHECK(moved);
        }
        // Lids and specimens never overlap: the planner itself sees only a sphere inside each cube.
        std::size_t overlaps = 0;
        for (std::size_t t = 0; t <= T; ++t)
            for (std::size_t a = 0; a < scene.objects.size(); ++a)
                for (std::size_t b = a + 1; b < scene.objects.size(); ++b)
                    overlaps += (at(a, t) - at(b, t)).cwiseAbs().maxCoeff() < 0.038 - 1e-6;
        CHECK(overlaps == 0);
        // The two gantries never touch (exact shapes), at every timestep.
        const BodyModels models(scene);
        const CollisionChecker exact(CollisionChecker::Backend::Fcl);
        for (std::size_t t = 0; t <= T; ++t)
            REQUIRE(exact.isValidPair(*models.armMesh(0), result.robot_paths[0][t], *models.armMesh(1),
                                      result.robot_paths[1][t]));
    }
}
