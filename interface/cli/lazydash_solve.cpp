// Solve a scene; print JSON statistics, and with --out write a CoMotion viewer result.
// Exit code: 0 solved, 1 not solved, 2 wrong arguments or files.
#include "cli.h"

#include "core/Scene.h"
#include "core/robot/Capabilities.h"
#include "json/ResultJson.h"
#include "json/SceneJson.h"
#include "lazydash/LazyDash.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/query/TaskHeuristic.h"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void printUsage(std::ostream &out) {
    const lazydash::LazyDashParams p;
    out << "usage: lazydash_solve <scene.json> [options]\n"
        << "  --out FILE            write the result for the viewers\n"
        << "  --stride K            keep every K-th timestep in that file (1)\n"
        << "  --seed N              random seed (" << p.seed << ")\n"
        << "  --time-limit S        seconds for the whole run (" << p.time_limit << ")\n"
        << "  --log                 print the conflicts and constraints after the run\n"
        << "  --verbose             print progress during the run\n"
        << "  --stage-time S        task plan: estimated seconds per transition (" << p.durations.stage_time << ")\n"
        << "  --detour F            task plan: estimated seconds per radian (" << p.durations.detour << ")\n"
        << "  --rrt-time S          seconds per RRT query (" << p.roadmap.rrt_time << ")\n"
        << "  --roadmap-samples N   samples in a new roadmap (" << p.roadmap.initial_samples << ")\n";
}

/// Name the objects that no sequence of picks, handovers and places brings to a goal. Only if the planner found
/// no more task plans (`exhausted`) does this take the resting places into account that it had added halfway.
void printUnreachable(const std::string &scene_path, const lazydash::Scene &scene, bool exhausted) {
    const lazydash::Capabilities caps(scene, scene.makeArms());
    const auto hg = lazydash::TaskHypergraph::build(caps);
    const lazydash::TaskHeuristic h(hg);
    const auto graspable = [&](const Eigen::Isometry3d &pose) {
        for (int r = 0; r < caps.numRobots(); ++r)
            for (int g = 0; g < caps.numGrasps(); ++g)
                if (caps.canHold(r, g, pose))
                    return true;
        return false;
    };
    bool any = false;
    for (int o = 0; o < hg.numObjects(); ++o) {
        if (h(hg.startElement(o)) < lazydash::TaskHeuristic::kInfinity)
            continue;
        const auto &object = scene.objects[static_cast<std::size_t>(o)];
        bool goal = false;
        for (const auto &pose : object.goals)
            goal = goal || graspable(pose);
        const char *reason = !graspable(object.start) ? "no arm can grasp it at its start"
                             : !goal                  ? "no arm can place it at a goal"
                             : exhausted ? "no handovers and resting places lead from its start to a goal"
                                         : nullptr;
        if (!reason)
            continue;
        any = true;
        std::cerr << object.name << ": " << reason << "\n";
    }
    if (any)
        std::cerr << "for each arm's reach and grasps: check_scene " << scene_path << "\n";
}

int run(int argc, char **argv) {
    std::string scene_path, out;
    lazydash::LazyDashParams params;
    int stride = 1;
    bool log = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const auto next = [&]() -> std::string {
            if (i + 1 >= argc)
                throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--help" || a == "-h") {
            printUsage(std::cout);
            return 0;
        } else if (a == "--out")
            out = next();
        else if (a == "--stride")
            stride = cli::number<int>(a, next());
        else if (a == "--seed")
            params.seed = cli::number<std::uint64_t>(a, next());
        else if (a == "--time-limit")
            params.time_limit = cli::number<double>(a, next());
        else if (a == "--log")
            log = true;
        else if (a == "--verbose")
            params.verbose = true;
        else if (a == "--stage-time")
            params.durations.stage_time = cli::number<double>(a, next());
        else if (a == "--detour")
            params.durations.detour = cli::number<double>(a, next());
        else if (a == "--rrt-time")
            params.roadmap.rrt_time = cli::number<double>(a, next());
        else if (a == "--roadmap-samples")
            params.roadmap.initial_samples = cli::number<int>(a, next());
        else if (a.starts_with("-") || !scene_path.empty())
            throw std::runtime_error("unknown argument " + a + " (see --help)");
        else
            scene_path = a;
    }
    if (scene_path.empty()) {
        printUsage(std::cerr);
        return 2;
    }
    const auto scene = lazydash::loadScene(scene_path);
    if (!out.empty())
        cli::openOutput(out);
    lazydash::LazyDash planner(scene, params);
    const auto result = planner.solve();
    if (log)
        for (const auto &line : result.log)
            std::cerr << line << "\n";
    std::cout << lazydash::statsJson(result) << std::endl;
    if (!result.success)
        printUnreachable(scene_path, scene, result.failure == "H_T exhausted under C_T");
    if (!out.empty())
        cli::writeOutput(out, lazydash::resultJson(scene, result, stride));
    return result.success ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << "lazydash_solve: " << e.what() << "\n";
        return 2;
    }
}
