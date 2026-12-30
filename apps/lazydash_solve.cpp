// Solve a scene; print JSON statistics, and with --out write a CoMotion viewer result.
// Exit code: 0 solved, 1 not solved, 2 wrong arguments or files.
#include "lazydash/planning/LazyDash.h"
#include "lazydash/planning/ResultJson.h"
#include "lazydash/scene/Scene.h"
#include "lazydash/task/Capabilities.h"
#include "lazydash/task/Heuristic.h"
#include "lazydash/task/TaskHypergraph.h"

#include <charconv>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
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

/// The whole of `text` as a number.
template <class T> T number(const std::string &option, const std::string &text) {
    T value{};
    const char *const last = text.data() + text.size();
    const auto [end, error] = std::from_chars(text.data(), last, value);
    if (error != std::errc{} || end != last)
        throw std::runtime_error(option + " needs a number, got '" + text + "'");
    return value;
}

/// Name the objects that no sequence of picks, handovers and places brings to a goal.
void printUnreachable(const std::string &scene_path, const lazydash::Scene &scene) {
    const lazydash::Capabilities caps(scene, scene.makeArms());
    const auto hg = lazydash::TaskHypergraph::build(caps);
    const lazydash::Heuristic h(hg);
    const auto graspable = [&](const Eigen::Isometry3d &pose) {
        for (int r = 0; r < caps.numRobots(); ++r)
            for (int g = 0; g < caps.numGrasps(); ++g)
                if (caps.canHold(r, g, pose))
                    return true;
        return false;
    };
    bool any = false;
    for (int o = 0; o < hg.numObjects(); ++o) {
        if (h(hg.startElement(o)) < lazydash::Heuristic::kInfinity)
            continue;
        any = true;
        const auto &object = scene.objects[static_cast<std::size_t>(o)];
        bool goal = false;
        for (const auto &pose : object.goals)
            goal = goal || graspable(pose);
        std::cerr << object.name << ": "
                  << (!graspable(object.start) ? "no arm can grasp it at its start"
                      : !goal                  ? "no arm can place it at a goal"
                                               : "no handovers lead from its start to a goal")
                  << "\n";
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
            stride = number<int>(a, next());
        else if (a == "--seed")
            params.seed = number<std::uint64_t>(a, next());
        else if (a == "--time-limit")
            params.time_limit = number<double>(a, next());
        else if (a == "--log")
            log = true;
        else if (a == "--verbose")
            params.verbose = true;
        else if (a == "--stage-time")
            params.durations.stage_time = number<double>(a, next());
        else if (a == "--detour")
            params.durations.detour = number<double>(a, next());
        else if (a == "--rrt-time")
            params.roadmap.rrt_time = number<double>(a, next());
        else if (a == "--roadmap-samples")
            params.roadmap.initial_samples = number<int>(a, next());
        else if (a.starts_with("-") || !scene_path.empty())
            throw std::runtime_error("unknown argument " + a + " (see --help)");
        else
            scene_path = a;
    }
    if (scene_path.empty()) {
        printUsage(std::cerr);
        return 2;
    }
    const auto scene = lazydash::Scene::load(scene_path);
    if (!out.empty()) { // fail now, not after a long run
        const auto folder = std::filesystem::path(out).parent_path();
        if (!folder.empty())
            std::filesystem::create_directories(folder);
        if (!std::ofstream(out, std::ios::app))
            throw std::runtime_error("cannot write " + out);
    }
    lazydash::LazyDash planner(scene, params);
    const auto result = planner.solve();
    if (log)
        for (const auto &line : result.log)
            std::cerr << line << "\n";
    std::cout << lazydash::statsJson(result) << std::endl;
    if (!result.success)
        printUnreachable(scene_path, scene);
    if (!out.empty()) { // the viewer serves the repository root, where it finds the robots' URDFs
        std::ofstream file(out);
        file << lazydash::resultJson(scene, result, "", stride);
        if (!file.flush())
            throw std::runtime_error("cannot write " + out);
    }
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
