// Solve a scene with SMART, the baseline of Lazy-DaSH; print JSON statistics, and with
// --out write a CoMotion viewer result. Every solution is replayed and checked.
// Exit code: 0 solved, 1 not solved, 2 wrong arguments or files.
#include "cli.h"

#include "lazydash/scene/Scene.h"
#include "lazydash/smart/Smart.h"
#include "lazydash/smart/SmartJson.h"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void printUsage(std::ostream &out) {
    const lazydash::smart::SmartParams p;
    out << "usage: smart_solve <scene.json> [options]\n"
        << "  --out FILE            write the result for the viewers\n"
        << "  --stride K            keep every K-th timestep in that file (1)\n"
        << "  --seed N              random seed (" << p.seed << ")\n"
        << "  --time-limit S        seconds of CPU time for the whole run (" << p.time_limit << ")\n"
        << "  --improve             improve the first solution until the time limit\n"
        << "  --guidance NAME       smart, or a comparison point of the paper: sequential, greedy\n"
        << "  --roadmap-samples N   samples in the roadmap of an arm (" << p.roadmap.samples << ")\n"
        << "  --transitions N       samples per pick, place or handover (" << p.transition_samples << ")\n"
        << "  --goal-bias P         fraction of the expansions of a mode with the fewest steps left ("
        << p.goal_bias << ")\n"
        << "  --log                 print the actions that were ruled out\n"
        << "  --verbose             print the solutions as they are found\n";
}

lazydash::smart::Guidance guidance(const std::string &name) {
    using lazydash::smart::Guidance;
    if (name == "smart")
        return Guidance::Smart;
    if (name == "sequential")
        return Guidance::Sequential;
    if (name == "greedy")
        return Guidance::Greedy;
    throw std::runtime_error("--guidance is smart, sequential or greedy, not '" + name + "'");
}

int run(int argc, char **argv) {
    std::string scene_path, out;
    lazydash::smart::SmartParams params;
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
        else if (a == "--improve")
            params.improve = true;
        else if (a == "--log")
            log = true;
        else if (a == "--verbose")
            params.verbose = true;
        else if (a == "--guidance")
            params.guidance = guidance(next());
        else if (a == "--roadmap-samples")
            params.roadmap.samples = cli::number<int>(a, next());
        else if (a == "--transitions")
            params.transition_samples = cli::number<int>(a, next());
        else if (a == "--goal-bias")
            params.goal_bias = cli::number<double>(a, next());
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
    if (!out.empty())
        cli::openOutput(out);
    const auto result = lazydash::smart::Smart(scene, params).solve();
    if (log)
        for (const auto &line : result.log)
            std::cerr << line << "\n";
    std::cout << lazydash::smart::statsJson(result) << std::endl;
    if (!out.empty())
        cli::writeOutput(out, lazydash::smart::resultJson(scene, result, stride));
    return result.success ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << "smart_solve: " << e.what() << "\n";
        return 2;
    }
}
