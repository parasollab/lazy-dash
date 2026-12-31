// Solve a scene with DaSH, the baseline of Lazy-DaSH; print JSON statistics, and with --out
// write a result for the viewers. Exit code: 0 solved, 1 not solved, 2 wrong arguments or files.
#include "cli.h"

#include "lazydash/dash/Dash.h"
#include "lazydash/dash/DashJson.h"
#include "lazydash/scene/Scene.h"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void printUsage(std::ostream &out) {
    const lazydash::dash::DashParams p;
    out << "usage: dash_solve <scene.json> [options]\n"
        << "  --greedy              Greedy-MM-DaSH: first solution of the greedy query\n"
        << "                        (default MM-DaSH: Next-Best Search, optimal for the representation)\n"
        << "  --single-attempt      with --greedy: the representation grows after one failed task plan, as the\n"
        << "                        paper's text says (default: further plans first, like the authors' code)\n"
        << "  --out FILE            write the result for the viewers\n"
        << "  --stride K            keep every K-th timestep in that file (1)\n"
        << "  --seed N              random seed (" << p.seed << ")\n"
        << "  --time-limit S        seconds for the whole run (" << p.time_limit << ")\n"
        << "  --roadmap-samples N   samples per roadmap and round (" << p.representation.roadmap_samples << ")\n"
        << "  --move-outs N         random poses for putting an object down in between, per object and round\n"
        << "                        after the first; only in the scene's placement regions ("
        << p.representation.move_outs << ")\n"
        << "  --query-memory G      GB that a task query may take; the run fails beyond (" << p.query_memory << ")\n"
        << "  --cbs-nodes N         conflict resolution gives up on a task plan after N nodes, and after N\n"
        << "                        more each time it did; 0: never (" << p.cbs.max_nodes << ")\n"
        << "  --margin              also keep bodies as far apart as Lazy-DaSH does (planning_padding)\n"
        << "  --paper-durations     moves with a block take as long as in the paper's runs, where the block's\n"
        << "                        travel and turning count too (default: only the joints, as in Lazy-DaSH)\n"
        << "  --log                 print the task plans and constraints after the run\n"
        << "  --verbose             print them during the run\n";
}

int run(int argc, char **argv) {
    std::string scene_path, out;
    lazydash::dash::DashParams params;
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
        } else if (a == "--greedy")
            params.greedy = true;
        else if (a == "--single-attempt")
            params.retry = false;
        else if (a == "--out")
            out = next();
        else if (a == "--stride")
            stride = cli::number<int>(a, next());
        else if (a == "--seed")
            params.seed = cli::number<std::uint64_t>(a, next());
        else if (a == "--time-limit")
            params.time_limit = cli::number<double>(a, next());
        else if (a == "--roadmap-samples")
            params.representation.roadmap_samples = cli::number<int>(a, next());
        else if (a == "--move-outs")
            params.representation.move_outs = cli::number<int>(a, next());
        else if (a == "--query-memory")
            params.query_memory = cli::number<double>(a, next());
        else if (a == "--cbs-nodes")
            params.cbs.max_nodes = cli::number<int>(a, next());
        else if (a == "--margin")
            params.margin = true;
        else if (a == "--paper-durations")
            params.representation.paper_durations = true;
        else if (a == "--log")
            log = true;
        else if (a == "--verbose")
            params.verbose = true;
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
    const auto result = lazydash::dash::Dash(scene, params).solve();
    if (log)
        for (const auto &line : result.plan.log)
            std::cerr << line << "\n";
    std::cout << lazydash::dash::statsJson(result, params) << std::endl;
    if (!out.empty())
        cli::writeOutput(out, lazydash::dash::resultJson(scene, result, params, stride));
    return result.plan.success ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << "dash_solve: " << e.what() << "\n";
        return 2;
    }
}
