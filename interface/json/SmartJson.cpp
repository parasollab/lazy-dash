#include "json/SmartJson.h"

#include "json/ResultJson.h"

#include <nlohmann/json.hpp>

namespace lazydash::smart {

using nlohmann::json;

namespace {

json statsObject(const SmartResult &r) {
    const auto &s = r.stats;
    return {
        {"planner", "smart"},
        {"success", r.success},
        {"failure", r.failure},
        {"makespan", s.makespan},
        {"planning_time", s.total},
        {"steps", s.steps},
        {"actions", s.actions},
        {"iterations", s.iterations},
        {"modes", s.modes},
        {"tree_vertices", s.tree_vertices},
        {"roadmap_vertices", s.roadmap_vertices},
        {"roadmap_edges_checked", s.roadmap_edges_checked},
        {"motion_pairs_checked", s.motion_pairs_checked},
        {"transitions", s.transitions},
        {"mapf_queries", s.mapf_queries},
        {"mapf_programs", s.mapf_programs},
        {"banned_edges", s.banned_edges},
        {"construction_time", s.construction},
        {"mapf_time", s.mapf},
        {"sampling_time", s.sampling},
        {"check_time", s.checks},
        {"first_solution_time", s.first_solution},
        {"first_makespan", s.first_makespan},
    };
}

} // namespace

std::string statsJson(const SmartResult &result) { return statsObject(result).dump(); }

std::string resultJson(const Scene &scene, const SmartResult &result, int stride) {
    return solutionJson(scene, result, "smart", statsJson(result), stride);
}

} // namespace lazydash::smart
