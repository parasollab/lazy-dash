#include "lazydash/smart/SmartJson.h"

#include "lazydash/planning/ResultJson.h"

#include <nlohmann/json.hpp>

namespace lazydash::smart {

using nlohmann::json;

namespace {

json statsObject(const SmartResult &r) {
    const auto &s = r.smart;
    return {
        {"planner", "smart"},
        {"success", r.success},
        {"failure", r.failure},
        {"makespan", r.stats.makespan},
        {"planning_time", r.stats.total},
        {"steps", s.steps},
        {"actions", s.actions},
        {"iterations", s.iterations},
        {"modes", s.modes},
        {"tree_vertices", s.tree_vertices},
        {"roadmap_vertices", r.stats.roadmap_vertices},
        {"roadmap_edges_checked", s.roadmap_edges_checked},
        {"motion_pairs_checked", s.motion_pairs_checked},
        {"transitions", s.transitions},
        {"mapf_queries", s.mapf_queries},
        {"mapf_programs", s.mapf_programs},
        {"mapf_unproven", s.mapf_unproven},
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
    json doc = json::parse(lazydash::resultJson(scene, result, "", stride));
    doc["planner"] = "smart";
    doc["lazydash"]["stats"] = statsObject(result);
    return doc.dump();
}

} // namespace lazydash::smart
