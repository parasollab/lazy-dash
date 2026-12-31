#include "json/DashJson.h"

#include "json/ResultJson.h"

#include <nlohmann/json.hpp>

namespace lazydash::dash {

using nlohmann::json;

namespace {

std::string planner(const DashParams &params) { return params.greedy ? "greedy-mm-dash" : "mm-dash"; }

json statsObject(const DashResult &r, const DashParams &params) {
    const auto &s = r.stats;
    return {
        {"planner", planner(params)},
        {"retry", params.retry},
        {"margin", params.margin},
        {"paper_durations", params.representation.paper_durations},
        {"success", r.plan.success},
        {"failure", r.plan.failure},
        {"makespan", s.makespan},
        {"first_makespan", s.first_makespan},
        {"planning_time", s.total - s.verification},
        {"construction_time", s.construction},
        {"expansion_time", s.expansion},
        {"query_time", s.query},
        {"conflict_resolution_time", s.conflict_resolution},
        {"verification_time", s.verification},
        {"first_solution_time", s.first_solution},
        {"lower_bound", s.lower_bound},
        {"rounds", s.rounds},
        {"ht_vertices", s.ht_vertices},
        {"ht_hyperarcs", s.ht_arcs},
        {"hm_vertices", s.hm_vertices},
        {"hm_hyperarcs", s.hm_arcs},
        {"roadmap_vertices", s.roadmap_nodes},
        {"move_outs", s.move_outs},
        {"hte_hyperarcs", s.hte_arcs},
        {"task_plans", s.task_plans},
        {"scheduling_constraints", s.constraints},
        {"cbs_nodes", s.cbs_nodes},
        {"cbs_gave_up", s.gave_up},
        {"conflicts", s.conflicts},
    };
}

} // namespace

std::string statsJson(const DashResult &result, const DashParams &params) { return statsObject(result, params).dump(); }

std::string resultJson(const Scene &scene, const DashResult &result, const DashParams &params, int stride) {
    return solutionJson(scene, result.plan, planner(params), statsJson(result, params), stride);
}

} // namespace lazydash::dash
