#include "lazydash/dash/Dash.h"

#include "lazydash/dash/GreedyQuery.h"
#include "lazydash/dash/HyperpathQuery.h"
#include "lazydash/dash/PlanExport.h"
#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"

#include <algorithm>
#include <iostream>
#include <memory>
#include <optional>
#include <unordered_set>

namespace lazydash::dash {

namespace {

double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

/// Adds the time it lives to a statistic.
class Timer {
public:
    explicit Timer(double &sum) : sum_(sum), start_(Clock::now()) {}
    ~Timer() { sum_ += since(start_); }

private:
    double &sum_;
    Clock::time_point start_;
};

} // namespace

DashResult Dash::solve() {
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(params_.time_limit));
    DashResult result;
    auto &stats = result.stats;
    auto &out = result.plan;
    const auto outOfTime = [&] { return Clock::now() >= deadline; };
    const auto say = [&](const std::string &line) {
        out.log.push_back(line);
        if (params_.verbose)
            std::cerr << "[" << since(start) << " s] " << line << "\n";
    };

    const BodyModels models(scene_);
    const MeshVerifier mesh(scene_);
    MotionHypergraph hm(scene_, models, mesh, params_.representation, params_.seed);
    const auto expand = [&](double &clock) {
        const Timer timer(clock);
        do
            hm.expand(deadline);
        while (!hm.containsSolution() && !outOfTime());
        say("representation: round " + std::to_string(hm.rounds()) + ", " + std::to_string(hm.graph().numVertices()) +
            " vertices, " + std::to_string(hm.graph().numArcs()) + " hyperarcs, " +
            std::to_string(hm.moveOuts()) + " move-out poses");
    };
    expand(stats.construction);

    BodyConflicts conflicts(hm, models, mesh, params_.margin);
    ScheduledCbs cbs(hm, conflicts, params_.cbs);
    SchedulingConstraints constraints;
    std::optional<std::pair<TaskPlan, TimedMotions>> best;
    Step upper = kNever;
    Step abandoned = kNever; // cost of the cheapest task plan that conflict resolution gave up on
    bool out_of_memory = false;
    const auto query_memory = static_cast<std::size_t>(params_.query_memory * 1e9);

    // Resolves the conflicts of a task plan. True if there is a new scheduling constraint.
    const auto resolve = [&](const TaskPlan &plan) {
        ++stats.task_plans;
        const MotionPlan tasks(hm, plan);
        ScheduledCbs::Result r;
        {
            const Timer timer(stats.conflict_resolution);
            r = cbs.solve(tasks, upper, deadline);
        }
        stats.cbs_nodes += r.nodes;
        stats.conflicts += r.conflicts;
        const char *const names[] = {"solved", "exclusive", "infeasible", "gave up", "out of time"};
        say("task plan " + std::to_string(stats.task_plans) + ": cost " + std::to_string(plan.cost) + ", " +
            names[static_cast<int>(r.outcome)] + (r.bounded ? " below the best cost" : "") + " after " +
            std::to_string(r.nodes) + " nodes" + (r.motions ? ", " + std::to_string(r.motions->makespan) : ""));
        if (r.motions) {
            upper = r.motions->makespan;
            if (!best) {
                stats.first_solution = since(start);
                stats.first_makespan = static_cast<std::size_t>(upper);
            }
            best.emplace(plan, std::move(*r.motions));
            return false;
        }
        if (r.outcome == ScheduledCbs::Outcome::GaveUp)
            abandoned = std::min(abandoned, plan.cost);
        if (!r.pair)
            return false;
        if (!constraints.add(r.pair->first, r.pair->second))
            return false;
        const auto name = [&](Occupant o) {
            if (!o.vertex)
                return hm.describe(o.id);
            const auto &v = hm.graph().vertex(o.id);
            const bool object = v.kind == MotionHypergraph::Vertex::Kind::Object;
            const char *const where = !object ? " waiting" : v.goal ? "@goal" : v.pose == 0 ? "@start" : "@moveout";
            return hm.taskSpace().describe(v.element) + where + " (vertex " + std::to_string(o.id) + ")";
        };
        say("scheduling constraint: " + name(r.pair->first) + " | " + name(r.pair->second));
        return true;
    };

    while (!best && !outOfTime()) {
        if (params_.greedy) {
            for (bool again = true; again && !best && !outOfTime();) {
                std::optional<TaskPlan> plan;
                {
                    const Timer timer(stats.query);
                    GreedyQuery query(hm, constraints, query_memory);
                    plan = query.run(deadline);
                    out_of_memory = query.limited() && !outOfTime();
                    stats.hte_arcs += query.explored();
                    say("task query: " + std::to_string(query.explored()) + " histories, " +
                        (plan ? "a plan" : query.limited() ? "ran into its limit" : "no plan"));
                }
                again = plan && resolve(*plan) && params_.retry;
            }
        } else {
            std::unordered_set<std::uint64_t> returned;
            for (bool restart = true; restart && !outOfTime();) {
                restart = false;
                std::optional<HyperpathQuery> query;
                for (;;) {
                    std::optional<TaskPlan> plan;
                    {
                        const Timer timer(stats.query);
                        if (!query)
                            query.emplace(hm, constraints, returned, query_memory);
                        plan = query->next(deadline);
                    }
                    if (plan)
                        stats.lower_bound = plan->cost;
                    else if (!query->limited())
                        stats.lower_bound = kNever; // there is no other task plan
                    if (!plan || plan->cost >= upper)
                        break;
                    if (resolve(*plan)) {
                        restart = true;
                        break;
                    }
                }
                if (query->limited() && !outOfTime()) {
                    say("the task query ran into its memory limit");
                    out_of_memory = true;
                }
                stats.hte_arcs += query->explored();
            }
        }
        if (best || out_of_memory || outOfTime())
            break;
        // No task plan of this representation works.
        abandoned = kNever;
        stats.lower_bound = 0;
        expand(stats.expansion);
    }

    stats.rounds = hm.rounds();
    stats.gave_up = cbs.timesGivenUp();
    stats.constraints = constraints.size();
    stats.ht_vertices = hm.taskSpace().graph().numVertices();
    stats.ht_arcs = hm.taskSpace().graph().numArcs();
    stats.hm_vertices = hm.graph().numVertices();
    stats.hm_arcs = hm.graph().numArcs();
    stats.roadmap_nodes = hm.roadmapNodes();
    stats.move_outs = hm.moveOuts();
    if (best) {
        const Timer timer(stats.verification);
        out.failure = exportPlan(hm, models, mesh, best->first, best->second, params_, out);
        out.success = out.failure.empty();
        stats.makespan = static_cast<std::size_t>(best->second.makespan);
        stats.lower_bound = std::min(stats.lower_bound, static_cast<double>(std::min(best->second.makespan, abandoned)));
    } else {
        out.failure = out_of_memory            ? "memory limit"
                      : hm.containsSolution() ? "time limit"
                                              : "no solution in the representation";
    }
    stats.total = since(start);
    out.stats.total = stats.total;
    out.stats.makespan = stats.makespan;
    return result;
}

} // namespace lazydash::dash
