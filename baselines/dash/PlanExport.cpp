#include "dash/PlanExport.h"

#include "dash/schedule/MotionSchedule.h"
#include "lazydash/conflict/MotionConflictResolution.h"
#include "lazydash/schedule/TimedSchedule.h"

namespace lazydash::dash {

std::string exportPlan(const MotionHypergraph &hm, const BodyModels &models, const MeshVerifier &mesh,
                       const TaskPlan &plan, const TimedMotions &motions, const DashParams &params,
                       Solution &result) {
    const std::size_t resolution = params.representation.resolution;
    const auto &g = hm.graph();
    const MotionSchedule tasks(hm, plan);
    lazydash::MotionSchedule sm;
    TaskSchedule st;
    sm.by_robot.resize(static_cast<std::size_t>(tasks.robots()));
    for (const auto &arm : models.scene().arms)
        sm.start.push_back(arm.start);
    std::vector<int> step_of(plan.firings.size(), -1); // only transitions are steps
    for (std::size_t f = 0; f < plan.firings.size(); ++f) {
        const int arc = plan.firings[f].arc;
        if (g.arc(arc).data.kind != MotionHypergraph::Arc::Kind::Transition)
            continue;
        step_of[f] = static_cast<int>(st.steps.size());
        TaskStep step;
        step.arc = hm.groundingArc(arc);
        st.steps.push_back(step);
        sm.anchors.push_back(hm.anchors(arc));
        result.task_plan.push_back(hm.describe(arc));
    }
    for (int i = 0; i < tasks.size(); ++i) {
        const auto &t = tasks.task(i);
        const auto &state = t.roadmap->state();
        MotionSegment seg;
        seg.kind = t.stage < 0 ? MotionSegment::Kind::Move : MotionSegment::Kind::Stage;
        seg.robot = t.robot;
        seg.step = t.stage < 0 ? -1 : step_of[static_cast<std::size_t>(t.firing)];
        seg.stage = t.stage;
        seg.holding_grasp = state.holding;
        seg.contact_object = state.contact_object;
        seg.contact_robot = state.contact_robot;
        seg.contact_grasp = state.contact_grasp;
        seg.path = {t.roadmap->node(t.start), t.roadmap->node(t.goal)};
        sm.by_robot[static_cast<std::size_t>(t.robot)].push_back(i);
        sm.segments.push_back(std::move(seg));
    }

    TimedSchedule schedule(sm, st, hm.groundings(), models, resolution, params.representation.vmax);
    for (int i = 0; i < tasks.size(); ++i) {
        const auto &t = tasks.task(i);
        std::vector<std::size_t> times{0};
        comotion::Path path{t.roadmap->node(t.start)};
        const auto reach = [&](int node, Step at) {
            if (static_cast<std::size_t>(at) > times.back()) {
                path.push_back(t.roadmap->node(node));
                times.push_back(static_cast<std::size_t>(at));
            }
        };
        int node = t.start;
        for (const auto &leg : motions.paths[static_cast<std::size_t>(i)]->legs) {
            const auto &edge = t.roadmap->edge(leg.edge);
            reach(node, leg.start);
            reach(edge.to, leg.start + edge.steps);
            node = edge.to;
        }
        path.set_waypoint_timesteps(times);
        schedule.segments()[static_cast<std::size_t>(i)].path = std::move(path);
        schedule.segments()[static_cast<std::size_t>(i)].delay = 0;
    }
    for (int i = 0; i < tasks.size(); ++i) { // each task's start fixes those of later ones
        schedule.retime();
        auto &seg = schedule.segments()[static_cast<std::size_t>(i)];
        const auto start = static_cast<std::size_t>(motions.start[static_cast<std::size_t>(i)]);
        if (seg.start > start)
            return "task " + std::to_string(i) + " starts before the tasks it depends on have ended";
        seg.delay = start - seg.start;
    }
    schedule.retime();
    if (schedule.makespan() != static_cast<std::size_t>(motions.makespan))
        return "the makespan changed in the export";

    const MotionConflictResolution detection(hm.groundings(), st, models, mesh);
    for (const bool exact : {true, false}) {
        if (!exact && !params.margin)
            continue;
        if (const auto c = detection.firstConflict(schedule, exact))
            return std::string(exact ? "mesh" : "sphere") + " conflict at " + std::to_string(c->t) + " between arm " +
                   std::to_string(c->arm_a) + " and " +
                   (c->object >= 0 ? "object " + std::to_string(c->object) : "arm " + std::to_string(c->arm_b));
    }
    for (int o = 0; o < schedule.numObjects(); ++o) {
        const auto at = schedule.objectAt(o, schedule.makespan());
        bool done = false;
        for (const auto &goal : models.scene().objects[static_cast<std::size_t>(o)].goals)
            done = done || (!at.carried && (at.position - goal.translation()).norm() < 1e-6);
        if (!done)
            return "object " + std::to_string(o) + " does not end at a goal";
    }

    result.resolution = resolution;
    for (int r = 0; r < schedule.numRobots(); ++r)
        result.robot_paths.push_back(schedule.robotSlice(r, 0, schedule.makespan()));
    for (int o = 0; o < schedule.numObjects(); ++o)
        result.object_paths.push_back(schedule.objectSlice(o, 0, schedule.makespan()));
    for (int i = 0; i < tasks.size(); ++i) {
        const auto &t = tasks.task(i);
        // A move is shown as part of the transition it leads to, if any.
        int toward = i;
        while (toward >= 0 && tasks.task(toward).stage < 0)
            toward = tasks.task(toward).next;
        TimelineEntry e;
        e.robot = t.robot;
        e.start = static_cast<std::size_t>(motions.start[static_cast<std::size_t>(i)]);
        e.end = static_cast<std::size_t>(motions.end(i));
        e.stage = t.stage >= 0;
        e.action = "move away";
        if (toward >= 0) {
            const int firing = tasks.task(toward).firing;
            const auto &transition =
                hm.groundings().graph().arc(hm.groundingArc(plan.firings[static_cast<std::size_t>(firing)].arc)).data;
            e.action = transition.type == TransitionType::Pick    ? "pick"
                       : transition.type == TransitionType::Place ? "place"
                                                                  : "handover";
            e.object = transition.object;
            e.step = step_of[static_cast<std::size_t>(firing)];
        }
        e.holding = t.roadmap->state().holding >= 0;
        result.timeline.push_back(std::move(e));
    }
    return "";
}

} // namespace lazydash::dash
