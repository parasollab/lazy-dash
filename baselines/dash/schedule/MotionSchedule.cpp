#include "dash/schedule/MotionSchedule.h"

#include <algorithm>

namespace lazydash::dash {

using ArcKind = MotionHypergraph::Arc::Kind;
using VertexKind = MotionHypergraph::Vertex::Kind;

MotionSchedule::MotionSchedule(const MotionHypergraph &hm, const TaskPlan &plan) {
    const auto &g = hm.graph();
    const int robots = hm.taskHypergraph().robots();
    first_.assign(static_cast<std::size_t>(robots), -1);
    start_vertex_.assign(static_cast<std::size_t>(robots), -1);
    std::vector<int> last_task(static_cast<std::size_t>(robots), -1);
    std::vector<int> rest_of(static_cast<std::size_t>(hm.taskHypergraph().objects()), -1);
    for (int v : g.arc(hm.sourceArc()).head) {
        if (g.vertex(v).kind == VertexKind::Robot) {
            start_vertex_[static_cast<std::size_t>(g.vertex(v).robot)] = v;
        } else {
            rest_of[static_cast<std::size_t>(g.vertex(v).object)] = static_cast<int>(rests_.size());
            rests_.push_back({g.vertex(v).object, v, -1, -1});
        }
    }
    const auto headOf = [&](const auto &arc, int robot) {
        for (int v : arc.head)
            if (g.vertex(v).robot == robot)
                return v;
        return -1;
    };
    const auto add = [&](MotionTask t) {
        const int id = size();
        auto &last = last_task[static_cast<std::size_t>(t.robot)];
        t.previous = last;
        if (last >= 0)
            tasks_[static_cast<std::size_t>(last)].next = id;
        else
            first_[static_cast<std::size_t>(t.robot)] = id;
        last = id;
        tasks_.push_back(std::move(t));
        return id;
    };

    std::vector<int> last_of; // firing -> its last task
    for (int f = 0; f < static_cast<int>(plan.firings.size()); ++f) {
        const auto &firing = plan.firings[static_cast<std::size_t>(f)];
        const auto &arc = g.arc(firing.arc);
        MotionTask t;
        t.firing = f;
        t.arc = firing.arc;
        for (int p : firing.after)
            t.after.push_back(last_of[static_cast<std::size_t>(p)]);
        if (arc.data.kind == ArcKind::Move) {
            const auto &from = g.vertex(arc.tail.front()), &to = g.vertex(arc.head.front());
            t.robot = from.robot;
            t.roadmap = &hm.roadmap(arc.tail.front());
            t.start = from.node;
            t.goal = to.node;
            t.rest_vertex = arc.head.front();
            last_of.push_back(add(std::move(t)));
            continue;
        }
        const auto stages = hm.stages(firing.arc);
        for (int s = 0; s < 2; ++s) {
            MotionTask stage = t;
            const auto &motion = stages[static_cast<std::size_t>(s)];
            stage.stage = s;
            stage.roadmap = motion.roadmap;
            stage.robot = motion.roadmap->state().robot;
            stage.start = motion.start;
            stage.goal = motion.goal;
            stage.rest_vertex = headOf(arc, stage.robot);
            if (s == 1)
                stage.after = {last_of.back()};
            const int id = add(std::move(stage));
            if (s == 0)
                last_of.push_back(id);
            else
                last_of.back() = id;
            if (s == 1)
                continue;
            // Stage 0 ends with the block changing hands, or leaving or reaching its pose.
            for (int v : arc.tail)
                if (g.vertex(v).kind == VertexKind::Object)
                    rests_[static_cast<std::size_t>(rest_of[static_cast<std::size_t>(g.vertex(v).object)])].taken = id;
            for (int v : arc.head)
                if (g.vertex(v).kind == VertexKind::Object) {
                    rest_of[static_cast<std::size_t>(g.vertex(v).object)] = static_cast<int>(rests_.size());
                    rests_.push_back({g.vertex(v).object, v, id, -1});
                }
        }
    }
    const std::size_t words = tasks_.size() / 64 + 1;
    ancestors_.assign(tasks_.size(), std::vector<std::uint64_t>(words, 0));
    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        auto &t = tasks_[i];
        if (t.previous >= 0)
            t.after.push_back(t.previous);
        std::sort(t.after.begin(), t.after.end());
        t.after.erase(std::unique(t.after.begin(), t.after.end()), t.after.end());
        for (int p : t.after) {
            for (std::size_t w = 0; w < words; ++w)
                ancestors_[i][w] |= ancestors_[static_cast<std::size_t>(p)][w];
            ancestors_[i][static_cast<std::size_t>(p) / 64] |= std::uint64_t{1} << (p % 64);
        }
    }
}

} // namespace lazydash::dash
