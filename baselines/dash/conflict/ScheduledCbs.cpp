#include "dash/conflict/ScheduledCbs.h"

#include <algorithm>
#include <queue>

namespace lazydash::dash {

namespace {

bool sameTimes(const TimedMotions &a, const TimedMotions &b) {
    for (int t = 0; t < static_cast<int>(a.start.size()); ++t)
        if (a.end(t) != b.end(t))
            return false;
    return a.start == b.start;
}

/// The interval that contains `k`, or else the first one after it.
const Interval *intervalFrom(const std::vector<Interval> &v, Step k) {
    const auto it = std::find_if(v.begin(), v.end(), [&](const Interval &i) { return i.to > k; });
    return it == v.end() ? nullptr : &*it;
}

} // namespace

std::vector<ScheduledCbs::Leg> ScheduledCbs::timeline(const TimedMotions &m, int robot) const {
    std::vector<Leg> legs;
    int previous = -1, vertex = plan_->startVertex(robot);
    Step now = 0;
    const auto standBetweenTasks = [&](Step until, int next) {
        if (until <= now)
            return;
        Leg leg;
        leg.arm = {&hm_.roadmap(vertex), -1, hm_.graph().vertex(vertex).node};
        leg.start = now;
        leg.end = until;
        leg.arrived = previous;
        leg.leaves = next;
        legs.push_back(leg);
    };
    for (int t = plan_->first(robot); t >= 0; t = plan_->task(t).next) {
        const auto &task = plan_->task(t);
        const Step start = m.start[static_cast<std::size_t>(t)];
        standBetweenTasks(start, t);
        now = start;
        int node = task.start;
        for (const auto &move : m.paths[static_cast<std::size_t>(t)]->legs) {
            const auto &edge = task.roadmap->edge(move.edge);
            Leg leg;
            leg.task = t;
            if (start + move.start > now) {
                leg.arm = {task.roadmap, -1, node};
                leg.start = now;
                leg.end = start + move.start;
                legs.push_back(leg);
            }
            leg.arm = {task.roadmap, move.edge, -1};
            leg.start = start + move.start;
            leg.end = leg.start + edge.steps;
            legs.push_back(leg);
            now = leg.end;
            node = edge.to;
        }
        previous = t;
        vertex = task.rest_vertex;
    }
    standBetweenTasks(kNever, -1);
    return legs;
}

void ScheduledCbs::note(Node &node, Conflict c) {
    ++node.conflicts;
    if (c.time < node.first.time)
        node.first = std::move(c);
}

void ScheduledCbs::compare(const std::vector<Leg> &a, const std::vector<Leg> &b, Node &node) {
    for (std::size_t i = 0, j = 0; i < a.size() && j < b.size();) {
        const Leg &x = a[i], &y = b[j];
        const Step from = std::max(x.start, y.start), to = std::min(x.end, y.end);
        Step time = kNever;
        if (x.moving() && y.moving()) {
            const Step k = conflicts_.meeting(x.arm, y.arm, y.start - x.start);
            if (k >= 0)
                time = x.start + k;
        } else if (x.moving() || y.moving()) {
            const Leg &mover = x.moving() ? x : y, &stander = x.moving() ? y : x;
            const auto *hit = intervalFrom(conflicts_.touching(mover.arm, stander.arm), from - mover.start);
            if (hit && std::max(from, mover.start + hit->from) < to)
                time = std::max(from, mover.start + hit->from);
        } else if (conflicts_.clash(x.arm, y.arm)) {
            time = from;
        }
        if (time < kNever)
            note(node, {time, x, y, -1});
        (x.end < y.end ? i : j)++;
        if (x.end == y.end)
            ++i;
    }
}

void ScheduledCbs::compare(const std::vector<Leg> &a, int rest_id, Node &node) {
    const auto &rest = plan_->rests()[static_cast<std::size_t>(rest_id)];
    const auto &m = node.motions;
    const Step placed = rest.placed < 0 ? 0 : m.end(rest.placed), taken = rest.taken < 0 ? kNever : m.end(rest.taken);
    auto it = std::partition_point(a.begin(), a.end(), [&](const Leg &l) { return l.end <= placed; });
    for (; it != a.end() && it->start < taken; ++it) {
        const Step from = std::max(it->start, placed), to = std::min(it->end, taken);
        Step time = kNever;
        if (it->moving()) {
            const auto *hit = intervalFrom(conflicts_.touching(it->arm, rest.vertex), from - it->start);
            if (hit && std::max(from, it->start + hit->from) < to)
                time = std::max(from, it->start + hit->from);
        } else if (conflicts_.clash(it->arm, rest.vertex)) {
            time = from;
        }
        if (time < kNever)
            note(node, {time, *it, {}, rest_id});
    }
}

void ScheduledCbs::findConflicts(Node &node) {
    std::vector<std::vector<Leg>> legs;
    for (int r = 0; r < plan_->robots(); ++r)
        legs.push_back(timeline(node.motions, r));
    node.conflicts = 0;
    node.first = {};
    for (std::size_t r = 0; r < legs.size(); ++r) {
        for (std::size_t s = r + 1; s < legs.size(); ++s)
            compare(legs[r], legs[s], node);
        for (int o = 0; o < static_cast<int>(plan_->rests().size()); ++o)
            compare(legs[r], o, node);
    }
}

ScheduledCbs::Stay ScheduledCbs::stay(const TimedMotions &m, const Leg &leg) {
    return {leg.arrived, leg.leaves, leg.leaves < 0 ? kNever : m.start[static_cast<std::size_t>(leg.leaves)]};
}

ScheduledCbs::Stay ScheduledCbs::stay(const TimedMotions &m, const Rest &rest) {
    return {rest.placed, rest.taken, rest.taken < 0 ? kNever : m.end(rest.taken)};
}

std::vector<ScheduledCbs::Limit> ScheduledCbs::waysOut(const Node &node, const Conflict &c) {
    // Motions that break the limits of both sides must collide. The times of a node are the
    // earliest that its limits allow; a body that stays cannot leave before `until`.
    const auto &m = node.motions;
    std::vector<Limit> out;
    const auto startAt = [&](const Leg &mover, Step time) { // or later, or not along this edge
        Limit l;
        l.task = mover.task;
        l.edge = mover.arm.edge;
        l.blocked = {mover.start, time};
        out.push_back(l);
    };
    const auto leave = [&](const Leg &waiting, Interval when) { // not there within `when`
        Limit l;
        l.task = waiting.task;
        l.node = waiting.arm.node;
        l.blocked = when;
        out.push_back(l);
        const auto &task = plan_->task(waiting.task);
        if (waiting.arm.node != task.start || task.previous < 0)
            return;
        Limit later; // the arm may only get there afterwards
        later.task = task.previous;
        later.earliest_end = when.to;
        out.push_back(later);
    };
    // Not before `time`, when `ending` has let the other body go: no use if that waits for it.
    const auto bringAt = [&](const Stay &s, Step time, int ending) {
        if (s.brought_by < 0 || time == kNever || ending == s.brought_by || plan_->dependsOn(ending, s.brought_by))
            return;
        Limit l;
        l.task = s.brought_by;
        l.earliest_end = time;
        out.push_back(l);
    };

    if (c.rest < 0 && c.a.moving() && c.b.moving()) {
        const Step offset = c.b.start - c.a.start;
        startAt(c.a, c.a.start + conflicts_.delayPast(c.a.arm, c.b.arm, offset, c.time - c.a.start));
        startAt(c.b, c.b.start + conflicts_.delayPast(c.b.arm, c.a.arm, -offset, c.time - c.b.start));
        return out;
    }
    const bool b_first = c.rest < 0 && (c.b.moving() || (!c.a.moving() && c.b.task >= 0 && c.a.task < 0));
    const Leg &x = b_first ? c.b : c.a, &y = b_first ? c.a : c.b; // y may be a resting object
    const bool y_waits = c.rest < 0 && y.task >= 0;
    const Stay y_stay = y_waits      ? Stay{}
                        : c.rest < 0 ? stay(m, y)
                                     : stay(m, plan_->rests()[static_cast<std::size_t>(c.rest)]);
    if (x.moving()) {
        const auto &touching = c.rest < 0 ? conflicts_.touching(x.arm, y.arm)
                                          : conflicts_.touching(x.arm, plan_->rests()[static_cast<std::size_t>(c.rest)].vertex);
        const auto *hit = intervalFrom(touching, c.time - x.start);
        const Step first = x.start + hit->from, last = x.start + hit->to; // x passes within [first, last)
        if (y_waits) {
            const Step delay = std::min(y.end, last) - first;
            startAt(x, x.start + delay);
            leave(y, {first + delay - 1, last});
        } else {
            const bool waits_for_x = y_stay.ended_by >= 0 && plan_->dependsOn(y_stay.ended_by, x.task);
            startAt(x, waits_for_x || y_stay.until == kNever ? kNever : y_stay.until - hit->from);
            bringAt(y_stay, last, x.task);
        }
    } else if (x.task >= 0) { // x waits within its task
        const Step until = std::min(x.end, y_waits ? y.end : y_stay.until);
        leave(x, {until - 1, until});
        if (y_waits)
            leave(y, {until - 1, until});
        else
            bringAt(y_stay, until, x.task);
    } else {
        const Stay x_stay = stay(m, x);
        bringAt(x_stay, y_stay.until, y_stay.ended_by);
        bringAt(y_stay, x_stay.until, x_stay.ended_by);
    }
    return out;
}

bool ScheduledCbs::canAvoid(const Leg &mover, const Conflict &c) {
    // Depth-first over the edges of the roadmap that never touch the other body.
    const auto &task = plan_->task(mover.task);
    const auto &map = *task.roadmap;
    const Leg &stander = &mover == &c.a ? c.b : c.a;
    std::vector<char> seen(static_cast<std::size_t>(map.numNodes()), 0);
    std::vector<int> open{task.start};
    seen[static_cast<std::size_t>(task.start)] = 1;
    while (!open.empty()) {
        const int v = open.back();
        open.pop_back();
        if (v == task.goal)
            return true;
        for (int e : map.out(v)) {
            const int w = map.edge(e).to;
            if (seen[static_cast<std::size_t>(w)])
                continue;
            const BodyConflicts::Arm arm{&map, e, -1};
            const bool clear =
                (c.rest >= 0 ? conflicts_.touching(arm, plan_->rests()[static_cast<std::size_t>(c.rest)].vertex)
                             : conflicts_.touching(arm, stander.arm))
                    .empty();
            if (clear) {
                seen[static_cast<std::size_t>(w)] = 1;
                open.push_back(w);
            }
        }
    }
    return false;
}

std::optional<ScheduledCbs::Node> ScheduledCbs::child(const Node &parent, const Limit &limit) const {
    Node node;
    node.limits = parent.limits;
    node.motions = parent.motions;
    auto &own = node.limits[static_cast<std::size_t>(limit.task)];
    auto limits = own ? *own : MotionLimits{};
    if (limit.edge >= 0)
        limits.edges.emplace_back(limit.edge, limit.blocked);
    if (limit.node >= 0)
        limits.nodes.emplace_back(limit.node, limit.blocked);
    limits.earliest_end = std::max(limits.earliest_end, limit.earliest_end);
    own = std::make_shared<const MotionLimits>(std::move(limits));

    auto &m = node.motions;
    for (int t = limit.task; t < plan_->size(); ++t) {
        const auto &task = plan_->task(t);
        const auto i = static_cast<std::size_t>(t);
        Step start = 0;
        for (int p : task.after)
            start = std::max(start, m.end(p));
        if (start == m.start[i] && t != limit.task)
            continue;
        m.start[i] = start;
        if (!node.limits[i]) {
            m.paths[i] = shortest_[i];
            continue;
        }
        auto path = sipp(*task.roadmap, task.start, task.goal, start, *node.limits[i]);
        if (!path)
            return std::nullopt;
        m.paths[i] = std::make_shared<const TimedPath>(std::move(*path));
    }
    m.makespan = 0;
    for (int t = 0; t < plan_->size(); ++t)
        m.makespan = std::max(m.makespan, m.end(t));
    return node;
}

Occupant ScheduledCbs::occupant(const Leg &leg) const {
    if (leg.task >= 0)
        return {false, plan_->task(leg.task).arc};
    if (leg.arrived >= 0)
        return {true, plan_->task(leg.arrived).rest_vertex};
    for (int r = 0; r < plan_->robots(); ++r) // still at its start
        if (plan_->startVertex(r) >= 0 && &hm_.roadmap(plan_->startVertex(r)) == leg.arm.roadmap)
            return {true, plan_->startVertex(r)};
    return {};
}

ScheduledCbs::Result ScheduledCbs::solve(const MotionSchedule &plan, Step upper_bound, Clock::time_point deadline) {
    plan_ = &plan;
    Result result;
    shortest_.clear();
    auto root = std::make_shared<Node>();
    root->limits.resize(static_cast<std::size_t>(plan.size()));
    for (const auto &task : plan.tasks()) {
        auto path = shortestPath(*task.roadmap, task.start, task.goal);
        if (!path)
            return result; // cannot happen: H_M only has moves with a path
        shortest_.push_back(std::make_shared<const TimedPath>(std::move(*path)));
        Step start = 0;
        for (int p : task.after)
            start = std::max(start, root->motions.end(p));
        root->motions.start.push_back(start);
        root->motions.paths.push_back(shortest_.back());
        root->motions.makespan = std::max(root->motions.makespan, start + shortest_.back()->steps);
    }
    if (root->motions.makespan >= upper_bound) {
        result.bounded = true;
        return result;
    }
    findConflicts(*root);

    const auto later = [](const std::shared_ptr<Node> &a, const std::shared_ptr<Node> &b) {
        if (a->motions.makespan != b->motions.makespan)
            return a->motions.makespan > b->motions.makespan;
        return a->conflicts != b->conflicts ? a->conflicts > b->conflicts : a->id < b->id;
    };
    std::priority_queue<std::shared_ptr<Node>, std::vector<std::shared_ptr<Node>>, decltype(later)> open(later);
    open.push(root);
    int ids = 0;
    while (!open.empty()) {
        const auto node = open.top();
        open.pop();
        ++result.nodes;
        for (bool expanded = false; !expanded;) {
            if (node->conflicts == 0) {
                result.outcome = Outcome::Solved;
                result.motions = node->motions;
                return result;
            }
            if (Clock::now() >= deadline) {
                result.outcome = Outcome::OutOfTime;
                return result;
            }
            if (params_.max_nodes > 0 && result.nodes > params_.max_nodes * (given_up_ + 1LL)) {
                ++given_up_;
                result.outcome = Outcome::GaveUp;
                return result;
            }
            const Conflict c = node->first;
            ++result.conflicts;
            const auto pair = std::make_pair(
                occupant(c.a), c.rest >= 0 ? Occupant{true, plan.rests()[static_cast<std::size_t>(c.rest)].vertex}
                                           : occupant(c.b));
            std::vector<std::shared_ptr<Node>> children;
            bool bypassed = false, way_out = false;
            for (const auto &limit : waysOut(*node, c)) {
                // An edge that is blocked for good leaves only a detour.
                const Leg &leg = limit.edge < 0 || limit.task == c.a.task ? c.a : c.b;
                if (limit.edge >= 0 && limit.blocked.to == kNever && !canAvoid(leg, c))
                    continue;
                way_out = true;
                auto next = child(*node, limit);
                if (!next)
                    continue;
                if (next->motions.makespan >= upper_bound) {
                    result.bounded = true;
                    continue;
                }
                findConflicts(*next);
                if (next->conflicts < node->conflicts && sameTimes(next->motions, node->motions)) {
                    // As good as this node but with fewer conflicts: go on from there, without
                    // the new limit (bypass).
                    node->motions = std::move(next->motions);
                    node->first = std::move(next->first);
                    node->conflicts = next->conflicts;
                    bypassed = true;
                    break;
                }
                next->id = ++ids;
                children.push_back(std::make_shared<Node>(std::move(*next)));
            }
            if (!way_out) {
                result.outcome = Outcome::Exclusive;
                result.pair = pair;
                return result;
            }
            if (bypassed)
                continue;
            for (auto &ch : children)
                open.push(std::move(ch));
            expanded = true;
        }
    }
    result.outcome = Outcome::Infeasible;
    return result;
}

} // namespace lazydash::dash
