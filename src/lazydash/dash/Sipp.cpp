#include "lazydash/dash/Sipp.h"

#include <algorithm>
#include <map>
#include <queue>

namespace lazydash::dash {

namespace {

/// Sorted and merged.
std::vector<Interval> merged(std::vector<Interval> v) {
    std::sort(v.begin(), v.end(), [](const Interval &a, const Interval &b) { return a.from < b.from; });
    std::vector<Interval> out;
    for (const auto &i : v) {
        if (i.to <= i.from)
            continue;
        if (!out.empty() && i.from <= out.back().to)
            out.back().to = std::max(out.back().to, i.to);
        else
            out.push_back(i);
    }
    return out;
}

/// What the blocked intervals (sorted, merged) leave free.
std::vector<Interval> freeOf(const std::vector<Interval> &blocked) {
    std::vector<Interval> out;
    Step t = 0;
    for (const auto &b : blocked) {
        if (b.from > t)
            out.push_back({t, b.from});
        t = b.to;
    }
    if (t < kNever)
        out.push_back({t, kNever});
    return out;
}

} // namespace

std::optional<TimedPath> shortestPath(const Roadmap &roadmap, int start, int goal) {
    const auto &to_goal = roadmap.stepsTo(goal);
    TimedPath path;
    path.steps = to_goal[static_cast<std::size_t>(start)];
    if (path.steps >= kNever)
        return std::nullopt;
    Step t = 0;
    for (int v = start; v != goal;)
        for (int e : roadmap.out(v)) {
            const auto &edge = roadmap.edge(e);
            if (to_goal[static_cast<std::size_t>(v)] == edge.steps + to_goal[static_cast<std::size_t>(edge.to)]) {
                path.legs.push_back({e, t});
                t += edge.steps;
                v = edge.to;
                break;
            }
        }
    return path;
}

std::optional<TimedPath> sipp(const Roadmap &roadmap, int start, int goal, Step from, const MotionLimits &limits) {
    if (limits == MotionLimits{})
        return shortestPath(roadmap, start, goal);
    std::map<int, std::vector<Interval>> edge_blocks, node_blocks;
    for (const auto &[e, i] : limits.edges)
        edge_blocks[e].push_back(i);
    for (const auto &[v, i] : limits.nodes)
        node_blocks[v].push_back(i);
    if (limits.earliest_end > 0)
        node_blocks[goal].push_back({0, limits.earliest_end});
    for (auto &[e, blocks] : edge_blocks)
        blocks = merged(std::move(blocks));
    std::map<int, std::vector<Interval>> safe;
    for (auto &[v, blocks] : node_blocks)
        safe.emplace(v, freeOf(merged(std::move(blocks))));
    static const std::vector<Interval> always{{0, kNever}};
    const auto intervals = [&](int v) -> const std::vector<Interval> & {
        const auto it = safe.find(v);
        return it == safe.end() ? always : it->second;
    };

    struct State {
        int node, interval;
        Step time;
        int parent, edge;
        Step departure;
    };
    std::vector<State> states;
    std::map<std::pair<int, int>, Step> best; // (node, interval) -> earliest arrival
    const auto &to_goal = roadmap.stepsTo(goal);
    using Item = std::pair<Step, int>; // earliest end, state
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    const auto push = [&](State s) {
        const Step rest = to_goal[static_cast<std::size_t>(s.node)];
        if (rest >= kNever)
            return;
        const auto [it, fresh] = best.emplace(std::make_pair(s.node, s.interval), s.time);
        if (!fresh && it->second <= s.time)
            return;
        it->second = s.time;
        open.push({s.time + rest, static_cast<int>(states.size())});
        states.push_back(s);
    };
    const auto &at_start = intervals(start);
    for (int i = 0; i < static_cast<int>(at_start.size()); ++i)
        if (at_start[static_cast<std::size_t>(i)].from <= from && from < at_start[static_cast<std::size_t>(i)].to)
            push({start, i, from, -1, -1, 0});
    while (!open.empty()) {
        const int id = open.top().second;
        open.pop();
        const State s = states[static_cast<std::size_t>(id)];
        if (s.time > best.at({s.node, s.interval}))
            continue;
        if (s.node == goal) {
            TimedPath path;
            path.steps = s.time - from;
            for (int i = id; states[static_cast<std::size_t>(i)].parent >= 0; i = states[static_cast<std::size_t>(i)].parent)
                path.legs.push_back({states[static_cast<std::size_t>(i)].edge,
                                     states[static_cast<std::size_t>(i)].departure - from});
            std::reverse(path.legs.begin(), path.legs.end());
            return path;
        }
        const Step leave_by = intervals(s.node)[static_cast<std::size_t>(s.interval)].to;
        for (int e : roadmap.out(s.node)) {
            const auto &edge = roadmap.edge(e);
            const auto blocks = edge_blocks.find(e);
            const auto &targets = intervals(edge.to);
            for (int i = 0; i < static_cast<int>(targets.size()); ++i) {
                const auto &target = targets[static_cast<std::size_t>(i)];
                Step departure = std::max(s.time, target.from - edge.steps);
                if (blocks != edge_blocks.end())
                    for (const auto &b : blocks->second)
                        if (b.from <= departure && departure < b.to)
                            departure = b.to;
                if (departure >= leave_by)
                    break; // later intervals need an even later departure
                if (departure + edge.steps < target.to)
                    push({edge.to, i, departure + edge.steps, id, e, departure});
            }
        }
    }
    return std::nullopt;
}

} // namespace lazydash::dash
