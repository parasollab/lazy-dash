#include "dash/query/GreedyQuery.h"

#include <algorithm>

namespace lazydash::dash {

namespace {

using ArcKind = MotionHypergraph::Arc::Kind;
using VertexKind = MotionHypergraph::Vertex::Kind;

} // namespace

GreedyQuery::GreedyQuery(const MotionHypergraph &hm, const SchedulingConstraints &constraints,
                         std::size_t max_memory)
    : hm_(hm), constraints_(constraints), max_memory_(max_memory), histories_(hm) {
    states_.push_back({std::vector<int>(static_cast<std::size_t>(histories_.numBodies()), ExtendedHypergraph::kSource),
                       histories_.size(),
                       {}});
    pushChildren(0);
}

std::size_t GreedyQuery::memory() const { return known_.size() * 48 + stack_.capacity() * sizeof(Child); }

std::optional<TaskPlan> GreedyQuery::run(Clock::time_point deadline) {
    if (done(states_[0].last))
        return histories_.plan(states_[0].last);
    for (int steps = 0; !stack_.empty(); ++steps) {
        if (steps % 64 == 0 && (memory() >= max_memory_ || Clock::now() >= deadline)) {
            limited_ = true;
            return std::nullopt;
        }
        const Child child = stack_.back();
        stack_.pop_back();
        const int state = apply(child);
        if (state < 0)
            continue;
        if (done(states_.back().last))
            return histories_.plan(states_.back().last);
        pushChildren(state);
    }
    return std::nullopt;
}

bool GreedyQuery::done(const std::vector<int> &state) const {
    for (int o = 0; o < hm_.taskHypergraph().objects(); ++o)
        if (!hm_.isGoal(vertexOf(state, histories_.objectBody(o))))
            return false;
    return true;
}

GreedyQuery::Fate GreedyQuery::fire(int arc, std::vector<int> &state) {
    // The producers are the arcs that left the bodies where they are.
    std::vector<int> producers;
    for (int body : histories_.bodies(arc))
        if (body >= 0) {
            const int last = state[static_cast<std::size_t>(body)];
            if (std::find(producers.begin(), producers.end(), last) == producers.end())
                producers.push_back(last);
        }
    std::vector<int> joined(state.size(), ExtendedHypergraph::kSource);
    for (int p : producers)
        histories_.join(joined, p);

    std::vector<int> after;
    Fate fate = Fate::Fired;
    const auto &own = histories_.bodies(arc);
    const auto respect = [&](Occupant o) {
        for (const auto &p : constraints_.with(o)) {
            const auto bodies = p.vertex ? histories_.vertexBodies(p.id)
                                         : std::array<int, 2>{histories_.bodies(p.id)[0], -1};
            const int body = bodies[0];
            if (std::find(own.begin(), own.end(), body) != own.end())
                continue;
            int f = state[static_cast<std::size_t>(body)];
            if (p.vertex && histories_.vertexAfter(f, body) == p.id) {
                const bool arm = hm_.graph().vertex(p.id).kind == VertexKind::Robot;
                fate = arm && fate != Fate::Blocked ? Fate::BlockedByArm : Fate::Blocked;
                blocking_vertex_ = p.id;
                continue;
            }
            // Wait for the last arc that ended the constrained occupancy.
            for (; f != ExtendedHypergraph::kSource; f = histories_.previous(f, body)) {
                const bool ends = p.vertex ? histories_.vertexAfter(histories_.previous(f, body), body) == p.id
                                           : histories_.arc(f) == p.id;
                if (ends) {
                    if (!histories_.contains(joined, f)) {
                        after.push_back(f);
                        histories_.join(joined, f);
                    }
                    break;
                }
            }
        }
    };
    respect({false, arc});
    for (int h : hm_.graph().arc(arc).head)
        respect({true, h});
    if (fate != Fate::Fired)
        return fate;
    const int fired = histories_.fire(arc, joined, producers, after);
    for (int body : own)
        if (body >= 0)
            state[static_cast<std::size_t>(body)] = fired;
    return Fate::Fired;
}

int GreedyQuery::apply(const Child &child) {
    // Depth-first: nothing on the stack needs the states that followed this child's parent.
    states_.erase(states_.begin() + child.state + 1, states_.end());
    histories_.shrink(states_.back().fired);
    auto state = states_.back().last;
    for (int arc : {child.moves[0], child.moves[1], child.transition}) {
        if (arc < 0)
            continue;
        const auto fate = fire(arc, state);
        if (fate == Fate::BlockedByArm)
            pushYields(child.state, blocking_vertex_);
        if (fate != Fate::Fired)
            return -1;
    }
    if (!known_.insert(histories_.signature(state)).second)
        return -1;
    states_.push_back({std::move(state), histories_.size(), {}});
    return static_cast<int>(states_.size()) - 1;
}

void GreedyQuery::pushYields(int state, int arm_vertex) {
    // Moves of the idle arm to anywhere else, the nearest one on top. An arm that was only
    // brought here to be out of the way stays. Once per state: two arms can be in each other's way.
    const int body = histories_.robotBody(hm_.graph().vertex(arm_vertex).robot);
    auto &from = states_[static_cast<std::size_t>(state)];
    const int last = from.last[static_cast<std::size_t>(body)];
    if (histories_.vertexAfter(last, body) != arm_vertex ||
        hm_.graph().arc(histories_.arc(last)).data.kind == ArcKind::Move ||
        std::find(from.asked.begin(), from.asked.end(), body) != from.asked.end())
        return;
    from.asked.push_back(body);
    std::vector<Child> yields;
    for (int a : hm_.graph().outArcs(arm_vertex)) {
        const auto &arc = hm_.graph().arc(a);
        if (arc.data.kind != ArcKind::Move)
            continue;
        Child c;
        c.state = state;
        c.moves[0] = a;
        c.end = arc.data.cost;
        yields.push_back(c);
    }
    std::sort(yields.begin(), yields.end(), [](const Child &a, const Child &b) { return a.end > b.end; });
    stack_.insert(stack_.end(), yields.begin(), yields.end());
}

void GreedyQuery::pushChildren(int state_id) {
    const auto &g = hm_.graph();
    const auto &state = states_[static_cast<std::size_t>(state_id)].last;
    std::vector<Child> children;
    std::vector<int> before; // the transition, after the moves

    // The move that brings a robot from its vertex to `to`; false if it has none.
    const auto reach = [&](int robot, int to, int &move, Step &ready) {
        const int body = histories_.robotBody(robot);
        const int at = vertexOf(state, body);
        ready = histories_.end(state[static_cast<std::size_t>(body)]);
        move = -1;
        if (at == to)
            return true;
        move = hm_.moveArc(at, to);
        if (move < 0)
            return false;
        ready += g.arc(move).data.cost;
        return true;
    };
    const auto offer = [&](int transition, Child child, Step ready) {
        const auto &arc = g.arc(transition);
        for (int t : arc.tail) {
            const auto &v = g.vertex(t);
            if (v.kind == VertexKind::Object) {
                ready = std::max(ready, histories_.end(state[static_cast<std::size_t>(histories_.objectBody(v.object))]));
            } else if (v.kind == VertexKind::Robot) { // the partner of a holding arm, or the picking arm
                Step partner = 0;
                if (!reach(v.robot, t, child.moves[1], partner))
                    return;
                ready = std::max(ready, partner);
            }
        }
        before = state;
        for (int m : child.moves)
            if (m >= 0) // then this arm has not just put the block down that it may pick up
                before[static_cast<std::size_t>(histories_.bodies(m)[0])] = -1;
        if (hm_.isDeadEnd(transition) || !histories_.monotone(before, transition))
            return;
        child.transition = transition;
        for (int h : arc.head)
            child.cost_to_go = std::max(child.cost_to_go, hm_.costToGo(h));
        child.end = ready + arc.data.cost;
        if (child.cost_to_go < kNever)
            children.push_back(child);
    };

    for (int o = 0; o < hm_.taskHypergraph().objects(); ++o) {
        const int at = vertexOf(state, histories_.objectBody(o));
        const auto &v = g.vertex(at);
        Child child;
        child.state = state_id;
        if (v.kind == VertexKind::Object) {
            if (hm_.isGoal(at))
                continue; // stays there
            for (int a : g.outArcs(at))
                if (g.arc(a).data.kind == ArcKind::Transition)
                    offer(a, child, 0);
            continue;
        }
        const Step ready = histories_.end(state[static_cast<std::size_t>(histories_.robotBody(v.robot))]);
        for (int a : g.outArcs(at)) {
            if (g.arc(a).data.kind == ArcKind::Transition) {
                offer(a, child, ready);
                continue;
            }
            const int to = g.arc(a).head.front();
            Child moved = child;
            moved.moves[0] = a;
            for (int b : g.outArcs(to))
                if (g.arc(b).data.kind == ArcKind::Transition)
                    offer(b, moved, ready + g.arc(a).data.cost);
        }
    }
    std::stable_sort(children.begin(), children.end(), [](const Child &a, const Child &b) {
        return a.cost_to_go != b.cost_to_go ? a.cost_to_go > b.cost_to_go : a.end > b.end;
    });
    stack_.insert(stack_.end(), children.begin(), children.end());
}

} // namespace lazydash::dash
