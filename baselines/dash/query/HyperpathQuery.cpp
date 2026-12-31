#include "dash/query/HyperpathQuery.h"

#include <algorithm>
#include <stdexcept>

namespace lazydash::dash {

namespace {

using ArcKind = MotionHypergraph::Arc::Kind;

std::uint64_t meetingKey(int place, int robot, int last) {
    return static_cast<std::uint64_t>(place) << 40 | static_cast<std::uint64_t>(robot) << 32 |
           static_cast<std::uint32_t>(last);
}

} // namespace

HyperpathQuery::HyperpathQuery(const MotionHypergraph &hm, const SchedulingConstraints &constraints,
                               std::unordered_set<std::uint64_t> &returned, std::size_t max_memory)
    : hm_(hm), constraints_(constraints), returned_(returned), max_memory_(max_memory), histories_(hm),
      reached_(static_cast<std::size_t>(hm.graph().numVertices())),
      instances_(static_cast<std::size_t>(hm.graph().numArcs())),
      brought_(static_cast<std::size_t>(hm.taskHypergraph().robots()), 0) {
    const int objects = hm.taskHypergraph().objects();
    if (objects > 63)
        throw std::invalid_argument("HyperpathQuery: at most 63 objects");
    all_objects_ = (std::uint64_t{1} << objects) - 1;
    for (int v : hm.graph().arc(hm.sourceArc()).head) {
        reached_[static_cast<std::size_t>(v)].push_back(ExtendedHypergraph::kSource);
        file(v, hm.graph().vertex(v).robot, ExtendedHypergraph::kSource);
    }
    expand(ExtendedHypergraph::kSource);
}

void HyperpathQuery::file(int place, int own, int fired, std::uint64_t at_goal) {
    if (own < 0)
        return;
    const auto last = [&](int history, int robot) {
        return histories_.frontier(history)[static_cast<std::size_t>(histories_.robotBody(robot))];
    };
    for (int r = 0; r < hm_.taskHypergraph().robots(); ++r) {
        if (r == own)
            continue;
        const int known = last(fired, r);
        const std::uint64_t objects = moved(fired, own, last(known, own));
        auto &groups = meetings_[meetingKey(place, r, known)];
        auto it = std::find_if(groups.begin(), groups.end(),
                               [&](const Meeting &m) { return m.moved == objects && m.at_goal == at_goal; });
        if (it == groups.end())
            it = groups.insert(groups.end(), Meeting{objects, at_goal, {}});
        it->fired.push_back(fired);
    }
}

std::uint64_t HyperpathQuery::moved(int fired, int robot, int since) const {
    const auto frontier = histories_.frontier(fired);
    std::uint64_t objects = 0;
    for (int o = 0; o < hm_.taskHypergraph().objects(); ++o) {
        const int last = frontier[static_cast<std::size_t>(histories_.objectBody(o))];
        const auto &by = histories_.bodies(histories_.arc(last));
        if (last > since && std::find(by.begin(), by.end(), histories_.robotBody(robot)) != by.end())
            objects |= std::uint64_t{1} << o;
    }
    return objects;
}

template <class Visit>
void HyperpathQuery::forEachMeeting(int place, int other, int fired, int robot, Visit &&visit) const {
    const auto last = [&](int history, int r) {
        return histories_.frontier(history)[static_cast<std::size_t>(histories_.robotBody(r))];
    };
    const int known = last(fired, other);
    for (int f = last(fired, robot);; f = histories_.previous(f, histories_.robotBody(robot))) {
        if (const auto it = meetings_.find(meetingKey(place, robot, f)); it != meetings_.end()) {
            // If `fired` knows no more of the other robot than `f` did, then both have been on
            // their own since, and must have moved different objects.
            const std::uint64_t mine = last(f, other) == known ? moved(fired, robot, f) : 0;
            for (const auto &m : it->second)
                if ((m.moved & mine) == 0)
                    visit(m);
        }
        if (f <= last(known, robot))
            return;
    }
}

std::size_t HyperpathQuery::memory() const {
    const auto explored = static_cast<std::size_t>(histories_.size());
    const auto bodies = static_cast<std::size_t>(histories_.numBodies());
    return explored * (60 + 4 * bodies) + meetings_.size() * 150 + open_.size() * sizeof(Candidate) + after_.size() * 60;
}

std::optional<TaskPlan> HyperpathQuery::next(Clock::time_point deadline) {
    for (int steps = 0;; ++steps) {
        while (!found_.empty()) {
            const auto placements = std::move(found_.back());
            found_.pop_back();
            std::uint64_t signature = 0;
            std::vector<int> joined(static_cast<std::size_t>(histories_.numBodies()), ExtendedHypergraph::kSource);
            for (int f : placements) {
                signature += histories_.hash(f);
                histories_.join(joined, f);
            }
            if (returned_.insert(signature).second)
                return histories_.plan(joined);
        }
        if (open_.empty())
            return std::nullopt;
        if (steps % 256 == 0 && (memory() >= max_memory_ || Clock::now() >= deadline)) {
            limited_ = true;
            return std::nullopt;
        }
        const Candidate c = open_.top();
        open_.pop();
        const int fired = explore(c);
        if (fired < 0)
            continue;
        collectPlans(fired);
        expand(fired);
    }
}

int HyperpathQuery::explore(const Candidate &c) {
    const auto first = histories_.frontier(c.producers[0]);
    std::vector<int> joined(first.begin(), first.end());
    if (c.producers[1] >= 0)
        histories_.join(joined, c.producers[1]);
    static const std::vector<int> none;
    const auto &after = c.after < 0 ? none : after_[static_cast<std::size_t>(c.after)];
    for (int a : after)
        histories_.join(joined, a);
    // Histories that only meet here may hold constrained pairs in no particular order.
    if ((c.producers[1] >= 0 || !after.empty()) && !histories_.ordered(joined, constraints_))
        return -1;
    const std::size_t producers = c.producers[1] >= 0 ? 2 : 1;
    const int fired = histories_.fire(c.arc, joined, std::span(c.producers).first(producers), after);
    for (int v : hm_.graph().arc(c.arc).head) {
        reached_[static_cast<std::size_t>(v)].push_back(fired);
        file(v, hm_.graph().vertex(v).robot, fired);
    }
    instances_[static_cast<std::size_t>(c.arc)].push_back(fired);
    return fired;
}

void HyperpathQuery::expand(int fired) {
    const auto &g = hm_.graph();
    const bool moved = fired != ExtendedHypergraph::kSource && g.arc(histories_.arc(fired)).data.kind == ArcKind::Move;
    const auto heads = g.arc(histories_.arc(fired)).head;
    for (int v : heads)
        for (int a : g.outArcs(v)) {
            const auto &arc = g.arc(a);
            if (arc.data.kind == ArcKind::Move) {
                if (!moved) // a move goes directly to where the next transition begins
                    consider(a, {fired, -1});
            } else if (arc.data.kind == ArcKind::Transition && !hm_.isDeadEnd(a)) {
                if (arc.tail.size() == 1) {
                    consider(a, {fired, -1});
                    continue;
                }
                const int other = arc.tail[0] == v ? arc.tail[1] : arc.tail[0];
                const auto pair = [&](int partner) {
                    if (partner != fired || v < other) // both tails from one arc: once
                        consider(a, {fired, partner == fired ? -1 : partner});
                };
                if (g.vertex(v).robot >= 0 && g.vertex(other).robot >= 0)
                    forEachMeeting(other, g.vertex(other).robot, fired, g.vertex(v).robot, [&](const Meeting &m) {
                        std::for_each(m.fired.begin(), m.fired.end(), pair);
                    });
                else
                    std::for_each(reached_[static_cast<std::size_t>(other)].begin(),
                                  reached_[static_cast<std::size_t>(other)].end(), pair);
            }
        }
    if (constraints_.size() == 0 || fired == ExtendedHypergraph::kSource)
        return;
    // Arcs that could already be fired may now also wait for this one, which another robot did.
    const int robot = histories_.bodies(histories_.arc(fired))[0];
    for (int a : released(fired)) {
        auto tail = g.arc(a).tail;
        if (g.vertex(tail[0]).robot < 0)
            std::swap(tail[0], tail[1]); // a pick: the robot's vertex first
        const int first_robot = g.vertex(tail[0]).robot;
        if (first_robot == robot || (tail.size() > 1 && g.vertex(tail[1]).robot == robot))
            continue;
        const auto wait = [&](int first) {
            const bool first_moved =
                first != ExtendedHypergraph::kSource && g.arc(histories_.arc(first)).data.kind == ArcKind::Move;
            if (g.arc(a).data.kind == ArcKind::Move && first_moved)
                return;
            if (tail.size() == 1) {
                consider(a, {first, -1}, fired);
                return;
            }
            const auto pair = [&](int second) { consider(a, {first, second == first ? -1 : second}, fired); };
            if (g.vertex(tail[1]).robot >= 0)
                forEachMeeting(tail[1], g.vertex(tail[1]).robot, first, first_robot, [&](const Meeting &m) {
                    std::for_each(m.fired.begin(), m.fired.end(), pair);
                });
            else
                std::for_each(reached_[static_cast<std::size_t>(tail[1])].begin(),
                              reached_[static_cast<std::size_t>(tail[1])].end(), pair);
        };
        forEachMeeting(tail[0], first_robot, fired, robot,
                       [&](const Meeting &m) { std::for_each(m.fired.begin(), m.fired.end(), wait); });
    }
}

bool HyperpathQuery::producersLast(int arc, std::array<int, 2> producers, std::span<const int> joined) const {
    // Every body of the arc must still be where a producer left it.
    for (int body : histories_.bodies(arc))
        if (body >= 0) {
            const int last = joined[static_cast<std::size_t>(body)];
            if (last != producers[0] && last != producers[1])
                return false;
        }
    return true;
}

void HyperpathQuery::consider(int arc, std::array<int, 2> producers, int forced) {
    const auto first = histories_.frontier(producers[0]);
    scratch_.assign(first.begin(), first.end());
    if (producers[1] >= 0 && !histories_.join(scratch_, producers[1]))
        return;
    if (!producersLast(arc, producers, scratch_) || !histories_.monotone(scratch_, arc))
        return;
    std::vector<int> after;
    if (constraints_.size() == 0) {
        queue(arc, producers, after);
        return;
    }
    if (forced >= 0) {
        if (histories_.contains(scratch_, forced) || !histories_.join(scratch_, forced) ||
            !producersLast(arc, producers, scratch_))
            return;
        after.push_back(forced);
    }
    const auto joined = scratch_;
    order(arc, producers, joined, after, releases(arc, forced), 0);
}

void HyperpathQuery::order(int arc, std::array<int, 2> producers, const std::vector<int> &joined,
                           std::vector<int> &after, const std::vector<int> &candidates, std::size_t first) {
    if (!blocked(arc, joined))
        queue(arc, producers, after);
    for (std::size_t i = first; i < candidates.size(); ++i) {
        const int z = candidates[i];
        if (histories_.contains(joined, z) ||
            std::any_of(after.begin(), after.end(), [&](int a) { return histories_.includes(z, a); }))
            continue; // waiting for one of them would be enough
        auto wider = joined;
        if (!histories_.join(wider, z) || !producersLast(arc, producers, wider))
            continue;
        after.push_back(z);
        order(arc, producers, wider, after, candidates, i + 1);
        after.pop_back();
    }
}

void HyperpathQuery::queue(int arc, std::array<int, 2> producers, const std::vector<int> &after) {
    const auto &a = hm_.graph().arc(arc);
    Candidate c;
    c.arc = arc;
    c.producers = producers;
    for (int p : producers)
        if (p >= 0)
            c.end = std::max(c.end, histories_.end(p));
    for (int z : after)
        c.end = std::max(c.end, histories_.end(z));
    c.end += a.data.cost;
    Step rest = 0;
    for (int h : a.head) { // with constraints, an arm alone may also move just to make way
        const bool goes_on = a.data.kind == ArcKind::Move && (constraints_.size() == 0 || hm_.graph().vertex(h).object >= 0);
        rest = std::max(rest, goes_on ? hm_.costToGoAfterMove(h) : hm_.costToGo(h));
    }
    if (rest >= kNever)
        return;
    c.bound = c.end + rest;
    if (!after.empty()) {
        c.after = static_cast<int>(after_.size());
        after_.push_back(after);
    }
    open_.push(c);
}

bool HyperpathQuery::blocked(int arc, std::span<const int> joined) const {
    const auto &own = histories_.bodies(arc);
    const auto occupied = [&](Occupant o) {
        for (const auto &p : constraints_.with(o))
            if (p.vertex)
                for (int body : histories_.vertexBodies(p.id))
                    if (body >= 0 && std::find(own.begin(), own.end(), body) == own.end() &&
                        histories_.vertexAfter(joined[static_cast<std::size_t>(body)], body) == p.id)
                        return true;
        return false;
    };
    if (occupied({false, arc}))
        return true;
    const auto &head = hm_.graph().arc(arc).head;
    return std::any_of(head.begin(), head.end(), [&](int h) { return occupied({true, h}); });
}

std::vector<int> HyperpathQuery::releases(int arc, int before) const {
    std::vector<int> out;
    const auto add = [&](int a) {
        for (int f : instances_[static_cast<std::size_t>(a)])
            if (before < 0 || f < before)
                out.push_back(f);
    };
    const auto collect = [&](Occupant o) {
        for (const auto &p : constraints_.with(o)) {
            if (!p.vertex)
                add(p.id);
            else
                for (int a : hm_.graph().outArcs(p.id))
                    add(a);
        }
    };
    collect({false, arc});
    for (int h : hm_.graph().arc(arc).head)
        collect({true, h});
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<int> HyperpathQuery::released(int fired) const {
    const auto &g = hm_.graph();
    std::vector<int> out;
    const auto collect = [&](Occupant o) {
        for (const auto &p : constraints_.with(o)) {
            if (!p.vertex) {
                out.push_back(p.id);
                continue;
            }
            for (int a : g.inArcs(p.id))
                if (g.arc(a).data.kind != ArcKind::Source && !hm_.isDeadEnd(a))
                    out.push_back(a);
        }
    };
    collect({false, histories_.arc(fired)});
    for (int t : g.arc(histories_.arc(fired)).tail)
        collect({true, t});
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::uint64_t HyperpathQuery::atGoal(std::span<const int> joined) const {
    std::uint64_t mask = 0;
    for (int o = 0; o < hm_.taskHypergraph().objects(); ++o) {
        const int body = histories_.objectBody(o);
        if (hm_.isGoal(histories_.vertexAfter(joined[static_cast<std::size_t>(body)], body)))
            mask |= std::uint64_t{1} << o;
    }
    return mask;
}

void HyperpathQuery::collectPlans(int fired) {
    // The sink's tail set: a placement at a goal for every object. The last ones, at most
    // one per robot, contain the others in their histories. `fired` is the latest of them.
    const auto &arc = hm_.graph().arc(histories_.arc(fired));
    if (!std::any_of(arc.head.begin(), arc.head.end(), [&](int h) { return hm_.isGoal(h); }))
        return;
    const auto frontier = histories_.frontier(fired);
    GoalPlacements chosen{fired};
    collectPlans(chosen, {frontier.begin(), frontier.end()}, 0);
    const int robot = histories_.bodies(histories_.arc(fired))[0];
    const std::uint64_t at_goal = atGoal(histories_.frontier(fired));
    brought_[static_cast<std::size_t>(robot)] |= at_goal;
    file(goalsOf(robot), robot, fired, at_goal);
}

void HyperpathQuery::collectPlans(GoalPlacements &chosen, const std::vector<int> &joined, int next_robot) {
    const std::uint64_t missing = all_objects_ & ~atGoal(joined);
    if (missing == 0) {
        if (histories_.ordered(joined, constraints_))
            found_.push_back(chosen);
        return;
    }
    const int robots = hm_.taskHypergraph().robots();
    const auto used = [&](int r) {
        return std::any_of(chosen.begin(), chosen.end(),
                           [&](int f) { return histories_.bodies(histories_.arc(f))[0] == r; });
    };
    const int fired = chosen.front(), robot = histories_.bodies(histories_.arc(fired))[0];
    for (int r = next_robot; r < robots; ++r) {
        if (used(r))
            continue;
        std::uint64_t later = 0; // what the robots after r could still bring to goals
        for (int s = r + 1; s < robots; ++s)
            if (!used(s))
                later |= brought_[static_cast<std::size_t>(s)];
        const auto add = [&](int f) {
            if (std::any_of(chosen.begin(), chosen.end(), [&](int c) { return histories_.includes(f, c); }))
                return;
            auto wider = joined;
            if (!histories_.join(wider, f))
                return;
            // The chosen placements must stay the last word on their objects.
            chosen.push_back(f);
            if (std::all_of(chosen.begin(), chosen.end(), [&](int c) {
                    const int body = histories_.bodies(histories_.arc(c))[1];
                    return wider[static_cast<std::size_t>(body)] == c;
                }))
                collectPlans(chosen, wider, r + 1);
            chosen.pop_back();
        };
        forEachMeeting(goalsOf(r), r, fired, robot, [&](const Meeting &m) {
            if ((m.at_goal & missing) != 0 && (missing & ~(m.at_goal | later)) == 0)
                std::for_each(m.fired.begin(), m.fired.end(), add);
        });
    }
}

} // namespace lazydash::dash
