#include "lazydash/dash/Histories.h"

#include <algorithm>

namespace lazydash::dash {

namespace {

std::uint64_t mix(std::uint64_t x) { // splitmix64
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}

} // namespace

bool SchedulingConstraints::add(Occupant a, Occupant b) {
    auto &of_a = partners_[a];
    if (std::find(of_a.begin(), of_a.end(), b) != of_a.end())
        return false;
    of_a.push_back(b);
    partners_[b].push_back(a);
    ++size_;
    return true;
}

const std::vector<Occupant> &SchedulingConstraints::with(Occupant o) const {
    static const std::vector<Occupant> none;
    const auto it = partners_.find(o);
    return it == partners_.end() ? none : it->second;
}

Histories::Histories(const MotionHypergraph &hm)
    : hm_(hm), robots_(hm.taskSpace().robots()), objects_(hm.taskSpace().objects()),
      start_vertex_(static_cast<std::size_t>(robots_ + objects_), -1), goals_(static_cast<std::size_t>(objects_), 0) {
    const auto &g = hm.graph();
    for (int v = 0; v < g.numVertices(); ++v)
        if (hm.isGoal(v))
            ++goals_[static_cast<std::size_t>(g.vertex(v).object)];
    for (int a = 0; a < g.numArcs(); ++a) {
        std::array<int, 3> bodies{-1, -1, -1};
        const auto kind = g.arc(a).data.kind;
        if (kind == MotionHypergraph::Arc::Kind::Move || kind == MotionHypergraph::Arc::Kind::Transition) {
            std::size_t n = 0;
            for (int v : g.arc(a).tail)
                for (int b : vertexBodies(v))
                    if (b >= 0)
                        bodies.at(n++) = b;
        }
        arc_bodies_.push_back(bodies);
    }
    for (int v : g.arc(hm.sourceArc()).head)
        for (int b : vertexBodies(v))
            if (b >= 0)
                start_vertex_[static_cast<std::size_t>(b)] = v;
    fired_.push_back({hm.sourceArc(), 0, {kSource, kSource, kSource}, 0});
    frontiers_.assign(static_cast<std::size_t>(numBodies()), kSource);
}

std::array<int, 2> Histories::vertexBodies(int vertex) const {
    const auto &v = hm_.graph().vertex(vertex);
    std::array<int, 2> bodies{-1, -1};
    if (v.robot >= 0)
        bodies[0] = robotBody(v.robot);
    if (v.object >= 0)
        bodies[v.robot >= 0 ? 1 : 0] = objectBody(v.object);
    return bodies;
}

int Histories::vertexAfter(int fired, int body) const {
    if (fired == kSource)
        return start_vertex_[static_cast<std::size_t>(body)];
    for (int v : hm_.graph().arc(arc(fired)).head) {
        const auto b = vertexBodies(v);
        if (b[0] == body || b[1] == body)
            return v;
    }
    return -1;
}

int Histories::previous(int fired, int body) const {
    const auto &f = fired_[static_cast<std::size_t>(fired)];
    const auto &b = bodies(f.arc);
    return f.previous[b[0] == body ? 0 : b[1] == body ? 1 : 2];
}

bool Histories::contains(std::span<const int> joined, int fired) const {
    if (fired == kSource)
        return true;
    // Follow the chain of one of its bodies back.
    const int body = bodies(arc(fired))[0];
    int f = joined[static_cast<std::size_t>(body)];
    while (f > fired)
        f = previous(f, body);
    return f == fired;
}

bool Histories::join(std::span<int> into, int fired) const {
    const auto other = frontier(fired);
    for (int body = 0; body < numBodies(); ++body) {
        auto &mine = into[static_cast<std::size_t>(body)];
        const int theirs = other[static_cast<std::size_t>(body)];
        if (mine == theirs)
            continue;
        // Ids grow along a chain, so the later one must lead back to the earlier one.
        const int earlier = std::min(mine, theirs);
        int f = std::max(mine, theirs);
        mine = f;
        while (f > earlier)
            f = previous(f, body);
        if (f != earlier)
            return false;
    }
    return true;
}

bool Histories::monotone(std::span<const int> joined, int arc) const {
    const auto &g = hm_.graph();
    if (g.arc(arc).data.kind != MotionHypergraph::Arc::Kind::Transition)
        return true;
    for (int t : g.arc(arc).tail) {
        if (g.vertex(t).kind != MotionHypergraph::Vertex::Kind::Object)
            continue;
        const int object = g.vertex(t).object, body = objectBody(object);
        const int put_down = joined[static_cast<std::size_t>(body)];
        if (put_down != kSource && joined[static_cast<std::size_t>(bodies(arc)[0])] == put_down)
            return false;
        int left = goals_[static_cast<std::size_t>(object)];
        for (int f = put_down; f != kSource; f = previous(f, body))
            left -= hm_.isGoal(vertexAfter(f, body));
        if (left == 0)
            return false;
    }
    for (int h : g.arc(arc).head) {
        const auto &to = g.vertex(h);
        if (to.object < 0)
            continue;
        const bool held = to.robot >= 0;
        const int body = objectBody(to.object);
        for (int f = joined[static_cast<std::size_t>(body)];; f = previous(f, body)) {
            const int v = vertexAfter(f, body);
            const auto &was = g.vertex(v);
            if (held ? was.robot >= 0 && was.element == to.element : v == h)
                return false;
            if (f == kSource || (held && was.robot < 0)) // its start, or since it last rested
                break;
        }
    }
    return true;
}

int Histories::fire(int arc, std::span<const int> joined, std::span<const int> producers,
                    std::span<const int> after) {
    const int id = size();
    Fired f{arc, 0, {-1, -1, -1}, 0};
    std::uint64_t inputs = 0;
    for (int p : producers) {
        f.end = std::max(f.end, end(p));
        inputs += mix(hash(p));
    }
    for (int a : after) {
        f.end = std::max(f.end, end(a));
        inputs += mix(~hash(a));
    }
    f.end += hm_.graph().arc(arc).data.cost;
    f.hash = mix(inputs ^ mix(static_cast<std::uint64_t>(arc) + 1));
    const std::size_t at = frontiers_.size();
    frontiers_.insert(frontiers_.end(), joined.begin(), joined.end());
    const auto &b = bodies(arc);
    for (std::size_t i = 0; i < b.size() && b[i] >= 0; ++i) {
        auto &last = frontiers_[at + static_cast<std::size_t>(b[i])];
        f.previous[i] = last;
        last = id;
    }
    fired_.push_back(f);
    if (!after.empty())
        after_.emplace(id, std::vector<int>(after.begin(), after.end()));
    return id;
}

void Histories::shrink(int size) {
    for (int f = size; f < this->size() && !after_.empty(); ++f)
        after_.erase(f);
    fired_.erase(fired_.begin() + size, fired_.end());
    frontiers_.resize(static_cast<std::size_t>(size) * static_cast<std::size_t>(numBodies()));
}

std::vector<int> Histories::all(std::span<const int> joined) const {
    seen_.resize(fired_.size(), 0);
    ++visit_;
    std::vector<int> found;
    for (int body = 0; body < numBodies(); ++body)
        for (int f = joined[static_cast<std::size_t>(body)]; f != kSource; f = previous(f, body)) {
            if (seen_[static_cast<std::size_t>(f)] == visit_)
                continue; // seen through another body, whose chain goes on by itself
            seen_[static_cast<std::size_t>(f)] = visit_;
            found.push_back(f);
        }
    std::sort(found.begin(), found.end());
    return found;
}

std::uint64_t Histories::signature(std::span<const int> joined) const {
    std::uint64_t h = 0;
    for (int f : joined)
        h = mix(h ^ hash(f));
    return h;
}

bool Histories::ordered(std::span<const int> joined, const SchedulingConstraints &constraints) const {
    if (constraints.size() == 0)
        return true;
    // Every occupant with constraints, from the arc that starts it to the one that ends it:
    // a motion is both, a vertex lies between the arcs that reach and leave it.
    struct Use {
        Occupant what;
        int from, to; // to -1: still there
    };
    std::vector<Use> uses;
    const auto add = [&](Occupant o, int from, int to) {
        if (!constraints.with(o).empty())
            uses.push_back({o, from, to});
    };
    for (int body = 0; body < numBodies(); ++body)
        for (int f = joined[static_cast<std::size_t>(body)], next = -1;; next = f, f = previous(f, body)) {
            const int v = vertexAfter(f, body);
            if (vertexBodies(v)[0] == body) // count a held block's vertex once, for its robot
                add({true, v}, f, next);
            if (f == kSource)
                break;
            if (bodies(arc(f))[0] == body)
                add({false, arc(f)}, f, f);
        }
    for (std::size_t i = 0; i < uses.size(); ++i)
        for (std::size_t j = i + 1; j < uses.size(); ++j) {
            const auto &a = uses[i], &b = uses[j];
            const auto &partners = constraints.with(a.what);
            if (std::find(partners.begin(), partners.end(), b.what) == partners.end())
                continue;
            // One must have ended in the history of the other's first arc.
            const auto before = [&](const Use &x, const Use &y) {
                if (x.to < 0)
                    return false;
                if (x.to == y.from) // left by the very arc that begins the other
                    return x.what.vertex;
                return includes(y.from, x.to);
            };
            if (!before(a, b) && !before(b, a))
                return false;
        }
    return true;
}

TaskPlan Histories::plan(std::span<const int> joined) const {
    TaskPlan plan;
    const auto fired = all(joined);
    std::unordered_map<int, int> index;
    for (int f : fired) {
        TaskPlan::Firing firing;
        firing.arc = arc(f);
        const auto dependsOn = [&](int p) {
            if (p == kSource)
                return;
            const int i = index.at(p);
            if (std::find(firing.after.begin(), firing.after.end(), i) == firing.after.end())
                firing.after.push_back(i);
        };
        for (int p : fired_[static_cast<std::size_t>(f)].previous)
            if (p >= 0)
                dependsOn(p);
        if (const auto it = after_.find(f); it != after_.end())
            for (int p : it->second)
                dependsOn(p);
        index.emplace(f, static_cast<int>(plan.firings.size()));
        plan.firings.push_back(std::move(firing));
        plan.cost = std::max(plan.cost, end(f));
    }
    return plan;
}

} // namespace lazydash::dash
