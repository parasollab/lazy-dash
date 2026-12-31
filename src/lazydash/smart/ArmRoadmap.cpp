#include "lazydash/smart/ArmRoadmap.h"

#include "lazydash/smart/Stopwatch.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <random>

namespace lazydash::smart {

namespace {

constexpr int kSampleAttempts = 1000;  // per valid sample
constexpr std::size_t kMaxRoutes = 1'000'000; // before they are forgotten
constexpr std::size_t kContact = 32;   // timesteps before and after a transition in which the hand may touch
                                       // the object, unless its approach is a motion of its own

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

double distance(const std::vector<double> &a, const std::vector<double> &b) {
    double d = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        d += (a[i] - b[i]) * (a[i] - b[i]);
    return std::sqrt(d);
}

/// PRM*: the number of neighbours grows with log n.
std::size_t neighbours(std::size_t n, std::size_t dim) {
    return static_cast<std::size_t>(std::ceil(std::exp(1.0) * (1.0 + 1.0 / static_cast<double>(dim)) *
                                              std::log(static_cast<double>(n) + 1.0)));
}

} // namespace

std::size_t ArmRoadmapParams::steps(const std::vector<double> &a, const std::vector<double> &b) const {
    return static_cast<std::size_t>(
        std::max(1ll, std::llround(distance(a, b) / vmax * static_cast<double>(resolution))));
}

ArmRoadmap::ArmRoadmap(int arm, const Scene &scene, MotionChecks &checks,
                       const std::vector<std::vector<int>> &arrangements, std::uint64_t seed, ArmRoadmapParams params)
    : arm_(arm), checks_(checks), arrangements_(arrangements), params_(params), hands_(scene.grasps.size() + 1) {
    std::mt19937_64 rng(seed);
    const auto &spec = scene.arms[idx(arm)];
    Config q(spec.lower.size());
    for (int i = 0; i < params_.samples; ++i)
        for (int attempt = 0; attempt < kSampleAttempts; ++attempt) {
            for (std::size_t j = 0; j < q.size(); ++j)
                q[j] = std::uniform_real_distribution<double>(spec.lower[j], spec.upper[j])(rng);
            if (checks_.clearOfScene(checks_.addMotion(arm_, {{-1, q, q, 0, -1, -1}}))) {
                vertices_.push_back({q, -1, -1, {}});
                break;
            }
        }
    samples_ = size();
    vertex_uses_.resize(vertices_.size() * hands_);
    for (int v = 0; v < samples_; ++v)
        join(v, 0, samples_);
}

/// Joins `v` to its nearest neighbours among the vertices from `first` to `last`.
void ArmRoadmap::join(int v, int first, int last) {
    std::vector<std::pair<double, int>> near;
    for (int w = first; w < last; ++w)
        if (w != v)
            near.emplace_back(distance(config(v), config(w)), w);
    const std::size_t k = std::min(near.size(), neighbours(near.size(), config(v).size()));
    std::partial_sort(near.begin(), near.begin() + static_cast<std::ptrdiff_t>(k), near.end());
    for (std::size_t i = 0; i < k; ++i) {
        const int w = near[i].second;
        if (edge(v, w) >= 0)
            continue;
        const int e = static_cast<int>(edges_.size());
        edges_.emplace_back(v, w);
        steps_.push_back(params_.steps(config(v), config(w)));
        edge_uses_.resize(edges_.size() * hands_);
        vertices_[idx(v)].links.push_back({w, e, steps_.back()});
        vertices_[idx(w)].links.push_back({v, e, steps_.back()});
    }
}

int ArmRoadmap::add(const Config &q, int spot, int handoff) {
    for (int v = samples_; v < size(); ++v)
        if (this->spot(v) == spot && this->handoff(v) == handoff && distance(config(v), q) < 1e-9)
            return v;
    vertices_.push_back({q, spot, handoff, {}});
    vertex_uses_.resize(vertices_.size() * hands_);
    const int v = size() - 1;
    join(v, 0, samples_);
    join(v, samples_, v);
    return v;
}

int ArmRoadmap::edge(int a, int b) const {
    const bool fewer = links(a).size() <= links(b).size();
    for (const auto &link : links(fewer ? a : b))
        if (link.to == (fewer ? b : a))
            return link.edge;
    return -1;
}

ArmRoadmap::Use &ArmRoadmap::use(int grasp, int from, int to) {
    return from == to ? vertex_uses_[useIndex(grasp, from)] : edge_uses_[useIndex(grasp, edge(from, to))];
}

/// The way between two vertices, divided where the hand begins or ceases to touch something.
std::vector<MotionChecks::Phase> ArmRoadmap::phases(int grasp, int from, int to) const {
    const Vertex &a = vertices_[idx(from)], &b = vertices_[idx(to)];
    // With an object in the hand, only the other arm of a handoff may be touched.
    const auto spot = [&](const Vertex &v) { return grasp < 0 ? v.spot : -1; };
    if (from == to)
        return {{grasp, a.q, a.q, 0, spot(a), a.handoff}};
    const std::size_t n = steps_[idx(edge(from, to))];
    std::size_t first = spot(a) >= 0 || a.handoff >= 0 ? kContact : 0, last = spot(b) >= 0 || b.handoff >= 0 ? kContact : 0;
    if (first + last > n) {
        first = last == 0 ? n : first == 0 ? 0 : n / 2;
        last = n - first;
    }
    const auto at = [&](std::size_t t) {
        Config q(a.q.size());
        for (std::size_t j = 0; j < q.size(); ++j)
            q[j] = a.q[j] + static_cast<double>(t) / static_cast<double>(n) * (b.q[j] - a.q[j]);
        return q;
    };
    std::vector<MotionChecks::Phase> out;
    if (first > 0)
        out.push_back({grasp, a.q, at(first), first, spot(a), a.handoff, true});
    if (first + last < n)
        out.push_back({grasp, at(first), at(n - last), n - first - last, -1, -1});
    if (last > 0)
        out.push_back({grasp, at(n - last), b.q, last, spot(b), b.handoff});
    return out;
}

int ArmRoadmap::motion(int grasp, int from, int to) {
    grasp = checks_.sameAs(arm_, grasp);
    Use &u = use(grasp, from, to);
    int &id = from <= to ? u.forward : u.backward;
    if (id < 0)
        id = checks_.addMotion(arm_, phases(grasp, from, to));
    return id;
}

bool ArmRoadmap::closed(int grasp, int edge, int arrangement) const {
    const Use &u = edge_uses_[useIndex(checks_.sameAs(arm_, grasp), edge)];
    if (u.status == Status::Invalid)
        return true;
    if (u.blocked.empty())
        return false;
    const auto &occupied = arrangements_[idx(arrangement)];
    return std::any_of(u.blocked.begin(), u.blocked.end(),
                       [&](int s) { return std::find(occupied.begin(), occupied.end(), s) != occupied.end(); });
}

bool ArmRoadmap::clearOfScene(int grasp, int from, int to) {
    const int id = motion(grasp, from, to);
    Use &u = use(grasp, from, to);
    if (u.status == Status::Unknown) {
        ++checked_;
        u.status = checks_.clearOfScene(id) ? Status::Valid : Status::Invalid;
    }
    return u.status == Status::Valid;
}

void ArmRoadmap::checkAll(double end) {
    for (int grasp = -1; grasp + 1 < static_cast<int>(hands_); ++grasp)
        for (std::size_t e = 0; e < edges_.size() && cpuTime() < end; ++e)
            clearOfScene(checks_.sameAs(arm_, grasp), edges_[e].first, edges_[e].second);
}

bool ArmRoadmap::usable(int grasp, int from, int to, int arrangement) {
    grasp = checks_.sameAs(arm_, grasp);
    const int e = from == to ? -1 : edge(from, to);
    if ((e >= 0 && closed(grasp, e, arrangement)) || !clearOfScene(grasp, from, to))
        return false;
    for (const int spot : arrangements_[idx(arrangement)])
        if (!checks_.clearOfSpot(motion(grasp, from, to), spot)) {
            if (e >= 0)
                use(grasp, from, to).blocked.push_back(spot);
            return false;
        }
    return true;
}

double ArmRoadmap::estimate(int from, int to) const {
    return distance(config(from), config(to)) / params_.vmax * static_cast<double>(params_.resolution);
}

const ArmRoadmap::Route &ArmRoadmap::route(int grasp, int from, int to, int arrangement) {
    grasp = checks_.sameAs(arm_, grasp);
    if (routes_.size() > kMaxRoutes)
        routes_.clear();
    Route &route = routes_[{grasp, from, to, arrangement}];
    // New vertices can make it shorter; if edges turn out to be unusable, it matters if it has them.
    bool valid = route.vertices == size();
    for (std::size_t i = 0; i + 1 < route.path.size() && valid; ++i)
        valid = !closed(grasp, edge(route.path[i], route.path[i + 1]), arrangement);
    if (!valid)
        search(route, grasp, from, to, arrangement);
    return route;
}

/// A*, with the straight way as the estimate.
void ArmRoadmap::search(Route &route, int grasp, int from, int to, int arrangement) {
    route = {kUnreachable, {}, size()};
    labels_.resize(vertices_.size());
    ++search_;
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    labels_[idx(from)] = {search_, -1, 0.0, estimate(from, to)};
    open.push({labels_[idx(from)].to_go, from});
    while (!open.empty()) {
        const auto [total, v] = open.top();
        open.pop();
        const Label here = labels_[idx(v)];
        if (total > here.steps + here.to_go)
            continue;
        if (v == to) {
            route.steps = here.steps;
            for (int w = to; w >= 0; w = labels_[idx(w)].before)
                route.path.push_back(w);
            std::reverse(route.path.begin(), route.path.end());
            return;
        }
        for (const auto &link : links(v)) {
            Label &next = labels_[idx(link.to)];
            const bool fresh = next.search != search_;
            const double steps = here.steps + static_cast<double>(link.steps);
            if ((!fresh && steps >= next.steps) || closed(grasp, link.edge, arrangement))
                continue;
            next = {search_, v, steps, fresh ? estimate(link.to, to) : next.to_go};
            open.push({steps + next.to_go, link.to});
        }
    }
}

} // namespace lazydash::smart
