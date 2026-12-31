#include "lazydash/dash/Roadmap.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>

namespace lazydash::dash {

double Roadmap::distance(const Config &a, const Config &b) {
    double d = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        d += (a[i] - b[i]) * (a[i] - b[i]);
    return std::sqrt(d);
}

int Roadmap::addNode(Config q, int geometry) {
    nodes_.push_back(std::move(q));
    geometry_.push_back(geometry < 0 ? ids_.next() : geometry);
    out_.emplace_back();
    steps_to_.clear();
    return numNodes() - 1;
}

int Roadmap::findNode(const Config &q) const {
    for (int v = 0; v < numNodes(); ++v)
        if (distance(node(v), q) < 1e-9)
            return v;
    return -1;
}

int Roadmap::addEdge(int a, int b, Step steps, int geometry) {
    const int e = static_cast<int>(edges_.size());
    if (geometry < 0)
        geometry = ids_.next();
    edges_.push_back({a, b, steps, geometry});
    edges_.push_back({b, a, steps, geometry});
    out_[static_cast<std::size_t>(a)].push_back(e);
    out_[static_cast<std::size_t>(b)].push_back(e + 1);
    steps_to_.clear();
    return e;
}

bool Roadmap::adjacent(int a, int b) const {
    return std::any_of(out(a).begin(), out(a).end(), [&](int e) { return edge(e).to == b; });
}

std::vector<int> Roadmap::nearest(int v, int k) const {
    std::vector<std::pair<double, int>> near;
    for (int w = 0; w < numNodes(); ++w)
        if (w != v)
            near.emplace_back(distance(node(v), node(w)), w);
    std::sort(near.begin(), near.end());
    std::vector<int> ids;
    for (std::size_t i = 0; i < near.size() && i < static_cast<std::size_t>(k); ++i)
        ids.push_back(near[i].second);
    return ids;
}

std::vector<int> Roadmap::components() const {
    std::vector<int> component(nodes_.size(), -1);
    int count = 0;
    for (int root = 0; root < numNodes(); ++root) {
        if (component[static_cast<std::size_t>(root)] >= 0)
            continue;
        std::vector<int> open{root};
        component[static_cast<std::size_t>(root)] = count;
        while (!open.empty()) {
            const int v = open.back();
            open.pop_back();
            for (int e : out(v)) {
                auto &c = component[static_cast<std::size_t>(edge(e).to)];
                if (c < 0) {
                    c = count;
                    open.push_back(edge(e).to);
                }
            }
        }
        ++count;
    }
    return component;
}

Roadmap::Config Roadmap::along(int e, Step step) const {
    const auto &a = node(edge(e).from), &b = node(edge(e).to);
    const double t = static_cast<double>(step) / edge(e).steps;
    Config q(a.size());
    for (std::size_t i = 0; i < q.size(); ++i)
        q[i] = a[i] + t * (b[i] - a[i]);
    return q;
}

const std::vector<Step> &Roadmap::stepsTo(int goal) const {
    steps_to_.resize(nodes_.size());
    auto &entry = steps_to_[static_cast<std::size_t>(goal)];
    if (entry)
        return *entry;
    std::vector<Step> steps(nodes_.size(), kNever);
    using Item = std::pair<Step, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    steps[static_cast<std::size_t>(goal)] = 0;
    open.push({0, goal});
    while (!open.empty()) {
        const auto [s, v] = open.top();
        open.pop();
        if (s > steps[static_cast<std::size_t>(v)])
            continue;
        for (int e : out(v)) { // edges are symmetric
            auto &best = steps[static_cast<std::size_t>(edge(e).to)];
            if (s + edge(e).steps < best) {
                best = s + edge(e).steps;
                open.push({best, edge(e).to});
            }
        }
    }
    entry = std::make_shared<const std::vector<Step>>(std::move(steps));
    return *entry;
}

} // namespace lazydash::dash
