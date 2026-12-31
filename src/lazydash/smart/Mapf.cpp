#include "lazydash/smart/Mapf.h"

#include "lazydash/smart/Stopwatch.h"

#include "Highs.h"

#include <algorithm>
#include <utility>

namespace lazydash::smart {

namespace {

constexpr double kInfinity = 1e18;

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

/// Costs per time step and vertex.
class Table {
public:
    Table(int steps, int vertices)
        : vertices_(vertices), cost_(static_cast<std::size_t>((steps + 1) * vertices), kInfinity) {}
    double &operator()(int t, int v) { return cost_[idx(t * vertices_ + v)]; }
    double operator()(int t, int v) const { return cost_[idx(t * vertices_ + v)]; }

private:
    int vertices_;
    std::vector<double> cost_;
};

/// C'(e) of the paper; time steps count from 1.
double weighted(int t, const ModeEdge &e) { return (t + 1) * e.cost; }

} // namespace

Mapf::Mapf(const ModeGraph &graph, Guidance guidance)
    : graph_(graph), guidance_(guidance), banned_(idx(graph.numObjects() * graph.numEdges()), 0) {
    for (int e = 0; e < graph.numEdges(); ++e) // to a region that is there for another object
        if (const int to = graph.edge(e).to; !graph.isArm(to) && graph.region(to).object >= 0)
            for (int o = 0; o < graph.numObjects(); ++o)
                banned_[index(o, e)] = o != graph.region(to).object && to != graph.goals()[idx(o)];
}

void Mapf::ban(const Action &action) {
    banned_[index(action.object, action.edge)] = 1;
    known_.clear();
}

const std::optional<Plan> &Mapf::solve(const ModalState &state, double seconds) {
    const auto [it, fresh] = known_.try_emplace(state);
    if (fresh) {
        const Stopwatch watch(stats_.seconds);
        ++stats_.queries;
        it->second = compute(state, seconds);
    }
    return it->second;
}

ModalState Mapf::apply(ModalState state, const Step &step) const {
    for (const auto &a : step)
        state[idx(a.object)] = graph_.edge(a.edge).to;
    return state;
}

bool Mapf::allowed(const ModalState &state, const Step &step) const {
    std::vector<int> moving(idx(graph_.numVertices()), 0), there(moving);
    for (const auto &a : step) {
        const auto &e = graph_.edge(a.edge);
        if (state[idx(a.object)] != e.from || banned(a) || ++moving[idx(e.from)] > graph_.capacity(e.from) ||
            ++moving[idx(e.to)] > graph_.capacity(e.to))
            return false;
    }
    for (const int v : apply(state, step))
        if (++there[idx(v)] > graph_.capacity(v))
            return false;
    return true;
}

std::vector<Step> Mapf::asSteps(const Paths &paths) {
    std::vector<Step> steps;
    for (std::size_t i = 0; i < paths.size(); ++i)
        for (std::size_t t = 0; t < paths[i].size(); ++t)
            if (paths[i][t] >= 0) {
                steps.resize(std::max(steps.size(), t + 1));
                steps[t].push_back({static_cast<int>(i), paths[i][t]});
            }
    // Only the largest cost counts, so a solution can have a step in which nothing moves.
    std::erase_if(steps, [](const Step &s) { return s.empty(); });
    return steps;
}

std::optional<Plan> Mapf::compute(const ModalState &state, double seconds) {
    Plan plan;
    if (guidance_ == Guidance::Smart) {
        const int full = std::max(graph_.numArms() * graph_.numObjects(), 1); // T_max = r k
        const double end = cpuTime() + seconds;
        std::optional<Paths> paths; // T_max can be too short: trading places takes 8 steps in the paper
        for (int horizon = full; horizon <= 8 * full && !paths && !out_of_time_; horizon *= 2)
            paths = program(state, horizon, end - cpuTime());
        if (!paths)
            return std::nullopt;
        plan.steps = asSteps(*paths);
        plan.left = static_cast<int>(plan.steps.size());
        return plan;
    }
    if (guidance_ == Guidance::Sequential) {
        for (int i = 0; i < graph_.numObjects(); ++i) {
            if (state[idx(i)] == graph_.goals()[idx(i)])
                continue;
            const bool next = plan.steps.empty(); // the later ones only count for `left`
            std::vector<int> others(idx(graph_.numVertices()), 0);
            for (int j = 0; j < graph_.numObjects() && next; ++j)
                others[idx(state[idx(j)])] += j != i;
            const auto own = path(i, state[idx(i)], others);
            if (!own)
                return std::nullopt;
            plan.left += static_cast<int>(own->size());
            for (std::size_t t = 0; t < own->size() && next; ++t)
                plan.steps.push_back({{i, (*own)[t]}});
        }
        return plan;
    }
    // Greedy: as many of the objects' next moves as can take place together, in the scene's order.
    Paths paths;
    for (int i = 0; i < graph_.numObjects(); ++i) {
        auto own = path(i, state[idx(i)], std::vector<int>(idx(graph_.numVertices()), 0));
        if (!own)
            return std::nullopt;
        plan.left += static_cast<int>(own->size());
        paths.push_back(std::move(*own));
    }
    Step first;
    for (int i = 0; i < graph_.numObjects(); ++i) {
        auto &own = paths[idx(i)];
        if (own.empty())
            continue;
        first.push_back({i, own.front()});
        if (allowed(state, first)) {
            own.erase(own.begin());
        } else {
            first.pop_back();
        }
    }
    plan.steps = asSteps(paths);
    plan.steps.insert(plan.steps.begin(), first);
    return plan;
}

/// The cheapest path of one object past `others`: how many objects rest at each vertex.
std::optional<std::vector<int>> Mapf::path(int object, int start, const std::vector<int> &others) const {
    const int n = graph_.numVertices(), goal = graph_.goals()[idx(object)];
    Table cost(n, n);
    std::vector<int> by(idx((n + 1) * n), -1); // the last edge
    cost(0, start) = 0.0;
    int length = 0;
    for (int t = 0; t < n; ++t) {
        for (int e = 0; e < graph_.numEdges(); ++e) {
            const auto &[from, to, type, distance] = graph_.edge(e);
            const double c = cost(t, from) + weighted(t, graph_.edge(e));
            if (c < cost(t + 1, to) && !banned({object, e}) && others[idx(to)] < graph_.capacity(to)) {
                cost(t + 1, to) = c;
                by[idx((t + 1) * n + to)] = e;
            }
        }
        if (cost(t + 1, goal) < cost(length, goal))
            length = t + 1;
    }
    if (cost(length, goal) >= kInfinity)
        return std::nullopt;
    std::vector<int> edges(idx(length));
    for (int t = length, v = goal; t > 0; --t) {
        edges[idx(t - 1)] = by[idx(t * n + v)];
        v = graph_.edge(edges[idx(t - 1)]).from;
    }
    return edges;
}

/// The integer program. x(i, t, a) = 1 if object i uses arc a (an edge, or staying at a
/// vertex) at step t.
std::optional<Mapf::Paths> Mapf::program(const ModalState &state, int horizon, double seconds) {
    if (out_of_time_ = seconds <= 0.0; out_of_time_)
        return std::nullopt;
    const int k = graph_.numObjects(), n = graph_.numVertices(), edges = graph_.numEdges();
    struct Column {
        int object, t, arc;
        double cost;
    };
    std::vector<Column> columns;
    const auto from = [&](int arc) { return arc < edges ? graph_.edge(arc).from : arc - edges; };
    const auto to = [&](int arc) { return arc < edges ? graph_.edge(arc).to : arc - edges; };
    for (int i = 0; i < k; ++i) { // only arcs on a way from the start to the goal
        std::vector<char> before(idx((horizon + 1) * n), 0), after(before);
        const auto at = [&](int t, int v) { return idx(t * n + v); };
        const auto usable = [&](int arc) { return arc >= edges || !banned({i, arc}); };
        before[at(0, state[idx(i)])] = 1;
        after[at(horizon, graph_.goals()[idx(i)])] = 1;
        for (int t = 0; t < horizon; ++t)
            for (int a = 0; a < edges + n; ++a)
                before[at(t + 1, to(a))] |= usable(a) && before[at(t, from(a))];
        for (int t = horizon - 1; t >= 0; --t)
            for (int a = 0; a < edges + n; ++a)
                after[at(t, from(a))] |= usable(a) && after[at(t + 1, to(a))];
        if (!after[at(0, state[idx(i)])])
            return std::nullopt;
        for (int t = 0; t < horizon; ++t)
            for (int a = 0; a < edges + n; ++a)
                if (usable(a) && before[at(t, from(a))] && after[at(t + 1, to(a))])
                    columns.push_back({i, t, a, a < edges ? weighted(t, graph_.edge(a)) : 0.0});
    }

    HighsLp lp;
    const int variables = static_cast<int>(columns.size()), worst = variables; // the last one: the maximum
    std::vector<std::vector<std::pair<int, double>>> entries(idx(variables + 1));
    const auto addRow = [&](double lower, double upper) {
        lp.row_lower_.push_back(lower);
        lp.row_upper_.push_back(upper);
        return static_cast<int>(lp.row_lower_.size()) - 1;
    };
    // Each object flows from its start to its goal.
    std::vector<int> flow(idx(k * (horizon + 1) * n), -1);
    const auto flowRow = [&](int i, int t, int v) {
        int &row = flow[idx((i * (horizon + 1) + t) * n + v)];
        if (row < 0) {
            const double net = (t == horizon && v == graph_.goals()[idx(i)]) - (t == 0 && v == state[idx(i)]);
            row = addRow(net, net);
        }
        return row;
    };
    for (int j = 0; j < variables; ++j) {
        const auto &c = columns[idx(j)];
        entries[idx(j)].push_back({flowRow(c.object, c.t, from(c.arc)), -1.0});
        entries[idx(j)].push_back({flowRow(c.object, c.t + 1, to(c.arc)), 1.0});
    }
    // The maximum is no less than the cost of any object.
    std::vector<int> total;
    for (int i = 0; i < k; ++i) {
        total.push_back(addRow(-kHighsInf, 0.0));
        entries[idx(worst)].push_back({total.back(), -1.0});
    }
    for (int j = 0; j < variables; ++j)
        if (const auto &c = columns[idx(j)]; c.cost > 0.0)
            entries[idx(j)].push_back({total[idx(c.object)], c.cost});
    // Capacities: of the moves over the edges of a vertex, and of the objects at it.
    std::vector<std::vector<int>> moves(idx(horizon * n)), stays(moves);
    for (int j = 0; j < variables; ++j) {
        const auto &c = columns[idx(j)];
        if (c.arc < edges) {
            moves[idx(c.t * n + from(c.arc))].push_back(j);
            moves[idx(c.t * n + to(c.arc))].push_back(j);
        }
        stays[idx(c.t * n + to(c.arc))].push_back(j);
    }
    for (const auto *group : {&moves, &stays})
        for (std::size_t r = 0; r < group->size(); ++r) {
            const int capacity = graph_.capacity(static_cast<int>(r) % n);
            if (static_cast<int>((*group)[r].size()) <= capacity)
                continue;
            const int row = addRow(-kHighsInf, capacity);
            for (const int j : (*group)[r])
                entries[idx(j)].push_back({row, 1.0});
        }

    lp.num_col_ = variables + 1;
    lp.num_row_ = static_cast<HighsInt>(lp.row_lower_.size());
    lp.a_matrix_.format_ = MatrixFormat::kColwise;
    lp.a_matrix_.start_ = {0};
    for (const auto &column : entries) {
        for (const auto &[row, value] : column) {
            lp.a_matrix_.index_.push_back(row);
            lp.a_matrix_.value_.push_back(value);
        }
        lp.a_matrix_.start_.push_back(static_cast<HighsInt>(lp.a_matrix_.index_.size()));
    }
    lp.col_lower_.assign(idx(variables + 1), 0.0);
    lp.col_upper_.assign(idx(variables), 1.0);
    lp.col_upper_.push_back(kHighsInf);
    lp.col_cost_.assign(idx(variables), 0.0);
    lp.col_cost_.push_back(1.0);
    lp.integrality_.assign(idx(variables), HighsVarType::kInteger);
    lp.integrality_.push_back(HighsVarType::kContinuous);

    ++stats_.programs;
    Highs solver;
    solver.setOptionValue("output_flag", false);
    solver.setOptionValue("threads", 1);
    solver.setOptionValue("time_limit", seconds);
    solver.setOptionValue("mip_rel_gap", 1e-6);
    solver.passModel(std::move(lp));
    solver.run();
    out_of_time_ = solver.getModelStatus() == HighsModelStatus::kTimeLimit;
    if (solver.getModelStatus() != HighsModelStatus::kOptimal)
        return std::nullopt;
    Paths paths(idx(k), std::vector<int>(idx(horizon), -1));
    const auto &value = solver.getSolution().col_value;
    for (int j = 0; j < variables; ++j)
        if (const auto &c = columns[idx(j)]; value[idx(j)] > 0.5 && c.arc < edges)
            paths[idx(c.object)][idx(c.t)] = c.arc;
    return paths;
}

} // namespace lazydash::smart
