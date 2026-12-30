#include "lazydash/smart/Mapf.h"

#include "lazydash/smart/Stopwatch.h"

#include "Highs.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace lazydash::smart {

namespace {

constexpr double kInfinity = 1e18;
constexpr int kFirstHorizon = 16, kLastHorizon = 128; // steps, in prioritized planning
constexpr int kOrders = 24;         // of the objects in prioritized planning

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

Mapf::Mapf(const ModeGraph &graph, Guidance guidance, MapfParams params)
    : graph_(graph), guidance_(guidance), params_(params), banned_(idx(graph.numObjects() * graph.numEdges()), 0) {}

void Mapf::ban(const Action &action) {
    banned_[index(action.object, action.edge)] = 1;
    known_.clear();
    hints_.clear();
}

const std::optional<Plan> &Mapf::solve(const ModalState &state) {
    const auto [it, fresh] = known_.try_emplace(state);
    if (fresh) {
        const Stopwatch watch(stats_.seconds);
        ++stats_.queries;
        it->second = compute(state);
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

std::optional<Plan> Mapf::compute(const ModalState &state) {
    Plan plan;
    if (guidance_ == Guidance::Smart) {
        const auto paths = solveTogether(state);
        if (!paths)
            return std::nullopt;
        plan.steps = asSteps(*paths);
        plan.left = static_cast<int>(plan.steps.size());
        return plan;
    }
    const int horizon = std::max(kFirstHorizon, graph_.numArms() * graph_.numObjects());
    const Traffic alone(horizon, graph_.numVertices());
    if (guidance_ == Guidance::Sequential) {
        for (int i = 0; i < graph_.numObjects(); ++i) {
            if (state[idx(i)] == graph_.goals()[idx(i)])
                continue;
            Traffic others = alone;
            for (int j = 0; j < graph_.numObjects() && plan.steps.empty(); ++j)
                for (int t = 0; t <= horizon && j != i; ++t)
                    ++others.there[others.at(t, state[idx(j)])];
            const auto own = cheapest(i, state[idx(i)], others);
            if (!own)
                return std::nullopt;
            Paths paths(state.size());
            paths[idx(i)] = own->edges;
            const auto steps = asSteps(paths);
            plan.left += static_cast<int>(steps.size());
            if (plan.steps.empty())
                plan.steps = steps;
        }
        return plan;
    }
    // Greedy: as many of the objects' next moves as can take place together, in the scene's order.
    Paths paths;
    for (int i = 0; i < graph_.numObjects(); ++i) {
        const auto own = cheapest(i, state[idx(i)], alone);
        if (!own)
            return std::nullopt;
        paths.push_back(own->edges);
        std::erase(paths.back(), -1);
        plan.left += static_cast<int>(paths.back().size());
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

Mapf::Traffic::Traffic(int horizon, int vertices)
    : horizon(horizon), vertices(vertices), there(static_cast<std::size_t>((horizon + 1) * vertices), 0),
      moving(there) {}

/// The cheapest path of one object past the others.
std::optional<Mapf::Path> Mapf::cheapest(int object, int start, const Traffic &others) const {
    const int n = graph_.numVertices(), horizon = others.horizon, goal = graph_.goals()[idx(object)];
    Table cost(horizon, n);
    std::vector<int> by(others.there.size(), -1);
    cost(0, start) = 0.0;
    for (int t = 0; t < horizon; ++t)
        for (int v = 0; v < n; ++v) {
            const double here = cost(t, v);
            if (here >= kInfinity)
                continue;
            if (others.there[others.at(t + 1, v)] < graph_.capacity(v) && here < cost(t + 1, v)) {
                cost(t + 1, v) = here;
                by[others.at(t + 1, v)] = -1;
            }
            if (others.moving[others.at(t, v)] >= graph_.capacity(v))
                continue;
            for (const int e : graph_.out(v)) {
                const int to = graph_.edge(e).to;
                const double c = here + weighted(t, graph_.edge(e));
                if (c < cost(t + 1, to) && !banned({object, e}) && others.moving[others.at(t, to)] < graph_.capacity(to) &&
                    others.there[others.at(t + 1, to)] < graph_.capacity(to)) {
                    cost(t + 1, to) = c;
                    by[others.at(t + 1, to)] = e;
                }
            }
        }
    if (cost(horizon, goal) >= kInfinity)
        return std::nullopt;
    Path path{std::vector<int>(idx(horizon), -1), cost(horizon, goal)};
    for (int t = horizon, v = goal; t > 0; --t)
        if (const int e = path.edges[idx(t - 1)] = by[others.at(t, v)]; e >= 0)
            v = graph_.edge(e).from;
    return path;
}

std::optional<Mapf::Paths> Mapf::solveTogether(const ModalState &state) {
    const int full = std::max(graph_.numArms() * graph_.numObjects(), 1); // T_max = r k
    std::optional<Known> best;
    for (int horizon = kFirstHorizon; horizon <= kLastHorizon && !best; horizon *= 2)
        best = prioritized(state, horizon);
    if (const auto it = hints_.find(state); it != hints_.end()) {
        Known rest{it->second, 0.0};
        for (const auto &own : rest.paths) {
            double cost = 0.0;
            for (std::size_t t = 0; t < own.size(); ++t)
                cost += own[t] < 0 ? 0.0 : weighted(static_cast<int>(t), graph_.edge(own[t]));
            rest.cost = std::max(rest.cost, cost);
        }
        if (!best || rest.cost <= best->cost + 1e-9)
            best = std::move(rest);
    }
    std::optional<Paths> paths;
    if (best) { // a later move than this costs more than the known solution
        double cheapest = kInfinity;
        for (int e = 0; e < graph_.numEdges(); ++e)
            cheapest = std::min(cheapest, std::max(graph_.edge(e).cost, 1e-3));
        const int latest = static_cast<int>(best->cost / cheapest) + 1;
        paths = program(state, std::min(std::max<int>(full, static_cast<int>(best->paths[0].size())), latest), &*best);
        if (!paths)
            paths = std::move(best->paths);
    } else { // T_max can be too short: trading places needs 8 steps in the paper's demonstration
        for (int horizon = full; horizon <= 8 * full && !paths; horizon *= 2)
            paths = program(state, horizon, nullptr);
    }
    if (paths) { // the rest of it is a solution for the states on the way
        ModalState now = state;
        std::size_t length = 0;
        for (const auto &own : *paths)
            length = std::max(length, own.size());
        for (std::size_t t = 0; t < length; ++t) {
            for (std::size_t i = 0; i < now.size(); ++i)
                if (t < (*paths)[i].size() && (*paths)[i][t] >= 0)
                    now[i] = graph_.edge((*paths)[i][t]).to;
            Paths rest;
            for (const auto &own : *paths)
                rest.emplace_back(own.begin() + static_cast<std::ptrdiff_t>(std::min(t + 1, own.size())), own.end());
            hints_.try_emplace(now, std::move(rest));
        }
    }
    return paths;
}

/// One object after another, each past those planned before it and past the starts of
/// the others: the best of several orders. A quick solution that bounds the program.
std::optional<Mapf::Known> Mapf::prioritized(const ModalState &state, int horizon) const {
    std::vector<int> order(state.size());
    std::iota(order.begin(), order.end(), 0);
    std::optional<Known> best;
    for (int trial = 0; trial < kOrders; ++trial) {
        Known known{Paths(state.size()), 0.0};
        Traffic traffic(horizon, graph_.numVertices());
        const auto rests = [&](int v, int count) {
            for (int t = 0; t <= horizon; ++t)
                traffic.there[traffic.at(t, v)] += count;
        };
        for (const int v : state)
            rests(v, 1);
        bool solved = true;
        for (const int i : order) {
            int v = state[idx(i)];
            rests(v, -1);
            auto own = cheapest(i, v, traffic);
            if (!own || (best && own->cost >= best->cost)) {
                solved = false;
                break;
            }
            for (int t = 0; t <= horizon; ++t) {
                ++traffic.there[traffic.at(t, v)];
                if (const int e = t < horizon ? own->edges[idx(t)] : -1; e >= 0) {
                    ++traffic.moving[traffic.at(t, v)];
                    ++traffic.moving[traffic.at(t, v = graph_.edge(e).to)];
                }
            }
            known.cost = std::max(known.cost, own->cost);
            known.paths[idx(i)] = std::move(own->edges);
        }
        if (solved)
            best = std::move(known);
        if (!std::next_permutation(order.begin(), order.end()))
            break;
    }
    return best;
}

/// The integer program. x(i, t, a) = 1 if object i uses arc a (an edge, or staying at a
/// vertex) at step t. Arcs that cost more than the known solution are left out.
std::optional<Mapf::Paths> Mapf::program(const ModalState &state, int horizon, const Known *known) {
    const int k = graph_.numObjects(), n = graph_.numVertices(), edges = graph_.numEdges();
    const double bound = (known ? known->cost : kInfinity) + 1e-6;
    struct Column {
        int object, t, arc;
        double cost;
    };
    std::vector<Column> columns;
    double alone = 0.0; // no solution is cheaper than the objects on their own
    const auto from = [&](int arc) { return arc < edges ? graph_.edge(arc).from : arc - edges; };
    const auto to = [&](int arc) { return arc < edges ? graph_.edge(arc).to : arc - edges; };
    for (int i = 0; i < k; ++i) {
        Table before(horizon, n), after(horizon, n);
        before(0, state[idx(i)]) = 0.0;
        after(horizon, graph_.goals()[idx(i)]) = 0.0;
        const auto relax = [](double &x, double y) { x = std::min(x, y); };
        for (int t = 0; t < horizon; ++t)
            for (int a = 0; a < edges + n; ++a)
                if (a >= edges || !banned({i, a}))
                    relax(before(t + 1, to(a)), before(t, from(a)) + (a < edges ? weighted(t, graph_.edge(a)) : 0.0));
        for (int t = horizon - 1; t >= 0; --t)
            for (int a = 0; a < edges + n; ++a)
                if (a >= edges || !banned({i, a}))
                    relax(after(t, from(a)), after(t + 1, to(a)) + (a < edges ? weighted(t, graph_.edge(a)) : 0.0));
        if (after(0, state[idx(i)]) >= kInfinity)
            return std::nullopt;
        alone = std::max(alone, after(0, state[idx(i)]));
        for (int t = 0; t < horizon; ++t)
            for (int a = 0; a < edges + n; ++a) {
                const double cost = a < edges ? weighted(t, graph_.edge(a)) : 0.0;
                const double total = before(t, from(a)) + cost + after(t + 1, to(a));
                if ((a >= edges || !banned({i, a})) && total <= bound && total < kInfinity)
                    columns.push_back({i, t, a, cost});
            }
    }
    if (known && known->cost <= alone + 1e-9)
        return known->paths;
    if (static_cast<int>(columns.size()) > params_.max_variables) {
        ++stats_.unproven;
        return std::nullopt;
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
    lp.col_upper_.push_back(known ? bound : kHighsInf);
    lp.col_cost_.assign(idx(variables), 0.0);
    lp.col_cost_.push_back(1.0);
    lp.integrality_.assign(idx(variables), HighsVarType::kInteger);
    lp.integrality_.push_back(HighsVarType::kContinuous);

    ++stats_.programs;
    Highs solver;
    solver.setOptionValue("output_flag", false);
    solver.setOptionValue("threads", 1);
    solver.setOptionValue("time_limit", params_.time_limit);
    solver.setOptionValue("mip_rel_gap", 1e-6);
    solver.passModel(std::move(lp));
    if (known) {
        HighsSolution start;
        start.col_value.assign(idx(variables + 1), 0.0);
        for (int j = 0; j < variables; ++j) {
            const auto &c = columns[idx(j)];
            const auto &own = known->paths[idx(c.object)];
            int v = state[idx(c.object)];
            for (int t = 0; t < std::min(c.t, static_cast<int>(own.size())); ++t)
                v = own[idx(t)] < 0 ? v : graph_.edge(own[idx(t)]).to;
            const int e = c.t < static_cast<int>(own.size()) ? own[idx(c.t)] : -1;
            start.col_value[idx(j)] = c.arc == (e >= 0 ? e : edges + v);
        }
        start.col_value[idx(worst)] = known->cost;
        solver.setSolution(start);
    }
    solver.run();
    if (const auto status = solver.getModelStatus();
        status != HighsModelStatus::kOptimal && status != HighsModelStatus::kInfeasible)
        ++stats_.unproven;
    if (solver.getInfo().primal_solution_status != kSolutionStatusFeasible)
        return std::nullopt;
    Paths paths(idx(k), std::vector<int>(idx(horizon), -1));
    const auto &value = solver.getSolution().col_value;
    for (int j = 0; j < variables; ++j)
        if (const auto &c = columns[idx(j)]; value[idx(j)] > 0.5 && c.arc < edges)
            paths[idx(c.object)][idx(c.t)] = c.arc;
    return paths;
}

} // namespace lazydash::smart
