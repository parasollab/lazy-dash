#include "lazydash/smart/Smart.h"

#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"
#include "lazydash/smart/MotionChecks.h"
#include "lazydash/smart/Stopwatch.h"
#include "lazydash/smart/Transitions.h"
#include "lazydash/smart/Verify.h"
#include "lazydash/task/Capabilities.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>

namespace lazydash::smart {

namespace {

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

constexpr double kUnreachable = ArmRoadmap::kUnreachable;

/// Actions of one step with the transitions that realize them.
using Grounded = std::vector<std::pair<Action, int>>;

/// τ: a mode, together with the sequence of transitions that led to it.
struct Mode {
    Grounded entry;             // the last step of that sequence
    ModalState state;
    std::vector<int> placement; // per object (-1: held)
    std::vector<int> grasp;     // per arm (-1: empty hand)
    int arrangement = 0;        // of the resting objects
    std::optional<Plan> plan;   // H(τ); none if MAPF finds no way to the goal
    std::vector<Step> goals;    // the steps that modal_check looks for
    bool expanded = false;
    std::vector<int> target;    // per arm: the roadmap vertex that extend moves it to (-1: none)
    int last = -1;              // V_last of dRRT*: go on from this vertex towards the targets
    std::vector<int> vertices;
    std::map<std::vector<int>, int> vertex_at;
    std::map<std::vector<int>, int> next; // the modes entered from here, by the transitions
};

/// A vertex <Q, τ> of the search tree.
struct Vertex {
    int mode = -1;
    std::vector<int> at;           // Q: per arm a vertex of its roadmap
    int parent = -1;               // in another mode: a step leads from there to here
    std::size_t cost = 0;          // timesteps from the start to here
    std::vector<int> children;
};

class Search {
public:
    Search(const Scene &scene, const SmartParams &params);
    SmartResult run();

private:
    // Algorithm 1.
    void pruneModeGraph();
    void begin();
    int selectMode();
    void sampleTransitions(int tau);
    int select(const Mode &m);
    std::vector<int> extend(const Mode &m, const std::vector<int> &at, bool guided);
    int rewire(int tau, const std::vector<int> &at);
    void modalCheck(int tau, int vertex);
    void retrace(SmartResult &out);

    // Modes.
    void plan(Mode &m);
    Transitions::Context context(const Mode &m, const Action &action) const;
    void aim(Mode &m, const std::vector<int> &at);
    std::optional<int> ground(const Mode &m, const Action &action, const Transitions::Context &context,
                              const std::vector<int> &at, const std::vector<char> &busy, std::size_t count);
    Step randomStep(const Mode &m);
    void take(int tau, int vertex, const Grounded &step);
    int enter(int tau, const Grounded &step);
    int arrangement(const std::vector<int> &placement);

    // The tree and the tensor roadmap.
    const ArmRoadmap::Route &route(const Mode &m, int arm, int from, int to) {
        return roadmaps_[idx(arm)].route(m.grasp[idx(arm)], from, to, m.arrangement);
    }
    int towards(const Mode &m, int arm, int at, int target);
    int anywhere(const Mode &m, int arm, int at);
    bool motionValid(const Mode &m, const std::vector<int> &from, const std::vector<int> &to);
    bool clear(const std::vector<int> &motions);
    double toGo(const Mode &m, int vertex);
    int insert(int tau, const std::vector<int> &at, int parent);
    void improve(int tau, int vertex);
    void findWays(const std::vector<int> &at);
    std::optional<std::size_t> through(int vertex, const std::vector<int> &there) const;
    void measure(int vertex);
    void reparent(int vertex, int parent);
    void keep(int vertex);

    double uniform() { return std::uniform_real_distribution<double>(0.0, 1.0)(rng_); }
    int random(std::size_t n) { return static_cast<int>(std::uniform_int_distribution<std::size_t>(0, n - 1)(rng_)); }
    double elapsed() const { return cpuTime() - started_; }
    bool outOfTime() const { return elapsed() > params_.time_limit || mapf_.outOfTime(); }

    const double started_ = cpuTime();
    const Scene &scene_;
    const SmartParams &params_;
    const BodyModels models_;
    const Capabilities capabilities_;
    const MeshVerifier mesh_;
    MotionChecks checks_;
    const ModeGraph graph_;
    const int arms_;
    std::vector<std::vector<int>> arrangements_; // spots of the resting objects, sorted
    std::vector<ArmRoadmap> roadmaps_;
    Mapf mapf_;
    Transitions transitions_;
    std::mt19937_64 rng_;

    std::vector<Mode> modes_;
    std::vector<Vertex> vertices_;
    struct Way { // of one arm; valid if the stamp is the last one
        int stamp = -1;
        std::size_t steps = 0;
    };
    std::vector<std::vector<Way>> ways_; // per arm and vertex of its roadmap
    int stamp_ = 0;
    int best_ = -1; // the vertex at which the best solution ends
    std::size_t best_cost_ = std::numeric_limits<std::size_t>::max(), first_cost_ = 0;
    double first_solution_ = 0.0;
    std::vector<std::string> log_;
};

Search::Search(const Scene &scene, const SmartParams &params)
    : scene_(scene), params_(params), models_(scene), capabilities_(scene, scene.makeArms()), mesh_(scene),
      checks_(models_, mesh_), graph_(ModeGraph::build(capabilities_)), arms_(graph_.numArms()),
      roadmaps_([&] {
          std::vector<ArmRoadmap> all;
          for (int r = 0; r < graph_.numArms(); ++r)
              all.emplace_back(r, scene_, checks_, arrangements_, params.seed * 1009 + static_cast<std::uint64_t>(r),
                               params.roadmap);
          return all;
      }()),
      mapf_(graph_, params.guidance),
      transitions_(graph_, capabilities_, checks_, roadmaps_, params.seed), rng_(params.seed), ways_(idx(arms_)) {}

SmartResult Search::run() {
    SmartResult out;
    out.resolution = params_.roadmap.resolution;
    auto &s = out.smart;
    pruneModeGraph();
    for (auto &roadmap : roadmaps_)
        roadmap.checkAll(started_ + params_.time_limit);
    s.construction = elapsed();
    begin();
    while (!outOfTime() && (best_ < 0 || params_.improve)) {
        const int tau = selectMode();
        if (tau < 0)
            break;
        ++s.iterations;
        if (!modes_[idx(tau)].expanded || uniform() < params_.sample_fraction)
            sampleTransitions(tau);
        Mode &m = modes_[idx(tau)];
        if (!m.plan)
            continue;
        const bool guided = m.last >= 0;
        const int near = guided ? m.last : select(m);
        if (!guided || m.target.empty())
            aim(m, vertices_[idx(near)].at);
        m.last = -1;
        const auto next = extend(m, vertices_[idx(near)].at, guided);
        if (next == vertices_[idx(near)].at)
            continue;
        const int vertex = rewire(tau, next);
        if (vertex < 0)
            continue;
        if (const int parent = vertices_[idx(vertex)].parent;
            parent >= 0 && vertices_[idx(parent)].mode == tau && toGo(m, vertex) < toGo(m, parent))
            m.last = vertex;
        modalCheck(tau, vertex);
    }

    s.modes = static_cast<int>(modes_.size());
    s.tree_vertices = vertices_.size();
    s.transitions = transitions_.size();
    s.motion_pairs_checked = checks_.checked();
    for (const auto &roadmap : roadmaps_) {
        s.roadmap_edges_checked += roadmap.edgesChecked();
        out.stats.roadmap_vertices += roadmap.size();
    }
    s.mapf_queries = mapf_.stats().queries;
    s.mapf_programs = mapf_.stats().programs;
    s.banned_edges = static_cast<int>(log_.size());
    s.mapf = mapf_.stats().seconds;
    s.sampling = transitions_.seconds();
    s.checks = checks_.seconds();
    s.first_solution = first_solution_;
    s.first_makespan = first_cost_;
    out.success = best_ >= 0;
    if (out.success)
        retrace(out);
    else
        out.failure = outOfTime() ? "time limit" : "no mode is left to expand";
    out.log = log_;
    out.stats.total = elapsed();
    return out;
}

// ---------------------------------------------------------------------------
// Algorithm 1

/// The mode graph knows which arms reach a region, and which are close enough for a handoff.
/// This leaves out the actions that are impossible all the same, with every grasp: picks
/// where an object starts, places where it has to go, and handoffs, e.g. through a wall.
void Search::pruneModeGraph() {
    const std::vector<int> none;
    const auto possible = [&](const Action &a) {
        const auto &e = graph_.edge(a.edge);
        if (e.type == ActionType::Pick)
            return transitions_.sample(a, {transitions_.start(a.object), -1, &none, -1}, 1);
        for (int grasp = 0; grasp < capabilities_.numGrasps(); ++grasp)
            if (transitions_.sample(a, {-1, grasp, &none, -1}, 1))
                return true;
        return false;
    };
    const auto leaveOut = [&](const Action &a, const std::string &object) {
        log_.push_back(object + graph_.describe(a.edge) + ": impossible");
    };
    for (int i = 0; i < graph_.numEdges(); ++i) {
        const auto &e = graph_.edge(i);
        if (e.type == ActionType::Handoff) { // the same for all objects
            if (possible({0, i}))
                continue;
            for (int o = 0; o < graph_.numObjects(); ++o)
                mapf_.ban({o, i});
            leaveOut({0, i}, "");
            continue;
        }
        const bool pick = e.type == ActionType::Pick;
        if (pick && graph_.region(e.from).surface >= 0) // objects can rest in other places there
            continue;
        for (int o = 0; o < graph_.numObjects(); ++o)
            if ((pick ? graph_.starts()[idx(o)] == e.from : graph_.goals()[idx(o)] == e.to) && !possible({o, i})) {
                mapf_.ban({o, i});
                leaveOut({o, i}, "o" + std::to_string(o) + ": ");
            }
    }
}

void Search::begin() {
    Mode root;
    root.state = graph_.starts();
    for (int o = 0; o < graph_.numObjects(); ++o)
        root.placement.push_back(transitions_.start(o));
    root.grasp.assign(idx(arms_), -1);
    root.arrangement = arrangement(root.placement);
    plan(root);
    std::vector<int> start;
    for (int r = 0; r < arms_; ++r)
        start.push_back(roadmaps_[idx(r)].add(scene_.arms[idx(r)].start));
    modes_.push_back(std::move(root));
    modes_[0].last = insert(0, start, -1);
}

/// Line 5: mostly, one of the modes with the fewest steps left.
int Search::selectMode() {
    std::vector<int> open;
    int fewest = std::numeric_limits<int>::max();
    for (int tau = 0; tau < static_cast<int>(modes_.size()); ++tau) {
        const auto &m = modes_[idx(tau)];
        if (!m.plan || m.plan->left == 0 ||
            std::none_of(m.vertices.begin(), m.vertices.end(), [&](int v) { return vertices_[idx(v)].cost < best_cost_; }))
            continue;
        open.push_back(tau);
        fewest = std::min(fewest, m.plan->left);
    }
    if (open.empty())
        return -1;
    if (uniform() < params_.goal_bias)
        std::erase_if(open, [&](int tau) { return modes_[idx(tau)].plan->left > fewest; });
    return open[idx(random(open.size()))];
}

/// H(τ) and G, line 7.
void Search::plan(Mode &m) {
    m.plan = mapf_.solve(m.state, params_.time_limit - elapsed());
    if (m.plan && !m.plan->steps.empty() && !m.plan->steps.front().empty())
        m.goals.push_back(m.plan->steps.front());
}

Transitions::Context Search::context(const Mode &m, const Action &action) const {
    const auto &e = graph_.edge(action.edge);
    return {m.placement[idx(action.object)], e.type == ActionType::Pick ? -1 : m.grasp[idx(e.from)],
            &arrangements_[idx(m.arrangement)], m.arrangement};
}

/// Line 9: transitions to the adjacent modes. The first time, several for every action;
/// later one more for a random action, and another step for modal_check to look for.
void Search::sampleTransitions(int tau) {
    auto &m = modes_[idx(tau)];
    std::vector<Action> adjacent;
    for (int o = 0; o < graph_.numObjects(); ++o)
        for (const int e : graph_.out(m.state[idx(o)]))
            if (mapf_.allowed(m.state, {{o, e}}))
                adjacent.push_back({o, e});
    if (adjacent.empty())
        return;
    if (m.expanded) {
        const Action &a = adjacent[idx(random(adjacent.size()))];
        transitions_.sample(a, context(m, a), transitions_.of(a, context(m, a)).size() + 1);
        if (auto step = randomStep(m); !step.empty() && std::find(m.goals.begin(), m.goals.end(), step) == m.goals.end())
            m.goals.push_back(std::move(step));
        return;
    }
    m.expanded = true;
    for (const auto &a : adjacent)
        transitions_.sample(a, context(m, a), idx(std::max(params_.transition_samples, 1)));
}

/// Sampled actions that can take place together from `m`, so many that no other can join them.
Step Search::randomStep(const Mode &m) {
    std::vector<Action> all;
    for (int o = 0; o < graph_.numObjects(); ++o)
        for (const int e : graph_.out(m.state[idx(o)]))
            if (!transitions_.of({o, e}, context(m, {o, e})).empty())
                all.push_back({o, e});
    std::shuffle(all.begin(), all.end(), rng_);
    Step step;
    std::vector<char> moves(m.state.size(), 0);
    for (const auto &a : all) {
        if (moves[idx(a.object)])
            continue;
        step.push_back(a);
        if (mapf_.allowed(m.state, step))
            moves[idx(a.object)] = 1;
        else
            step.pop_back();
    }
    std::sort(step.begin(), step.end());
    return step;
}

/// Line 10 when it explores: the vertex nearest to a random configuration of all arms.
int Search::select(const Mode &m) {
    std::vector<std::vector<double>> sample(idx(arms_)), distance(idx(arms_));
    for (int r = 0; r < arms_; ++r) {
        const auto &spec = scene_.arms[idx(r)];
        for (std::size_t j = 0; j < spec.lower.size(); ++j)
            sample[idx(r)].push_back(spec.lower[j] + uniform() * (spec.upper[j] - spec.lower[j]));
        distance[idx(r)].assign(idx(roadmaps_[idx(r)].size()), -1.0);
    }
    int nearest = -1;
    double least = std::numeric_limits<double>::max();
    for (const int v : m.vertices) {
        if (vertices_[idx(v)].cost >= best_cost_)
            continue;
        double sum = 0.0;
        for (int r = 0; r < arms_ && sum < least; ++r) {
            const int at = vertices_[idx(v)].at[idx(r)];
            double &d = distance[idx(r)][idx(at)];
            if (d < 0.0) {
                d = 0.0;
                const auto &q = roadmaps_[idx(r)].config(at);
                for (std::size_t j = 0; j < q.size(); ++j)
                    d += (q[j] - sample[idx(r)][j]) * (q[j] - sample[idx(r)][j]);
            }
            sum += d;
        }
        if (sum < least) {
            least = sum;
            nearest = v;
        }
    }
    return nearest;
}

/// Line 11, the oracle of dRRT*: guided, every arm takes the next vertex on its shortest
/// path to its target; exploring, some of the arms do and the others go to random ones.
std::vector<int> Search::extend(const Mode &m, const std::vector<int> &at, bool guided) {
    std::vector<int> next = at;
    for (int r = 0; r < arms_; ++r) {
        if (guided || uniform() < params_.arm_bias) {
            if (m.target[idx(r)] >= 0)
                next[idx(r)] = towards(m, r, at[idx(r)], m.target[idx(r)]);
        } else {
            next[idx(r)] = anywhere(m, r, at[idx(r)]);
        }
    }
    return next;
}

/// Lines 12 to 16: adds the vertex below the best parent among its neighbours in the
/// tree, and makes it their parent where that is cheaper. -1 if no motion there is valid,
/// or if a solution is known that is cheaper.
int Search::rewire(int tau, const std::vector<int> &at) {
    Mode &m = modes_[idx(tau)];
    findWays(at);
    const auto known = m.vertex_at.find(at);
    const auto limit = known == m.vertex_at.end() ? best_cost_ : std::min(best_cost_, vertices_[idx(known->second)].cost);
    std::vector<std::pair<std::size_t, int>> parents; // with the cost through them
    for (const int v : m.vertices)
        if (vertices_[idx(v)].cost < limit)
            if (const auto cost = through(v, vertices_[idx(v)].at); cost && *cost < limit)
                parents.emplace_back(*cost, v);
    std::sort(parents.begin(), parents.end());
    for (const auto &[cost, parent] : parents)
        if (motionValid(m, vertices_[idx(parent)].at, at)) {
            const int vertex = insert(tau, at, parent);
            improve(tau, vertex);
            return vertex;
        }
    return known == m.vertex_at.end() ? -1 : known->second;
}

/// Line 17: whether the arms are at transitions for all actions of a step that is looked for.
void Search::modalCheck(int tau, int vertex) {
    const auto goals = modes_[idx(tau)].goals; // copies: `take` adds modes
    const auto at = vertices_[idx(vertex)].at;
    for (const Step &goal : goals) {
        Grounded step;
        for (const auto &action : goal) {
            const auto &m = modes_[idx(tau)];
            for (const int id : transitions_.of(action, context(m, action))) {
                const auto &sides = transitions_[id].sides;
                if (std::all_of(sides.begin(), sides.end(), [&](const auto &s) { return at[idx(s.arm)] == s.before; })) {
                    step.emplace_back(action, id);
                    break;
                }
            }
        }
        if (step.size() == goal.size())
            take(tau, vertex, step);
    }
}

// ---------------------------------------------------------------------------
// Modes

int Search::arrangement(const std::vector<int> &placement) {
    std::vector<int> spots;
    for (const int p : placement)
        if (p >= 0)
            spots.push_back(transitions_.spot(p));
    std::sort(spots.begin(), spots.end());
    const auto it = std::find(arrangements_.begin(), arrangements_.end(), spots);
    if (it != arrangements_.end())
        return static_cast<int>(it - arrangements_.begin());
    arrangements_.push_back(std::move(spots));
    return static_cast<int>(arrangements_.size()) - 1;
}

/// Lines 18 to 25: the arms do the actions of a step, if nothing is in their way.
void Search::take(int tau, int vertex, const Grounded &step) {
    std::size_t steps = 0;
    for (const auto &[action, id] : step)
        steps = std::max(steps, transitions_[id].steps);
    const auto cost = vertices_[idx(vertex)].cost + steps;
    if (cost >= best_cost_)
        return;
    const int next = enter(tau, step);
    const Mode &before = modes_[idx(tau)];
    Mode &after = modes_[idx(next)];

    // During the stage motions (if there are any), and then with the new hand states.
    std::vector<int> at = vertices_[idx(vertex)].at, motions;
    for (int r = 0; r < arms_ && steps > 0; ++r)
        motions.push_back(roadmaps_[idx(r)].motion(before.grasp[idx(r)], at[idx(r)], at[idx(r)]));
    for (const auto &[action, id] : step)
        for (const auto &side : transitions_[id].sides) {
            if (steps > 0)
                motions[idx(side.arm)] = side.stage;
            at[idx(side.arm)] = side.after;
        }
    if (steps > 0) {
        if (!clear(motions))
            return;
        for (const int a : {before.arrangement, after.arrangement})
            for (const int spot : arrangements_[idx(a)])
                for (const int motion : motions)
                    if (!checks_.clearOfSpot(motion, spot))
                        return;
    }
    if (!motionValid(after, at, at))
        return;
    const auto known = after.vertex_at.find(at);
    if (known != after.vertex_at.end() && vertices_[idx(known->second)].cost <= cost)
        return;
    const int entry = insert(next, at, vertex);
    findWays(at);
    improve(next, entry);
    after.last = entry;
    after.target.clear();
}

/// The mode that a step leads to.
int Search::enter(int tau, const Grounded &step) {
    std::vector<int> ids;
    for (const auto &[action, id] : step)
        ids.push_back(id);
    if (const auto it = modes_[idx(tau)].next.find(ids); it != modes_[idx(tau)].next.end())
        return it->second;
    const Mode &from = modes_[idx(tau)];
    Mode next;
    next.entry = step;
    next.state = from.state;
    next.placement = from.placement;
    next.grasp = from.grasp;
    for (const auto &[action, id] : step) {
        next.state[idx(action.object)] = graph_.edge(action.edge).to;
        const auto &t = transitions_[id];
        for (const auto &side : t.sides)
            next.grasp[idx(side.arm)] = side.grasp_after;
        next.placement[idx(action.object)] =
            graph_.edge(action.edge).type == ActionType::Place ? t.placement : -1;
    }
    next.arrangement = arrangement(next.placement);
    plan(next);
    const int id = static_cast<int>(modes_.size());
    modes_.push_back(std::move(next));
    return modes_[idx(tau)].next[ids] = id;
}

/// Targets for the arms, from H: each goes to a transition of its first action in the
/// MAPF solution, also if that is not in the next step (Section 4). Actions that depend
/// on earlier ones of the same object follow the transitions chosen for those.
void Search::aim(Mode &m, const std::vector<int> &at) {
    m.target.assign(idx(arms_), -1);
    std::vector<char> busy(idx(arms_), 0); // arms whose first action has come
    std::vector<int> placement = m.placement, grasp; // of the objects
    for (const int v : m.state)
        grasp.push_back(graph_.isArm(v) ? m.grasp[idx(v)] : -1);
    std::vector<char> known(m.state.size(), 1);
    for (std::size_t s = 0; s < m.plan->steps.size(); ++s)
        for (const auto &action : m.plan->steps[s]) {
            const auto &e = graph_.edge(action.edge);
            const auto o = idx(action.object);
            if (!known[o])
                continue;
            Transitions::Context now = context(m, action);
            now.placement = placement[o];
            now.grasp = grasp[o];
            const auto id = ground(m, action, now, at, busy, s == 0 ? idx(params_.transition_samples) : 1);
            known[o] = id.has_value();
            if (!id) {
                for (const int v : {e.from, e.to})
                    if (graph_.isArm(v))
                        busy[idx(v)] = 1;
                continue;
            }
            const auto &t = transitions_[*id];
            for (const auto &side : t.sides) {
                if (!busy[idx(side.arm)])
                    m.target[idx(side.arm)] = side.before;
                busy[idx(side.arm)] = 1;
            }
            grasp[o] = t.sides.back().grasp_after;
            placement[o] = e.type == ActionType::Place ? t.placement : -1;
        }
}

/// A transition for an action: the one that its arms reach first, or a random one.
std::optional<int> Search::ground(const Mode &m, const Action &action, const Transitions::Context &context,
                                  const std::vector<int> &at, const std::vector<char> &busy, std::size_t count) {
    if (transitions_.of(action, context).empty() && !transitions_.sample(action, context, count))
        return std::nullopt;
    std::vector<std::pair<double, int>> options;
    for (const int id : transitions_.of(action, context)) {
        double way = 0.0;
        for (const auto &side : transitions_[id].sides)
            if (!busy[idx(side.arm)])
                way = std::max(way, roadmaps_[idx(side.arm)].estimate(at[idx(side.arm)], side.before));
        options.emplace_back(way, id);
    }
    if (uniform() < 0.5)
        std::sort(options.begin(), options.end());
    else
        std::shuffle(options.begin(), options.end(), rng_);
    for (const auto &[way, id] : options) {
        const auto &sides = transitions_[id].sides;
        if (std::all_of(sides.begin(), sides.end(), [&](const auto &side) {
                return busy[idx(side.arm)] || route(m, side.arm, at[idx(side.arm)], side.before).steps < kUnreachable;
            }))
            return id;
    }
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// The tree and the tensor roadmap

/// The next vertex on the shortest path of an arm by itself.
int Search::towards(const Mode &m, int arm, int at, int target) {
    while (at != target) {
        const auto &path = route(m, arm, at, target).path;
        if (path.empty())
            return at;
        const int next = path[1];
        if (roadmaps_[idx(arm)].usable(m.grasp[idx(arm)], at, next, m.arrangement))
            return next;
    }
    return at;
}

/// A random neighbour in the roadmap of an arm, or where it is.
int Search::anywhere(const Mode &m, int arm, int at) {
    auto &roadmap = roadmaps_[idx(arm)];
    const auto &links = roadmap.links(at);
    const int i = random(links.size() + 1);
    if (i == static_cast<int>(links.size()) || !roadmap.usable(m.grasp[idx(arm)], at, links[idx(i)].to, m.arrangement))
        return at;
    return links[idx(i)].to;
}

bool Search::clear(const std::vector<int> &motions) {
    for (std::size_t i = 0; i < motions.size(); ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (!checks_.clear(motions[i], motions[j]))
                return false;
    return true;
}

bool Search::motionValid(const Mode &m, const std::vector<int> &from, const std::vector<int> &to) {
    std::vector<int> motions;
    for (int r = 0; r < arms_; ++r) {
        auto &roadmap = roadmaps_[idx(r)];
        if (!roadmap.usable(m.grasp[idx(r)], from[idx(r)], to[idx(r)], m.arrangement))
            return false;
        motions.push_back(roadmap.motion(m.grasp[idx(r)], from[idx(r)], to[idx(r)]));
    }
    return clear(motions);
}

/// How far the arms are from their targets: the largest of their distances.
double Search::toGo(const Mode &m, int vertex) {
    double most = 0.0;
    for (int r = 0; r < arms_; ++r)
        if (const int target = m.target[idx(r)]; target >= 0)
            most = std::max(most, route(m, r, vertices_[idx(vertex)].at[idx(r)], target).steps);
    return most;
}

/// Adds a vertex, or gives the one with these configurations another parent.
int Search::insert(int tau, const std::vector<int> &at, int parent) {
    auto &m = modes_[idx(tau)];
    const auto [it, fresh] = m.vertex_at.try_emplace(at, static_cast<int>(vertices_.size()));
    const int vertex = it->second;
    if (fresh) {
        m.vertices.push_back(vertex);
        vertices_.push_back({tau, at, -1, 0, {}});
    }
    if (parent >= 0)
        reparent(vertex, parent);
    else
        keep(vertex);
    return vertex;
}

/// Makes a vertex the parent of its neighbours where that is cheaper. After findWays.
void Search::improve(int tau, int vertex) {
    const Mode &m = modes_[idx(tau)];
    for (const int v : m.vertices) {
        const auto before = vertices_[idx(v)].cost;
        if (v == vertex || before <= vertices_[idx(vertex)].cost)
            continue;
        if (const auto cost = through(vertex, vertices_[idx(v)].at);
            cost && *cost < before && motionValid(m, vertices_[idx(vertex)].at, vertices_[idx(v)].at))
            reparent(v, vertex);
    }
}

/// Prepares `through`: the ways between `at` and the vertices of the tensor roadmap next to it.
void Search::findWays(const std::vector<int> &at) {
    ++stamp_;
    for (int r = 0; r < arms_; ++r) {
        auto &ways = ways_[idx(r)];
        ways.resize(idx(roadmaps_[idx(r)].size()));
        ways[idx(at[idx(r)])] = {stamp_, 0};
        for (const auto &link : roadmaps_[idx(r)].links(at[idx(r)]))
            ways[idx(link.to)] = {stamp_, link.steps};
    }
}

/// The cost after the motion from a vertex between `there` and the configurations given to
/// findWays; none if they are not next to each other.
std::optional<std::size_t> Search::through(int vertex, const std::vector<int> &there) const {
    std::size_t steps = 0;
    for (int r = 0; r < arms_; ++r) {
        const Way &w = ways_[idx(r)][idx(there[idx(r)])];
        if (w.stamp != stamp_)
            return std::nullopt;
        steps = std::max(steps, w.steps);
    }
    return vertices_[idx(vertex)].cost + steps;
}

/// Sets the cost of a vertex from that of its parent: the arm that takes longest counts.
void Search::measure(int vertex) {
    auto &v = vertices_[idx(vertex)];
    const auto &from = vertices_[idx(v.parent)];
    std::size_t steps = 0;
    if (from.mode == v.mode) {
        for (int r = 0; r < arms_; ++r)
            steps = std::max(steps, roadmaps_[idx(r)].steps(from.at[idx(r)], v.at[idx(r)]));
    } else {
        for (const auto &[action, id] : modes_[idx(v.mode)].entry)
            steps = std::max(steps, transitions_[id].steps);
    }
    v.cost = from.cost + steps;
}

/// Moves a vertex to another parent, and measures all vertices below it again.
void Search::reparent(int vertex, int parent) {
    auto &v = vertices_[idx(vertex)];
    if (v.parent >= 0)
        std::erase(vertices_[idx(v.parent)].children, vertex);
    v.parent = parent;
    vertices_[idx(parent)].children.push_back(vertex);
    std::vector<int> stack{vertex};
    while (!stack.empty()) {
        const int i = stack.back();
        stack.pop_back();
        measure(i);
        keep(i);
        stack.insert(stack.end(), vertices_[idx(i)].children.begin(), vertices_[idx(i)].children.end());
    }
}

/// Lines 22 to 25: the way to a vertex, if it is at the goal and better than the best so far.
void Search::keep(int vertex) {
    const auto &end = vertices_[idx(vertex)];
    if (!mapf_.atGoal(modes_[idx(end.mode)].state) || end.cost >= best_cost_)
        return;
    if (best_ < 0) {
        first_solution_ = elapsed();
        first_cost_ = end.cost;
    }
    best_ = vertex;
    best_cost_ = end.cost;
    if (params_.verbose) {
        std::cerr << "[" << elapsed() << " s] solution of "
                  << static_cast<double>(end.cost) / static_cast<double>(params_.roadmap.resolution) << " s\n";
    }
}

// ---------------------------------------------------------------------------
// The solution

/// The paths of all bodies in the best solution, and its actions.
void Search::retrace(SmartResult &out) {
    std::vector<int> solution; // vertices, from the start
    for (int v = best_; v >= 0; v = vertices_[idx(v)].parent)
        solution.push_back(v);
    std::reverse(solution.begin(), solution.end());
    out.robot_paths.resize(idx(arms_));
    out.object_paths.resize(idx(graph_.numObjects()));
    /// All bodies at timestep `t` of the arms' motions in mode `m`; during a step, objects
    /// whose exchange has come are where they are in mode `after`.
    const auto record = [&](const Mode &m, const std::vector<int> &motions, std::size_t t, const Mode *after) {
        for (int r = 0; r < arms_; ++r)
            out.robot_paths[idx(r)].push_back(MotionChecks::configAt(checks_.motion(motions[idx(r)]), t));
        for (int o = 0; o < graph_.numObjects(); ++o) {
            const Mode *now = &m;
            if (after)
                for (const auto &[action, id] : after->entry)
                    if (action.object == o && t >= transitions_[id].exchange)
                        now = after;
            auto &path = out.object_paths[idx(o)];
            if (const int at = now->state[idx(o)]; graph_.isArm(at)) {
                path.push_back(
                    models_.formation(at, now->grasp[idx(at)]).followerConfig(out.robot_paths[idx(at)].back()));
            } else {
                const Eigen::Vector3d p = transitions_.placement(now->placement[idx(o)]).pose.translation();
                path.push_back({p.x(), p.y(), p.z()});
            }
        }
    };
    std::size_t now = 0;
    int step = 0;
    std::vector<int> motions(idx(arms_));
    for (std::size_t i = 0; i + 1 < solution.size(); ++i) {
        const Vertex &from = vertices_[idx(solution[i])], &next = vertices_[idx(solution[i + 1])];
        const Mode &m = modes_[idx(from.mode)];
        const Mode *const after = next.mode != from.mode ? &modes_[idx(next.mode)] : nullptr;
        for (int r = 0; r < arms_; ++r) {
            const int here = from.at[idx(r)], to = after ? here : next.at[idx(r)];
            motions[idx(r)] = roadmaps_[idx(r)].motion(m.grasp[idx(r)], here, to);
            if (here != to)
                out.timeline.push_back({r, now, now + checks_.motion(motions[idx(r)]).steps, false, "move", -1,
                                        m.grasp[idx(r)] >= 0, -1});
        }
        if (after) {
            for (const auto &[action, id] : after->entry) {
                const auto &t = transitions_[id];
                const auto &e = graph_.edge(action.edge);
                for (const auto &side : t.sides)
                    if (side.stage >= 0)
                        motions[idx(side.arm)] = side.stage;
                const auto &first = t.sides.front(), &second = t.sides.back();
                const bool handoff = e.type == ActionType::Handoff;
                out.actions.push_back({e.type, action.object, first.arm, std::max(first.grasp_before, first.grasp_after),
                                       handoff ? second.arm : -1, handoff ? second.grasp_after : -1, step, now,
                                       now + t.exchange, now + t.steps});
                if (t.placement >= 0)
                    out.actions.back().pose = transitions_.placement(t.placement).pose;
                const char *const name = e.type == ActionType::Pick    ? "pick"
                                         : e.type == ActionType::Place ? "place"
                                                                       : "handover";
                for (const auto &side : t.sides) {
                    out.timeline.push_back({side.arm, now, now + t.exchange, true, name, action.object,
                                            side.grasp_before >= 0, step});
                    out.timeline.push_back({side.arm, now + t.exchange, now + t.steps, true, name, action.object,
                                            side.grasp_after >= 0, step});
                }
                std::ostringstream line; // starts with the action, as the viewer expects
                line << name << " o" << action.object << ": r" << first.arm;
                if (handoff)
                    line << " to r" << second.arm;
                line << " (step " << step << ")";
                out.task_plan.push_back(line.str());
            }
            ++step;
        }
        std::size_t duration = 0;
        for (const int motion : motions)
            duration = std::max(duration, checks_.motion(motion).steps);
        for (std::size_t t = 0; t < duration; ++t)
            record(m, motions, t, after);
        now += duration;
    }
    // The end: all arms hold still.
    const Vertex &end = vertices_[idx(best_)];
    const Mode &m = modes_[idx(end.mode)];
    for (int r = 0; r < arms_; ++r)
        motions[idx(r)] = roadmaps_[idx(r)].motion(m.grasp[idx(r)], end.at[idx(r)], end.at[idx(r)]);
    record(m, motions, 0, nullptr);

    std::stable_sort(out.actions.begin(), out.actions.end(),
                     [](const auto &a, const auto &b) { return a.exchange < b.exchange; });
    // A move belongs to the next action of its arm, and is about the object of that action.
    std::vector<const TimelineEntry *> upcoming(idx(arms_), nullptr);
    std::stable_sort(out.timeline.begin(), out.timeline.end(),
                     [](const auto &a, const auto &b) { return a.start < b.start; });
    for (std::size_t i = out.timeline.size(); i-- > 0;) {
        auto &entry = out.timeline[i];
        auto &next = upcoming[idx(entry.robot)];
        if (entry.stage) {
            next = &entry;
        } else if (next) {
            entry.action = next->action;
            entry.object = next->object;
            entry.step = next->step;
        }
    }
    for (auto *paths : {&out.robot_paths, &out.object_paths})
        for (auto &path : *paths)
            path.markDenseTimestepsImplicit();
    out.stats.makespan = now;
    out.smart.steps = step;
    out.smart.actions = static_cast<int>(out.actions.size());
}

} // namespace

Smart::Smart(const Scene &scene, SmartParams params) : scene_(scene), params_(params) {}

SmartResult Smart::solve() {
    for (const auto &object : scene_.objects)
        if (std::any_of(object.goals.begin(), object.goals.end(), [&](const auto &goal) {
                return (goal.translation() - object.start.translation()).norm() < 1e-6;
            })) { // for MAPF it would be done, without a plan
            SmartResult out;
            out.resolution = params_.roadmap.resolution;
            out.failure = object.name + " is to be picked up and put back, which the mode graph cannot express";
            return out;
        }
    auto out = Search(scene_, params_).run();
    if (const auto problem = out.success ? verify(scene_, params_, out) : ""; !problem.empty()) {
        out.success = false;
        out.failure = "the solution is not valid: " + problem;
    }
    return out;
}

} // namespace lazydash::smart
