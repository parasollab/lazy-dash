#include "lazydash/dash/MotionHypergraph.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <queue>

namespace lazydash::dash {

namespace {

int checksFor(const std::vector<double> &a, const std::vector<double> &b) {
    double span = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        span = std::max(span, std::abs(a[i] - b[i]));
    return std::max(1, static_cast<int>(std::ceil(span / MeshVerifier::kCheckStep)));
}

Eigen::Vector3d rollPitchYaw(const Eigen::Matrix3d &m) {
    return {std::atan2(m(2, 1), m(2, 2)), std::atan2(-m(2, 0), std::hypot(m(2, 1), m(2, 2))),
            std::atan2(m(1, 0), m(0, 0))};
}

bool anyHandoff(const Capabilities &caps) {
    for (int a = 0; a < caps.numRobots(); ++a)
        for (int b = 0; b < caps.numRobots(); ++b)
            if (caps.canHandOver(a, b))
                return true;
    return false;
}

/// The same handoff the other way round: the receiver gives the block back.
TransitionAnchors handedBack(TransitionAnchors a) {
    std::swap(a.robot, a.robot2);
    std::swap(a.grasp, a.grasp2);
    std::swap(a.q_approach, a.q2_approach);
    std::swap(a.q_grasp, a.q2_grasp);
    return a;
}

} // namespace

MotionHypergraph::MotionHypergraph(const Scene &scene, const BodyModels &models, const MeshVerifier &mesh,
                                   RepresentationParams params, std::uint64_t seed)
    : scene_(scene), models_(models), mesh_(mesh), params_(params), caps_(scene, scene.makeArms()),
      task_space_(caps_.numRobots(), static_cast<int>(scene.objects.size()), caps_.numGrasps(),
                  [this](int a, int b) { return caps_.compatibleGrasps(a, b); }, anyHandoff(caps_)),
      sampler_(groundings_, caps_, models, mesh, seed),
      spheres_(comotion::CollisionChecker::Backend::Spheres), rng_(seed ^ 0x726f61646d6170ull),
      move_out_rng_(seed ^ 0x6d6f76656f7574ull) {
    scene.applyObstacles(spheres_);

    // The virtual source and sink, every object at its start and goals, every robot at its start.
    graph_.addVertex({Vertex::Kind::Source});
    graph_.addVertex({Vertex::Kind::Sink});
    buildGroundings();
    std::vector<int> start, goals;
    for (const auto &rests : rests_)
        for (const auto &r : rests)
            (isGoal(r.vertex) ? goals : start).push_back(r.vertex);
    for (int r = 0; r < task_space_.robots(); ++r)
        start.push_back(armVertex(r, -1, -1, scene.arms[static_cast<std::size_t>(r)].start));
    Arc source, sink;
    source.kind = Arc::Kind::Source;
    sink.kind = Arc::Kind::Sink;
    graph_.addArc({0}, start, source);
    graph_.addArc(goals, {1}, sink);
    updateCostToGo();
}

int MotionHypergraph::addRest(int object, const Eigen::Isometry3d &pose, int location, int alternative) {
    auto &rests = rests_[static_cast<std::size_t>(object)];
    Vertex v;
    v.kind = Vertex::Kind::Object;
    v.element = task_space_.object(object);
    v.object = object;
    v.pose = static_cast<int>(rests.size());
    v.goal = groundings_.locations()[static_cast<std::size_t>(location)].kind == Location::Kind::Goal;
    rests.push_back({pose, graph_.addVertex(v), location, alternative});
    groundings_.element({ElementKind::ObjectAt, -1, object, -1, location});
    return v.pose;
}

int MotionHypergraph::moveOuts() const {
    std::size_t n = 0;
    for (std::size_t o = 0; o < rests_.size(); ++o)
        n += rests_[o].size() - 1 - scene_.objects[o].goals.size();
    return static_cast<int>(n);
}

void MotionHypergraph::groundPick(int pick, int place, int pose) {
    const auto &d = task_space_.graph().arc(pick).data;
    const auto &at = rest(d.object, pose);
    if (!caps_.canHold(d.robot, d.grasp, at.pose))
        return;
    const int robot = groundings_.robotElement(d.robot);
    const int held = groundings_.element({ElementKind::RobotObject, d.robot, d.object, d.grasp});
    const int resting = groundings_.element({ElementKind::ObjectAt, -1, d.object, -1, at.location});
    Transition t;
    t.type = TransitionType::Pick;
    t.object = d.object;
    t.location = at.location;
    t.pose = at.alternative;
    t.robot = d.robot;
    t.grasp = d.grasp;
    Grounding g;
    g.forward = groundings_.addTransition({robot, resting}, {held}, t);
    t.type = TransitionType::Place;
    g.backward = groundings_.addTransition({held}, {robot, resting}, t);
    g.action = pick;
    g.reverse_action = place;
    g.pose = pose;
    grounded_.push_back(std::move(g));
}

void MotionHypergraph::buildGroundings() {
    const int R = task_space_.robots(), O = task_space_.objects();
    for (int r = 0; r < R; ++r)
        groundings_.element({ElementKind::RobotOnly, r});
    rests_.resize(static_cast<std::size_t>(O));
    picks_.resize(static_cast<std::size_t>(O));
    for (int o = 0; o < O; ++o) {
        const auto &object = scene_.objects[static_cast<std::size_t>(o)];
        addRest(o, object.start, groundings_.addLocation({o, Location::Kind::Start, {object.start}}));
        const int goals = groundings_.addLocation({o, Location::Kind::Goal, object.goals});
        for (std::size_t g = 0; g < object.goals.size(); ++g)
            addRest(o, object.goals[g], goals, static_cast<int>(g));
    }
    const auto &arcs = task_space_.graph();
    const auto actionArc = [&](const ActionArc &wanted) {
        for (int a = 0; a < arcs.numArcs(); ++a) {
            const auto &d = arcs.arc(a).data;
            if (d.action == wanted.action && d.object == wanted.object && d.robot == wanted.robot &&
                d.grasp == wanted.grasp && d.robot2 == wanted.robot2 && d.grasp2 == wanted.grasp2)
                return a;
        }
        return -1;
    };
    for (int a = 0; a < arcs.numArcs(); ++a) {
        const auto &d = arcs.arc(a).data;
        if (d.action == Action::Pick) {
            const int place = actionArc({Action::Place, d.object, d.robot, d.grasp});
            picks_[static_cast<std::size_t>(d.object)].emplace_back(a, place);
            for (int p = 0; p < static_cast<int>(rests_[static_cast<std::size_t>(d.object)].size()); ++p)
                groundPick(a, place, p);
        } else if (d.action == Action::Handoff && d.robot < d.robot2 && caps_.canHandOver(d.robot, d.robot2)) {
            const int robot = groundings_.robotElement(d.robot), receiver = groundings_.robotElement(d.robot2);
            const int held = groundings_.element({ElementKind::RobotObject, d.robot, d.object, d.grasp});
            const int taken = groundings_.element({ElementKind::RobotObject, d.robot2, d.object, d.grasp2});
            Transition t;
            t.type = TransitionType::Handover;
            t.object = d.object;
            t.robot = d.robot;
            t.grasp = d.grasp;
            t.robot2 = d.robot2;
            t.grasp2 = d.grasp2;
            Grounding g;
            g.forward = groundings_.addTransition({held, receiver}, {robot, taken}, t);
            std::swap(t.robot, t.robot2);
            std::swap(t.grasp, t.grasp2);
            g.backward = groundings_.addTransition({taken, robot}, {receiver, held}, t);
            g.action = a;
            g.reverse_action = actionArc({Action::Handoff, d.object, d.robot2, d.grasp2, d.robot, d.grasp});
            grounded_.push_back(std::move(g));
        }
    }
    groundings_.finalize(R, O);
}

void MotionHypergraph::expand(Clock::time_point deadline) {
    if (++rounds_ > 1)
        sampleMoveOuts(deadline);
    sampleTransitions(deadline);
    growRoadmaps(deadline);
    updateMoves();
    updateCostToGo();
}

void MotionHypergraph::sampleMoveOuts(Clock::time_point deadline) {
    for (int o = 0; o < task_space_.objects(); ++o)
        for (int i = 0; i < params_.move_outs && Clock::now() < deadline; ++i) {
            const auto pose = sampleMoveOut(o);
            if (!pose)
                break;
            const int p = addRest(o, *pose, groundings_.addLocation({o, Location::Kind::MoveOut, {*pose}}));
            for (const auto &[pick, place] : picks_[static_cast<std::size_t>(o)])
                groundPick(pick, place, p);
        }
}

std::optional<Eigen::Isometry3d> MotionHypergraph::sampleMoveOut(int object) {
    std::vector<const PlacementRegion *> regions; // its own ones, else the shared ones, else any
    const auto add = [&](auto &&wanted) {
        if (regions.empty())
            for (const auto &r : scene_.placement_regions)
                if (wanted(r))
                    regions.push_back(&r);
    };
    add([&](const PlacementRegion &r) { return r.object == object; });
    add([](const PlacementRegion &r) { return r.object < 0; });
    add([](const PlacementRegion &) { return true; });
    const auto held = [&](const Eigen::Isometry3d &pose) {
        for (int r = 0; r < caps_.numRobots(); ++r)
            for (int g = 0; g < caps_.numGrasps(); ++g)
                if (caps_.canHold(r, g, pose))
                    return true;
        return false;
    };
    const auto between = [&](double a, double b) {
        return a + (b - a) * std::uniform_real_distribution<double>(0.0, 1.0)(move_out_rng_);
    };
    for (int attempt = 0; attempt < 1000 && !regions.empty(); ++attempt) {
        const auto &region = *regions[static_cast<std::size_t>(move_out_rng_() % regions.size())];
        Eigen::Vector3d p;
        for (int k = 0; k < 3; ++k)
            p[k] = between(region.min[k], region.max[k]);
        const auto pose = poseFromRpy(p, Eigen::Vector3d(0.0, 0.0, between(region.yaw_min, region.yaw_max)));
        if (spheres_.isValidSingle(*models_.object(object), {p.x(), p.y(), p.z()}) && held(pose))
            return pose;
    }
    return std::nullopt;
}

void MotionHypergraph::sampleTransitions(Clock::time_point deadline) {
    // The sampler gives up on a pair of grasps that failed within the same budget, for every
    // object, so later rounds try longer.
    sampler_.setBudgetScale(params_.handoff_tries * rounds_);
    for (int i = 0; i < static_cast<int>(grounded_.size()) && Clock::now() < deadline; ++i) {
        auto &g = grounded_[static_cast<std::size_t>(i)];
        if (g.pose < 0) {
            if (auto sample = sampler_.sample(g.forward))
                addSample(i, std::move(*sample));
            continue;
        }
        if (!g.branches_known) {
            g.branches = sampler_.pickPlaceBranches(g.forward);
            std::reverse(g.branches.begin(), g.branches.end()); // best one last
            g.branches_known = true;
        }
        if (!g.branches.empty()) {
            auto next = std::move(g.branches.back());
            g.branches.pop_back();
            addSample(i, std::move(next));
        }
    }
}

void MotionHypergraph::addSample(int grounding, TransitionAnchors a) {
    const auto &g = grounded_[static_cast<std::size_t>(grounding)];
    Sample s;
    s.grounding = grounding;
    std::vector<int> tail, head;
    if (g.pose >= 0) {
        // Pick: down with the hand free, up with the block.
        s.stages[0] = newRoadmap({a.robot, -1, a.object, -1, a.grasp, -1});
        s.stages[1] = newRoadmap({a.robot, a.grasp});
        for (auto &stage : s.stages) {
            stage->addNode(a.q_approach);
            stage->addNode(a.q_grasp);
        }
        tail = {armVertex(a.robot, -1, -1, a.q_approach), rest(a.object, g.pose).vertex};
        head = {armVertex(a.robot, a.object, a.grasp, a.q_approach)};
    } else {
        // Handoff: the receiver closes in while the giver holds still, then the giver backs off.
        s.stages[0] = newRoadmap({a.robot2, -1, -1, a.robot, a.grasp2, a.grasp});
        s.stages[0]->addNode(a.q2_approach);
        s.stages[0]->addNode(a.q2_grasp);
        s.stages[1] = newRoadmap({a.robot, -1, -1, a.robot2, a.grasp, a.grasp2});
        s.stages[1]->addNode(a.q_approach);
        s.stages[1]->addNode(a.q_grasp);
        tail = {armVertex(a.robot, a.object, a.grasp, a.q_grasp), armVertex(a.robot2, -1, -1, a.q2_approach)};
        head = {armVertex(a.robot, -1, -1, a.q_approach), armVertex(a.robot2, a.object, a.grasp2, a.q2_grasp)};
    }
    Arc arc;
    arc.kind = Arc::Kind::Transition;
    arc.sample = static_cast<int>(samples_.size());
    for (auto &stage : s.stages) {
        const Step steps = duration({}, stage->node(0), stage->node(1)); // by the joints alone, in PPL too
        stage->addEdge(0, 1, steps);
        arc.cost += steps;
    }
    arc.action = g.action;
    graph_.addArc(tail, head, arc);
    arc.action = g.reverse_action;
    arc.reversed = true;
    graph_.addArc(head, tail, arc);
    s.anchors = std::move(a);
    samples_.push_back(std::move(s));
}

std::array<MotionHypergraph::Stage, 2> MotionHypergraph::stages(int arc) const {
    const auto &a = graph_.arc(arc).data;
    const auto &s = samples_.at(static_cast<std::size_t>(a.sample)).stages;
    // Backwards, the second stage comes first, and both run the other way.
    if (a.reversed)
        return {Stage{s[1].get(), 0, 1}, Stage{s[0].get(), 1, 0}};
    return {Stage{s[0].get(), 0, 1}, Stage{s[1].get(), 1, 0}};
}

int MotionHypergraph::groundingArc(int arc) const {
    const auto &a = graph_.arc(arc).data;
    const auto &g = grounded_[static_cast<std::size_t>(samples_.at(static_cast<std::size_t>(a.sample)).grounding)];
    return a.reversed ? g.backward : g.forward;
}

TransitionAnchors MotionHypergraph::anchors(int arc) const {
    const auto &a = graph_.arc(arc).data;
    auto anchors = samples_.at(static_cast<std::size_t>(a.sample)).anchors;
    if (a.reversed && anchors.type == TransitionType::Handover)
        anchors = handedBack(std::move(anchors));
    else if (a.reversed)
        anchors.type = TransitionType::Place;
    anchors.arc = groundingArc(arc);
    return anchors;
}

Eigen::Vector3d MotionHypergraph::position(int vertex) const {
    const auto &v = graph_.vertex(vertex);
    return rest(v.object, v.pose).pose.translation();
}

MotionHypergraph::ElementMap &MotionHypergraph::elementMap(int robot, int object, int grasp) {
    const int element = object < 0 ? task_space_.robot(robot) : task_space_.holding(robot, object, grasp);
    auto &map = maps_[element];
    if (!map.roadmap)
        map.roadmap = newRoadmap({robot, grasp});
    return map;
}

const Roadmap &MotionHypergraph::roadmap(int vertex) const {
    return *elementMap(graph_.vertex(vertex).element).roadmap;
}

int MotionHypergraph::armVertex(int robot, int object, int grasp, const std::vector<double> &q) {
    auto &map = elementMap(robot, object, grasp);
    int node = map.roadmap->findNode(q);
    if (node < 0)
        node = map.roadmap->addNode(q);
    if (const auto it = map.vertex_at.find(node); it != map.vertex_at.end())
        return it->second;
    Vertex v;
    v.kind = object < 0 ? Vertex::Kind::Robot : Vertex::Kind::Holding;
    v.element = object < 0 ? task_space_.robot(robot) : task_space_.holding(robot, object, grasp);
    v.robot = robot;
    v.object = object;
    v.grasp = grasp;
    v.node = node;
    const int id = graph_.addVertex(v);
    map.vertices.push_back(id);
    map.vertex_at.emplace(node, id);
    return id;
}

Step MotionHypergraph::duration(const ArmState &state, const std::vector<double> &a,
                                const std::vector<double> &b) const {
    double angle = Roadmap::distance(a, b);
    if (params_.paper_durations && state.holding >= 0) {
        const auto &held = models_.formation(state.robot, state.holding);
        const auto from = held.followerPose(a), to = held.followerPose(b);
        Eigen::Vector3d turn = rollPitchYaw(to.linear()) - rollPitchYaw(from.linear());
        for (double &t : turn)
            t = std::remainder(t, 2.0 * std::numbers::pi);
        angle = std::max(std::hypot(angle, turn.norm()),
                         std::numbers::pi * (to.translation() - from.translation()).norm());
    }
    const double seconds = angle / params_.vmax;
    return std::max<Step>(1, static_cast<Step>(std::lround(seconds * static_cast<double>(params_.resolution))));
}

bool MotionHypergraph::configValid(const ArmState &s, const std::vector<double> &q) const {
    if (s.holding < 0)
        return spheres_.isValidSingleFull(*models_.arm(s.robot), q) &&
               mesh_.checker().isValidSingleFull(*models_.armMesh(s.robot), q);
    return spheres_.isValidSingleFull(*models_.holding(s.robot, s.holding), q) &&
           mesh_.checker().isValidSingleFull(*models_.holdingMesh(s.robot, s.holding), q);
}

bool MotionHypergraph::motionValid(const ArmState &s, const std::vector<double> &a,
                                   const std::vector<double> &b) const {
    if (s.holding < 0)
        return spheres_.isMotionValid(*models_.arm(s.robot), a, b, checksFor(a, b)) &&
               mesh_.pathValid(*models_.armMesh(s.robot), {a, b});
    return spheres_.isMotionValid(*models_.holding(s.robot, s.holding), a, b, checksFor(a, b)) &&
           mesh_.pathValid(*models_.holdingMesh(s.robot, s.holding), {a, b});
}

int MotionHypergraph::neighbours(const Roadmap &map) const {
    // PRM*: k = e (1 + 1/d) log n.
    if (map.numNodes() < 2)
        return params_.neighbours;
    const double d = static_cast<double>(map.node(0).size());
    return std::max(params_.neighbours,
                    static_cast<int>(std::ceil(std::numbers::e * (1.0 + 1.0 / d) * std::log(map.numNodes()))));
}

void MotionHypergraph::connect(Roadmap &map, int node, int from) {
    for (int w : map.nearest(node, neighbours(map)))
        if (w >= from && !map.adjacent(node, w) && motionValid(map.state(), map.node(node), map.node(w)))
            map.addEdge(node, w, duration(map.state(), map.node(node), map.node(w)));
}

void MotionHypergraph::connectComponents(Roadmap &map) {
    const auto component = map.components();
    const int count = component.empty() ? 0 : *std::max_element(component.begin(), component.end()) + 1;
    std::vector<int> size(static_cast<std::size_t>(count), 0);
    for (int c : component)
        ++size[static_cast<std::size_t>(c)];
    const int largest = static_cast<int>(std::max_element(size.begin(), size.end()) - size.begin());
    for (int c = 0; c < count; ++c) {
        if (c == largest)
            continue;
        std::vector<std::tuple<double, int, int>> pairs; // to other components, nearest first
        for (int v = 0; v < map.numNodes(); ++v)
            for (int w = 0; w < map.numNodes(); ++w)
                if (component[static_cast<std::size_t>(v)] == c && component[static_cast<std::size_t>(w)] != c &&
                    !map.adjacent(v, w))
                    pairs.emplace_back(Roadmap::distance(map.node(v), map.node(w)), v, w);
        const std::size_t tries = std::min(pairs.size(), static_cast<std::size_t>(neighbours(map)));
        std::partial_sort(pairs.begin(), pairs.begin() + static_cast<std::ptrdiff_t>(tries), pairs.end());
        for (std::size_t i = 0; i < tries; ++i) {
            const auto [d, v, w] = pairs[i];
            if (motionValid(map.state(), map.node(v), map.node(w))) {
                map.addEdge(v, w, duration(map.state(), map.node(v), map.node(w)));
                break;
            }
        }
    }
}

void MotionHypergraph::addSamples(Roadmap &map) {
    const auto &arm = scene_.arms[static_cast<std::size_t>(map.state().robot)];
    const int first = map.numNodes();
    std::vector<double> q(arm.lower.size());
    for (int tries = 0; map.numNodes() < first + params_.roadmap_samples && tries < 100 * params_.roadmap_samples;
         ++tries) {
        for (std::size_t i = 0; i < q.size(); ++i)
            q[i] = std::uniform_real_distribution<double>(arm.lower[i], arm.upper[i])(rng_);
        if (configValid(map.state(), q))
            map.addNode(q);
    }
}

void MotionHypergraph::growRoadmaps(Clock::time_point deadline) {
    // A robot's samples while holding suit every object (one collision sphere): they are
    // drawn and connected once per grasp, then copied into each object's roadmap.
    for (const auto &[element, map] : maps_) {
        const auto &s = map.roadmap->state();
        auto &base = bases_[{s.robot, s.holding}];
        if (s.holding >= 0 && !base)
            base = newRoadmap(s);
    }
    for (auto &[key, base] : bases_) {
        if (!base) // hand free: one element, no copies
            continue;
        const int first = base->numNodes();
        addSamples(*base);
        for (int v = first; v < base->numNodes() && Clock::now() < deadline; ++v)
            connect(*base, v);
        connectComponents(*base);
    }
    for (auto &[element, map] : maps_) {
        auto &roadmap = *map.roadmap;
        const auto &base = bases_.at({roadmap.state().robot, roadmap.state().holding});
        const int first = roadmap.numNodes(); // the vertices of this round's transitions are in already
        if (!base) {
            addSamples(roadmap);
        } else {
            for (int v = static_cast<int>(map.shared.size()); v < base->numNodes(); ++v)
                map.shared.push_back(roadmap.addNode(base->node(v), base->geometry(v)));
            for (; map.shared_edges < base->numEdges(); ++map.shared_edges) {
                const auto &e = base->edge(2 * map.shared_edges);
                roadmap.addEdge(map.shared[static_cast<std::size_t>(e.from)], map.shared[static_cast<std::size_t>(e.to)],
                                e.steps, e.geometry);
            }
        }
        for (int v = first; !base && v < roadmap.numNodes() && Clock::now() < deadline; ++v)
            connect(roadmap, v);
        // New vertices try every node, those of earlier rounds only this round's samples.
        for (std::size_t i = 0; i < map.vertices.size() && Clock::now() < deadline; ++i)
            connect(roadmap, graph_.vertex(map.vertices[i]).node, i < map.connected ? first : 0);
        map.connected = map.vertices.size();
        connectComponents(roadmap);
    }
}

int MotionHypergraph::moveArc(int u, int w) const {
    if (u >= static_cast<int>(moves_.size()))
        return -1;
    const auto &from = moves_[static_cast<std::size_t>(u)];
    const auto it = from.find(w);
    return it == from.end() ? -1 : it->second;
}

void MotionHypergraph::updateMoves() {
    moves_.resize(static_cast<std::size_t>(graph_.numVertices()));
    const auto entersTransition = [&](int v) { // not so for a robot's start
        const auto &out = graph_.outArcs(v);
        return std::any_of(out.begin(), out.end(),
                           [&](int a) { return graph_.arc(a).data.kind == Arc::Kind::Transition; });
    };
    for (const auto &[element, map] : maps_)
        for (int w : map.vertices) {
            if (!entersTransition(w))
                continue;
            const auto &steps = map.roadmap->stepsTo(graph_.vertex(w).node);
            for (int u : map.vertices) {
                const Step cost = steps[static_cast<std::size_t>(graph_.vertex(u).node)];
                if (u == w || cost >= kNever)
                    continue;
                if (const int known = moveArc(u, w); known >= 0) {
                    graph_.arc(known).data.cost = cost;
                    continue;
                }
                Arc move;
                move.kind = Arc::Kind::Move;
                move.cost = cost;
                moves_[static_cast<std::size_t>(u)].emplace(w, graph_.addArc({u}, {w}, move));
            }
        }
}

bool MotionHypergraph::isDeadEnd(int id) const {
    const auto &arc = graph_.arc(id);
    if (arc.data.kind != Arc::Kind::Transition)
        return false;
    return std::any_of(arc.head.begin(), arc.head.end(), [&](int h) { return graph_.vertex(h).pose == 0; }) ||
           std::any_of(arc.tail.begin(), arc.tail.end(), [&](int t) {
               return isGoal(t) && scene_.objects[static_cast<std::size_t>(graph_.vertex(t).object)].goals.size() == 1;
           });
}

void MotionHypergraph::updateCostToGo() {
    cost_to_go_.assign(static_cast<std::size_t>(graph_.numVertices()), kNever);
    using Item = std::pair<Step, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    for (int v = 0; v < graph_.numVertices(); ++v) {
        const auto kind = graph_.vertex(v).kind;
        if (kind == Vertex::Kind::Robot || kind == Vertex::Kind::Sink)
            cost_to_go_[static_cast<std::size_t>(v)] = 0;
        if (isGoal(v)) {
            cost_to_go_[static_cast<std::size_t>(v)] = 0;
            open.push({0, v});
        }
    }
    while (!open.empty()) {
        const auto [cost, v] = open.top();
        open.pop();
        if (cost > costToGo(v))
            continue;
        for (int a : graph_.inArcs(v)) {
            const auto &arc = graph_.arc(a);
            if (isDeadEnd(a))
                continue;
            for (int t : arc.tail) {
                if (graph_.vertex(t).object != graph_.vertex(v).object) // the source, a robot alone
                    continue;
                auto &best = cost_to_go_[static_cast<std::size_t>(t)];
                if (cost + arc.data.cost < best) {
                    best = cost + arc.data.cost;
                    open.push({best, t});
                }
            }
        }
    }
    after_move_.assign(cost_to_go_.size(), kNever);
    for (int a = 0; a < graph_.numArcs(); ++a) {
        const auto &arc = graph_.arc(a);
        if (arc.data.kind != Arc::Kind::Transition || isDeadEnd(a))
            continue;
        Step rest = 0;
        for (int h : arc.head)
            rest = std::max(rest, costToGo(h));
        for (int t : arc.tail)
            after_move_[static_cast<std::size_t>(t)] =
                std::min({after_move_[static_cast<std::size_t>(t)], arc.data.cost + rest, kNever});
    }
}

bool MotionHypergraph::containsSolution() const {
    std::vector<char> reached(static_cast<std::size_t>(graph_.numVertices()), 0);
    std::vector<int> missing, open{source()};
    for (int a = 0; a < graph_.numArcs(); ++a)
        missing.push_back(static_cast<int>(graph_.arc(a).tail.size()));
    reached[0] = 1;
    while (!open.empty()) {
        const int v = open.back();
        open.pop_back();
        for (int a : graph_.outArcs(v)) {
            if (--missing[static_cast<std::size_t>(a)] > 0)
                continue;
            for (int h : graph_.arc(a).head)
                if (!reached[static_cast<std::size_t>(h)]) {
                    reached[static_cast<std::size_t>(h)] = 1;
                    open.push_back(h);
                }
        }
    }
    return std::all_of(rests_.begin(), rests_.end(), [&](const auto &rests) {
        return std::any_of(rests.begin(), rests.end(), [&](const Rest &r) {
            return isGoal(r.vertex) && reached[static_cast<std::size_t>(r.vertex)];
        });
    });
}

std::size_t MotionHypergraph::roadmapNodes() const {
    std::size_t n = 0;
    for (const auto &[element, map] : maps_)
        n += static_cast<std::size_t>(map.roadmap->numNodes());
    return n;
}

std::string MotionHypergraph::describe(int arc) const {
    const auto &a = graph_.arc(arc);
    if (a.data.kind == Arc::Kind::Transition)
        return groundings_.describeArc(groundingArc(arc));
    if (a.data.kind == Arc::Kind::Move)
        return "move " + task_space_.describe(graph_.vertex(a.tail.front()).element);
    return a.data.kind == Arc::Kind::Source ? "source" : "sink";
}

} // namespace lazydash::dash
