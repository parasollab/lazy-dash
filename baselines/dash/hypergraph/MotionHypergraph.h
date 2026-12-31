#pragma once

#include "core/Hypergraph.h"
#include "core/Scene.h"
#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "core/robot/Capabilities.h"
#include "dash/hypergraph/TaskHypergraph.h"
#include "dash/motion/Roadmap.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/transition/TransitionSampler.h"

#include "comotion/collision/CollisionChecker.h"

#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace lazydash::dash {

using Clock = std::chrono::steady_clock;

struct RepresentationParams {
    int roadmap_samples = 10;  // valid samples a round adds to every roadmap
    int neighbours = 10;       // smallest k of the k-nearest connections
    double handoff_tries = 10; // sampler calls per handoff and round, each of `handover_attempts` poses
    /// Move-out poses that every round after the first adds for every object: random places in
    /// the scene's placement regions where it can be put down in between.
    int move_outs = 1;
    std::size_t resolution = 128; // timesteps per second
    double vmax = 1.0;            // rad/s, of the joint vector
    /// The durations behind the costs in the paper's Table I. In PPL, a move with a block
    /// takes one step per cm that the block travels, or per pi/100 that the joints and the
    /// block's roll, pitch and yaw turn as one vector, whichever takes longer. Otherwise only
    /// the joints count, as in Lazy-DaSH.
    bool paper_durations = false;
};

/// DaSH's motion hypergraph H_M, built eagerly (paper, Alg. 3). A vertex is a task space
/// element with a configuration: a roadmap node, or an object's pose. Transition hyperarcs
/// are sampled pick, place and handoff motions; move hyperarcs are roadmap paths between all
/// their endpoints inside one element, stored with their duration.
///
/// Every round of `expand` samples one more motion per transition of H_T and more nodes for
/// every roadmap. A sample also gives its reverse: a pick a place, a handoff the way back.
/// Rounds after the first also sample move-out poses. Nothing says which objects need them or
/// where, so every object gets some. They are vertices of H_M alone: in H_T, an object alone is
/// one element wherever it rests. Picks and places join them to the arms as at any other pose.
class MotionHypergraph {
public:
    struct Vertex {
        enum class Kind { Source, Sink, Robot, Object, Holding };
        Kind kind = Kind::Source;
        int element = -1; // in H_T
        int robot = -1, object = -1, grasp = -1;
        int node = -1;    // Robot, Holding: node of the element's roadmap
        int pose = -1;    // Object: 0 its start, then its goals, then its move-outs
        bool goal = false;
    };
    struct Arc {
        enum class Kind { Source, Sink, Move, Transition };
        Kind kind = Kind::Move;
        Step cost = 0;
        int action = -1; // Transition: arc of H_T
        int sample = -1; // Transition: which sampled motion, and whether backwards
        bool reversed = false;
    };
    using Graph = Hypergraph<Vertex, Arc>;

    /// One straight stage of a transition: an edge of a two-node roadmap.
    struct Stage {
        const Roadmap *roadmap = nullptr;
        int start = -1, goal = -1;
    };

    MotionHypergraph(const Scene &scene, const BodyModels &models, const MeshVerifier &mesh,
                     RepresentationParams params, std::uint64_t seed);
    MotionHypergraph(const MotionHypergraph &) = delete; // its parts refer to each other
    MotionHypergraph &operator=(const MotionHypergraph &) = delete;

    /// One round of construction. Stops early at `deadline`, leaving a usable graph.
    void expand(Clock::time_point deadline);
    /// Whether the sink can be reached when hyperarcs are fired as soon as their tails are
    /// reached, whatever the other bodies do.
    bool containsSolution() const;
    int rounds() const { return rounds_; }

    const Graph &graph() const { return graph_; }
    const TaskHypergraph &taskHypergraph() const { return task_hypergraph_; }
    int source() const { return 0; }
    int sourceArc() const { return 0; }
    /// An object at rest at one of its goals. The sink's hyperarc needs one per object.
    bool isGoal(int vertex) const { return graph_.vertex(vertex).goal; }
    /// How many move-out poses there are.
    int moveOuts() const;
    /// A transition that no plan contains: it puts its object back to the start, or takes it off
    /// its only goal.
    bool isDeadEnd(int arc) const;
    /// Lower bound for a vertex with an object: the shortest path (not hyperpath) that takes
    /// the object to a goal. 0 for a robot alone; kNever if there is no such path.
    Step costToGo(int vertex) const { return cost_to_go_[static_cast<std::size_t>(vertex)]; }
    /// The same for an arm that has just moved to the vertex: a transition must follow.
    Step costToGoAfterMove(int vertex) const { return after_move_[static_cast<std::size_t>(vertex)]; }
    /// The move from vertex u to vertex w (-1 if the roadmap does not connect them).
    int moveArc(int u, int w) const;

    /// How long a straight joint motion takes.
    Step duration(const ArmState &state, const std::vector<double> &a, const std::vector<double> &b) const;

    /// Roadmap of a Robot or Holding vertex's element.
    const Roadmap &roadmap(int vertex) const;
    std::array<Stage, 2> stages(int arc) const;
    Eigen::Vector3d position(int vertex) const; // of an Object vertex
    std::string describe(int arc) const;

    /// The same transitions in Lazy-DaSH's types, which its timing, conflict detection and
    /// result code read: a hypergraph with one arc per action and pose, and stage anchors.
    const lazydash::TaskHypergraph &groundings() const { return groundings_; }
    int groundingArc(int arc) const;
    TransitionAnchors anchors(int arc) const;

    std::size_t roadmapNodes() const;

private:
    /// A pose where an object can rest, in the order of `Vertex::pose`.
    struct Rest {
        Eigen::Isometry3d pose;
        int vertex = -1;
        int location = -1, alternative = 0; // in `groundings_`; a goal location has all goals
    };
    /// A transition of H_T at one pose, and its reverse.
    struct Grounding {
        int forward = -1, backward = -1;               // arcs of `groundings_`
        int action = -1, reverse_action = -1;          // arcs of H_T
        int pose = -1;                                 // picks: the object's pose
        bool branches_known = false;
        std::vector<TransitionAnchors> branches;       // picks: one per IK branch, unused ones
    };
    struct Sample {
        TransitionAnchors anchors;
        int grounding = -1;
        std::array<std::unique_ptr<Roadmap>, 2> stages; // from approach to grasp
    };
    /// An element's roadmap, its H_M vertices, and (Holding) which node is which shared sample.
    struct ElementMap {
        std::unique_ptr<Roadmap> roadmap;
        std::vector<int> vertices;
        std::size_t connected = 0;    // how many of them earlier rounds have connected
        std::map<int, int> vertex_at; // node -> H_M vertex
        std::vector<int> shared;
        int shared_edges = 0;
    };

    int addRest(int object, const Eigen::Isometry3d &pose, int location, int alternative = 0);
    void buildGroundings();
    /// The pick arc `pick` of H_T, and its reverse `place`, at a pose of its object.
    void groundPick(int pick, int place, int pose);
    void sampleMoveOuts(Clock::time_point deadline);
    /// A random pose in a placement region for the object: clear of the static scene, and some
    /// arm can hold the object there. None if many samples fail. Not Lazy-DaSH's sampler, which
    /// looks for places that help.
    std::optional<Eigen::Isometry3d> sampleMoveOut(int object);
    void sampleTransitions(Clock::time_point deadline);
    void addSample(int grounding, TransitionAnchors anchors);
    void growRoadmaps(Clock::time_point deadline);
    void updateMoves();
    void updateCostToGo();

    const Rest &rest(int object, int pose) const {
        return rests_[static_cast<std::size_t>(object)][static_cast<std::size_t>(pose)];
    }
    /// The vertex of `state`'s element at q, new if need be.
    int armVertex(int robot, int object, int grasp, const std::vector<double> &q);
    ElementMap &elementMap(int robot, int object, int grasp);
    const ElementMap &elementMap(int element) const { return maps_.at(element); }

    std::unique_ptr<Roadmap> newRoadmap(ArmState state) {
        return std::make_unique<Roadmap>(state, ids_);
    }
    bool configValid(const ArmState &state, const std::vector<double> &q) const;
    bool motionValid(const ArmState &state, const std::vector<double> &a, const std::vector<double> &b) const;
    /// Tries straight motions from `node` to its nearest nodes numbered `from` or higher.
    void connect(Roadmap &map, int node, int from = 0);
    void connectComponents(Roadmap &map);
    int neighbours(const Roadmap &map) const;
    void addSamples(Roadmap &map);

    const Scene &scene_;
    const BodyModels &models_;
    const MeshVerifier &mesh_;
    RepresentationParams params_;
    Capabilities caps_;
    TaskHypergraph task_hypergraph_;
    lazydash::TaskHypergraph groundings_;
    TransitionSampler sampler_;
    comotion::CollisionChecker spheres_;
    std::mt19937_64 rng_, move_out_rng_;

    Graph graph_;
    GeometryIds ids_;
    std::vector<Grounding> grounded_;
    std::vector<Sample> samples_;
    std::map<int, ElementMap> maps_;                               // H_T element -> its roadmap
    std::map<std::pair<int, int>, std::unique_ptr<Roadmap>> bases_; // (robot, grasp) -> shared samples
    std::vector<std::vector<Rest>> rests_;                         // per object
    std::vector<std::vector<std::pair<int, int>>> picks_;          // per object: H_T's picks and their places
    std::vector<std::unordered_map<int, int>> moves_; // vertex -> (vertex -> arc)
    std::vector<Step> cost_to_go_, after_move_;
    int rounds_ = 0;
};

} // namespace lazydash::dash
