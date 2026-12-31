#pragma once

#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "dash/hypergraph/MotionHypergraph.h"
#include "dash/motion/Sipp.h"

#include "comotion/collision/CollisionChecker.h"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <unordered_map>
#include <vector>

namespace lazydash::dash {

/// Collisions between two arms, and between arms and resting objects, for motions of the
/// roadmaps. The exact meshes decide; widely padded spheres only tell which pairs are too far
/// apart to check. Every pair is checked once at each timestep, then remembered.
class BodyConflicts {
public:
    /// An arm on a roadmap edge, or standing at a node.
    struct Arm {
        const Roadmap *roadmap = nullptr;
        int edge = -1, node = -1;
    };

    /// `margin`: the padded spheres for planning must not touch either, as in Lazy-DaSH.
    BodyConflicts(const MotionHypergraph &hm, const BodyModels &models, const MeshVerifier &mesh, bool margin);

    /// Two arms on edges, b starting `offset` steps after a: the first step after a's start at
    /// which they collide (-1: they do not).
    Step meeting(const Arm &a, const Arm &b, Step offset);
    /// The number of steps by which a has to start later to get past b, if they collide `at`
    /// steps after a's start.
    Step delayPast(const Arm &a, const Arm &b, Step offset, Step at);

    /// The steps of a's edge at which it collides with b, standing at a node.
    const std::vector<Interval> &touching(const Arm &a, const Arm &b);
    /// ... with an object at an H_M vertex.
    const std::vector<Interval> &touching(const Arm &a, int object_vertex);

    bool clash(const Arm &a, const Arm &b); // both standing
    bool clash(const Arm &a, int object_vertex);

private:
    using Model = std::shared_ptr<const comotion::RobotModel>;
    /// An arm state's models: far apart if `screen` is clear.
    struct Body {
        Model screen, mesh;
        Model spheres; // only with a margin
    };
    using Key = std::array<std::int64_t, 2>;
    struct Hash {
        std::size_t operator()(const Key &k) const {
            std::uint64_t h = static_cast<std::uint64_t>(k[0]) * 0x9e3779b97f4a7c15ull;
            h ^= h >> 32;
            h = (h + static_cast<std::uint64_t>(k[1])) * 0xbf58476d1ce4e5b9ull;
            return static_cast<std::size_t>(h ^ (h >> 29));
        }
    };
    /// Which geometry an arm shows: a directed edge, or a node.
    static std::int64_t identity(const Arm &a) {
        return a.edge >= 0 ? 2ll * a.roadmap->edge(a.edge).geometry + (a.edge & 1)
                           : 2ll * a.roadmap->geometry(a.node);
    }
    static std::vector<double> config(const Arm &a, Step step) {
        return a.edge >= 0 ? a.roadmap->along(a.edge, step) : a.roadmap->node(a.node);
    }

    const Body &body(const ArmState &state);
    bool collide(const Arm &a, Step step_a, const Arm &b, Step step_b);
    bool collide(const Arm &a, Step step, int object_vertex);
    bool collide(const Body &a, const std::vector<double> &qa, const Body &b, const std::vector<double> &qb) const;
    template <class Collides> const std::vector<Interval> &steps(const Arm &a, Key key, Collides &&collides);

    const MotionHypergraph &hm_;
    const BodyModels &models_;
    const MeshVerifier &mesh_;
    bool margin_;
    comotion::CollisionChecker spheres_;
    std::map<ArmState, Body> bodies_;
    std::unordered_map<Key, Step, Hash> meeting_, delay_;
    std::unordered_map<Key, std::vector<Interval>, Hash> touching_;
    std::unordered_map<Key, bool, Hash> clash_;
};

} // namespace lazydash::dash
