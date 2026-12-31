#pragma once

#include "lazydash/robot/BodyModels.h"
#include "lazydash/robot/MeshVerifier.h"

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

namespace lazydash::smart {

/// Collision checks of the arms' motions: against the scene, against the motions that
/// other arms make at the same time, and against resting objects. Each arm runs at full
/// speed and holds its last configuration until the slowest arm is done, so the verdict
/// on two motions does not depend on other arms and is remembered.
///
/// Links are padded spheres that move on straight lines between configurations 1/8 s
/// apart, or one timestep when they pick or place an object; how far that is off (up to
/// 3 mm) is added to the padding. Spheres that do not contain the links' meshes (those of
/// the UR5e and the gantry) are a first level; then the meshes are checked as well: two arms
/// at every timestep, an arm and the scene every 0.01 rad, like in the other planners.
class MotionChecks {
public:
    using Config = std::vector<double>;
    /// A straight motion with one hand state (`from` = `to`: the arm holds still).
    struct Phase {
        int grasp = -1; // -1: empty hand
        Config from, to;
        std::size_t steps = 0;
        /// What the hand may touch meanwhile: the object resting at a spot (or it has just
        /// taken it from there), or at a handoff the hand of the other arm, if one of them
        /// has an object, and both come or both leave.
        int spot = -1, handoff = -1;
        bool leaves = false;
    };
    struct Motion {
        int arm = -1;
        std::vector<Phase> phases;
        std::size_t steps = 0;
    };

    MotionChecks(const BodyModels &models, const MeshVerifier &mesh);
    ~MotionChecks();

    int addMotion(int arm, std::vector<Phase> phases);
    int addSpot(const Eigen::Vector3d &position); // where an object can rest
    const Motion &motion(int id) const { return motions_[static_cast<std::size_t>(id)]; }
    const Eigen::Vector3d &spot(int id) const { return spots_[static_cast<std::size_t>(id)]; }
    static Config configAt(const Motion &motion, std::size_t t);
    /// Grasps that hold the object at the same place look the same here: the first of them.
    int sameAs(int arm, int grasp) const {
        return grasp < 0 ? -1 : same_[static_cast<std::size_t>(arm)][static_cast<std::size_t>(grasp)];
    }

    /// Whether the arm stays clear of the static scene and of itself (not remembered).
    bool clearOfScene(int motion);
    /// Whether two arms that start these motions together stay clear of each other.
    bool clear(int motion_a, int motion_b);
    /// Whether a motion stays clear of an object resting at a spot.
    bool clearOfSpot(int motion, int spot);

    std::size_t checked() const { return checked_; } // pairs of motions, and motions and spots
    double seconds() const { return seconds_; }

private:
    struct Box {
        Eigen::Array3f min = Eigen::Array3f::Constant(1e9f), max = Eigen::Array3f::Constant(-1e9f);
        void grow(const Box &o) {
            min = min.min(o.min);
            max = max.max(o.max);
        }
        bool meets(const Box &o) const { return (min <= o.max).all() && (o.min <= max).all(); }
    };
    struct Body;     // the spheres of an arm, with what it holds
    struct Interval; // of a motion, with its spheres at both ends
    struct Track;    // a motion as intervals
    struct Obstacle;

    const Body &body(int arm, int grasp);
    const Track &track(int id);
    /// Between the timesteps `begin` and `end`: whether two links (or a link and a resting
    /// object) stay further apart than `padding`.
    static bool apart(const Interval &a, std::size_t link_a, const Interval &b, std::size_t link_b, std::size_t begin,
                      std::size_t end, float padding);
    static bool handOver(const Interval &a, const Interval &b);
    template <class Visit> static bool together(const Track &a, const Track &b, const Visit &visit);
    bool meshesClear(const Interval &a, const Interval &b, std::size_t begin, std::size_t end, bool contact) const;

    const BodyModels &models_;
    const MeshVerifier &mesh_;
    std::vector<std::vector<int>> same_; // per arm and grasp
    std::map<std::pair<int, int>, std::unique_ptr<Body>> bodies_;
    std::vector<Obstacle> obstacles_;
    std::vector<Motion> motions_;
    std::vector<std::unique_ptr<Track>> tracks_; // empty: not used yet, or forgotten
    std::size_t memory_ = 0;                     // of the tracks, in numbers
    std::vector<Eigen::Vector3d> spots_;
    std::vector<std::unique_ptr<Track>> resting_; // an object at each spot
    std::unique_ptr<Body> object_;
    std::unordered_map<std::uint64_t, bool> pairs_, against_spots_;
    std::size_t checked_ = 0;
    double seconds_ = 0.0;
};

} // namespace lazydash::smart
