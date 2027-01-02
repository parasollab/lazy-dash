#pragma once

#include "core/collision/BodyModels.h"
#include "core/collision/MeshVerifier.h"
#include "core/motion/LazyRoadmap.h"
#include "lazydash/conflict/TaskConflictDetection.h"
#include "lazydash/constraint/MotionConstraints.h"
#include "lazydash/hypergraph/MotionHypergraph.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/schedule/MotionSchedule.h"
#include "lazydash/schedule/TaskSchedule.h"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lazydash {

struct MotionQueryStats {
    int queries = 0;
    double seconds = 0.0;
};

struct MotionQueryResult {
    std::optional<MotionSchedule> schedule;  // set when every E^move was found
    std::vector<TaskConstraint> constraints; // C_T emitted on failure
    std::vector<int> failed_arcs;            // H_T arcs whose anchors a failed move joined
    MotionHypergraph hm;                     // H_M of this S_T
    MotionQueryStats stats;
    std::vector<std::string> log;
};

/// Layer 3, motion planning (MotionHg and QueryMotionPlan): builds H_M for the current
/// S_T and answers each E^move with its composition space's lazy roadmap, adding
/// matching C_M regions as obstacles. A failed E^move emits C_T and returns.
class MotionQuery {
public:
    MotionQuery(const TaskHypergraph &hg, const BodyModels &models, const MeshVerifier &mesh,
                RoadmapParams params = {}, std::uint64_t seed = 1);

    MotionQueryResult plan(const TaskSchedule &st, const TaskConflictResult &layer2,
                           const MotionConstraints &cm);

    /// Whether the roadmaps connect these anchors with where the arms have been, as far as failed
    /// queries raise the question (LazyRoadmap::connects).
    bool connects(const TransitionAnchors &a);

    /// Total roadmap vertices (representation size, for lifting tentative C_T).
    std::size_t roadmapVertices() const;
    /// Seconds spent on building the roadmaps, and on checking the motions found in them.
    double constructionTime() const;
    double checkTime() const;
    LazyRoadmap &roadmap(int robot, int grasp);
    /// Grow every roadmap query budget (on lifts of tentative C_T).
    void setBudgetScale(double scale);

private:
    /// Step a precedes-or-equals step b in the hyperpath (H_TE partial order).
    using Precedence = std::vector<std::vector<char>>;
    static Precedence precedence(const TaskSchedule &st);
    std::vector<comotion::ObstacleSphere> regions(const TaskSchedule &st, const std::vector<int> &consumers,
                                                  const Precedence &before, int te, int step,
                                                  const MotionConstraints &cm, const MotionConstraint **active) const;

    const TaskHypergraph &hg_;
    const BodyModels &models_;
    const MeshVerifier &mesh_;
    RoadmapParams params_;
    std::uint64_t seed_;
    comotion::CollisionChecker scene_spheres_;
    std::map<std::pair<int, int>, std::unique_ptr<LazyRoadmap>> roadmaps_;
    double scale_ = 1.0;
    double creation_time_ = 0.0; // of the roadmaps, before queries add samples
    // (robot, grasp, from, to, region) -> path; reusable since static validity never changes.
    std::map<std::vector<long long>, comotion::Path> query_cache_;
};

} // namespace lazydash
