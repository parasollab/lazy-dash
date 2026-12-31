#pragma once

#include "core/collision/BodyModels.h"
#include "lazydash/constraint/TaskConstraints.h"
#include "lazydash/hypergraph/TaskHypergraph.h"
#include "lazydash/schedule/TaskSchedule.h"
#include "lazydash/transition/TransitionSampler.h"

#include <functional>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

namespace lazydash {

/// Output of layer 2 for one S_T.
struct TaskConflictResult {
    /// Anchors per S_T step (empty for the source and sink steps).
    std::vector<std::optional<TransitionAnchors>> anchors;
    /// Constraints emitted, from all conflicts found (not only the first).
    std::vector<TaskConstraint> constraints;
    int conflicts = 0;  // vertex-vertex conflicts found
    int resamples = 0;  // anchors resampled to avoid a conflict
    std::vector<int> changed; // arcs that now have other anchors than before
    std::vector<std::string> log;

    bool valid() const { return constraints.empty(); }
};

/// Layer 2, task conflict detection (Alg. 2). Walks S_T with the frontier of
/// resting objects and checks each transition's anchors for vertex-vertex
/// conflicts; unresolved ones emit C_f(B@q, head of the blocked transition).
class TaskConflictDetection {
public:
    TaskConflictDetection(const TaskHypergraph &hg, TransitionSampler &sampler,
                          const BodyModels &models, int resample_budget = 5);

    TaskConflictResult run(const TaskSchedule &st);

    /// Of several anchors for a transition, take one that passes `test` if there is any.
    void prefer(std::function<bool(const TransitionAnchors &)> test) { preferred_ = std::move(test); }

    /// The cached anchors of `arc` led to no motion: its next use takes others (a pick or place: the
    /// next IK branch).
    void invalidate(int arc);

private:
    struct Resting {
        int element;
        Eigen::Vector3d position;
    };
    /// Resting objects the anchors of `a` collide with (other than its own object).
    std::vector<int> blockers(const TransitionAnchors &a, const std::map<int, Resting> &resting) const;

    const TaskHypergraph &hg_;
    TransitionSampler &sampler_;
    const BodyModels &models_;
    int resample_budget_;
    std::map<int, TransitionAnchors> cache_;
    std::set<int> stale_; // arcs whose cached anchors were invalidated
    std::map<int, std::vector<TransitionAnchors>> branches_; // pick/place: every IK branch
    std::function<bool(const TransitionAnchors &)> preferred_ = [](const auto &) { return true; };
    std::mt19937_64 rng_;
};

} // namespace lazydash
