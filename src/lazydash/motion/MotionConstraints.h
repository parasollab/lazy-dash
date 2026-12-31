#pragma once

#include "comotion/collision/ObstacleShapes.h"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace lazydash {

/// A motion constraint C_M = (Pi_1, Pi_2, p), emitted by layer 4 and enforced by
/// layer 3: the E^move of `element` into H_T arc `consumer_arc` must avoid
/// `region` while H_T element `context` is alive in the hyperpath's partial order.
/// For an arm as context, `from` is the H_T arc that left it in its configuration (-1: any) and `until`
/// the next one it takes part in. The region holds for the anchors that these two had.
struct MotionConstraint {
    int element = -1;
    int consumer_arc = -1;
    int context = -1;
    int from = -1, until = -1;
    std::vector<comotion::ObstacleSphere> region;
    std::string origin;
};

/// The set C_M (accumulates within a run).
class MotionConstraints {
public:
    /// Add `c`; one with the same (element, consumer_arc, context, from, until) gets the
    /// new region added to its own instead. Returns false if nothing changed.
    bool add(MotionConstraint c) {
        for (auto &old : all_) {
            if (old.element != c.element || old.consumer_arc != c.consumer_arc || old.context != c.context ||
                old.from != c.from || old.until != c.until)
                continue;
            bool grew = false;
            for (const auto &s : c.region) {
                bool known = false;
                for (const auto &o : old.region)
                    known = known || ((o.center - s.center).norm() < 1e-6 && std::abs(o.radius - s.radius) < 1e-6);
                if (!known) {
                    old.region.push_back(s);
                    grew = true;
                }
            }
            return grew;
        }
        all_.push_back(std::move(c));
        return true;
    }
    /// Remove those about an arm where the anchors of `arc` put it.
    void dropAnchoredBy(int arc) {
        std::erase_if(all_, [&](const MotionConstraint &c) { return c.from == arc || c.until == arc; });
    }
    const std::vector<MotionConstraint> &all() const { return all_; }
    std::size_t size() const { return all_.size(); }

private:
    std::vector<MotionConstraint> all_;
};

} // namespace lazydash
