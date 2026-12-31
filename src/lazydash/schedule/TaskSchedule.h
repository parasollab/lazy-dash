#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace lazydash {

/// A vertex of the task-extended hypergraph H_TE: v_TE = <v_T, Pi>, with
/// `history` a bitset of the H_T elements on its hyperpath from the source.
/// `producer` is the step that put it on the frontier, `arc` that step's H_T arc.
/// `ready` (s) and `point` are when and where the element holds (estimated).
struct TEVertex {
    int element = -1;
    int producer = -1, arc = -1;
    std::vector<std::uint64_t> history;
    std::uint64_t history_hash = 0;
    double ready = 0.0;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();

    bool inHistory(int element_id) const {
        const auto w = static_cast<std::size_t>(element_id) / 64;
        return w < history.size() && (history[w] >> (element_id % 64)) & 1u;
    }
};

/// One fired hyperarc E_TE = <Tail, Head, E_T> (tail/head: H_TE vertex ids).
/// `after`: extra orderings committed by C_f; `finish`: estimated end (s).
struct TaskStep {
    int arc = -1;
    std::vector<int> tail, head;
    std::vector<int> after;
    double finish = 0.0;
};

/// The unvalidated schedule S_T: a source-to-sink hyperpath in H_TE, as steps
/// in firing order (one linearization of the partial order).
struct TaskSchedule {
    std::vector<TEVertex> vertices;
    std::vector<TaskStep> steps;

    /// The step that consumes H_TE vertex `v` (-1: still on the final frontier).
    std::vector<int> consumers() const;
};

} // namespace lazydash
