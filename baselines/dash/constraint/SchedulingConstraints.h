#pragma once

#include <compare>
#include <map>
#include <vector>

namespace lazydash::dash {

/// What occupies space in a schedule: a body standing at an H_M vertex, or a motion of H_M.
struct Occupant {
    bool vertex = false;
    int id = -1;

    auto operator<=>(const Occupant &) const = default;
};

/// Pairs that conflict resolution found impossible at the same time (paper, Sec. IV-D4):
/// one must be over before the other begins. DaSH's only feedback to the task query. They
/// stay with their vertices and hyperarcs when the representation grows.
class SchedulingConstraints {
public:
    /// False if the pair is known already.
    bool add(Occupant a, Occupant b);
    const std::vector<Occupant> &with(Occupant o) const;
    int size() const { return size_; }

private:
    std::map<Occupant, std::vector<Occupant>> partners_;
    int size_ = 0;
};

} // namespace lazydash::dash
