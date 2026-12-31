#include "dash/constraint/SchedulingConstraints.h"

#include <algorithm>

namespace lazydash::dash {

bool SchedulingConstraints::add(Occupant a, Occupant b) {
    auto &of_a = partners_[a];
    if (std::find(of_a.begin(), of_a.end(), b) != of_a.end())
        return false;
    of_a.push_back(b);
    partners_[b].push_back(a);
    ++size_;
    return true;
}

const std::vector<Occupant> &SchedulingConstraints::with(Occupant o) const {
    static const std::vector<Occupant> none;
    const auto it = partners_.find(o);
    return it == partners_.end() ? none : it->second;
}

} // namespace lazydash::dash
