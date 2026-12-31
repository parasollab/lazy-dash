#include "lazydash/schedule/TaskSchedule.h"

namespace lazydash {

std::vector<int> TaskSchedule::consumers() const {
    std::vector<int> consumer(vertices.size(), -1);
    for (std::size_t s = 0; s < steps.size(); ++s)
        for (int v : steps[s].tail)
            consumer[static_cast<std::size_t>(v)] = static_cast<int>(s);
    return consumer;
}

} // namespace lazydash
