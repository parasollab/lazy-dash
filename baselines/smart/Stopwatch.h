#pragma once

#include <ctime>

namespace lazydash::smart {

/// The CPU time of the program in seconds. SMART runs in one thread, so this is its running
/// time on a machine that does nothing else.
inline double cpuTime() { return static_cast<double>(std::clock()) / CLOCKS_PER_SEC; }

/// Adds the time it lives to a total.
class Stopwatch {
public:
    explicit Stopwatch(double &total) : total_(total) {}
    ~Stopwatch() { total_ += cpuTime() - start_; }
    Stopwatch(const Stopwatch &) = delete;
    Stopwatch &operator=(const Stopwatch &) = delete;

private:
    double &total_;
    const double start_ = cpuTime();
};

} // namespace lazydash::smart
