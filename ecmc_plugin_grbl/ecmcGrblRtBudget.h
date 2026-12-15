#ifndef ECMC_GRBL_RT_BUDGET_H
#define ECMC_GRBL_RT_BUDGET_H
#include <cmath>

namespace grbl_rt {
// A work-count ceiling, not a guarantee of wall-clock execution time.
constexpr unsigned maxStepsPerCycle = 1024;

template<class Step>
inline bool advance(double &remaining, double period, Step step,
                    unsigned limit = maxStepsPerCycle) {
  unsigned count = 0;
  while (remaining < period) {
    if (count++ >= limit) return false;
    const double interval = step();
    if (!std::isfinite(interval) || interval == 0.0) return false;
    if (interval < 0.0) {
      remaining = 0.0;
      return true;
    }
    const double next = remaining + interval;
    if (!std::isfinite(next) || next <= remaining) return false;
    remaining = next;
  }
  remaining -= period;
  return true;
}
}
#endif
