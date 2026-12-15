#include "../ecmc_plugin_grbl/ecmcGrblRtBudget.h"
#include <cassert>
#include <limits>

int main() {
  double t = 0;
  unsigned calls = 0;
  auto step = [&] { ++calls; return 0.125; };
  assert(grbl_rt::advance(t, 0.5, step));
  assert(calls == 4 && t == 0);
  assert(grbl_rt::advance(t, 1.0, step));
  assert(calls == 12 && t == 0);
  assert(grbl_rt::advance(t, 0.5, [] { return 0.75; }));
  assert(t == 0.25);
  assert(grbl_rt::advance(t, 0.5, [] { return -1.0; }));
  assert(t == 0);
  assert(!grbl_rt::advance(t, 1.0, [] { return 0.0; }));
  assert(!grbl_rt::advance(t, 1.0, [] {
    return std::numeric_limits<double>::quiet_NaN();
  }));
  assert(!grbl_rt::advance(t, 1.0, [] {
    return std::numeric_limits<double>::infinity();
  }));
  calls = 0;
  assert(!grbl_rt::advance(t, 1.0, [&] {
    ++calls; return 0.00001;
  }));
  assert(calls == grbl_rt::maxStepsPerCycle);
  t = 0;
  assert(grbl_rt::advance(t, 1.0, [] { return 0.25; }, 4));
  assert(t == 0);
}
