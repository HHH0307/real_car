#pragma once
#include <algorithm>
#include <cmath>

namespace grid_world_ns {
// Evidence is local to a cell and expires across gaps in the 1 Hz planner.
struct CoverageEvidence {
  int quiet=0, productive=0;
  double last=-1.;
  enum Decision { Hold, Explore, Complete };

  Decision observe(double now, int candidates, bool selected, bool gain, bool strong) {
    if (!std::isfinite(now) || now<=last || now-last>1.75) quiet=productive=0;
    last=now;
    if (!std::isfinite(now) || candidates<=0) {
      quiet=productive=0;
      return Hold;
    }
    productive=gain ? std::min(2,productive+1) : 0;
    quiet=(!selected && !gain && !strong && candidates>=3) ? std::min(3,quiet+1) : 0;
    if (selected || strong || productive>=2) return Explore;
    return quiet>=3 ? Complete : Hold;
  }
};
}
