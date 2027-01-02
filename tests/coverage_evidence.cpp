#include "grid_world/coverage_evidence.h"
#include <cassert>
#include <limits>
using E = grid_world_ns::CoverageEvidence;
int main() {
  E e;
  assert(e.observe(0,3,false,false,false)==E::Hold);
  assert(e.observe(1,3,false,false,false)==E::Hold);
  assert(e.observe(2,0,false,false,false)==E::Hold);
  assert(e.observe(3,2,false,false,false)==E::Hold);
  assert(e.observe(4,3,false,false,false)==E::Hold);
  assert(e.observe(5,3,false,false,false)==E::Hold);
  assert(e.observe(6,3,false,false,false)==E::Complete);
  assert(e.observe(7,1,false,true,false)==E::Hold);
  assert(e.observe(8,1,false,true,false)==E::Explore);
  assert(e.observe(9,3,false,false,false)==E::Hold);
  assert(e.observe(10,3,false,false,false)==E::Hold);
  assert(e.observe(12,3,false,false,false)==E::Hold);
  assert(e.observe(13,3,true,false,false)==E::Explore);
  assert(e.observe(14,10,false,true,true)==E::Explore);
  assert(e.observe(15,3,false,false,false)==E::Hold);
  assert(e.observe(15,3,false,false,false)==E::Hold);
  assert(e.observe(16,3,false,false,false)==E::Hold);
  assert(e.observe(std::numeric_limits<double>::quiet_NaN(),3,false,false,false)==E::Hold);
}
