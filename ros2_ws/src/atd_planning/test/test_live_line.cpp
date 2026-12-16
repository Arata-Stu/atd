#include "atd_planning/live_line.hpp"

int main()
{
  using namespace atd_planning;
  const Reference current({{0,0},{3,0},{4,0}}, {1,1,1}, false);
  const Reference faster({{0,0},{3,0},{4,0}}, {2,2,2}, false);
  check_join(current, faster, .1, 0, 0, 1, 1.5);
  for (const auto & next : {
      Reference({{0,.2},{3,.2}}, {1,1}, false),
      Reference({{0,0},{1,0},{2,.25}}, {1,1,1}, false),
      Reference({{3,0},{0,0}}, {1,1}, false)})
  {
    try {
      check_join(current, next, .1, 0, 0, 1, 1.5);
      return 1;
    } catch (const std::invalid_argument &) {}
  }
  return 0;
}
