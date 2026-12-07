// Reproduces PathValidatorNode::updateObstacleDatabase ROI index math (path_validator_node.cpp:2190-2260)
// with the real nav2_costmap_2d::Costmap2D, pose taken from poses.log at the crash.
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include "nav2_costmap_2d/costmap_2d.hpp"
int main(int argc, char** argv) {
  double px = argc > 1 ? atof(argv[1]) : -13.194, py = argc > 2 ? atof(argv[2]) : 4.196, yawd = argc > 3 ? atof(argv[3]) : 21.8;
  bool do_read = argc > 4 && atoi(argv[4]);
  nav2_costmap_2d::Costmap2D cm(382, 243, 0.05, -20.05, -6.05, 0);
  const nav2_costmap_2d::Costmap2D * costmap = &cm;
  const double lookahead = std::max(0.8, 0.5 * 15.0);
  const double map_min_x = costmap->getOriginX(), map_min_y = costmap->getOriginY();
  const double map_max_x = map_min_x + costmap->getSizeInCellsX() * costmap->getResolution();
  const double map_max_y = map_min_y + costmap->getSizeInCellsY() * costmap->getResolution();
  const double min_x = std::max(px - lookahead, map_min_x), min_y = std::max(py - lookahead, map_min_y);
  const double max_x = std::min(px + lookahead, map_max_x), max_y = std::min(py + lookahead, map_max_y);
  int a, b, c, d;
  costmap->worldToMapEnforceBounds(min_x, min_y, a, b);
  costmap->worldToMapEnforceBounds(max_x, max_y, c, d);
  printf("size %ux%u  ROI mx[%d..%d] my[%d..%d]  (max_my==size_y? %s)\n", costmap->getSizeInCellsX(), costmap->getSizeInCellsY(), a, c, b, d, (unsigned)d == costmap->getSizeInCellsY() ? "YES -> one row past the end" : "no");
  const double yaw = yawd * M_PI / 180.0, ux = std::cos(yaw), uy = std::sin(yaw), cos_half = std::cos((170.0 * M_PI / 180.0) * 0.5);
  const size_t N = (size_t)costmap->getSizeInCellsX() * costmap->getSizeInCellsY();
  long oob = 0, maxoff = -1; volatile unsigned sink = 0;
  for (unsigned mx = a; mx <= (unsigned)c; ++mx) for (unsigned my = b; my <= (unsigned)d; ++my) {
    double wx, wy; costmap->mapToWorld(mx, my, wx, wy);
    const double dx = wx - px, dy = wy - py, dist = std::hypot(dx, dy);
    if (dist > lookahead) continue;
    if ((dx * ux + dy * uy) / std::max(1e-6, dist) < cos_half) continue;
    const size_t idx = (size_t)my * costmap->getSizeInCellsX() + mx;   // == Costmap2D::getIndex, read by getCost()
    if (idx >= N) { ++oob; maxoff = std::max<long>(maxoff, idx - N); if (do_read) sink += costmap->getCharMap()[idx]; }
  }
  printf("getCost reads past end of the %zu-byte grid per cycle: %ld (max %ld bytes past end)\n", N, oob, maxoff);
  return 0;
}
