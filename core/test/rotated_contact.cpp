#include "igo_local_planner/core.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace igo_local_planner;

// At yaw atan2(-3, 4), the near side of this rectangle has outward normal
// (-3/5,-4/5). Its midpoint is the upper-right corner of the single occupied
// cell. Translating the rectangle along X makes the perpendicular signed gap
// 3*dx/5. The chosen powers of two keep all near-edge endpoints representable
// both at the origin and at the translated map position.
int main() {
  unsigned total = 0, missed = 0, spurious = 0;
  std::cout << std::setprecision(17);
  for (const Point corner : {Point{0., 0.}, Point{500000., 4000000.}}) {
    Grid grid;
    grid.width = grid.height = 8;
    grid.resolution = 1.;
    grid.origin_x = corner.x - 4.;
    grid.origin_y = corner.y - 4.;
    grid.cells.resize(64);
    grid.cells[3 * grid.width + 3] = 254;
    grid.prepare();
    for (double scale : {1., .0625}) {
      const double half = .625 * scale;
      std::vector<Point> body{{-half, 0.}, {half, 0.}, {half, half}, {-half, half}};
      for (int winding : {1, -1}) {
        if (winding < 0) std::reverse(body.begin(), body.end());
        for (double dx : {-1./1024, -std::ldexp(1., -27), -std::ldexp(1., -31), 0.,
                          std::ldexp(1., -31), std::ldexp(1., -27), 1./1024}) {
          const State pose{corner.x + dx, corner.y, std::atan2(-3., 4.)};
          // Confirm that the expected geometry actually reaches the public API
          // after the platform's trigonometric evaluation and world transform.
          for (const int side : {-1, 1}) {
            const double end = side * half;
            if (pose.x + std::cos(pose.yaw) * end != (corner.x + dx) + side * .5 * scale ||
                pose.y + std::sin(pose.yaw) * end != corner.y - side * .375 * scale) {
              std::cerr << "Near edge is not represented by the fixture on this platform\n";
              return 2;
            }
          }
          const bool expected = dx <= 0.;
          const bool contact = !grid.footprint(pose, body);
          ++total;
          missed += expected && !contact;
          spurious += !expected && contact;
          std::cout << "{\"map_x\":" << corner.x << ",\"map_y\":" << corner.y
                    << ",\"scale\":" << scale << ",\"winding\":" << winding << ",\"dx_m\":" << dx
                    << ",\"signed_gap_m\":" << .6*dx << ",\"expected\":" << std::boolalpha << expected
                    << ",\"collision\":" << contact << "}\n";
        }
      }
    }
  }
  std::cout << "{\"cases\":" << total << ",\"missed\":" << missed << ",\"spurious\":" << spurious << "}\n";
  return missed || spurious;
}
