#include "igo_local_planner/core.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>

using igo_local_planner::Grid;
using igo_local_planner::Point;
using igo_local_planner::State;

namespace {
struct Box {
  double left, bottom, right, top;
  std::vector<Point> corners() const {
    return {{left, bottom}, {right, bottom}, {right, top}, {left, top}};
  }
  bool intersects(const Box& b) const {
    return left <= b.right && right >= b.left && bottom <= b.top && top >= b.bottom;
  }
};

Grid square_grid(unsigned size, double origin, double resolution) {
  Grid grid;
  grid.width = grid.height = size;
  grid.origin_x = grid.origin_y = origin;
  grid.resolution = resolution;
  grid.cells.resize(size * size);
  return grid;
}

Box cell_box(const Grid& grid, unsigned x, unsigned y) {
  return {grid.origin_x + x * grid.resolution, grid.origin_y + y * grid.resolution,
          grid.origin_x + (x + 1) * grid.resolution, grid.origin_y + (y + 1) * grid.resolution};
}

bool collides(Grid& grid, unsigned x, unsigned y, const State& pose, const Box& body) {
  auto& cell = grid.cells[y * grid.width + x];
  cell = 254;
  grid.prepare();
  const bool contact = !grid.footprint(pose, body.corners());
  cell = 0;
  return contact;
}

void print_box(const Box& box) {
  std::cout << box.left << ',' << box.bottom << ',' << box.right << ',' << box.top;
}

// Three named inputs from footprint_cell_contacts() in test/scenarios.cpp.
void example(const char* name, unsigned x, unsigned y, double half) {
  auto grid = square_grid(5, -2., 1.);
  const State pose{.5, .5, 0.};
  const Box body{-half, -half, half, half};
  const Box world{pose.x - half, pose.y - half, pose.x + half, pose.y + half};
  const Box occupied = cell_box(grid, x, y);
  std::cout << name << ',' << x << ',' << y << ',';
  print_box(occupied);
  std::cout << ',';
  print_box(world);
  std::cout << ',' << world.intersects(occupied) << ',' << collides(grid, x, y, pose, body) << '\n';
}

double shifted(double value, int direction) {
  if (direction == 0) return value;
  const double inf = std::numeric_limits<double>::infinity();
  return std::nextafter(value, direction > 0 ? inf : -inf);
}

void matrix() {
  int total = 0, missed = 0, spurious = 0;
  for (double resolution : {.0625, .1, .3, 1.}) {
    for (double origin : {-9.75, -.3, 0., .7}) {
      auto grid = square_grid(12, origin, resolution);
      for (unsigned index : {2u, 5u, 9u}) {
        const Box ref = cell_box(grid, index, index);
        for (int sx : {-1, 0, 1}) {
          for (int sy : {-1, 0, 1}) {
            const Box body{shifted(ref.left, sx), shifted(ref.bottom, sy),
                           shifted(ref.right, sx), shifted(ref.top, sy)};
            for (unsigned y = index - 1; y <= index + 1; ++y) {
              for (unsigned x = index - 1; x <= index + 1; ++x) {
                const bool expected = body.intersects(cell_box(grid, x, y));
                const bool actual = collides(grid, x, y, {}, body);
                ++total;
                missed += expected && !actual;
                spurious += !expected && actual;
              }
            }
          }
        }
      }
    }
  }
  std::cout << "matrix," << total << ',' << missed << ',' << spurious << '\n';
}
}  // namespace

int main() {
  std::cout << std::setprecision(17);
  example("edge", 1, 2, .5);
  example("corner", 1, 1, .5);
  example("gap", 1, 2, .49);
  matrix();
}
