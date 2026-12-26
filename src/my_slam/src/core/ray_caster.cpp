// Implements ray traversal over the occupancy grid.
// This file clips a world-space segment to the map boundary, converts the
// clipped endpoints to grid coordinates, and enumerates crossed cells.

#include "my_slam/mapping/ray_caster.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace my_slam
{

bool GridCell::operator==(const GridCell & other) const
{
  return x == other.x && y == other.y;
}

bool GridCell::operator<(const GridCell & other) const
{
  return y < other.y || (y == other.y && x < other.x);
}

bool RayCaster::clipToGrid(
  const OccupancyGrid & grid,
  const Eigen::Vector2d & start_world,
  const Eigen::Vector2d & end_world,
  Eigen::Vector2d & clipped_start,
  Eigen::Vector2d & clipped_end) const
{
  if (!start_world.allFinite() || !end_world.allFinite()) {
    return false;
  }

  const double minimum_x = grid.originX();
  const double minimum_y = grid.originY();
  const double maximum_x = minimum_x + static_cast<double>(grid.width()) * grid.resolution();
  const double maximum_y = minimum_y + static_cast<double>(grid.height()) * grid.resolution();
  const Eigen::Vector2d delta = end_world - start_world;

  double entering = 0.0;
  double leaving = 1.0;

  // Liang-Barsky clipping updates the parametric interval start + t * delta.
  const auto clip_boundary = [&entering, &leaving](double direction, double distance) {
      if (std::abs(direction) < std::numeric_limits<double>::epsilon()) {
        return distance >= 0.0;
      }

      const double ratio = distance / direction;
      if (direction < 0.0) {
        if (ratio > leaving) {
          return false;
        }
        entering = std::max(entering, ratio);
      } else {
        if (ratio < entering) {
          return false;
        }
        leaving = std::min(leaving, ratio);
      }
      return true;
    };

  if (!clip_boundary(-delta.x(), start_world.x() - minimum_x) ||
    !clip_boundary(delta.x(), maximum_x - start_world.x()) ||
    !clip_boundary(-delta.y(), start_world.y() - minimum_y) ||
    !clip_boundary(delta.y(), maximum_y - start_world.y()) || entering > leaving)
  {
    return false;
  }

  clipped_start = start_world + entering * delta;
  clipped_end = start_world + leaving * delta;

  // worldToGrid uses a half-open map boundary. Move points on the maximum
  // boundary by one floating-point step into the map.
  clipped_start.x() = std::clamp(
    clipped_start.x(), minimum_x, std::nextafter(maximum_x, minimum_x));
  clipped_start.y() = std::clamp(
    clipped_start.y(), minimum_y, std::nextafter(maximum_y, minimum_y));
  clipped_end.x() = std::clamp(
    clipped_end.x(), minimum_x, std::nextafter(maximum_x, minimum_x));
  clipped_end.y() = std::clamp(
    clipped_end.y(), minimum_y, std::nextafter(maximum_y, minimum_y));
  return true;
}

std::vector<GridCell> RayCaster::trace(
  const OccupancyGrid & grid,
  const Eigen::Vector2d & start_world,
  const Eigen::Vector2d & end_world) const
{
  Eigen::Vector2d clipped_start;
  Eigen::Vector2d clipped_end;
  if (!clipToGrid(grid, start_world, end_world, clipped_start, clipped_end)) {
    return {};
  }

  int start_x = 0;
  int start_y = 0;
  int end_x = 0;
  int end_y = 0;
  if (!grid.worldToGrid(clipped_start, start_x, start_y) ||
    !grid.worldToGrid(clipped_end, end_x, end_y))
  {
    return {};
  }

  std::vector<GridCell> cells;
  int x = start_x;
  int y = start_y;
  const int delta_x = std::abs(end_x - start_x);
  const int delta_y = std::abs(end_y - start_y);
  const int step_x = start_x < end_x ? 1 : -1;
  const int step_y = start_y < end_y ? 1 : -1;
  int error = delta_x - delta_y;

  while (true) {
    cells.push_back({x, y});
    if (x == end_x && y == end_y) {
      break;
    }

    const int doubled_error = 2 * error;
    if (doubled_error > -delta_y) {
      error -= delta_y;
      x += step_x;
    }
    if (doubled_error < delta_x) {
      error += delta_x;
      y += step_y;
    }
  }

  return cells;
}

}  // namespace my_slam
