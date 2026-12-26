// Declares utilities for tracing LiDAR rays through the occupancy grid.
// The ray caster converts a world-space line segment into the ordered grid
// cells crossed inside the map.

#pragma once

#include "my_slam/mapping/occupancy_grid.hpp"

#include <Eigen/Core>

#include <vector>

namespace my_slam
{

/// Integer coordinates of one occupancy-grid cell.
struct GridCell
{
  int x;
  int y;

  bool operator==(const GridCell & other) const;
  bool operator<(const GridCell & other) const;
};

/// Converts a world-space line segment into the grid cells crossed by that ray.
///
/// Segments are clipped to the fixed map boundary before Bresenham traversal, so
/// a ray may start or end outside the map and still clear the portion inside it.
class RayCaster
{
public:
  /// Return crossed cells in start-to-end order, including both end cells.
  /// Returns an empty vector when the segment does not intersect the map.
  std::vector<GridCell> trace(
    const OccupancyGrid & grid,
    const Eigen::Vector2d & start_world,
    const Eigen::Vector2d & end_world) const;

private:
  bool clipToGrid(
    const OccupancyGrid & grid,
    const Eigen::Vector2d & start_world,
    const Eigen::Vector2d & end_world,
    Eigen::Vector2d & clipped_start,
    Eigen::Vector2d & clipped_end) const;
};

}  // namespace my_slam
