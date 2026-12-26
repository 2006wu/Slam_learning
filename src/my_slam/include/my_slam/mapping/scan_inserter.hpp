#pragma once

#include "my_slam/mapping/occupancy_grid.hpp"
#include "my_slam/mapping/ray_caster.hpp"
#include "my_slam/math/se2.hpp"
#include "my_slam/sensor/laser_scan.hpp"

namespace my_slam
{

/// Applies one LiDAR scan to an occupancy grid using an inverse sensor model.
///
/// Laser beams are transformed into the world frame, ray-traced through the
/// grid, then accumulated as one batch. Obstacle hits take priority when a cell
/// is both traversed and hit by different beams in the same scan.
class ScanInserter
{
public:
  void insert(
    OccupancyGrid & grid,
    const LaserScan & scan,
    const SE2 & world_from_laser) const;

private:
  RayCaster ray_caster_;
};

}  // namespace my_slam
