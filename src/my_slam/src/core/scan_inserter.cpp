#include "my_slam/mapping/scan_inserter.hpp"

#include <set>

namespace my_slam
{

void ScanInserter::insert(
  OccupancyGrid & grid,
  const LaserScan & scan,
  const SE2 & world_from_laser) const
{
  const Eigen::Vector2d sensor_origin_world =
    world_from_laser.transformPoint(Eigen::Vector2d::Zero());

  std::set<GridCell> free_cells;
  std::set<GridCell> occupied_cells;

  for (const LaserBeam & beam : scan.beams) {
    const Eigen::Vector2d endpoint_world = world_from_laser.transformPoint(beam.endpoint);
    const std::vector<GridCell> cells =
      ray_caster_.trace(grid, sensor_origin_world, endpoint_world);
    if (cells.empty()) {
      continue;
    }

    int endpoint_x = 0;
    int endpoint_y = 0;
    const bool hit_is_inside =
      beam.has_hit && grid.worldToGrid(endpoint_world, endpoint_x, endpoint_y);
    const std::size_t free_cell_count =
      hit_is_inside ? cells.size() - 1U : cells.size();

    for (std::size_t index = 0; index < free_cell_count; ++index) {
      free_cells.insert(cells[index]);
    }
    if (hit_is_inside) {
      occupied_cells.insert(cells.back());
    }
  }

  // A measured obstacle endpoint is stronger evidence than another beam merely
  // passing through the same discretized cell during this scan.
  for (const GridCell & occupied_cell : occupied_cells) {
    free_cells.erase(occupied_cell);
  }
  for (const GridCell & free_cell : free_cells) {
    grid.updateFree(free_cell.x, free_cell.y);
  }
  for (const GridCell & occupied_cell : occupied_cells) {
    grid.updateOccupied(occupied_cell.x, occupied_cell.y);
  }
}

}  // namespace my_slam
