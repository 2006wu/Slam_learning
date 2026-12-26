#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <vector>

namespace my_slam
{

/// A fixed-size 2D probability grid stored internally as log-odds.
///
/// Grid coordinates start at the bottom-left cell. origin_x/origin_y describe
/// the world position of that cell's lower-left corner, while gridToWorld()
/// returns cell centres. Unknown cells are tracked separately from probability.
class OccupancyGrid
{
public:
  OccupancyGrid(int width, int height, double resolution, double origin_x, double origin_y);

  int width() const;
  int height() const;
  double resolution() const;
  double originX() const;
  double originY() const;

  /// Convert a world point to integer cell coordinates.
  /// Returns false when the resulting cell lies outside this fixed grid.
  bool worldToGrid(const Eigen::Vector2d & world_point, int & grid_x, int & grid_y) const;

  /// Return the world coordinate of a cell centre.
  Eigen::Vector2d gridToWorld(int grid_x, int grid_y) const;

  bool isInside(int grid_x, int grid_y) const;
  bool isObserved(int grid_x, int grid_y) const;

  /// Apply one inverse-sensor-model update. Out-of-grid cells are ignored.
  void updateFree(int grid_x, int grid_y);
  void updateOccupied(int grid_x, int grid_y);

  /// Return occupancy probability in [0, 1]. Unknown cells return the prior 0.5.
  double probability(int grid_x, int grid_y) const;

  /// Convert a cell to the ROS OccupancyGrid convention: -1 unknown, otherwise 0..100.
  std::int8_t toOccupancyValue(int grid_x, int grid_y) const;

  /// Add raw log-odds to one cell. Out-of-grid cells are ignored.
  void accumulateLogOdds(int grid_x, int grid_y, double delta_log_odds);

  /// Merge another grid with identical geometry into this grid by summing
  /// observed-cell log-odds and preserving unknown cells.
  void mergeFrom(const OccupancyGrid & other);

  const std::vector<double> & logOddsData() const;

private:
  int index(int grid_x, int grid_y) const;
  void clampCell(int grid_x, int grid_y);

  int width_;
  int height_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  std::vector<double> log_odds_;
  std::vector<std::uint8_t> observed_;

  double log_odds_free_;
  double log_odds_occupied_;
  double log_odds_min_;
  double log_odds_max_;
};

}  // namespace my_slam
