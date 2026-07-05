#include "my_slam/mapping/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace my_slam
{

OccupancyGrid::OccupancyGrid(
  int width, int height, double resolution, double origin_x, double origin_y)
: width_(width),
  height_(height),
  resolution_(resolution),
  origin_x_(origin_x),
  origin_y_(origin_y),
  log_odds_free_(-0.4),
  log_odds_occupied_(0.85),
  log_odds_min_(-5.0),
  log_odds_max_(5.0)
{
  if (width_ <= 0 || height_ <= 0) {
    throw std::invalid_argument("occupancy grid dimensions must be positive");
  }
  if (!std::isfinite(resolution_) || resolution_ <= 0.0) {
    throw std::invalid_argument("occupancy grid resolution must be positive and finite");
  }
  if (!std::isfinite(origin_x_) || !std::isfinite(origin_y_)) {
    throw std::invalid_argument("occupancy grid origin must be finite");
  }

  const std::size_t cell_count =
    static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
  log_odds_.assign(cell_count, 0.0);
  observed_.assign(cell_count, 0U);
}

int OccupancyGrid::width() const
{
  return width_;
}

int OccupancyGrid::height() const
{
  return height_;
}

double OccupancyGrid::resolution() const
{
  return resolution_;
}

double OccupancyGrid::originX() const
{
  return origin_x_;
}

double OccupancyGrid::originY() const
{
  return origin_y_;
}

bool OccupancyGrid::worldToGrid(
  const Eigen::Vector2d & world_point, int & grid_x, int & grid_y) const
{
  grid_x = static_cast<int>(std::floor((world_point.x() - origin_x_) / resolution_));
  grid_y = static_cast<int>(std::floor((world_point.y() - origin_y_) / resolution_));
  return isInside(grid_x, grid_y);
}

Eigen::Vector2d OccupancyGrid::gridToWorld(int grid_x, int grid_y) const
{
  if (!isInside(grid_x, grid_y)) {
    throw std::out_of_range("occupancy grid cell is outside the map");
  }

  const double world_x = origin_x_ + (static_cast<double>(grid_x) + 0.5) * resolution_;
  const double world_y = origin_y_ + (static_cast<double>(grid_y) + 0.5) * resolution_;
  return Eigen::Vector2d(world_x, world_y);
}

bool OccupancyGrid::isInside(int grid_x, int grid_y) const
{
  return grid_x >= 0 && grid_x < width_ && grid_y >= 0 && grid_y < height_;
}

bool OccupancyGrid::isObserved(int grid_x, int grid_y) const
{
  return isInside(grid_x, grid_y) && observed_[static_cast<std::size_t>(index(grid_x, grid_y))] != 0U;
}

int OccupancyGrid::index(int grid_x, int grid_y) const
{
  return grid_y * width_ + grid_x;
}

void OccupancyGrid::clampCell(int grid_x, int grid_y)
{
  const std::size_t cell_index = static_cast<std::size_t>(index(grid_x, grid_y));
  log_odds_[cell_index] =
    std::clamp(log_odds_[cell_index], log_odds_min_, log_odds_max_);
}

void OccupancyGrid::updateFree(int grid_x, int grid_y)
{
  if (!isInside(grid_x, grid_y)) {
    return;
  }

  const std::size_t cell_index = static_cast<std::size_t>(index(grid_x, grid_y));
  log_odds_[cell_index] += log_odds_free_;
  observed_[cell_index] = 1U;
  clampCell(grid_x, grid_y);
}

void OccupancyGrid::updateOccupied(int grid_x, int grid_y)
{
  if (!isInside(grid_x, grid_y)) {
    return;
  }

  const std::size_t cell_index = static_cast<std::size_t>(index(grid_x, grid_y));
  log_odds_[cell_index] += log_odds_occupied_;
  observed_[cell_index] = 1U;
  clampCell(grid_x, grid_y);
}

double OccupancyGrid::probability(int grid_x, int grid_y) const
{
  if (!isInside(grid_x, grid_y)) {
    throw std::out_of_range("occupancy grid cell is outside the map");
  }

  const double log_odds = log_odds_[static_cast<std::size_t>(index(grid_x, grid_y))];
  return 1.0 / (1.0 + std::exp(-log_odds));
}

std::int8_t OccupancyGrid::toOccupancyValue(int grid_x, int grid_y) const
{
  if (!isObserved(grid_x, grid_y)) {
    return -1;
  }

  return static_cast<std::int8_t>(std::lround(100.0 * probability(grid_x, grid_y)));
}

void OccupancyGrid::accumulateLogOdds(int grid_x, int grid_y, double delta_log_odds)
{
  if (!isInside(grid_x, grid_y) || !std::isfinite(delta_log_odds)) {
    return;
  }

  const std::size_t cell_index = static_cast<std::size_t>(index(grid_x, grid_y));
  log_odds_[cell_index] += delta_log_odds;
  observed_[cell_index] = 1U;
  clampCell(grid_x, grid_y);
}

void OccupancyGrid::mergeFrom(const OccupancyGrid & other)
{
  if (
    width_ != other.width_ || height_ != other.height_ ||
    resolution_ != other.resolution_ ||
    origin_x_ != other.origin_x_ || origin_y_ != other.origin_y_)
  {
    throw std::invalid_argument("occupancy grids must share geometry before merging");
  }

  for (std::size_t index = 0; index < log_odds_.size(); ++index) {
    if (other.observed_[index] == 0U) {
      continue;
    }
    const int grid_x = static_cast<int>(index % static_cast<std::size_t>(width_));
    const int grid_y = static_cast<int>(index / static_cast<std::size_t>(width_));
    accumulateLogOdds(grid_x, grid_y, other.log_odds_[index]);
  }
}

const std::vector<double> & OccupancyGrid::logOddsData() const
{
  return log_odds_;
}

}  // namespace my_slam
