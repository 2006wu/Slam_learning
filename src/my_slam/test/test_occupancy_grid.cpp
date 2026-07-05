#include "my_slam/mapping/occupancy_grid.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace
{

constexpr double kTolerance = 1e-9;

TEST(OccupancyGrid, ConvertsBetweenWorldAndCellCoordinates)
{
  const my_slam::OccupancyGrid grid(10, 8, 0.5, -1.0, -2.0);
  int grid_x = -1;
  int grid_y = -1;

  EXPECT_TRUE(grid.worldToGrid(Eigen::Vector2d(-0.75, -1.75), grid_x, grid_y));
  EXPECT_EQ(grid_x, 0);
  EXPECT_EQ(grid_y, 0);

  const Eigen::Vector2d centre = grid.gridToWorld(grid_x, grid_y);
  EXPECT_NEAR(centre.x(), -0.75, kTolerance);
  EXPECT_NEAR(centre.y(), -1.75, kTolerance);
}

TEST(OccupancyGrid, RejectsCoordinatesOutsideFixedMap)
{
  const my_slam::OccupancyGrid grid(2, 2, 1.0, 0.0, 0.0);
  int grid_x = 0;
  int grid_y = 0;

  EXPECT_FALSE(grid.worldToGrid(Eigen::Vector2d(-0.01, 0.5), grid_x, grid_y));
  EXPECT_FALSE(grid.isInside(2, 0));
  EXPECT_THROW(grid.gridToWorld(2, 0), std::out_of_range);
  EXPECT_THROW(grid.probability(2, 0), std::out_of_range);
}

TEST(OccupancyGrid, TracksUnknownSeparatelyFromProbability)
{
  my_slam::OccupancyGrid grid(2, 2, 1.0, 0.0, 0.0);
  EXPECT_FALSE(grid.isObserved(0, 0));
  EXPECT_NEAR(grid.probability(0, 0), 0.5, kTolerance);
  EXPECT_EQ(grid.toOccupancyValue(0, 0), -1);

  grid.updateFree(0, 0);
  EXPECT_TRUE(grid.isObserved(0, 0));
  EXPECT_LT(grid.probability(0, 0), 0.5);
  EXPECT_GE(grid.toOccupancyValue(0, 0), 0);
}

TEST(OccupancyGrid, OccupiedAndFreeUpdatesMoveProbabilityInExpectedDirection)
{
  my_slam::OccupancyGrid grid(2, 2, 1.0, 0.0, 0.0);
  grid.updateOccupied(1, 1);
  const double occupied_probability = grid.probability(1, 1);
  EXPECT_GT(occupied_probability, 0.5);

  grid.updateFree(1, 1);
  EXPECT_LT(grid.probability(1, 1), occupied_probability);
  EXPECT_TRUE(grid.isObserved(1, 1));
}

TEST(OccupancyGrid, RepeatedUpdatesAreClamped)
{
  my_slam::OccupancyGrid grid(1, 1, 1.0, 0.0, 0.0);
  for (int iteration = 0; iteration < 100; ++iteration) {
    grid.updateOccupied(0, 0);
  }
  EXPECT_NEAR(grid.logOddsData().front(), 5.0, kTolerance);

  for (int iteration = 0; iteration < 100; ++iteration) {
    grid.updateFree(0, 0);
  }
  EXPECT_NEAR(grid.logOddsData().front(), -5.0, kTolerance);
}

TEST(OccupancyGrid, MergesObservedCellsFromAnotherGrid)
{
  my_slam::OccupancyGrid base(2, 2, 1.0, 0.0, 0.0);
  my_slam::OccupancyGrid other(2, 2, 1.0, 0.0, 0.0);

  base.updateOccupied(0, 0);
  other.updateFree(0, 0);
  other.updateOccupied(1, 1);

  base.mergeFrom(other);

  EXPECT_TRUE(base.isObserved(0, 0));
  EXPECT_TRUE(base.isObserved(1, 1));
  EXPECT_LT(base.probability(0, 0), 0.7);
  EXPECT_GT(base.probability(0, 0), 0.5);
  EXPECT_GT(base.probability(1, 1), 0.5);
}

TEST(OccupancyGrid, RejectsInvalidConfiguration)
{
  EXPECT_THROW(my_slam::OccupancyGrid(0, 10, 0.1, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(my_slam::OccupancyGrid(10, 10, 0.0, 0.0, 0.0), std::invalid_argument);
}

}  // namespace
