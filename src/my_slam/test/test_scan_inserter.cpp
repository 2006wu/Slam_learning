#include "my_slam/mapping/scan_inserter.hpp"

#include <gtest/gtest.h>

namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(ScanInserter, MarksTraversedCellsFreeAndHitEndpointOccupied)
{
  my_slam::OccupancyGrid grid(6, 3, 1.0, 0.0, 0.0);
  const my_slam::LaserScan scan{0.0, {{{3.0, 0.0}, true}}};
  const my_slam::ScanInserter inserter;

  inserter.insert(grid, scan, my_slam::SE2(0.5, 0.5, 0.0));

  EXPECT_LT(grid.probability(0, 0), 0.5);
  EXPECT_LT(grid.probability(1, 0), 0.5);
  EXPECT_LT(grid.probability(2, 0), 0.5);
  EXPECT_GT(grid.probability(3, 0), 0.5);
  EXPECT_FALSE(grid.isObserved(4, 0));
}

TEST(ScanInserter, MarksEntireMissRayFree)
{
  my_slam::OccupancyGrid grid(6, 3, 1.0, 0.0, 0.0);
  const my_slam::LaserScan scan{0.0, {{{3.0, 0.0}, false}}};
  const my_slam::ScanInserter inserter;

  inserter.insert(grid, scan, my_slam::SE2(0.5, 0.5, 0.0));

  for (int x = 0; x <= 3; ++x) {
    EXPECT_LT(grid.probability(x, 0), 0.5);
  }
}

TEST(ScanInserter, AppliesLaserPoseBeforeRayCasting)
{
  my_slam::OccupancyGrid grid(4, 6, 1.0, 0.0, 0.0);
  const my_slam::LaserScan scan{0.0, {{{3.0, 0.0}, true}}};
  const my_slam::ScanInserter inserter;

  inserter.insert(grid, scan, my_slam::SE2(0.5, 0.5, kPi / 2.0));

  EXPECT_LT(grid.probability(0, 0), 0.5);
  EXPECT_LT(grid.probability(0, 1), 0.5);
  EXPECT_LT(grid.probability(0, 2), 0.5);
  EXPECT_GT(grid.probability(0, 3), 0.5);
}

TEST(ScanInserter, ObstacleHitTakesPriorityWithinSameScan)
{
  my_slam::OccupancyGrid grid(6, 3, 1.0, 0.0, 0.0);
  const my_slam::LaserScan scan{
    0.0,
    {{{3.0, 0.0}, false}, {{2.0, 0.0}, true}}};
  const my_slam::ScanInserter inserter;

  inserter.insert(grid, scan, my_slam::SE2(0.5, 0.5, 0.0));

  EXPECT_GT(grid.probability(2, 0), 0.5);
  EXPECT_LT(grid.probability(3, 0), 0.5);
}

TEST(ScanInserter, HitOutsideMapOnlyClearsVisibleMapPortion)
{
  my_slam::OccupancyGrid grid(4, 2, 1.0, 0.0, 0.0);
  const my_slam::LaserScan scan{0.0, {{{10.0, 0.0}, true}}};
  const my_slam::ScanInserter inserter;

  inserter.insert(grid, scan, my_slam::SE2(0.5, 0.5, 0.0));

  for (int x = 0; x < grid.width(); ++x) {
    EXPECT_LT(grid.probability(x, 0), 0.5);
  }
}

}  // namespace
