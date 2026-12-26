// Verifies occupancy-grid ray traversal behavior.
// These tests cover horizontal, vertical, diagonal, reverse, clipped, and
// non-intersecting rays.

#include "my_slam/mapping/ray_caster.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{

void expectCellsEqual(
  const std::vector<my_slam::GridCell> & actual,
  const std::vector<my_slam::GridCell> & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t index = 0; index < expected.size(); ++index) {
    EXPECT_EQ(actual[index].x, expected[index].x);
    EXPECT_EQ(actual[index].y, expected[index].y);
  }
}

TEST(RayCaster, TracesHorizontalRay)
{
  const my_slam::OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;

  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(0.5, 0.5), Eigen::Vector2d(3.5, 0.5)),
    {{0, 0}, {1, 0}, {2, 0}, {3, 0}});
}

TEST(RayCaster, TracesVerticalAndDiagonalRays)
{
  const my_slam::OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;

  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(1.5, 1.5), Eigen::Vector2d(1.5, 4.5)),
    {{1, 1}, {1, 2}, {1, 3}, {1, 4}});
  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(1.5, 1.5), Eigen::Vector2d(4.5, 4.5)),
    {{1, 1}, {2, 2}, {3, 3}, {4, 4}});
}

TEST(RayCaster, PreservesReverseTraversalOrder)
{
  const my_slam::OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;

  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(3.5, 0.5), Eigen::Vector2d(0.5, 0.5)),
    {{3, 0}, {2, 0}, {1, 0}, {0, 0}});
}

TEST(RayCaster, ReturnsOneCellForZeroLengthRay)
{
  const my_slam::OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;
  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(2.5, 2.5), Eigen::Vector2d(2.5, 2.5)),
    {{2, 2}});
}

TEST(RayCaster, ClipsRayToMapBoundary)
{
  const my_slam::OccupancyGrid grid(4, 2, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;

  expectCellsEqual(
    ray_caster.trace(grid, Eigen::Vector2d(-2.0, 0.5), Eigen::Vector2d(6.0, 0.5)),
    {{0, 0}, {1, 0}, {2, 0}, {3, 0}});
}

TEST(RayCaster, ReturnsEmptyWhenRayDoesNotIntersectMap)
{
  const my_slam::OccupancyGrid grid(4, 2, 1.0, 0.0, 0.0);
  const my_slam::RayCaster ray_caster;
  EXPECT_TRUE(
    ray_caster.trace(grid, Eigen::Vector2d(-2.0, 3.0), Eigen::Vector2d(6.0, 3.0)).empty());
}

}  // namespace
