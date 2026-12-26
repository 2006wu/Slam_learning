#include "my_slam/matching/correlative_matcher.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <stdexcept>

namespace
{

my_slam::LaserScan makeAsymmetricLandmarkScan()
{
  return {
    1.0,
    {
      {{1.0, 0.0}, true},
      {{0.3, 1.2}, true},
      {{-0.8, 0.6}, true},
      {{-1.1, -0.4}, true},
      {{0.5, -1.0}, true},
      {{1.3, 0.4}, true},
    }};
}

my_slam::OccupancyGrid makeLandmarkMap(
  const my_slam::LaserScan & scan,
  const my_slam::SE2 & true_pose)
{
  my_slam::OccupancyGrid map(200, 200, 0.05, -5.0, -5.0);

  // Make wrong candidates measurable as free rather than letting them disappear
  // into unknown space and obtain a misleading score from only one landmark.
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      map.updateFree(x, y);
    }
  }

  for (const auto & beam : scan.beams) {
    const Eigen::Vector2d endpoint_world = true_pose.transformPoint(beam.endpoint);
    int grid_x = 0;
    int grid_y = 0;
    EXPECT_TRUE(map.worldToGrid(endpoint_world, grid_x, grid_y));
    for (int update = 0; update < 10; ++update) {
      map.updateOccupied(grid_x, grid_y);
    }
  }
  return map;
}

TEST(CorrelativeMatcher, RecoversPoseFromAsymmetricLandmarks)
{
  const my_slam::LaserScan scan = makeAsymmetricLandmarkScan();
  const my_slam::SE2 true_pose(1.2, -0.7, 0.35);
  const my_slam::OccupancyGrid map = makeLandmarkMap(scan, true_pose);
  const my_slam::SE2 initial_pose(1.32, -0.78, 0.43);
  const my_slam::CorrelativeMatcher matcher({
      0.25, 0.20, 0.05, 0.05, 0.01, 0.01, 0.70, 6U});

  const my_slam::CorrelativeMatchResult result = matcher.match(map, scan, initial_pose);

  EXPECT_TRUE(result.accepted);
  EXPECT_GT(result.score, 0.9);
  EXPECT_EQ(result.valid_points, 6U);
  EXPECT_GT(result.evaluated_candidates, 1U);
  EXPECT_NEAR(result.pose.x(), true_pose.x(), 0.04);
  EXPECT_NEAR(result.pose.y(), true_pose.y(), 0.04);
  EXPECT_NEAR(
    my_slam::SE2::normalizeAngle(result.pose.theta() - true_pose.theta()),
    0.0, 0.03);
}

TEST(CorrelativeMatcher, RejectsScanWithoutObstacleHits)
{
  my_slam::OccupancyGrid map(20, 20, 0.1, -1.0, -1.0);
  const my_slam::LaserScan misses{
    1.0,
    {{{1.0, 0.0}, false}, {{0.0, 1.0}, false}}};
  const my_slam::SE2 initial_pose(0.0, 0.0, 0.0);
  const my_slam::CorrelativeMatcher matcher({
      0.1, 0.1, 0.05, 0.05, 0.01, 0.01, 0.5, 1U});

  const auto result = matcher.match(map, misses, initial_pose);
  EXPECT_FALSE(result.accepted);
  EXPECT_DOUBLE_EQ(result.score, 0.0);
  EXPECT_DOUBLE_EQ(result.pose.x(), initial_pose.x());
  EXPECT_DOUBLE_EQ(result.pose.y(), initial_pose.y());
  EXPECT_DOUBLE_EQ(result.pose.theta(), initial_pose.theta());
}

TEST(CorrelativeMatcher, RejectsBestCandidateBelowConfiguredScore)
{
  const my_slam::LaserScan scan = makeAsymmetricLandmarkScan();
  const my_slam::SE2 true_pose(1.2, -0.7, 0.35);
  const my_slam::OccupancyGrid map = makeLandmarkMap(scan, true_pose);
  const my_slam::SE2 initial_pose(1.3, -0.8, 0.4);
  const my_slam::CorrelativeMatcher matcher({
      0.25, 0.20, 0.05, 0.05, 0.01, 0.01, 1.0, 6U});

  const auto result = matcher.match(map, scan, initial_pose);
  EXPECT_FALSE(result.accepted);
  EXPECT_LT(result.score, 1.0);
  EXPECT_DOUBLE_EQ(result.pose.x(), initial_pose.x());
  EXPECT_DOUBLE_EQ(result.pose.y(), initial_pose.y());
  EXPECT_DOUBLE_EQ(result.pose.theta(), initial_pose.theta());
}

TEST(CorrelativeMatcher, RejectsInvalidConfiguration)
{
  EXPECT_THROW(
    my_slam::CorrelativeMatcher({
      -0.1, 0.2, 0.05, 0.05, 0.01, 0.01, 0.5, 1U}),
    std::invalid_argument);
  EXPECT_THROW(
    my_slam::CorrelativeMatcher({
      0.1, 0.2, 0.05, 0.05, 0.1, 0.01, 0.5, 1U}),
    std::invalid_argument);
  EXPECT_THROW(
    my_slam::CorrelativeMatcher({
      0.1, 0.2, 0.05, 0.05, 0.01, 0.01, 1.1, 1U}),
    std::invalid_argument);
  EXPECT_THROW(
    my_slam::CorrelativeMatcher({
      0.1, 0.2, 0.05, 0.05, 0.01, 0.01, 0.5, 1U, 0U}),
    std::invalid_argument);
}

}  // namespace
