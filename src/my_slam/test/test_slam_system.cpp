#include "my_slam/slam_system.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{

constexpr double kPi = 3.14159265358979323846;

my_slam::LaserScan makeSquareRoomScan(
  double timestamp,
  const Eigen::Vector2d & sensor_world,
  double room_minimum,
  double room_maximum,
  int beam_count)
{
  my_slam::LaserScan scan{timestamp, {}};
  scan.beams.reserve(static_cast<std::size_t>(beam_count));

  for (int beam_index = 0; beam_index < beam_count; ++beam_index) {
    const double angle =
      -kPi + 2.0 * kPi * static_cast<double>(beam_index) / static_cast<double>(beam_count);
    const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));

    const double distance_to_x_wall = std::abs(direction.x()) < 1e-12 ?
      std::numeric_limits<double>::infinity() :
      (direction.x() > 0.0 ?
      (room_maximum - sensor_world.x()) / direction.x() :
      (room_minimum - sensor_world.x()) / direction.x());
    const double distance_to_y_wall = std::abs(direction.y()) < 1e-12 ?
      std::numeric_limits<double>::infinity() :
      (direction.y() > 0.0 ?
      (room_maximum - sensor_world.y()) / direction.y() :
      (room_minimum - sensor_world.y()) / direction.y());
    const double hit_distance = std::min(distance_to_x_wall, distance_to_y_wall);

    // The synthetic sensor has yaw zero, so a world direction is also a laser-frame direction.
    scan.beams.push_back({hit_distance * direction, true});
  }

  return scan;
}

TEST(SlamSystem, StartsWithAnEmptyKnownPoseMap)
{
  const my_slam::SlamSystem system({20, 20, 1.0, 0.0, 0.0});
  EXPECT_EQ(system.insertedScanCount(), 0U);
  EXPECT_FALSE(system.latestTimestamp().has_value());
  EXPECT_FALSE(system.map().isObserved(10, 10));
}

TEST(SlamSystem, BuildsSquareRoomFromSyntheticScan)
{
  my_slam::SlamSystem system({20, 20, 1.0, 0.0, 0.0});
  const Eigen::Vector2d sensor_world(10.5, 10.5);
  const my_slam::LaserScan scan =
    makeSquareRoomScan(1.0, sensor_world, 2.5, 17.5, 720);

  system.addScanAtPose(scan, my_slam::SE2(sensor_world.x(), sensor_world.y(), 0.0));

  const my_slam::OccupancyGrid & map = system.map();
  EXPECT_GT(map.probability(2, 10), 0.5);
  EXPECT_GT(map.probability(17, 10), 0.5);
  EXPECT_GT(map.probability(10, 2), 0.5);
  EXPECT_GT(map.probability(10, 17), 0.5);
  EXPECT_LT(map.probability(10, 10), 0.5);
  EXPECT_FALSE(map.isObserved(0, 0));
  EXPECT_EQ(system.insertedScanCount(), 1U);
  ASSERT_TRUE(system.latestTimestamp().has_value());
  EXPECT_DOUBLE_EQ(system.latestTimestamp().value(), 1.0);
}

TEST(SlamSystem, ProducesDeterministicMapForSameInput)
{
  my_slam::SlamSystem first({20, 20, 1.0, 0.0, 0.0});
  my_slam::SlamSystem second({20, 20, 1.0, 0.0, 0.0});
  const Eigen::Vector2d sensor_world(10.5, 10.5);
  const my_slam::LaserScan scan =
    makeSquareRoomScan(1.0, sensor_world, 2.5, 17.5, 360);
  const my_slam::SE2 pose(sensor_world.x(), sensor_world.y(), 0.0);

  first.addScanAtPose(scan, pose);
  second.addScanAtPose(scan, pose);

  EXPECT_EQ(first.map().logOddsData(), second.map().logOddsData());
}

TEST(SlamSystem, RejectsOutOfOrderScansWithoutMutatingState)
{
  my_slam::SlamSystem system({10, 10, 1.0, 0.0, 0.0});
  const my_slam::LaserScan first_scan{2.0, {{{1.0, 0.0}, true}}};
  const my_slam::LaserScan stale_scan{1.0, {{{1.0, 0.0}, true}}};
  const my_slam::SE2 pose(5.5, 5.5, 0.0);

  system.addScanAtPose(first_scan, pose);
  EXPECT_THROW(system.addScanAtPose(stale_scan, pose), std::invalid_argument);
  EXPECT_EQ(system.insertedScanCount(), 1U);
  ASSERT_TRUE(system.latestTimestamp().has_value());
  EXPECT_DOUBLE_EQ(system.latestTimestamp().value(), 2.0);
}

TEST(SlamSystem, RejectsNonFiniteBeamEndpoint)
{
  my_slam::SlamSystem system({10, 10, 1.0, 0.0, 0.0});
  const my_slam::LaserScan invalid_scan{
    0.0,
    {{{std::numeric_limits<double>::quiet_NaN(), 0.0}, true}}};

  EXPECT_THROW(
    system.addScanAtPose(invalid_scan, my_slam::SE2(5.5, 5.5, 0.0)),
    std::invalid_argument);
  EXPECT_EQ(system.insertedScanCount(), 0U);
}

}  // namespace
