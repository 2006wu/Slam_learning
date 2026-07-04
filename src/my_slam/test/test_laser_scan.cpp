#include "my_slam/sensor/laser_scan.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1e-6;

TEST(LaserScanConverter, ConvertsPolarHitsToCartesianEndpoints)
{
  const my_slam::LaserScanConverter converter;
  const auto scan = converter.convert(
    12.5, std::vector<float>{1.0F, 2.0F}, 0.0, kPi / 2.0, 0.1, 5.0);

  ASSERT_EQ(scan.beams.size(), 2U);
  EXPECT_DOUBLE_EQ(scan.timestamp, 12.5);
  EXPECT_TRUE(scan.beams[0].has_hit);
  EXPECT_NEAR(scan.beams[0].endpoint.x(), 1.0, kTolerance);
  EXPECT_NEAR(scan.beams[0].endpoint.y(), 0.0, kTolerance);
  EXPECT_TRUE(scan.beams[1].has_hit);
  EXPECT_NEAR(scan.beams[1].endpoint.x(), 0.0, kTolerance);
  EXPECT_NEAR(scan.beams[1].endpoint.y(), 2.0, kTolerance);
}

TEST(LaserScanConverter, PreservesNoReturnRaysAsFreeSpaceMisses)
{
  const my_slam::LaserScanConverter converter;
  const auto scan = converter.convert(
    0.0,
    std::vector<float>{std::numeric_limits<float>::infinity(), 5.0F, 8.0F},
    0.0, 0.1, 0.1, 5.0);

  ASSERT_EQ(scan.beams.size(), 3U);
  for (const auto & beam : scan.beams) {
    EXPECT_FALSE(beam.has_hit);
    EXPECT_NEAR(beam.endpoint.norm(), 5.0, kTolerance);
  }
}

TEST(LaserScanConverter, SkipsInvalidMeasurementsWithoutChangingAngles)
{
  const my_slam::LaserScanConverter converter;
  const auto scan = converter.convert(
    0.0,
    std::vector<float>{
      std::numeric_limits<float>::quiet_NaN(), 0.05F, 1.0F},
    0.0, kPi / 2.0, 0.1, 5.0);

  ASSERT_EQ(scan.beams.size(), 1U);
  // The valid value remains at source index 2, so its angle is pi rather than 0.
  EXPECT_NEAR(scan.beams[0].endpoint.x(), -1.0, kTolerance);
  EXPECT_NEAR(scan.beams[0].endpoint.y(), 0.0, kTolerance);
}

TEST(LaserScanConverter, RejectsInvalidMetadata)
{
  const my_slam::LaserScanConverter converter;
  EXPECT_THROW(
    converter.convert(0.0, {}, 0.0, 0.1, 1.0, 1.0),
    std::invalid_argument);
  EXPECT_THROW(
    converter.convert(
      std::numeric_limits<double>::quiet_NaN(), {}, 0.0, 0.1, 0.1, 5.0),
    std::invalid_argument);
}

}  // namespace
