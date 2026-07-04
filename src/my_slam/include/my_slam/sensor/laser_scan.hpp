#pragma once

#include <Eigen/Core>

#include <vector>

namespace my_slam
{

/// One laser ray represented in the LiDAR sensor frame.
struct LaserBeam
{
  /// End of the measured ray. A miss ends at range_max.
  Eigen::Vector2d endpoint;

  /// True when the endpoint is an obstacle; false when the ray only observed free space.
  bool has_hit;
};

/// ROS-independent LiDAR data consumed by the SLAM core.
struct LaserScan
{
  /// Measurement time in seconds. The ROS adapter will convert the ROS stamp.
  double timestamp;

  /// Rays ordered by their original scan angle.
  std::vector<LaserBeam> beams;
};

/// Converts polar range measurements into Cartesian rays.
///
/// This class intentionally knows nothing about sensor_msgs. Keeping this
/// conversion in the core lets unit tests and offline tools use the same code.
class LaserScanConverter
{
public:
  /// Convert ranges into rays in the LiDAR frame.
  ///
  /// NaN, negative infinity and values below range_min are invalid and skipped.
  /// Positive infinity and values at/above range_max are free-space misses whose
  /// endpoints are clamped to range_max. Other finite values are obstacle hits.
  LaserScan convert(
    double timestamp,
    const std::vector<float> & ranges,
    double angle_min,
    double angle_increment,
    double range_min,
    double range_max) const;
};

}  // namespace my_slam
