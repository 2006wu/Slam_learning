#include "my_slam/sensor/laser_scan.hpp"

#include <cmath>
#include <stdexcept>

namespace my_slam
{

LaserScan LaserScanConverter::convert(
  double timestamp,
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max) const
{
  if (!std::isfinite(timestamp) || !std::isfinite(angle_min) ||
    !std::isfinite(angle_increment))
  {
    throw std::invalid_argument("scan timestamp and angles must be finite");
  }
  if (!std::isfinite(range_min) || !std::isfinite(range_max) ||
    range_min < 0.0 || range_max <= range_min)
  {
    throw std::invalid_argument("scan range limits are invalid");
  }

  LaserScan scan{timestamp, {}};
  scan.beams.reserve(ranges.size());

  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const double measured_range = static_cast<double>(ranges[index]);

    // NaN and negative infinity are invalid measurements. Positive infinity is
    // a valid no-return observation and is handled as a miss below.
    if (std::isnan(measured_range) || measured_range == -INFINITY ||
      measured_range < range_min)
    {
      continue;
    }

    const bool has_hit = std::isfinite(measured_range) && measured_range < range_max;
    const double ray_length = has_hit ? measured_range : range_max;
    const double angle = angle_min + static_cast<double>(index) * angle_increment;

    scan.beams.push_back({
      Eigen::Vector2d(ray_length * std::cos(angle), ray_length * std::sin(angle)),
      has_hit});
  }

  return scan;
}

}  // namespace my_slam
