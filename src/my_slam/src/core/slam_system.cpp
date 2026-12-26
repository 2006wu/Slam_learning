#include "my_slam/slam_system.hpp"

#include <cmath>
#include <stdexcept>

namespace my_slam
{

SlamSystem::SlamSystem(const SlamSystemConfig & config)
: map_(
    config.map_width, config.map_height, config.map_resolution,
    config.map_origin_x, config.map_origin_y),
  inserted_scan_count_(0U)
{
}

void SlamSystem::addScanAtPose(const LaserScan & scan, const SE2 & world_from_laser)
{
  if (!std::isfinite(scan.timestamp)) {
    throw std::invalid_argument("scan timestamp must be finite");
  }
  if (latest_timestamp_.has_value() && scan.timestamp < latest_timestamp_.value()) {
    throw std::invalid_argument("scan timestamps must not move backwards");
  }
  for (const LaserBeam & beam : scan.beams) {
    if (!beam.endpoint.allFinite()) {
      throw std::invalid_argument("scan beam endpoint must be finite");
    }
  }

  scan_inserter_.insert(map_, scan, world_from_laser);
  latest_timestamp_ = scan.timestamp;
  ++inserted_scan_count_;
}

const OccupancyGrid & SlamSystem::map() const
{
  return map_;
}

std::size_t SlamSystem::insertedScanCount() const
{
  return inserted_scan_count_;
}

std::optional<double> SlamSystem::latestTimestamp() const
{
  return latest_timestamp_;
}

}  // namespace my_slam
