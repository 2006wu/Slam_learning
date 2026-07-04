#pragma once

#include "my_slam/mapping/occupancy_grid.hpp"
#include "my_slam/mapping/scan_inserter.hpp"
#include "my_slam/math/se2.hpp"
#include "my_slam/sensor/laser_scan.hpp"

#include <cstddef>
#include <optional>

namespace my_slam
{

/// Fixed-grid parameters used by the known-pose mapping baseline.
struct SlamSystemConfig
{
  int map_width;
  int map_height;
  double map_resolution;
  double map_origin_x;
  double map_origin_y;
};

/// ROS-independent facade for the current known-pose mapping pipeline.
///
/// At this stage the caller supplies T_world_laser for every scan. This keeps
/// mapping independently testable before odometry messages, TF lookup and scan
/// matching are introduced. Later frontends may estimate this transform, while
/// retaining the same OccupancyGrid and ScanInserter implementations.
class SlamSystem
{
public:
  explicit SlamSystem(const SlamSystemConfig & config);

  /// Insert a scan at a known sensor pose.
  /// Throws if timestamps move backwards or the scan contains non-finite data.
  void addScanAtPose(const LaserScan & scan, const SE2 & world_from_laser);

  const OccupancyGrid & map() const;
  std::size_t insertedScanCount() const;
  std::optional<double> latestTimestamp() const;

private:
  OccupancyGrid map_;
  ScanInserter scan_inserter_;
  std::size_t inserted_scan_count_;
  std::optional<double> latest_timestamp_;
};

}  // namespace my_slam
