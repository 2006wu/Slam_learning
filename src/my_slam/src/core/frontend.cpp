// Implements the SLAM frontend update loop.
// This file uses odometry to predict the next pose, optionally refines that
// pose with scan-to-map matching, then inserts the scan into the map.

#include "my_slam/frontend/frontend.hpp"

namespace my_slam
{

Frontend::Frontend(FrontendConfig config)
: config_(config),
  mapping_system_(config.mapping),
  matcher_(config.matcher)
{
}

FrontendResult Frontend::process(
  const LaserScan & scan,
  const SE2 & odom_from_laser)
{
  SE2 predicted_pose = odom_from_laser;
  if (previous_odom_pose_.has_value() && current_pose_.has_value()) {
    const SE2 previous_laser_from_current_laser =
      previous_odom_pose_->inverse().compose(odom_from_laser);
    predicted_pose = current_pose_->compose(previous_laser_from_current_laser);
  }

  CorrelativeMatchResult match{
    predicted_pose, 0.0, 0U, 0U, false};
  const bool matcher_ran =
    mapping_system_.insertedScanCount() >= config_.bootstrap_scans;
  if (matcher_ran) {
    match = matcher_.match(mapping_system_.map(), scan, predicted_pose);
  }

  const bool used_match =
    matcher_ran && match.accepted && config_.apply_match_corrections;
  const SE2 selected_pose = used_match ? match.pose : predicted_pose;

  // SlamSystem validates timestamps and scan contents before mutating the map.
  // Commit frontend state only after insertion succeeds.
  mapping_system_.addScanAtPose(scan, selected_pose);
  previous_odom_pose_ = odom_from_laser;
  current_pose_ = selected_pose;

  return {predicted_pose, selected_pose, match, matcher_ran, used_match};
}

const OccupancyGrid & Frontend::map() const
{
  return mapping_system_.map();
}

std::size_t Frontend::processedScanCount() const
{
  return mapping_system_.insertedScanCount();
}

std::optional<SE2> Frontend::currentPose() const
{
  return current_pose_;
}

}  // namespace my_slam
