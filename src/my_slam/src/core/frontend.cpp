// Implements the SLAM frontend update loop.
// This file uses odometry to predict the next pose, optionally refines that
// pose with scan-to-map matching, then inserts the scan into the map.

#include "my_slam/frontend/frontend.hpp"

namespace my_slam
{

Frontend::Frontend(FrontendConfig config)
: config_(config),
  submaps_(config.submaps, config.mapping),
  global_map_builder_(config.mapping),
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
  const auto & active_submap = submaps_.activeSubmapRecord();
  const bool matcher_ran =
    active_submap.has_value() &&
    active_submap->mappingSystem().insertedScanCount() >= config_.bootstrap_scans;
  if (matcher_ran) {
    match = matcher_.match(active_submap->mappingSystem().map(), scan, predicted_pose);
  }

  const bool used_match =
    matcher_ran && match.accepted && config_.apply_match_corrections;
  const SE2 selected_pose = used_match ? match.pose : predicted_pose;

  // Active submap insertion validates timestamps and scan contents before
  // mutating frontend state. Commit pose bookkeeping only after insertion
  // succeeds.
  previous_odom_pose_ = odom_from_laser;
  current_pose_ = selected_pose;
  const bool keyframe_created = shouldCreateKeyframe(selected_pose);
  if (keyframe_created) {
    last_keyframe_pose_ = selected_pose;
    ++keyframe_count_;
  }
  submaps_.addScan(scan, selected_pose, keyframe_created);
  ++processed_scan_count_;
  global_map_builder_.rebuild(
    submaps_.frozenSubmaps(),
    submaps_.activeSubmapRecord(),
    submaps_.poseGraph());

  return {
    predicted_pose,
    selected_pose,
    match,
    matcher_ran,
    used_match,
    keyframe_created,
    submaps_.activeSubmapId(),
    submaps_.submapCount(),
    submaps_.frozenSubmapCount(),
    submaps_.poseGraphNodeCount(),
    submaps_.poseGraphEdgeCount(),
    submaps_.loopClosureCandidateCount(),
    submaps_.loopClosureValidationCount(),
    submaps_.acceptedLoopClosureCount()};
}

const OccupancyGrid & Frontend::map() const
{
  return global_map_builder_.map();
}

std::size_t Frontend::processedScanCount() const
{
  return processed_scan_count_;
}

std::size_t Frontend::keyframeCount() const
{
  return keyframe_count_;
}

std::size_t Frontend::submapCount() const
{
  return submaps_.submapCount();
}

std::size_t Frontend::frozenSubmapCount() const
{
  return submaps_.frozenSubmapCount();
}

std::optional<SE2> Frontend::currentPose() const
{
  return current_pose_;
}

bool Frontend::shouldCreateKeyframe(const SE2 & pose) const
{
  if (!last_keyframe_pose_.has_value()) {
    return true;
  }

  const Eigen::Vector2d translation_delta =
    pose.translation() - last_keyframe_pose_->translation();
  const double rotation_delta = std::abs(
    SE2::normalizeAngle(pose.theta() - last_keyframe_pose_->theta()));
  return translation_delta.norm() >= config_.keyframe_translation_threshold ||
         rotation_delta >= config_.keyframe_rotation_threshold;
}

}  // namespace my_slam
