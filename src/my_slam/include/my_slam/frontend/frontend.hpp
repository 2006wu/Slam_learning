// Declares the SLAM frontend interface and its input/output data structures.
// This frontend combines odometry prediction with optional scan matching and
// exposes the selected pose and updated occupancy grid state.

#pragma once

#include "my_slam/frontend/global_map_builder.hpp"
#include "my_slam/frontend/submap_collection.hpp"
#include "my_slam/matching/correlative_matcher.hpp"
#include "my_slam/slam_system.hpp"

#include <cstddef>
#include <optional>

namespace my_slam
{

/// Configuration for odometry prediction followed by scan-to-map correction.
struct FrontendConfig
{
  SlamSystemConfig mapping;
  CorrelativeMatcherConfig matcher;
  std::size_t bootstrap_scans{10U};
  bool apply_match_corrections{true};
  double keyframe_translation_threshold{0.50};
  double keyframe_rotation_threshold{0.35};
  SubmapConfig submaps{};
};

/// Observable state transition produced for every accepted input scan.
struct FrontendResult
{
  SE2 predicted_pose;
  SE2 selected_pose;
  CorrelativeMatchResult match;
  bool matcher_ran;
  bool used_match;
  bool keyframe_created;
  std::size_t active_submap_id;
  std::size_t submap_count;
  std::size_t frozen_submap_count;
  std::size_t pose_graph_node_count;
  std::size_t pose_graph_edge_count;
  std::size_t loop_closure_candidate_count;
  std::size_t loop_closure_validation_count;
  std::size_t accepted_loop_closure_count;
};

/// Stateful 2D LiDAR frontend.
///
/// Odometry supplies only the relative motion between consecutive scans. The
/// predicted map-frame pose is corrected by scan matching when an accepted
/// result is available, then the scan is inserted at the selected pose.
class Frontend
{
public:
  explicit Frontend(FrontendConfig config);

  FrontendResult process(
    const LaserScan & scan,
    const SE2 & odom_from_laser);

  const OccupancyGrid & map() const;
  std::size_t processedScanCount() const;
  std::size_t keyframeCount() const;
  std::size_t submapCount() const;
  std::size_t frozenSubmapCount() const;
  std::optional<SE2> currentPose() const;

private:
  bool shouldCreateKeyframe(const SE2 & pose) const;

  FrontendConfig config_;
  SubmapCollection submaps_;
  GlobalMapBuilder global_map_builder_;
  CorrelativeMatcher matcher_;
  std::optional<SE2> previous_odom_pose_;
  std::optional<SE2> current_pose_;
  std::optional<SE2> last_keyframe_pose_;
  std::size_t processed_scan_count_{0U};
  std::size_t keyframe_count_{0U};
};

}  // namespace my_slam
