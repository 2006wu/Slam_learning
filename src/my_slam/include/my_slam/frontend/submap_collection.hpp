// Declares the frontend submap pipeline.
// The pipeline owns the active submap, archived frozen submaps, and a minimal
// pose graph skeleton so future backends can consume a stable data flow.

#pragma once

#include "my_slam/frontend/loop_closure_detector.hpp"
#include "my_slam/frontend/pose_graph_optimizer.hpp"
#include "my_slam/slam_system.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <optional>
#include <vector>

namespace my_slam
{

struct SubmapConfig
{
  bool enabled{true};
  std::size_t keyframes_per_submap{8U};
  LoopClosureSearchConfig loop_closure{};
  PoseGraphOptimizerConfig optimizer{};
};

struct SubmapSummary
{
  std::size_t id;
  SE2 origin_pose;
  std::size_t inserted_scan_count;
  std::size_t keyframe_count;
  std::optional<double> latest_timestamp;
  bool finished;
};

struct PoseGraphNode
{
  std::size_t submap_id;
  SE2 world_from_submap;
  bool fixed;
};

struct PoseGraphEdge
{
  std::size_t from_submap_id;
  std::size_t to_submap_id;
  SE2 from_submap_to_to_submap;
  bool loop_closure;
  Eigen::Vector3d information_diagonal;
};

struct FrozenSubmap
{
  SubmapSummary summary;
  OccupancyGrid map;
};

class ActiveSubmap
{
public:
  ActiveSubmap(std::size_t id, const SE2 & origin_pose, const SlamSystemConfig & mapping_config);

  void addScan(const LaserScan & scan, const SE2 & world_from_laser, bool keyframe_created);

  std::size_t id() const;
  const SE2 & originPose() const;
  std::size_t keyframeCount() const;
  const SlamSystem & mappingSystem() const;
  SubmapSummary summary() const;

private:
  std::size_t id_;
  SE2 origin_pose_;
  SlamSystem mapping_system_;
  std::size_t keyframe_count_{0U};
};

class FrozenSubmaps
{
public:
  void add(FrozenSubmap submap);

  std::size_t count() const;
  const std::vector<FrozenSubmap> & submaps() const;

private:
  std::vector<FrozenSubmap> submaps_;
};

class PoseGraph
{
public:
  void addNode(const PoseGraphNode & node);
  void addSequentialEdge(const PoseGraphEdge & edge);
  void addLoopClosureEdge(const PoseGraphEdge & edge);
  void setNodePose(std::size_t submap_id, const SE2 & world_from_submap);
  std::optional<PoseGraphNode> node(std::size_t submap_id) const;
  bool hasEdge(std::size_t from_submap_id, std::size_t to_submap_id, bool loop_closure) const;

  std::size_t nodeCount() const;
  std::size_t edgeCount() const;
  const std::vector<PoseGraphNode> & nodes() const;
  const std::vector<PoseGraphEdge> & edges() const;

private:
  std::vector<PoseGraphNode> nodes_;
  std::vector<PoseGraphEdge> edges_;
};

class SubmapCollection
{
public:
  SubmapCollection(SubmapConfig config, SlamSystemConfig mapping_config);

  void addScan(
    const LaserScan & scan,
    const SE2 & world_from_laser,
    bool keyframe_created);

  bool enabled() const;
  std::size_t submapCount() const;
  std::size_t frozenSubmapCount() const;
  std::size_t activeSubmapId() const;
  std::size_t poseGraphNodeCount() const;
  std::size_t poseGraphEdgeCount() const;
  std::size_t loopClosureCandidateCount() const;
  std::size_t loopClosureValidationCount() const;
  std::size_t acceptedLoopClosureCount() const;
  SubmapSummary activeSubmap() const;
  std::vector<SubmapSummary> summaries() const;
  const std::vector<LoopClosureCandidate> & loopClosureCandidates() const;
  const std::vector<LoopClosureValidation> & loopClosureValidations() const;
  const FrozenSubmaps & frozenSubmaps() const;
  const std::optional<ActiveSubmap> & activeSubmapRecord() const;
  const PoseGraph & poseGraph() const;

private:
  bool shouldStartNewSubmap(bool keyframe_created) const;
  void startSubmap(const SE2 & origin_pose);
  void freezeActiveSubmapAndCreatePoseGraphEdge(const SE2 & next_submap_origin);
  void refreshLoopClosureCandidatesAndValidations();
  void insertAcceptedLoopClosureEdges();
  Eigen::Vector3d sequentialEdgeInformation() const;
  Eigen::Vector3d loopClosureEdgeInformation(const LoopClosureValidation & validation) const;

  SubmapConfig config_;
  SlamSystemConfig mapping_config_;
  std::optional<ActiveSubmap> active_submap_;
  FrozenSubmaps frozen_submaps_;
  PoseGraph pose_graph_;
  LoopClosureDetector loop_closure_detector_;
  LoopClosureValidator loop_closure_validator_;
  PoseGraphOptimizer pose_graph_optimizer_;
  std::vector<LoopClosureCandidate> loop_closure_candidates_;
  std::vector<LoopClosureValidation> loop_closure_validations_;
  std::size_t next_submap_id_{0U};
};

}  // namespace my_slam
