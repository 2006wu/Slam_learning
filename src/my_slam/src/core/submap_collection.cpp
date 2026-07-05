#include "my_slam/frontend/submap_collection.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace my_slam
{

ActiveSubmap::ActiveSubmap(
  std::size_t id,
  const SE2 & origin_pose,
  const SlamSystemConfig & mapping_config)
: id_(id),
  origin_pose_(origin_pose),
  mapping_system_(mapping_config)
{
}

void ActiveSubmap::addScan(
  const LaserScan & scan,
  const SE2 & world_from_laser,
  bool keyframe_created)
{
  mapping_system_.addScanAtPose(scan, world_from_laser);
  if (keyframe_created) {
    ++keyframe_count_;
  }
}

std::size_t ActiveSubmap::id() const
{
  return id_;
}

const SE2 & ActiveSubmap::originPose() const
{
  return origin_pose_;
}

std::size_t ActiveSubmap::keyframeCount() const
{
  return keyframe_count_;
}

const SlamSystem & ActiveSubmap::mappingSystem() const
{
  return mapping_system_;
}

SubmapSummary ActiveSubmap::summary() const
{
  return {
    id_,
    origin_pose_,
    mapping_system_.insertedScanCount(),
    keyframe_count_,
    mapping_system_.latestTimestamp(),
    false};
}

void FrozenSubmaps::add(FrozenSubmap submap)
{
  submap.summary.finished = true;
  submaps_.push_back(std::move(submap));
}

std::size_t FrozenSubmaps::count() const
{
  return submaps_.size();
}

const std::vector<FrozenSubmap> & FrozenSubmaps::submaps() const
{
  return submaps_;
}

void PoseGraph::addNode(const PoseGraphNode & node)
{
  nodes_.push_back(node);
}

void PoseGraph::addSequentialEdge(const PoseGraphEdge & edge)
{
  edges_.push_back(edge);
}

void PoseGraph::addLoopClosureEdge(const PoseGraphEdge & edge)
{
  if (!edge.loop_closure) {
    throw std::invalid_argument("loop closure edge must be marked as loop closure");
  }
  if (hasEdge(edge.from_submap_id, edge.to_submap_id, true)) {
    return;
  }
  edges_.push_back(edge);
}

void PoseGraph::setNodePose(std::size_t submap_id, const SE2 & world_from_submap)
{
  for (PoseGraphNode & node : nodes_) {
    if (node.submap_id == submap_id) {
      node.world_from_submap = world_from_submap;
      return;
    }
  }
  throw std::out_of_range("pose graph node was not found");
}

std::optional<PoseGraphNode> PoseGraph::node(std::size_t submap_id) const
{
  for (const PoseGraphNode & node : nodes_) {
    if (node.submap_id == submap_id) {
      return node;
    }
  }
  return std::nullopt;
}

bool PoseGraph::hasEdge(
  std::size_t from_submap_id,
  std::size_t to_submap_id,
  bool loop_closure) const
{
  return std::any_of(
    edges_.begin(), edges_.end(),
    [from_submap_id, to_submap_id, loop_closure](const PoseGraphEdge & edge) {
      return edge.from_submap_id == from_submap_id &&
             edge.to_submap_id == to_submap_id &&
             edge.loop_closure == loop_closure;
    });
}

std::size_t PoseGraph::nodeCount() const
{
  return nodes_.size();
}

std::size_t PoseGraph::edgeCount() const
{
  return edges_.size();
}

const std::vector<PoseGraphNode> & PoseGraph::nodes() const
{
  return nodes_;
}

const std::vector<PoseGraphEdge> & PoseGraph::edges() const
{
  return edges_;
}

SubmapCollection::SubmapCollection(
  SubmapConfig config,
  SlamSystemConfig mapping_config)
: config_(config),
  mapping_config_(mapping_config),
  loop_closure_detector_(config.loop_closure),
  loop_closure_validator_(config.loop_closure),
  pose_graph_optimizer_(config.optimizer)
{
  if (config_.keyframes_per_submap == 0U) {
    throw std::invalid_argument("keyframes_per_submap must be positive");
  }
}

void SubmapCollection::addScan(
  const LaserScan & scan,
  const SE2 & world_from_laser,
  bool keyframe_created)
{
  if (!config_.enabled) {
    return;
  }

  if (!active_submap_.has_value()) {
    startSubmap(world_from_laser);
  } else if (shouldStartNewSubmap(keyframe_created)) {
    freezeActiveSubmapAndCreatePoseGraphEdge(world_from_laser);
    startSubmap(world_from_laser);
  }

  active_submap_->addScan(scan, world_from_laser, keyframe_created);
  refreshLoopClosureCandidatesAndValidations();
}

bool SubmapCollection::enabled() const
{
  return config_.enabled;
}

std::size_t SubmapCollection::submapCount() const
{
  return frozen_submaps_.count() + (active_submap_.has_value() ? 1U : 0U);
}

std::size_t SubmapCollection::frozenSubmapCount() const
{
  return frozen_submaps_.count();
}

std::size_t SubmapCollection::activeSubmapId() const
{
  if (!active_submap_.has_value()) {
    throw std::logic_error("no active submap is available");
  }
  return active_submap_->id();
}

std::size_t SubmapCollection::poseGraphNodeCount() const
{
  return pose_graph_.nodeCount();
}

std::size_t SubmapCollection::poseGraphEdgeCount() const
{
  return pose_graph_.edgeCount();
}

std::size_t SubmapCollection::loopClosureCandidateCount() const
{
  return loop_closure_candidates_.size();
}

std::size_t SubmapCollection::loopClosureValidationCount() const
{
  return loop_closure_validations_.size();
}

std::size_t SubmapCollection::acceptedLoopClosureCount() const
{
  return static_cast<std::size_t>(std::count_if(
    loop_closure_validations_.begin(), loop_closure_validations_.end(),
    [](const LoopClosureValidation & validation) { return validation.accepted; }));
}

SubmapSummary SubmapCollection::activeSubmap() const
{
  if (!active_submap_.has_value()) {
    throw std::logic_error("no active submap is available");
  }
  return active_submap_->summary();
}

std::vector<SubmapSummary> SubmapCollection::summaries() const
{
  std::vector<SubmapSummary> output;
  output.reserve(submapCount());
  for (const FrozenSubmap & submap : frozen_submaps_.submaps()) {
    output.push_back(submap.summary);
  }
  if (active_submap_.has_value()) {
    output.push_back(active_submap_->summary());
  }
  return output;
}

const std::vector<LoopClosureCandidate> & SubmapCollection::loopClosureCandidates() const
{
  return loop_closure_candidates_;
}

const std::vector<LoopClosureValidation> & SubmapCollection::loopClosureValidations() const
{
  return loop_closure_validations_;
}

const FrozenSubmaps & SubmapCollection::frozenSubmaps() const
{
  return frozen_submaps_;
}

const std::optional<ActiveSubmap> & SubmapCollection::activeSubmapRecord() const
{
  return active_submap_;
}

const PoseGraph & SubmapCollection::poseGraph() const
{
  return pose_graph_;
}

bool SubmapCollection::shouldStartNewSubmap(bool keyframe_created) const
{
  if (!keyframe_created || !active_submap_.has_value()) {
    return false;
  }

  return active_submap_->keyframeCount() >= config_.keyframes_per_submap;
}

void SubmapCollection::startSubmap(const SE2 & origin_pose)
{
  const std::size_t submap_id = next_submap_id_++;
  active_submap_.emplace(submap_id, origin_pose, mapping_config_);
  pose_graph_.addNode(PoseGraphNode{
    submap_id,
    origin_pose,
    submap_id == 0U});
  refreshLoopClosureCandidatesAndValidations();
}

void SubmapCollection::freezeActiveSubmapAndCreatePoseGraphEdge(const SE2 & next_submap_origin)
{
  if (!active_submap_.has_value()) {
    return;
  }

  frozen_submaps_.add(FrozenSubmap{
    active_submap_->summary(),
    active_submap_->mappingSystem().map()});
  const SubmapSummary & summary = frozen_submaps_.submaps().back().summary;
  pose_graph_.addSequentialEdge(PoseGraphEdge{
    summary.id,
    next_submap_id_,
    summary.origin_pose.inverse().compose(next_submap_origin),
    false,
    sequentialEdgeInformation()});
  active_submap_.reset();
}

void SubmapCollection::refreshLoopClosureCandidatesAndValidations()
{
  if (!active_submap_.has_value()) {
    loop_closure_candidates_.clear();
    loop_closure_validations_.clear();
    return;
  }

  loop_closure_candidates_ = loop_closure_detector_.findCandidates(
    active_submap_->id(),
    frozen_submaps_,
    pose_graph_);
  loop_closure_validations_ = loop_closure_validator_.validateCandidates(
    loop_closure_candidates_,
    active_submap_.value(),
    frozen_submaps_);
  insertAcceptedLoopClosureEdges();
  if (acceptedLoopClosureCount() > 0U) {
    pose_graph_optimizer_.optimize(pose_graph_);
  }
}

void SubmapCollection::insertAcceptedLoopClosureEdges()
{
  for (const LoopClosureValidation & validation : loop_closure_validations_) {
    if (!validation.accepted) {
      continue;
    }

    pose_graph_.addLoopClosureEdge(PoseGraphEdge{
      validation.candidate.reference_submap_id,
      validation.candidate.query_submap_id,
      validation.candidate.query_from_reference,
      true,
      loopClosureEdgeInformation(validation)});
  }
}

Eigen::Vector3d SubmapCollection::sequentialEdgeInformation() const
{
  return Eigen::Vector3d(100.0, 100.0, 400.0);
}

Eigen::Vector3d SubmapCollection::loopClosureEdgeInformation(
  const LoopClosureValidation & validation) const
{
  const double overlap_scale = std::max(
    1.0,
    static_cast<double>(validation.overlapping_cells) /
    static_cast<double>(config_.loop_closure.minimum_validation_points));
  const double score_scale = std::max(0.1, validation.score);
  const double translation_weight = 60.0 * overlap_scale * score_scale;
  const double rotation_weight = 240.0 * overlap_scale * score_scale;
  return Eigen::Vector3d(translation_weight, translation_weight, rotation_weight);
}

}  // namespace my_slam
