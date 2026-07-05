#include "my_slam/frontend/loop_closure_detector.hpp"
#include "my_slam/frontend/submap_collection.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace my_slam
{
namespace
{

const FrozenSubmap * findFrozenSubmap(
  const FrozenSubmaps & frozen_submaps,
  std::size_t submap_id)
{
  for (const FrozenSubmap & submap : frozen_submaps.submaps()) {
    if (submap.summary.id == submap_id) {
      return &submap;
    }
  }
  return nullptr;
}

}  // namespace

LoopClosureDetector::LoopClosureDetector(LoopClosureSearchConfig config)
: config_(config)
{
  if (!std::isfinite(config_.maximum_candidate_distance) ||
    config_.maximum_candidate_distance < 0.0)
  {
    throw std::invalid_argument("maximum_candidate_distance must be finite and non-negative");
  }
  if (config_.maximum_candidates == 0U) {
    throw std::invalid_argument("maximum_candidates must be positive");
  }
  if (!std::isfinite(config_.minimum_validation_score) ||
    config_.minimum_validation_score < 0.0 || config_.minimum_validation_score > 1.0)
  {
    throw std::invalid_argument("minimum_validation_score must be in [0, 1]");
  }
  if (config_.minimum_validation_points == 0U) {
    throw std::invalid_argument("minimum_validation_points must be positive");
  }
  if (config_.validation_cell_stride == 0U) {
    throw std::invalid_argument("validation_cell_stride must be positive");
  }
}

std::vector<LoopClosureCandidate> LoopClosureDetector::findCandidates(
  std::size_t query_submap_id,
  const FrozenSubmaps & frozen_submaps,
  const PoseGraph & pose_graph) const
{
  if (!config_.enabled) {
    return {};
  }

  const auto query_node = pose_graph.node(query_submap_id);
  if (!query_node.has_value()) {
    throw std::invalid_argument("query submap node is missing from pose graph");
  }

  std::vector<LoopClosureCandidate> candidates;
  for (const FrozenSubmap & frozen_submap : frozen_submaps.submaps()) {
    const std::size_t reference_submap_id = frozen_submap.summary.id;
    if (query_submap_id <= reference_submap_id ||
      query_submap_id - reference_submap_id < config_.minimum_submap_index_gap)
    {
      continue;
    }

    const auto reference_node = pose_graph.node(reference_submap_id);
    if (!reference_node.has_value()) {
      continue;
    }

    const double origin_distance =
      (query_node->world_from_submap.translation() -
      reference_node->world_from_submap.translation()).norm();
    if (origin_distance > config_.maximum_candidate_distance) {
      continue;
    }

    candidates.push_back(LoopClosureCandidate{
      query_submap_id,
      reference_submap_id,
      query_node->world_from_submap.inverse().compose(reference_node->world_from_submap),
      origin_distance});
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const LoopClosureCandidate & lhs, const LoopClosureCandidate & rhs) {
      if (std::abs(lhs.origin_distance - rhs.origin_distance) > 1e-12) {
        return lhs.origin_distance < rhs.origin_distance;
      }
      return lhs.reference_submap_id < rhs.reference_submap_id;
    });

  if (candidates.size() > config_.maximum_candidates) {
    candidates.resize(config_.maximum_candidates);
  }
  return candidates;
}

LoopClosureValidator::LoopClosureValidator(LoopClosureSearchConfig config)
: config_(config)
{
  if (!std::isfinite(config_.minimum_validation_score) ||
    config_.minimum_validation_score < 0.0 || config_.minimum_validation_score > 1.0)
  {
    throw std::invalid_argument("minimum_validation_score must be in [0, 1]");
  }
  if (config_.minimum_validation_points == 0U) {
    throw std::invalid_argument("minimum_validation_points must be positive");
  }
  if (config_.validation_cell_stride == 0U) {
    throw std::invalid_argument("validation_cell_stride must be positive");
  }
}

std::vector<LoopClosureValidation> LoopClosureValidator::validateCandidates(
  const std::vector<LoopClosureCandidate> & candidates,
  const ActiveSubmap & active_submap,
  const FrozenSubmaps & frozen_submaps) const
{
  std::vector<LoopClosureValidation> validations;
  validations.reserve(candidates.size());

  const OccupancyGrid & active_map = active_submap.mappingSystem().map();
  const SE2 & world_from_query = active_submap.originPose();

  for (const LoopClosureCandidate & candidate : candidates) {
    const FrozenSubmap * reference_submap = findFrozenSubmap(
      frozen_submaps, candidate.reference_submap_id);
    if (reference_submap == nullptr) {
      continue;
    }

    const OccupancyGrid & reference_map = reference_submap->map;
    const SE2 reference_from_world = reference_submap->summary.origin_pose.inverse();
    double probability_sum = 0.0;
    std::size_t overlapping_cells = 0U;

    for (int y = 0; y < reference_map.height(); y += static_cast<int>(config_.validation_cell_stride)) {
      for (int x = 0; x < reference_map.width(); x += static_cast<int>(config_.validation_cell_stride)) {
        if (!reference_map.isObserved(x, y) || reference_map.probability(x, y) <= 0.55) {
          continue;
        }

        const Eigen::Vector2d reference_world = reference_map.gridToWorld(x, y);
        const Eigen::Vector2d reference_local =
          reference_from_world.transformPoint(reference_world);
        const Eigen::Vector2d query_local =
          candidate.query_from_reference.transformPoint(reference_local);
        const Eigen::Vector2d query_world =
          world_from_query.transformPoint(query_local);

        int active_x = 0;
        int active_y = 0;
        if (!active_map.worldToGrid(query_world, active_x, active_y) ||
          !active_map.isObserved(active_x, active_y))
        {
          continue;
        }

        probability_sum += active_map.probability(active_x, active_y);
        ++overlapping_cells;
      }
    }

    const double score = overlapping_cells == 0U ? 0.0 :
      probability_sum / static_cast<double>(overlapping_cells);
    validations.push_back(LoopClosureValidation{
      candidate,
      score,
      overlapping_cells,
      overlapping_cells >= config_.minimum_validation_points &&
      score >= config_.minimum_validation_score});
  }

  return validations;
}

}  // namespace my_slam
