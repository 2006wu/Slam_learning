#include "my_slam/frontend/pose_graph_optimizer.hpp"
#include "my_slam/frontend/submap_collection.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace my_slam
{
namespace
{

SE2 interpolatePose(const SE2 & current, const SE2 & target, double alpha)
{
  const Eigen::Vector2d interpolated_translation =
    (1.0 - alpha) * current.translation() + alpha * target.translation();
  const double interpolated_theta = SE2::normalizeAngle(
    current.theta() + alpha * SE2::normalizeAngle(target.theta() - current.theta()));
  return SE2(interpolated_translation.x(), interpolated_translation.y(), interpolated_theta);
}

}  // namespace

PoseGraphOptimizer::PoseGraphOptimizer(PoseGraphOptimizerConfig config)
: config_(config)
{
  if (config_.iterations == 0U) {
    throw std::invalid_argument("pose graph optimizer requires at least one iteration");
  }
  if (!std::isfinite(config_.relaxation_factor) ||
    config_.relaxation_factor <= 0.0 || config_.relaxation_factor > 1.0)
  {
    throw std::invalid_argument("relaxation_factor must be in (0, 1]");
  }
}

void PoseGraphOptimizer::optimize(PoseGraph & pose_graph) const
{
  if (pose_graph.nodeCount() < 2U || pose_graph.edgeCount() == 0U) {
    return;
  }

  for (std::size_t iteration = 0; iteration < config_.iterations; ++iteration) {
    std::vector<PoseGraphNode> updated_nodes = pose_graph.nodes();

    for (std::size_t node_index = 0; node_index < updated_nodes.size(); ++node_index) {
      PoseGraphNode & node = updated_nodes[node_index];
      if (node.fixed) {
        continue;
      }

      Eigen::Vector2d weighted_translation_sum = Eigen::Vector2d::Zero();
      double translation_weight_sum = 0.0;
      double weighted_cosine_sum = 0.0;
      double weighted_sine_sum = 0.0;
      double rotation_weight_sum = 0.0;

      for (const PoseGraphEdge & edge : pose_graph.edges()) {
        std::optional<PoseGraphNode> neighbor;
        SE2 target_world_from_node;
        double translation_weight = 0.0;
        double rotation_weight = 0.0;

        if (edge.to_submap_id == node.submap_id) {
          neighbor = pose_graph.node(edge.from_submap_id);
          if (!neighbor.has_value()) {
            continue;
          }
          target_world_from_node =
            neighbor->world_from_submap.compose(edge.from_submap_to_to_submap);
          translation_weight = edge.information_diagonal.x() + edge.information_diagonal.y();
          rotation_weight = edge.information_diagonal.z();
        } else if (edge.from_submap_id == node.submap_id) {
          neighbor = pose_graph.node(edge.to_submap_id);
          if (!neighbor.has_value()) {
            continue;
          }
          target_world_from_node =
            neighbor->world_from_submap.compose(edge.from_submap_to_to_submap.inverse());
          translation_weight = edge.information_diagonal.x() + edge.information_diagonal.y();
          rotation_weight = edge.information_diagonal.z();
        } else {
          continue;
        }

        weighted_translation_sum += translation_weight * target_world_from_node.translation();
        translation_weight_sum += translation_weight;
        weighted_cosine_sum += rotation_weight * std::cos(target_world_from_node.theta());
        weighted_sine_sum += rotation_weight * std::sin(target_world_from_node.theta());
        rotation_weight_sum += rotation_weight;
      }

      if (translation_weight_sum == 0.0 || rotation_weight_sum == 0.0) {
        continue;
      }

      const Eigen::Vector2d mean_translation = weighted_translation_sum / translation_weight_sum;
      const double mean_theta = std::atan2(
        weighted_sine_sum / rotation_weight_sum,
        weighted_cosine_sum / rotation_weight_sum);
      const SE2 target_pose(mean_translation.x(), mean_translation.y(), mean_theta);
      node.world_from_submap = interpolatePose(
        node.world_from_submap, target_pose, config_.relaxation_factor);
    }

    for (const PoseGraphNode & node : updated_nodes) {
      pose_graph.setNodePose(node.submap_id, node.world_from_submap);
    }
  }
}

}  // namespace my_slam
