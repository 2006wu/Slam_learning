#include "my_slam/frontend/global_map_builder.hpp"

#include <Eigen/Core>

#include <optional>
#include <stdexcept>

namespace my_slam
{
namespace
{

void rasterizeSubmapIntoGlobalMap(
  OccupancyGrid & global_map,
  const OccupancyGrid & submap_map,
  const SE2 & world_from_submap_delta)
{
  const auto & log_odds = submap_map.logOddsData();
  for (int y = 0; y < submap_map.height(); ++y) {
    for (int x = 0; x < submap_map.width(); ++x) {
      if (!submap_map.isObserved(x, y)) {
        continue;
      }

      const Eigen::Vector2d source_world = submap_map.gridToWorld(x, y);
      const Eigen::Vector2d target_world = world_from_submap_delta.transformPoint(source_world);
      int target_x = 0;
      int target_y = 0;
      if (!global_map.worldToGrid(target_world, target_x, target_y)) {
        continue;
      }

      const std::size_t source_index =
        static_cast<std::size_t>(y) * static_cast<std::size_t>(submap_map.width()) +
        static_cast<std::size_t>(x);
      global_map.accumulateLogOdds(target_x, target_y, log_odds[source_index]);
    }
  }
}

SE2 poseCorrectionForSubmap(
  const PoseGraph & pose_graph,
  std::size_t submap_id,
  const SE2 & original_world_from_submap)
{
  const std::optional<PoseGraphNode> graph_node = pose_graph.node(submap_id);
  if (!graph_node.has_value()) {
    throw std::invalid_argument("pose graph is missing a submap node");
  }
  return graph_node->world_from_submap.compose(original_world_from_submap.inverse());
}

}  // namespace


GlobalMapBuilder::GlobalMapBuilder(const SlamSystemConfig & mapping_config)
: map_(
    mapping_config.map_width,
    mapping_config.map_height,
    mapping_config.map_resolution,
    mapping_config.map_origin_x,
    mapping_config.map_origin_y)
{
}

void GlobalMapBuilder::rebuild(
  const FrozenSubmaps & frozen_submaps,
  const std::optional<ActiveSubmap> & active_submap,
  const PoseGraph & pose_graph)
{
  if (pose_graph.nodeCount() < frozen_submaps.count() + (active_submap.has_value() ? 1U : 0U)) {
    throw std::invalid_argument("pose graph is missing submap nodes");
  }

  map_ = OccupancyGrid(map_.width(), map_.height(), map_.resolution(), map_.originX(), map_.originY());
  for (const FrozenSubmap & submap : frozen_submaps.submaps()) {
    rasterizeSubmapIntoGlobalMap(
      map_,
      submap.map,
      poseCorrectionForSubmap(pose_graph, submap.summary.id, submap.summary.origin_pose));
  }
  if (active_submap.has_value()) {
    rasterizeSubmapIntoGlobalMap(
      map_,
      active_submap->mappingSystem().map(),
      poseCorrectionForSubmap(
        pose_graph,
        active_submap->id(),
        active_submap->originPose()));
  }
}

const OccupancyGrid & GlobalMapBuilder::map() const
{
  return map_;
}

}  // namespace my_slam
