// Declares the global map composition stage.
// This builder consumes frozen and active submaps plus the pose graph skeleton
// to produce the map published to ROS.

#pragma once

#include "my_slam/frontend/submap_collection.hpp"

namespace my_slam
{

class GlobalMapBuilder
{
public:
  explicit GlobalMapBuilder(const SlamSystemConfig & mapping_config);

  void rebuild(
    const FrozenSubmaps & frozen_submaps,
    const std::optional<ActiveSubmap> & active_submap,
    const PoseGraph & pose_graph);

  const OccupancyGrid & map() const;

private:
  OccupancyGrid map_;
};

}  // namespace my_slam
