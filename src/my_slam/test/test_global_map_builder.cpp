// Verifies that the global map builder composes frozen and active submaps.

#include "my_slam/frontend/global_map_builder.hpp"

#include <gtest/gtest.h>

namespace
{

my_slam::LaserScan testScan(double timestamp)
{
  return {
    timestamp,
    {
      {{1.0, 0.0}, true},
      {{0.0, 1.0}, true},
      {{-1.0, 0.0}, true},
    }};
}

my_slam::SlamSystemConfig mappingConfig()
{
  return {100, 100, 0.10, -5.0, -5.0};
}

TEST(GlobalMapBuilder, RebuildsMapFromSubmapPipeline)
{
  my_slam::SubmapCollection submaps({true, 1U}, mappingConfig());
  my_slam::GlobalMapBuilder builder(mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(1.0, 0.0, 0.0), true);
  builder.rebuild(
    submaps.frozenSubmaps(),
    submaps.activeSubmapRecord(),
    submaps.poseGraph());

  const auto & map = builder.map();
  int observed_cells = 0;
  for (int y = 0; y < map.height(); ++y) {
    for (int x = 0; x < map.width(); ++x) {
      if (map.isObserved(x, y)) {
        ++observed_cells;
      }
    }
  }

  EXPECT_EQ(submaps.frozenSubmapCount(), 1U);
  EXPECT_EQ(submaps.poseGraphNodeCount(), 2U);
  EXPECT_EQ(submaps.poseGraphEdgeCount(), 1U);
  EXPECT_GT(observed_cells, 0);
}

TEST(GlobalMapBuilder, AppliesPoseGraphNodeCorrectionWhenComposingMap)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::PoseGraph pose_graph;
  my_slam::GlobalMapBuilder builder(mappingConfig());
  my_slam::OccupancyGrid local_map(40, 40, 0.10, -2.0, -2.0);

  int source_x = 0;
  int source_y = 0;
  ASSERT_TRUE(local_map.worldToGrid(Eigen::Vector2d(0.0, 0.0), source_x, source_y));
  local_map.updateOccupied(source_x, source_y);
  frozen_submaps.add(my_slam::FrozenSubmap{
    {0U, my_slam::SE2(0.0, 0.0, 0.0), 1U, 1U, 1.0, true},
    local_map});
  pose_graph.addNode({0U, my_slam::SE2(1.0, 0.0, 0.0), true});

  builder.rebuild(frozen_submaps, std::nullopt, pose_graph);

  const auto & map = builder.map();
  int shifted_x = 0;
  int shifted_y = 0;
  ASSERT_TRUE(map.worldToGrid(Eigen::Vector2d(1.0, 0.0), shifted_x, shifted_y));
  EXPECT_TRUE(map.isObserved(shifted_x, shifted_y));

  int original_x = 0;
  int original_y = 0;
  ASSERT_TRUE(map.worldToGrid(Eigen::Vector2d(0.0, 0.0), original_x, original_y));
  EXPECT_FALSE(map.isObserved(original_x, original_y));
}

TEST(GlobalMapBuilder, RebuildUsesOptimizedPoseGraphNodePosesFromSubmapPipeline)
{
  my_slam::SubmapConfig submap_config;
  submap_config.enabled = true;
  submap_config.keyframes_per_submap = 1U;
  submap_config.loop_closure.minimum_submap_index_gap = 1U;
  submap_config.loop_closure.maximum_candidate_distance = 1.0;
  submap_config.loop_closure.maximum_candidates = 4U;
  submap_config.loop_closure.minimum_validation_score = 0.55;
  submap_config.loop_closure.minimum_validation_points = 3U;
  submap_config.loop_closure.validation_cell_stride = 1U;
  submap_config.optimizer.iterations = 15U;
  submap_config.optimizer.relaxation_factor = 0.5;

  my_slam::SubmapCollection submaps(submap_config, mappingConfig());
  my_slam::GlobalMapBuilder builder(mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(2.0, 0.0, 0.0), true);
  submaps.addScan(testScan(3.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(4.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  auto & pose_graph = const_cast<my_slam::PoseGraph &>(submaps.poseGraph());
  pose_graph.setNodePose(1U, my_slam::SE2(2.5, 0.0, 0.0));
  submaps.addScan(testScan(5.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  builder.rebuild(
    submaps.frozenSubmaps(),
    submaps.activeSubmapRecord(),
    submaps.poseGraph());

  const auto & map = builder.map();
  int corrected_x = 0;
  int corrected_y = 0;
  ASSERT_TRUE(map.worldToGrid(Eigen::Vector2d(3.0, 0.0), corrected_x, corrected_y));
  EXPECT_TRUE(map.isObserved(corrected_x, corrected_y));

  int perturbed_x = 0;
  int perturbed_y = 0;
  ASSERT_TRUE(map.worldToGrid(Eigen::Vector2d(3.5, 0.0), perturbed_x, perturbed_y));
  EXPECT_FALSE(map.isObserved(perturbed_x, perturbed_y));
}

}  // namespace
