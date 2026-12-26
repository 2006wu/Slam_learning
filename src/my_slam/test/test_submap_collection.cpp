// Verifies keyframe-driven submap segmentation independent from ROS.

#include "my_slam/frontend/submap_collection.hpp"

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

my_slam::SubmapConfig loopClosureConfig()
{
  my_slam::SubmapConfig config;
  config.enabled = true;
  config.keyframes_per_submap = 1U;
  config.loop_closure.minimum_submap_index_gap = 1U;
  config.loop_closure.maximum_candidate_distance = 1.0;
  config.loop_closure.maximum_candidates = 4U;
  config.loop_closure.minimum_validation_score = 0.55;
  config.loop_closure.minimum_validation_points = 3U;
  config.loop_closure.validation_cell_stride = 1U;
  config.optimizer.iterations = 15U;
  config.optimizer.relaxation_factor = 0.5;
  return config;
}

TEST(SubmapCollection, StartsFirstSubmapOnFirstScan)
{
  my_slam::SubmapCollection submaps({true, 2U}, mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);

  ASSERT_EQ(submaps.submapCount(), 1U);
  const auto active = submaps.activeSubmap();
  EXPECT_EQ(active.id, 0U);
  EXPECT_EQ(active.inserted_scan_count, 1U);
  EXPECT_EQ(active.keyframe_count, 1U);
  EXPECT_FALSE(active.finished);
  EXPECT_EQ(submaps.frozenSubmapCount(), 0U);
  EXPECT_EQ(submaps.poseGraphNodeCount(), 1U);
  EXPECT_EQ(submaps.poseGraphEdgeCount(), 0U);
}

TEST(SubmapCollection, RollsOverWhenKeyframeCapacityIsReached)
{
  my_slam::SubmapCollection submaps({true, 2U}, mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(0.4, 0.0, 0.0), false);
  submaps.addScan(testScan(3.0), my_slam::SE2(0.8, 0.0, 0.0), true);
  submaps.addScan(testScan(4.0), my_slam::SE2(1.2, 0.0, 0.0), true);

  ASSERT_EQ(submaps.submapCount(), 2U);
  const auto summaries = submaps.summaries();
  ASSERT_EQ(summaries.size(), 2U);
  EXPECT_TRUE(summaries[0].finished);
  EXPECT_EQ(summaries[0].keyframe_count, 2U);
  EXPECT_EQ(summaries[0].inserted_scan_count, 3U);
  EXPECT_FALSE(summaries[1].finished);
  EXPECT_EQ(summaries[1].keyframe_count, 1U);
  EXPECT_EQ(summaries[1].inserted_scan_count, 1U);
  EXPECT_EQ(submaps.activeSubmapId(), 1U);
  EXPECT_EQ(submaps.frozenSubmapCount(), 1U);
  EXPECT_EQ(submaps.poseGraphNodeCount(), 2U);
  EXPECT_EQ(submaps.poseGraphEdgeCount(), 1U);
  const auto & edges = submaps.poseGraph().edges();
  ASSERT_EQ(edges.size(), 1U);
  EXPECT_DOUBLE_EQ(edges[0].information_diagonal.x(), 100.0);
  EXPECT_DOUBLE_EQ(edges[0].information_diagonal.y(), 100.0);
  EXPECT_DOUBLE_EQ(edges[0].information_diagonal.z(), 400.0);
}

TEST(SubmapCollection, DisabledModeDoesNotAccumulateState)
{
  my_slam::SubmapCollection submaps({false, 2U}, mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);

  EXPECT_EQ(submaps.submapCount(), 0U);
}

TEST(SubmapCollection, InsertsAcceptedLoopClosureEdgeIntoPoseGraph)
{
  my_slam::SubmapCollection submaps(loopClosureConfig(), mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(2.0, 0.0, 0.0), true);
  submaps.addScan(testScan(3.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(4.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  EXPECT_EQ(submaps.acceptedLoopClosureCount(), 1U);
  ASSERT_EQ(submaps.poseGraphEdgeCount(), 3U);

  const auto & edges = submaps.poseGraph().edges();
  EXPECT_FALSE(edges[0].loop_closure);
  EXPECT_FALSE(edges[1].loop_closure);
  EXPECT_TRUE(edges[2].loop_closure);
  EXPECT_EQ(edges[2].from_submap_id, 0U);
  EXPECT_EQ(edges[2].to_submap_id, 2U);
  EXPECT_GT(edges[2].information_diagonal.x(), 0.0);
  EXPECT_GT(edges[2].information_diagonal.y(), 0.0);
  EXPECT_GT(edges[2].information_diagonal.z(), 0.0);
}

TEST(SubmapCollection, DoesNotDuplicateAcceptedLoopClosureEdges)
{
  my_slam::SubmapCollection submaps(loopClosureConfig(), mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(2.0, 0.0, 0.0), true);
  submaps.addScan(testScan(3.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(4.0), my_slam::SE2(0.0, 0.0, 0.0), false);
  submaps.addScan(testScan(5.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  EXPECT_EQ(submaps.acceptedLoopClosureCount(), 1U);
  EXPECT_EQ(submaps.poseGraphEdgeCount(), 3U);
}

TEST(SubmapCollection, OptimizesNodePosesAfterAcceptedLoopClosure)
{
  my_slam::SubmapCollection submaps(loopClosureConfig(), mappingConfig());

  submaps.addScan(testScan(1.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(2.0), my_slam::SE2(2.0, 0.0, 0.0), true);
  submaps.addScan(testScan(3.0), my_slam::SE2(0.0, 0.0, 0.0), true);
  submaps.addScan(testScan(4.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  auto & pose_graph = const_cast<my_slam::PoseGraph &>(submaps.poseGraph());
  pose_graph.setNodePose(1U, my_slam::SE2(2.5, 0.0, 0.0));

  submaps.addScan(testScan(5.0), my_slam::SE2(0.0, 0.0, 0.0), false);

  const auto node_1 = submaps.poseGraph().node(1U);
  ASSERT_TRUE(node_1.has_value());
  EXPECT_LT(node_1->world_from_submap.x(), 2.5);
  EXPECT_GT(node_1->world_from_submap.x(), 1.5);
}

}  // namespace
