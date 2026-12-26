// Verifies iterative pose-graph pose updates from weighted constraints.

#include "my_slam/frontend/pose_graph_optimizer.hpp"
#include "my_slam/frontend/submap_collection.hpp"

#include <Eigen/Core>

#include <gtest/gtest.h>

namespace
{

TEST(PoseGraphOptimizer, PullsNodeTowardLoopClosureConstraint)
{
  my_slam::PoseGraph pose_graph;
  pose_graph.addNode({0U, my_slam::SE2(0.0, 0.0, 0.0), true});
  pose_graph.addNode({1U, my_slam::SE2(1.2, 0.0, 0.0), false});
  pose_graph.addNode({2U, my_slam::SE2(2.4, 0.0, 0.0), false});

  pose_graph.addSequentialEdge({
    0U, 1U, my_slam::SE2(1.0, 0.0, 0.0), false, Eigen::Vector3d(100.0, 100.0, 400.0)});
  pose_graph.addSequentialEdge({
    1U, 2U, my_slam::SE2(1.0, 0.0, 0.0), false, Eigen::Vector3d(100.0, 100.0, 400.0)});
  pose_graph.addLoopClosureEdge({
    0U, 2U, my_slam::SE2(1.8, 0.0, 0.0), true, Eigen::Vector3d(300.0, 300.0, 800.0)});

  my_slam::PoseGraphOptimizer optimizer({20U, 0.5});
  optimizer.optimize(pose_graph);

  const auto optimized_node_1 = pose_graph.node(1U);
  const auto optimized_node_2 = pose_graph.node(2U);
  ASSERT_TRUE(optimized_node_1.has_value());
  ASSERT_TRUE(optimized_node_2.has_value());
  EXPECT_LT(optimized_node_2->world_from_submap.x(), 2.4);
  EXPECT_GT(optimized_node_2->world_from_submap.x(), 1.8);
  EXPECT_LT(optimized_node_1->world_from_submap.x(), 1.2);
  EXPECT_GT(optimized_node_1->world_from_submap.x(), 0.9);
}

TEST(PoseGraphOptimizer, KeepsFixedNodeUnchanged)
{
  my_slam::PoseGraph pose_graph;
  pose_graph.addNode({0U, my_slam::SE2(0.0, 0.0, 0.0), true});
  pose_graph.addNode({1U, my_slam::SE2(2.0, 1.0, 0.3), false});
  pose_graph.addSequentialEdge({
    0U, 1U, my_slam::SE2(1.0, 0.0, 0.0), false, Eigen::Vector3d(100.0, 100.0, 400.0)});

  my_slam::PoseGraphOptimizer optimizer({5U, 0.5});
  optimizer.optimize(pose_graph);

  const auto fixed_node = pose_graph.node(0U);
  ASSERT_TRUE(fixed_node.has_value());
  EXPECT_DOUBLE_EQ(fixed_node->world_from_submap.x(), 0.0);
  EXPECT_DOUBLE_EQ(fixed_node->world_from_submap.y(), 0.0);
  EXPECT_DOUBLE_EQ(fixed_node->world_from_submap.theta(), 0.0);
}

}  // namespace
