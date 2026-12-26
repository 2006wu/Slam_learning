// Verifies the SLAM frontend state transition logic.
// These tests cover pose initialization, odometry-based prediction, accepted
// scan-match correction, and shadow mode where corrections are reported only.

#include "my_slam/frontend/frontend.hpp"

#include <gtest/gtest.h>

namespace
{

constexpr double kTolerance = 1e-9;

my_slam::LaserScan landmarkScan(double timestamp)
{
  return {
    timestamp,
    {
      {{1.0, 0.0}, true},
      {{0.3, 1.2}, true},
      {{-0.8, 0.6}, true},
      {{-1.1, -0.4}, true},
      {{0.5, -1.0}, true},
      {{1.3, 0.4}, true},
    }};
}

my_slam::FrontendConfig frontendConfig(
  bool apply_corrections = true,
  std::size_t keyframes_per_submap = 2U)
{
  return {
    {200, 200, 0.05, -5.0, -5.0},
    {0.25, 0.20, 0.05, 0.05, 0.01, 0.01, 0.60, 2U},
    1U,
    apply_corrections,
    0.50,
    0.35,
    {true, keyframes_per_submap}};
}

void expectPoseNear(
  const my_slam::SE2 & actual,
  const my_slam::SE2 & expected,
  double tolerance)
{
  EXPECT_NEAR(actual.x(), expected.x(), tolerance);
  EXPECT_NEAR(actual.y(), expected.y(), tolerance);
  EXPECT_NEAR(
    my_slam::SE2::normalizeAngle(actual.theta() - expected.theta()),
    0.0, tolerance);
}

TEST(Frontend, FirstScanInitializesMapFrameFromOdometry)
{
  my_slam::Frontend frontend(frontendConfig());
  const my_slam::SE2 odom_pose(1.0, -0.5, 0.2);

  const auto result = frontend.process(landmarkScan(1.0), odom_pose);

  EXPECT_FALSE(result.matcher_ran);
  EXPECT_FALSE(result.used_match);
  EXPECT_TRUE(result.keyframe_created);
  expectPoseNear(result.predicted_pose, odom_pose, kTolerance);
  expectPoseNear(result.selected_pose, odom_pose, kTolerance);
  ASSERT_TRUE(frontend.currentPose().has_value());
  expectPoseNear(frontend.currentPose().value(), odom_pose, kTolerance);
  EXPECT_EQ(frontend.processedScanCount(), 1U);
  EXPECT_EQ(frontend.keyframeCount(), 1U);
  EXPECT_EQ(frontend.submapCount(), 1U);
  EXPECT_EQ(frontend.frozenSubmapCount(), 0U);
  EXPECT_EQ(result.active_submap_id, 0U);
  EXPECT_EQ(result.submap_count, 1U);
  EXPECT_EQ(result.frozen_submap_count, 0U);
  EXPECT_EQ(result.pose_graph_node_count, 1U);
  EXPECT_EQ(result.pose_graph_edge_count, 0U);
  EXPECT_EQ(result.loop_closure_candidate_count, 0U);
  EXPECT_EQ(result.loop_closure_validation_count, 0U);
  EXPECT_EQ(result.accepted_loop_closure_count, 0U);
}

TEST(Frontend, AppliesOdometryDeltaInPreviousLaserFrame)
{
  my_slam::Frontend frontend(frontendConfig());
  const my_slam::LaserScan miss_scan{1.0, {{{2.0, 0.0}, false}}};
  const my_slam::SE2 first_odom_pose(1.0, 2.0, 1.5707963267948966);
  const my_slam::SE2 second_odom_pose =
    first_odom_pose.compose(my_slam::SE2(1.0, 0.0, 0.0));

  frontend.process(miss_scan, first_odom_pose);
  const auto result = frontend.process(
    my_slam::LaserScan{2.0, miss_scan.beams}, second_odom_pose);

  EXPECT_TRUE(result.matcher_ran);
  EXPECT_FALSE(result.match.accepted);
  EXPECT_FALSE(result.used_match);
  EXPECT_TRUE(result.keyframe_created);
  EXPECT_EQ(result.active_submap_id, 0U);
  EXPECT_EQ(result.submap_count, 1U);
  EXPECT_EQ(result.frozen_submap_count, 0U);
  EXPECT_EQ(result.loop_closure_candidate_count, 0U);
  EXPECT_EQ(result.loop_closure_validation_count, 0U);
  EXPECT_EQ(result.accepted_loop_closure_count, 0U);
  expectPoseNear(result.predicted_pose, second_odom_pose, kTolerance);
  expectPoseNear(result.selected_pose, second_odom_pose, kTolerance);
}

TEST(Frontend, CorrectsInjectedOdometryDriftWithAcceptedMatch)
{
  my_slam::Frontend frontend(frontendConfig());
  const my_slam::SE2 true_pose(1.2, -0.7, 0.35);
  frontend.process(landmarkScan(1.0), true_pose);

  const my_slam::SE2 drifted_odom_pose(1.32, -0.78, 0.43);
  const auto result = frontend.process(landmarkScan(2.0), drifted_odom_pose);

  EXPECT_TRUE(result.matcher_ran);
  EXPECT_TRUE(result.match.accepted);
  EXPECT_TRUE(result.used_match);
  EXPECT_FALSE(result.keyframe_created);
  EXPECT_GT(result.match.score, 0.6);
  expectPoseNear(result.selected_pose, true_pose, 0.05);
  EXPECT_LT(
    (result.selected_pose.translation() - true_pose.translation()).norm(),
    (result.predicted_pose.translation() - true_pose.translation()).norm());
}

TEST(Frontend, ShadowModeReportsMatchWithoutApplyingIt)
{
  my_slam::Frontend frontend(frontendConfig(false));
  const my_slam::SE2 true_pose(1.2, -0.7, 0.35);
  frontend.process(landmarkScan(1.0), true_pose);

  const my_slam::SE2 drifted_odom_pose(1.32, -0.78, 0.43);
  const auto result = frontend.process(landmarkScan(2.0), drifted_odom_pose);

  EXPECT_TRUE(result.match.accepted);
  EXPECT_FALSE(result.used_match);
  EXPECT_FALSE(result.keyframe_created);
  expectPoseNear(result.selected_pose, result.predicted_pose, kTolerance);
}

TEST(Frontend, CreatesNewKeyframeAfterLargeRotation)
{
  my_slam::Frontend frontend(frontendConfig(true, 1U));
  const my_slam::SE2 first_pose(0.0, 0.0, 0.0);
  const my_slam::SE2 second_pose(0.0, 0.0, 0.40);

  frontend.process(landmarkScan(1.0), first_pose);
  const auto result = frontend.process(landmarkScan(2.0), second_pose);

  EXPECT_TRUE(result.keyframe_created);
  EXPECT_EQ(frontend.keyframeCount(), 2U);
  EXPECT_EQ(frontend.submapCount(), 2U);
  EXPECT_EQ(frontend.frozenSubmapCount(), 1U);
  EXPECT_EQ(result.active_submap_id, 1U);
  EXPECT_EQ(result.submap_count, 2U);
  EXPECT_EQ(result.frozen_submap_count, 1U);
  EXPECT_EQ(result.pose_graph_node_count, 2U);
  EXPECT_EQ(result.pose_graph_edge_count, 1U);
  EXPECT_EQ(result.loop_closure_candidate_count, 0U);
  EXPECT_EQ(result.loop_closure_validation_count, 0U);
  EXPECT_EQ(result.accepted_loop_closure_count, 0U);
}

TEST(Frontend, MatcherUsesActiveSubmapBootstrapInsteadOfGlobalHistory)
{
  my_slam::FrontendConfig config = frontendConfig();
  config.bootstrap_scans = 2U;
  config.submaps.keyframes_per_submap = 1U;
  my_slam::Frontend frontend(config);

  const my_slam::SE2 first_pose(0.0, 0.0, 0.0);
  const my_slam::SE2 second_pose(0.0, 0.0, 0.40);
  const my_slam::SE2 third_pose(0.1, 0.0, 0.40);

  const auto first = frontend.process(landmarkScan(1.0), first_pose);
  const auto second = frontend.process(landmarkScan(2.0), second_pose);
  const auto third = frontend.process(landmarkScan(3.0), third_pose);

  EXPECT_FALSE(first.matcher_ran);
  EXPECT_FALSE(second.matcher_ran);
  EXPECT_FALSE(third.matcher_ran);
  EXPECT_EQ(third.active_submap_id, 1U);
  EXPECT_EQ(third.submap_count, 2U);
  EXPECT_EQ(third.loop_closure_candidate_count, 0U);
  EXPECT_EQ(third.loop_closure_validation_count, 0U);
  EXPECT_EQ(third.accepted_loop_closure_count, 0U);
}

}  // namespace
