// Verifies geometric loop-closure candidate search over frozen submaps.

#include "my_slam/frontend/loop_closure_detector.hpp"
#include "my_slam/frontend/submap_collection.hpp"

#include <gtest/gtest.h>

namespace
{

TEST(LoopClosureDetector, FindsNearbyOlderFrozenSubmapsOnly)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::PoseGraph pose_graph;
  my_slam::LoopClosureDetector detector({true, 2U, 1.0, 4U});
  my_slam::OccupancyGrid dummy_map(10, 10, 0.1, -0.5, -0.5);

  frozen_submaps.add({{0U, my_slam::SE2(0.0, 0.0, 0.0), 1U, 1U, 1.0, true}, dummy_map});
  frozen_submaps.add({{1U, my_slam::SE2(5.0, 0.0, 0.0), 1U, 1U, 2.0, true}, dummy_map});
  frozen_submaps.add({{2U, my_slam::SE2(0.4, 0.0, 0.0), 1U, 1U, 3.0, true}, dummy_map});
  pose_graph.addNode({0U, my_slam::SE2(0.0, 0.0, 0.0), true});
  pose_graph.addNode({1U, my_slam::SE2(5.0, 0.0, 0.0), false});
  pose_graph.addNode({2U, my_slam::SE2(0.4, 0.0, 0.0), false});
  pose_graph.addNode({4U, my_slam::SE2(0.2, 0.0, 0.0), false});

  const auto candidates = detector.findCandidates(4U, frozen_submaps, pose_graph);

  ASSERT_EQ(candidates.size(), 2U);
  EXPECT_EQ(candidates[0].query_submap_id, 4U);
  EXPECT_EQ(candidates[0].reference_submap_id, 0U);
  EXPECT_NEAR(candidates[0].origin_distance, 0.2, 1e-9);
  EXPECT_EQ(candidates[1].reference_submap_id, 2U);
  EXPECT_NEAR(candidates[1].origin_distance, 0.2, 1e-9);
}

TEST(LoopClosureDetector, RespectsMaximumCandidateCount)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::PoseGraph pose_graph;
  my_slam::LoopClosureDetector detector({true, 1U, 10.0, 2U});
  my_slam::OccupancyGrid dummy_map(10, 10, 0.1, -0.5, -0.5);

  for (std::size_t id = 0; id < 4; ++id) {
    frozen_submaps.add(
      {{id, my_slam::SE2(static_cast<double>(id), 0.0, 0.0), 1U, 1U, 1.0, true}, dummy_map});
    pose_graph.addNode({id, my_slam::SE2(static_cast<double>(id), 0.0, 0.0), id == 0U});
  }
  pose_graph.addNode({5U, my_slam::SE2(0.1, 0.0, 0.0), false});

  const auto candidates = detector.findCandidates(5U, frozen_submaps, pose_graph);

  ASSERT_EQ(candidates.size(), 2U);
  EXPECT_LT(candidates[0].origin_distance, candidates[1].origin_distance + 1e-12);
}

}  // namespace
