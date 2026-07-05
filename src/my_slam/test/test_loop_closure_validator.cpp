// Verifies loop-closure candidate validation over active and frozen submaps.

#include "my_slam/frontend/loop_closure_detector.hpp"
#include "my_slam/frontend/submap_collection.hpp"

#include <gtest/gtest.h>

namespace
{

my_slam::LaserScan patchScan(double timestamp)
{
  return {
    timestamp,
    {
      {{0.2, 0.0}, true},
      {{0.0, 0.2}, true},
      {{-0.2, 0.0}, true},
      {{0.0, -0.2}, true},
      {{0.15, 0.15}, true},
      {{-0.15, 0.15}, true},
      {{-0.15, -0.15}, true},
      {{0.15, -0.15}, true},
    }};
}

my_slam::ActiveSubmap buildActiveSubmap(
  std::size_t id,
  const my_slam::SE2 & origin_pose,
  const my_slam::LaserScan & scan)
{
  my_slam::ActiveSubmap active_submap(id, origin_pose, {40, 40, 0.1, -2.0, -2.0});
  active_submap.addScan(scan, origin_pose, true);
  return active_submap;
}

TEST(LoopClosureValidator, AcceptsStrongOverlapCandidate)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::LoopClosureValidator validator({true, 1U, 3.0, 3U, 0.55, 4U, 1U});
  const auto scan = patchScan(1.0);
  const auto active_submap = buildActiveSubmap(2U, my_slam::SE2(0.0, 0.0, 0.0), scan);
  const auto reference_submap = buildActiveSubmap(0U, my_slam::SE2(0.0, 0.0, 0.0), scan);

  frozen_submaps.add({
    reference_submap.summary(),
    reference_submap.mappingSystem().map()});

  const auto validations = validator.validateCandidates(
    {{2U, 0U, my_slam::SE2(), 0.0}},
    active_submap,
    frozen_submaps);

  ASSERT_EQ(validations.size(), 1U);
  EXPECT_TRUE(validations[0].accepted);
  EXPECT_GE(validations[0].overlapping_cells, 4U);
  EXPECT_GE(validations[0].score, 0.55);
}

TEST(LoopClosureValidator, RejectsCandidateWithoutObservedOverlap)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::LoopClosureValidator validator({true, 1U, 3.0, 3U, 0.55, 4U, 1U});
  const auto scan = patchScan(1.0);
  const auto active_submap = buildActiveSubmap(2U, my_slam::SE2(5.0, 0.0, 0.0), scan);
  const auto reference_submap = buildActiveSubmap(0U, my_slam::SE2(0.0, 0.0, 0.0), scan);

  frozen_submaps.add({
    reference_submap.summary(),
    reference_submap.mappingSystem().map()});

  const auto validations = validator.validateCandidates(
    {{2U, 0U, my_slam::SE2(), 0.0}},
    active_submap,
    frozen_submaps);

  ASSERT_EQ(validations.size(), 1U);
  EXPECT_FALSE(validations[0].accepted);
  EXPECT_EQ(validations[0].overlapping_cells, 0U);
}

}  // namespace
