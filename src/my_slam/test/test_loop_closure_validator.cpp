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

TEST(LoopClosureValidator, RefinesCandidateTowardBetterAlignment)
{
  my_slam::FrozenSubmaps frozen_submaps;
  my_slam::LoopClosureValidator coarse_validator(
    {true, 1U, 3.0, 3U, 0.55, 4U, 1U, 0.0, 0.0, 0.05, 0.05});
  my_slam::LoopClosureValidator refining_validator(
    {true, 1U, 3.0, 3U, 0.55, 4U, 1U, 0.15, 0.05, 0.05, 0.05});
  const auto scan = patchScan(1.0);
  const auto active_submap = buildActiveSubmap(2U, my_slam::SE2(0.0, 0.0, 0.0), scan);
  const auto reference_submap = buildActiveSubmap(0U, my_slam::SE2(0.0, 0.0, 0.0), scan);

  frozen_submaps.add({
    reference_submap.summary(),
    reference_submap.mappingSystem().map()});

  const auto coarse_validations = coarse_validator.validateCandidates(
    {{2U, 0U, my_slam::SE2(-0.10, 0.0, 0.0), 0.0}},
    active_submap,
    frozen_submaps);
  const auto refining_validations = refining_validator.validateCandidates(
    {{2U, 0U, my_slam::SE2(-0.10, 0.0, 0.0), 0.0}},
    active_submap,
    frozen_submaps);

  ASSERT_EQ(coarse_validations.size(), 1U);
  ASSERT_EQ(refining_validations.size(), 1U);
  EXPECT_TRUE(refining_validations[0].accepted);
  EXPECT_GE(refining_validations[0].score, coarse_validations[0].score);
  EXPECT_GE(
    refining_validations[0].overlapping_cells,
    coarse_validations[0].overlapping_cells);
  EXPECT_LT(
    refining_validations[0].refined_query_from_reference.translation().norm(),
    coarse_validations[0].refined_query_from_reference.translation().norm());
}

}  // namespace
