// Declares loop-closure candidate search over frozen submaps.
// This stage proposes geometric candidates only; validating and adding
// loop-closure edges remains a later backend step.

#pragma once

#include "my_slam/math/se2.hpp"

#include <cstddef>
#include <vector>

namespace my_slam
{

class FrozenSubmaps;
class PoseGraph;

struct LoopClosureSearchConfig
{
  bool enabled{true};
  std::size_t minimum_submap_index_gap{3U};
  double maximum_candidate_distance{2.5};
  std::size_t maximum_candidates{3U};
  double minimum_validation_score{0.55};
  std::size_t minimum_validation_points{20U};
  std::size_t validation_cell_stride{2U};
  double refinement_linear_search_window{0.15};
  double refinement_angular_search_window{0.10};
  double refinement_linear_step{0.05};
  double refinement_angular_step{0.05};
};

struct LoopClosureCandidate
{
  std::size_t query_submap_id;
  std::size_t reference_submap_id;
  SE2 query_from_reference;
  double origin_distance;
};

struct LoopClosureValidation
{
  LoopClosureCandidate candidate;
  SE2 refined_query_from_reference;
  double score;
  std::size_t overlapping_cells;
  bool accepted;
};

class LoopClosureDetector
{
public:
  explicit LoopClosureDetector(LoopClosureSearchConfig config = {});

  std::vector<LoopClosureCandidate> findCandidates(
    std::size_t query_submap_id,
    const FrozenSubmaps & frozen_submaps,
    const PoseGraph & pose_graph) const;

private:
  LoopClosureSearchConfig config_;
};

class ActiveSubmap;

class LoopClosureValidator
{
public:
  explicit LoopClosureValidator(LoopClosureSearchConfig config = {});

  std::vector<LoopClosureValidation> validateCandidates(
    const std::vector<LoopClosureCandidate> & candidates,
    const ActiveSubmap & active_submap,
    const FrozenSubmaps & frozen_submaps) const;

private:
  LoopClosureSearchConfig config_;
};

}  // namespace my_slam
