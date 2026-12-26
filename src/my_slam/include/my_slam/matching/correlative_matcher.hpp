#pragma once

#include "my_slam/mapping/occupancy_grid.hpp"
#include "my_slam/math/se2.hpp"
#include "my_slam/sensor/laser_scan.hpp"

#include <cstddef>

namespace my_slam
{

/// Search limits and acceptance gates for the correlative scan matcher.
struct CorrelativeMatcherConfig
{
  double linear_search_window{0.25};
  double angular_search_window{0.20};
  double coarse_linear_step{0.05};
  double coarse_angular_step{0.05};
  double fine_linear_step{0.01};
  double fine_angular_step{0.01};
  double minimum_score{0.55};
  std::size_t minimum_valid_points{20U};
  std::size_t point_stride{1U};
};

/// Result of matching one scan against an existing occupancy grid.
struct CorrelativeMatchResult
{
  SE2 pose;
  double score;
  std::size_t valid_points;
  std::size_t evaluated_candidates;
  bool accepted;
};

/// Brute-force coarse-to-fine scan-to-map matcher.
///
/// Only obstacle-hit endpoints participate in scoring. Candidate endpoints that
/// land in unknown or out-of-map cells are ignored; a candidate must retain at
/// least minimum_valid_points before it can be accepted.
class CorrelativeMatcher
{
public:
  explicit CorrelativeMatcher(CorrelativeMatcherConfig config = {});

  CorrelativeMatchResult match(
    const OccupancyGrid & map,
    const LaserScan & scan,
    const SE2 & initial_pose) const;

private:
  struct CandidateScore
  {
    double score;
    std::size_t valid_points;
    bool valid;
  };

  CandidateScore scoreCandidate(
    const OccupancyGrid & map,
    const LaserScan & scan,
    const SE2 & candidate_pose) const;

  CorrelativeMatcherConfig config_;
};

}  // namespace my_slam
