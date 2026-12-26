#include "my_slam/matching/correlative_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace my_slam
{
namespace
{

struct SearchBest
{
  SE2 pose;
  double score{-std::numeric_limits<double>::infinity()};
  std::size_t valid_points{0U};
  double prior_cost{std::numeric_limits<double>::infinity()};
  bool valid{false};
};

}  // namespace

CorrelativeMatcher::CorrelativeMatcher(CorrelativeMatcherConfig config)
: config_(config)
{
  if (!std::isfinite(config_.linear_search_window) ||
    !std::isfinite(config_.angular_search_window) ||
    config_.linear_search_window < 0.0 || config_.angular_search_window < 0.0)
  {
    throw std::invalid_argument("correlative matcher search windows must be finite and non-negative");
  }
  if (!std::isfinite(config_.coarse_linear_step) ||
    !std::isfinite(config_.coarse_angular_step) ||
    !std::isfinite(config_.fine_linear_step) ||
    !std::isfinite(config_.fine_angular_step) ||
    config_.coarse_linear_step <= 0.0 || config_.coarse_angular_step <= 0.0 ||
    config_.fine_linear_step <= 0.0 || config_.fine_angular_step <= 0.0 ||
    config_.fine_linear_step > config_.coarse_linear_step ||
    config_.fine_angular_step > config_.coarse_angular_step)
  {
    throw std::invalid_argument("correlative matcher steps are invalid");
  }
  if (!std::isfinite(config_.minimum_score) ||
    config_.minimum_score < 0.0 || config_.minimum_score > 1.0)
  {
    throw std::invalid_argument("correlative matcher minimum score must be in [0, 1]");
  }
  if (config_.minimum_valid_points == 0U) {
    throw std::invalid_argument("correlative matcher requires at least one valid point");
  }
  if (config_.point_stride == 0U) {
    throw std::invalid_argument("correlative matcher point stride must be positive");
  }
}

CorrelativeMatcher::CandidateScore CorrelativeMatcher::scoreCandidate(
  const OccupancyGrid & map,
  const LaserScan & scan,
  const SE2 & candidate_pose) const
{
  double probability_sum = 0.0;
  std::size_t valid_points = 0U;
  const Eigen::Matrix2d rotation = candidate_pose.rotationMatrix();
  const Eigen::Vector2d translation = candidate_pose.translation();

  for (std::size_t beam_index = 0U;
    beam_index < scan.beams.size(); beam_index += config_.point_stride)
  {
    const LaserBeam & beam = scan.beams[beam_index];
    if (!beam.has_hit) {
      continue;
    }

    const Eigen::Vector2d endpoint_world = rotation * beam.endpoint + translation;
    int grid_x = 0;
    int grid_y = 0;
    if (!map.worldToGrid(endpoint_world, grid_x, grid_y) ||
      !map.isObserved(grid_x, grid_y))
    {
      continue;
    }

    probability_sum += map.probability(grid_x, grid_y);
    ++valid_points;
  }

  if (valid_points < config_.minimum_valid_points) {
    return {0.0, valid_points, false};
  }
  return {probability_sum / static_cast<double>(valid_points), valid_points, true};
}

CorrelativeMatchResult CorrelativeMatcher::match(
  const OccupancyGrid & map,
  const LaserScan & scan,
  const SE2 & initial_pose) const
{
  SearchBest best{initial_pose};
  std::size_t evaluated_candidates = 0U;

  const auto search = [this, &map, &scan, &initial_pose, &evaluated_candidates](
      const SE2 & centre,
      double linear_window,
      double angular_window,
      double linear_step,
      double angular_step,
      SearchBest current_best)
    {
      const int linear_steps =
        static_cast<int>(std::floor(linear_window / linear_step + 1e-12));
      const int angular_steps =
        static_cast<int>(std::floor(angular_window / angular_step + 1e-12));

      for (int yaw_index = -angular_steps; yaw_index <= angular_steps; ++yaw_index) {
        for (int y_index = -linear_steps; y_index <= linear_steps; ++y_index) {
          for (int x_index = -linear_steps; x_index <= linear_steps; ++x_index) {
            const SE2 candidate(
              centre.x() + static_cast<double>(x_index) * linear_step,
              centre.y() + static_cast<double>(y_index) * linear_step,
              centre.theta() + static_cast<double>(yaw_index) * angular_step);
            const CandidateScore candidate_score = scoreCandidate(map, scan, candidate);
            ++evaluated_candidates;
            if (!candidate_score.valid) {
              continue;
            }

            const double delta_x = candidate.x() - initial_pose.x();
            const double delta_y = candidate.y() - initial_pose.y();
            const double delta_yaw = SE2::normalizeAngle(
              candidate.theta() - initial_pose.theta());
            const double prior_cost =
              delta_x * delta_x + delta_y * delta_y + delta_yaw * delta_yaw;

            const bool better_score = candidate_score.score > current_best.score + 1e-12;
            const bool equal_score =
              std::abs(candidate_score.score - current_best.score) <= 1e-12;
            const bool better_support =
              equal_score && candidate_score.valid_points > current_best.valid_points;
            const bool better_prior =
              equal_score && candidate_score.valid_points == current_best.valid_points &&
              prior_cost < current_best.prior_cost;
            if (better_score || better_support || better_prior) {
              current_best = {
                candidate, candidate_score.score, candidate_score.valid_points,
                prior_cost, true};
            }
          }
        }
      }
      return current_best;
    };

  best = search(
    initial_pose,
    config_.linear_search_window,
    config_.angular_search_window,
    config_.coarse_linear_step,
    config_.coarse_angular_step,
    best);

  if (best.valid) {
    best = search(
      best.pose,
      config_.coarse_linear_step,
      config_.coarse_angular_step,
      config_.fine_linear_step,
      config_.fine_angular_step,
      best);
  }

  const bool accepted = best.valid && best.score >= config_.minimum_score;
  return {
    accepted ? best.pose : initial_pose,
    best.valid ? best.score : 0.0,
    best.valid_points,
    evaluated_candidates,
    accepted};
}

}  // namespace my_slam
