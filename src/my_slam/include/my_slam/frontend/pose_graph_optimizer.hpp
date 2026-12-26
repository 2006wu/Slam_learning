#pragma once

#include <cstddef>

namespace my_slam
{

class PoseGraph;

struct PoseGraphOptimizerConfig
{
  std::size_t iterations{15U};
  double relaxation_factor{0.5};
};

class PoseGraphOptimizer
{
public:
  explicit PoseGraphOptimizer(PoseGraphOptimizerConfig config = {});

  void optimize(PoseGraph & pose_graph) const;

private:
  PoseGraphOptimizerConfig config_;
};

}  // namespace my_slam
