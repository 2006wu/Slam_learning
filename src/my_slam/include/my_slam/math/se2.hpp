#pragma once

#include <Eigen/Core>

namespace my_slam
{

/// A rigid-body transform in the 2D plane.
///
/// An SE2 object named T_A_B transforms a point expressed in frame B into
/// frame A. Composition therefore follows T_A_C = T_A_B.compose(T_B_C).
class SE2
{
public:
  /// Construct the identity transform.
  SE2();

  /// Construct a transform from translation in metres and rotation in radians.
  SE2(double x, double y, double theta);

  double x() const;
  double y() const;
  double theta() const;

  Eigen::Vector2d translation() const;
  Eigen::Matrix2d rotationMatrix() const;

  /// Return the transform in the opposite direction: inverse(T_A_B) = T_B_A.
  SE2 inverse() const;

  /// Compose this transform with other: T_A_C = T_A_B * T_B_C.
  SE2 compose(const SE2 & other) const;

  /// Transform a point from this transform's child frame into its parent frame.
  Eigen::Vector2d transformPoint(const Eigen::Vector2d & point) const;

  /// Normalize a finite angle to the half-open interval [-pi, pi).
  static double normalizeAngle(double angle);

private:
  double x_;
  double y_;
  double theta_;
};

}  // namespace my_slam
