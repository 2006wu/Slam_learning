#include "my_slam/math/se2.hpp"

#include <cmath>
#include <stdexcept>

namespace my_slam
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

}  // namespace

SE2::SE2()
: x_(0.0), y_(0.0), theta_(0.0)
{
}

SE2::SE2(double x, double y, double theta)
: x_(x), y_(y), theta_(normalizeAngle(theta))
{
  if (!std::isfinite(x_) || !std::isfinite(y_)) {
    throw std::invalid_argument("SE2 translation must be finite");
  }
}

double SE2::x() const
{
  return x_;
}

double SE2::y() const
{
  return y_;
}

double SE2::theta() const
{
  return theta_;
}

Eigen::Vector2d SE2::translation() const
{
  return Eigen::Vector2d(x_, y_);
}

double SE2::normalizeAngle(double angle)
{
  if (!std::isfinite(angle)) {
    throw std::invalid_argument("SE2 angle must be finite");
  }

  double normalized = std::fmod(angle + kPi, kTwoPi);
  if (normalized < 0.0) {
    normalized += kTwoPi;
  }
  return normalized - kPi;
}

Eigen::Matrix2d SE2::rotationMatrix() const
{
  const double cosine = std::cos(theta_);
  const double sine = std::sin(theta_);

  Eigen::Matrix2d rotation;
  rotation << cosine, -sine,
              sine, cosine;
  return rotation;
}

Eigen::Vector2d SE2::transformPoint(const Eigen::Vector2d & point) const
{
  return rotationMatrix() * point + translation();
}

SE2 SE2::inverse() const
{
  const Eigen::Matrix2d inverse_rotation = rotationMatrix().transpose();
  const Eigen::Vector2d inverse_translation = -inverse_rotation * translation();
  return SE2(inverse_translation.x(), inverse_translation.y(), -theta_);
}

SE2 SE2::compose(const SE2 & other) const
{
  const Eigen::Vector2d composed_translation =
    translation() + rotationMatrix() * other.translation();
  const double composed_theta = normalizeAngle(theta_ + other.theta());
  return SE2(composed_translation.x(), composed_translation.y(), composed_theta);
}

}  // namespace my_slam
