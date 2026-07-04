#include "my_slam/math/se2.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1e-9;

void expectPoseNear(
  const my_slam::SE2 & actual, const my_slam::SE2 & expected,
  double tolerance = kTolerance)
{
  EXPECT_NEAR(actual.x(), expected.x(), tolerance);
  EXPECT_NEAR(actual.y(), expected.y(), tolerance);
  EXPECT_NEAR(actual.theta(), expected.theta(), tolerance);
}

TEST(SE2, IdentityDoesNotChangeTransform)
{
  const my_slam::SE2 identity;
  const my_slam::SE2 transform(1.2, -0.4, 0.7);
  expectPoseNear(identity.compose(transform), transform);
  expectPoseNear(transform.compose(identity), transform);
}

TEST(SE2, TransformPointAppliesRotationBeforeTranslation)
{
  const my_slam::SE2 transform(1.0, 2.0, kPi / 2.0);
  const Eigen::Vector2d result = transform.transformPoint(Eigen::Vector2d(1.0, 0.0));
  EXPECT_NEAR(result.x(), 1.0, kTolerance);
  EXPECT_NEAR(result.y(), 3.0, kTolerance);
}

TEST(SE2, TransformComposedWithInverseIsIdentity)
{
  const my_slam::SE2 transform(1.2, -0.4, 0.7);
  expectPoseNear(transform.compose(transform.inverse()), my_slam::SE2());
  expectPoseNear(transform.inverse().compose(transform), my_slam::SE2());
}

TEST(SE2, CompositionIsAssociative)
{
  const my_slam::SE2 first(1.0, 2.0, 0.3);
  const my_slam::SE2 second(-0.5, 0.8, -0.6);
  const my_slam::SE2 third(2.0, -1.0, 0.9);
  expectPoseNear(
    first.compose(second.compose(third)),
    first.compose(second).compose(third));
}

TEST(SE2, AngleUsesHalfOpenInterval)
{
  EXPECT_NEAR(my_slam::SE2::normalizeAngle(kPi), -kPi, kTolerance);
  EXPECT_NEAR(my_slam::SE2::normalizeAngle(-kPi), -kPi, kTolerance);
  EXPECT_NEAR(my_slam::SE2::normalizeAngle(3.0 * kPi), -kPi, kTolerance);
  EXPECT_NEAR(my_slam::SE2::normalizeAngle(-3.0 * kPi), -kPi, kTolerance);
}

TEST(SE2, RejectsNonFiniteValues)
{
  EXPECT_THROW(
    my_slam::SE2(std::numeric_limits<double>::infinity(), 0.0, 0.0),
    std::invalid_argument);
  EXPECT_THROW(
    my_slam::SE2(0.0, 0.0, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
}

}  // namespace
