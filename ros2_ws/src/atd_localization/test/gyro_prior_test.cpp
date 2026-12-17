#include <cmath>
#include <iostream>
#include "../planar_vo/gyro_prior.hpp"

namespace
{
using Eigen::Matrix3d;
using Eigen::Vector3d;

Matrix3d exp_rotation(Vector3d v)
{
  return Eigen::AngleAxisd(v.norm(), v.normalized()).toRotationMatrix();
}

bool check(bool xyz)
{
  const Vector3d delta(.02, -.03, .04);
  const auto previous = exp_rotation({-.1, .4, 3.05});
  const atd_vo::GyroPrior prior(previous.cast<float>(), delta, 1.e8, xyz);
  const Matrix3d expected = exp_rotation(xyz ? -delta : Vector3d(0, 0, -.04)) * previous;
  if (prior.residual(expected.cast<float>()).norm() > 1.e-6) {return false;}
  const Matrix3d current = exp_rotation({-.07, .09, -.14}) * previous;
  const Matrix3d pose = current;
  Matrix3d j;
  prior.residual(pose.cast<float>(), &j);
  for (int i = 0; i < 3; ++i) {
    const Vector3d step = .001 * Vector3d::Unit(i);
    const auto high = prior.residual((pose * exp_rotation(step)).cast<float>());
    const auto low = prior.residual((pose * exp_rotation(-step)).cast<float>());
    if (((high - low) / .002 - j.col(i)).norm() > 1.e-4) {return false;}
  }
  Eigen::Matrix<float, 6, 6> h = Eigen::Matrix<float, 6, 6>::Zero();
  Eigen::Matrix<float, 6, 1> g = Eigen::Matrix<float, 6, 1>::Zero();
  prior.add(pose.cast<float>(), h, g);
  if (!g.tail<3>().isZero() || !h.bottomRows<3>().isZero() || !h.rightCols<3>().isZero()) {return false;}
  return (xyz || j.topRows<2>().isZero()) && prior.cost(pose.cast<float>()) > 0.f;
}
}  // namespace

int main()
{
  if (check(false) && check(true)) {return 0;}
  std::cerr << "gyro prior residual or Jacobian mismatch\n";
  return 1;
}
