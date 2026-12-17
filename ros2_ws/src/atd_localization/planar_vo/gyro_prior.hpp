#pragma once

#include <cmath>
#include <Eigen/Geometry>

namespace atd_vo
{
// Upstream PnP updates rig_from_world on the right. The gyroscope measures
// forward rotation in the body frame. For D = R_current R_previous^T, the
// expected rotation error is Exp(delta_gyro) D = I.
class GyroPrior
{
public:
  GyroPrior(const Eigen::Matrix3f & previous, const Eigen::Vector3d & delta,
    double precision, bool xyz)
  : previous_(previous.cast<double>()), z_(delta.z()), precision_(precision), xyz_(xyz)
  {
    if (xyz_ && active() && delta.norm() > 0.) {
      forward_ = Eigen::AngleAxisd(delta.norm(), delta.normalized()).toRotationMatrix();
    }
  }

  bool active() const {return precision_ > 0.;}

  Eigen::Vector3d residual(
    const Eigen::Matrix3f & rotation, Eigen::Matrix3d * jacobian = nullptr) const
  {
    const Eigen::Matrix3d d = rotation.cast<double>() * previous_.transpose();
    if (xyz_) {
      const Eigen::AngleAxisd aa(forward_ * d);
      const Eigen::Vector3d r = aa.angle() * aa.axis();
      if (jacobian) {
        // Inverse SO(3) right Jacobian. The perturbation is in the world frame.
        Eigen::Matrix3d k;
        k << 0., -r.z(), r.y(), r.z(), 0., -r.x(), -r.y(), r.x(), 0.;
        const double a = aa.angle();
        const double b = a < 1.e-4 ? 1. / 12. : (1. - .5 * a / std::tan(.5 * a)) / (a * a);
        *jacobian = (Eigen::Matrix3d::Identity() + .5 * k + b * k * k) * previous_;
      }
      return r;
    }
    // Z-only mode measures twist about the previous body's Z axis.
    const Eigen::Quaterniond q(d);
    const double x = q.x(), y = q.y(), z = q.z(), w = q.w();
    if (jacobian) {
      const double norm = std::max(1e-12, z * z + w * w);
      jacobian->setZero();
      jacobian->row(2) =
        Eigen::RowVector3d((z * x - w * y) / norm, (w * x + z * y) / norm, 1.) * previous_;
    }
    const double angle = 2. * std::atan2(z, w) + z_;
    return {0., 0., std::atan2(std::sin(angle), std::cos(angle))};
  }

  float cost(const Eigen::Matrix3f & rotation) const
  {
    return float(.5 * precision_ * residual(rotation).squaredNorm());
  }

  void add(
    const Eigen::Matrix3f & rotation,
    Eigen::Matrix<float, 6, 6> & h, Eigen::Matrix<float, 6, 1> & g) const
  {
    Eigen::Matrix3d j;
    const auto r = residual(rotation, &j);
    // Upstream ComputeDHuberLoss differentiates w.r.t. squared error (1/2).
    h.topLeftCorner<3, 3>() += (.5 * precision_ * j.transpose() * j).cast<float>();
    g.head<3>() += (.5 * precision_ * j.transpose() * r).cast<float>();
  }

private:
  Eigen::Matrix3d previous_;
  Eigen::Matrix3d forward_{Eigen::Matrix3d::Identity()};
  double z_, precision_;
  bool xyz_;
};
}  // namespace atd_vo
