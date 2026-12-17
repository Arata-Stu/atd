#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <Eigen/Cholesky>
#include "planar_normal.hpp"

namespace atd_vo::pnp
{
struct Settings
{
  int min_points, max_iterations;
  double damping, cost_threshold;
  double delta_yaw, yaw_precision;  // 0 なら角度拘束なし
};

struct Linearization
{
  Eigen::Matrix3d h;
  Eigen::Vector3d g;
  double cost;
  double count;
  bool valid(int min_points) const
  {
    return count >= min_points && count > 0 && std::isfinite(cost) && cost >= 0. &&
           h.allFinite() && g.allFinite() && h.diagonal().minCoeff() > 0.;
  }
};

// 初期姿勢は直前の base_from_world。車体の正の回転は逆変換では負。
inline Linearization linearize(
  const Normal & n, const Settings & settings, Pose previous, Pose current)
{
  const auto & v = n.values;
  Linearization l;
  l.h << v[0], v[1], v[2], v[1], v[3], v[4], v[2], v[4], v[5];
  l.g << v[6], v[7], v[8];
  l.cost = v[9];
  l.count = v[10];
  if (settings.yaw_precision > 0.) {
    const double angle = std::atan2(current.s * previous.c - current.c * previous.s,
        current.c * previous.c + current.s * previous.s) + settings.delta_yaw;
    const double r = std::atan2(std::sin(angle), std::cos(angle));
    l.h(0, 0) += settings.yaw_precision;
    l.g[0] += settings.yaw_precision * r;
    l.cost += .5 * settings.yaw_precision * r * r;
  }
  // 観測の総和に事前分布を一度だけ加え、目的関数と両辺を同じ分母で正規化。
  const double scale = 1. / std::max(1., l.count);
  l.h *= scale;
  l.g *= scale;
  l.cost *= scale;
  return l;
}

inline Pose update(Pose p, const Eigen::Vector3d & step)
{
  const double c = std::cos(step[0]), s = std::sin(step[0]);
  return {c * p.c - s * p.s, s * p.c + c * p.s,
    c * p.tx - s * p.ty + step[1], s * p.tx + c * p.ty + step[2]};
}

struct Result
{
  Pose pose;
  Eigen::Matrix3d world_info;
};

template<class Evaluate>
std::optional<Result> solve(const Settings & settings, Pose previous, Evaluate evaluate)
{
  Pose pose = previous;
  auto current = linearize(evaluate(pose), settings, previous, pose);
  if (!current.valid(settings.min_points)) {return std::nullopt;}
  const double initial = current.cost;
  double lambda = settings.damping;
  for (int i = 0; i < settings.max_iterations; ++i) {
    Eigen::Matrix3d augmented = current.h;
    augmented.diagonal() *= 1. + lambda;
    const auto ldlt = augmented.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return std::nullopt;}
    const Eigen::Vector3d step = ldlt.solve(-current.g);
    if (!step.allFinite()) {return std::nullopt;}
    if (step.squaredNorm() < 1.e-14) {break;}
    const Pose guess = update(pose, step);
    const auto candidate = linearize(evaluate(guess), settings, previous, guess);
    const double predicted = -step.dot(current.g + .5 * current.h * step);
    const double improvement = current.cost - candidate.cost;
    if (candidate.valid(settings.min_points) && predicted > 0. && improvement > .25 * predicted) {
      pose = guess;
      current = candidate;
      if (improvement > .75 * predicted) {lambda *= .5;}
      if (improvement < 1.e-7 * current.cost) {break;}
    } else {
      lambda *= 4.;
    }
  }
  if (!(current.cost < settings.cost_threshold || current.cost < initial)) {return std::nullopt;}

  // cuVSLAM は右摂動の情報行列を要求するので Ad(base_from_world) で戻す。
  Eigen::Matrix3d adjoint;
  adjoint << 1., 0., 0., pose.ty, pose.c, -pose.s, -pose.tx, pose.s, pose.c;
  return Result{pose, current.count * adjoint.transpose() * current.h * adjoint};
}
}  // namespace atd_vo::pnp
