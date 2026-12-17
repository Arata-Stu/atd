#include "pnp/multicam_pnp.h"
#include "planar_solver.hpp"

namespace cuvslam::pnp
{
bool PNPSolver::solve_planar(
  Isometry3T & pose, Matrix6T & info, const PNPSettings & settings) const
{
  namespace se2 = atd_vo::pnp;
  if (rig_.num_cameras != 2 || observations_.empty() ||
    observations_.size() < static_cast<size_t>(settings.min_observations))
  {
    return false;
  }

  se2::Scene scene{};
  scene.huber = settings.huber;
  scene.min_depth = settings.point_z_thresh;
  for (int cam = 0; cam < 2; ++cam) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        scene.cameras[cam].m[r][c] = rig_.camera_from_rig[cam].matrix()(r, c);
      }
    }
  }
  std::vector<se2::Observation> points;
  points.reserve(observations_.size());
  for (size_t i = 0; i < observations_.size(); ++i) {
    const auto & obs = observations_[i].get();
    const auto & p = landmark_for_observation_[i].get();
    const auto & w = obs.xy_info;
    points.push_back({p.x(), p.y(), p.z(), obs.xy.x(), obs.xy.y(),
        w(0, 0), .5f * (w(0, 1) + w(1, 0)), w(1, 1), static_cast<int>(obs.cam_id)});
  }
  if (!planar_gpu_) {planar_gpu_ = std::make_shared<se2::CudaNormal>();}
  planar_gpu_->upload(points.data(), static_cast<int>(points.size()));
  const double yaw = std::atan2(double(pose.linear()(1, 0)), double(pose.linear()(0, 0)));
  const se2::Pose previous{std::cos(yaw), std::sin(yaw), pose.translation().x(), pose.translation().y()};
  const se2::Settings params{settings.min_observations, settings.max_iteration,
    settings.lambda, settings.cost_thresh, settings.delta_yaw, settings.yaw_precision};
  const auto result = se2::solve(params, previous, [&](se2::Pose p) {
      return planar_gpu_->evaluate(scene, p);
    });
  if (!result) {return false;}

  // 6×6 API の固定軸は正の対角、可動軸はロバスト化した正規行列。
  // float への丸めで特異にならないよう小さい相対対角項を加える。
  const Eigen::Matrix3f h = result->world_info.cast<float>();
  if (!h.allFinite()) {return false;}
  info.setIdentity();
  info *= std::max(1.f, h.diagonal().maxCoeff());
  info.block<3, 3>(2, 2) = h;
  info.diagonal().segment<3>(2) += 1.e-6f * h.diagonal().cwiseMax(1.f);
  if (!info.allFinite() || info.llt().info() != Eigen::Success) {return false;}

  const auto & p = result->pose;
  pose.linear() << p.c, -p.s, 0., p.s, p.c, 0., 0., 0., 1.;
  pose.translation() << p.tx, p.ty, 0.;
  if (settings.planar_solved) {*settings.planar_solved = true;}
  return true;
}
}  // namespace cuvslam::pnp
