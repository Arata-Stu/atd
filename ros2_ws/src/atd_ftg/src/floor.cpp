#include "atd_ftg/planner.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace atd_ftg
{
namespace
{
// One vote per 5 cm cell. Fit z(x,y) so vertical walls are not ground models.
constexpr double MIN_SUPPORT = .70;

std::optional<FloorPlane> fit(std::span<const XYZ> points)
{
  XYZ mean{};
  for (const auto & p : points) {
    for (int k = 0; k < 3; ++k) {mean[k] += p[k];}
  }
  for (auto & a : mean) {a /= points.size();}
  double xx = 0., xy = 0., yy = 0., xz = 0., yz = 0.;
  for (const auto & p : points) {
    const auto x = p[0] - mean[0], y = p[1] - mean[1], z = p[2] - mean[2];
    xx += x * x;
    xy += x * y;
    yy += y * y;
    xz += x * z;
    yz += y * z;
  }
  const auto det = xx * yy - xy * xy;
  if (det < 1e-7) {return std::nullopt;}
  const auto a = (xz * yy - yz * xy) / det;
  const auto b = (yz * xx - xz * xy) / det;
  if (!(std::hypot(a, b) <= .05)) {return std::nullopt;}
  return FloorPlane{mean[2] - a * mean[0] - b * mean[1], a, b, 0., 0., 0., 0.};
}

bool inlier(const FloorPlane & plane, const XYZ & p)
{
  return std::abs(p[2] - plane.at(p[0], p[1])) <= FloorPlane::inlier_m;
}
}  // namespace

std::optional<FloorPlane> DepthProjection::estimate_floor(const DepthView & image) const
{
  std::array<bool, 36 * 34> occupied{};
  std::vector<XYZ> points;
  points.reserve(occupied.size());
  const auto & origin = model_.origin;
  for (std::size_t v = 0; v < rows_.size(); v += 8) {
    for (std::size_t u = 0; u < columns_.size(); u += 8) {
      const auto d = image.at(u, v);
      if (!(d > 0. && d < 5.)) {continue;}
      XYZ p;
      for (int k = 0; k < 3; ++k) {p[k] = origin[k] + d * (rows_[v][k] + columns_[u][k]);}
      const auto [x, y, z] = p;
      if (!(x >= .30 && x < 2.1 && std::abs(y) < .85 && std::abs(z) < .08 &&
        z < origin[2] - .025)) {continue;}
      const int row = static_cast<int>(x * 20) - 6;
      const int col = static_cast<int>(std::floor(y * 20)) + 17;
      if (row < 0 || row >= 36 || col < 0 || col >= 34) {continue;}
      const auto cell = row * 34 + col;
      if (!occupied[cell]) {
        occupied[cell] = true;
        points.push_back(p);
      }
    }
  }
  if (points.size() < 48) {return std::nullopt;}
  std::minstd_rand random(97);
  std::optional<FloorPlane> best;
  std::size_t count = 0;
  for (int i = 0; i < 64; ++i) {
    std::array<XYZ, 3> triple;
    for (auto & p : triple) {p = points[random() % points.size()];}
    const auto plane = fit(triple);
    if (!plane) {continue;}
    std::size_t n = 0;
    for (const auto & p : points) {n += inlier(*plane, p);}
    if (n > count) {
      count = n;
      best = plane;
    }
  }
  if (!best || count < 48 || count < MIN_SUPPORT * points.size()) {return std::nullopt;}
  std::vector<XYZ> group;
  group.reserve(count);
  for (const auto & p : points) {
    if (inlier(*best, p)) {group.push_back(p);}
  }
  auto plane = fit(group);
  if (!plane) {return std::nullopt;}
  // Require support on both sides, near and far, after refinement.
  std::array<unsigned, 4> support{};
  double error = 0.;
  count = 0;
  for (const auto & p : points) {
    if (!inlier(*plane, p)) {continue;}
    ++count;
    const auto dz = p[2] - plane->at(p[0], p[1]);
    error += dz * dz;
    if (std::abs(p[1]) >= .18 && (p[0] < .85 || p[0] > 1.3)) {
      ++support[2 * (p[0] > 1.3) + (p[1] > 0.)];
    }
  }
  if (count < 48 || count < MIN_SUPPORT * points.size() || std::ranges::min(support) < 4) {
    return std::nullopt;
  }
  plane->rms = std::sqrt(error / count);
  plane->support = static_cast<double>(count) / points.size();
  plane->height_delta = -plane->at(origin[0], origin[1]);
  plane->camera_height = origin[2] + plane->height_delta;
  if (plane->rms > .004 || std::abs(plane->height_delta) > FloorPlane::max_delta_m ||
    plane->camera_height < .025) {return std::nullopt;}
  return plane;
}
}  // namespace atd_ftg
