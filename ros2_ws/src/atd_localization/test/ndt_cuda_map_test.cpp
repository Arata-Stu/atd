#include "../src/ndt_cuda_map.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

int main()
{
  using namespace atd_localization::ndt::cuda_ndt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  constexpr auto resolution = .25f;
  const auto add_plane = [&cloud](float origin) {
      for (int x = 1; x <= 3; ++x) {
        for (int y = 1; y <= 2; ++y) {
          cloud.push_back(pcl::PointXYZ(
            origin + x * .03125f, (x + y) * .03125f, .125f));
        }
      }
    };

  // ハッシュの先頭位置が一致する2セルを配置する。
  const auto bucket = hash_voxel(-1, 0, 0) & 3u;
  std::int32_t second_x = 400000;
  while ((hash_voxel(second_x, 0, 0) & 3u) != bucket) {
    ++second_x;
  }
  add_plane(-resolution);
  add_plane(second_x * resolution);
  for (int i = 0; i < 5; ++i) {
    cloud.push_back(pcl::PointXYZ(.125f, 1.f + i * .03125f, .125f));
  }
  for (int i = 0; i < 6; ++i) {
    cloud.push_back(pcl::PointXYZ(.125f, 1.25f, .125f));
  }

  const auto grid = build_target(cloud, resolution);
  if (grid.size() != 4 || find_voxel(grid.data(), 3, 0, 4, 0) ||
    find_voxel(grid.data(), 3, 0, 5, 0))
  {
    throw std::runtime_error("CUDA NDT の地図で少数点と重複点のセルが除外されません");
  }
  const auto * first = find_voxel(grid.data(), 3, -1, 0, 0);
  const auto * second = find_voxel(grid.data(), 3, second_x, 0, 0);
  if (!first || !second || first == second || first->mean[0] != -.1875f ||
    second->mean[0] != second_x * resolution + .0625f)
  {
    throw std::runtime_error("CUDA NDT の地図で負座標や衝突するキーを検索できません");
  }
  const auto & p = first->precision;
  if (!(p[0] > 0.f && p[3] > 0.f && std::abs(p[1]) > 1.f &&
    p[0] * p[3] > p[1] * p[1] && p[5] > p[0] && p[5] > p[3] &&
    std::abs(p[0] - second->precision[0]) < .1f))
  {
    throw std::runtime_error("CUDA NDT の地図で、平面の逆共分散を安定して計算できません");
  }
  std::int32_t key = 0;
  if (!voxel_coordinate(-.001, 4., key) || key != -1 ||
    !voxel_coordinate(0., 4., key) || key != 0 ||
    voxel_coordinate(std::numeric_limits<double>::infinity(), 4., key) ||
    voxel_coordinate(2147483647., 1., key))
  {
    throw std::runtime_error("CUDA NDT の地図でセル境界または無効な座標の扱いが不正です");
  }
}
