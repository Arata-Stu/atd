#pragma once

#include <cmath>
#include <cstdint>
#include <type_traits>

#if defined(__CUDACC__)
#define ATD_NDT_HOST_DEVICE __host__ __device__
#else
#define ATD_NDT_HOST_DEVICE
#endif

namespace atd_localization::ndt::cuda_ndt
{
struct Voxel
{
  std::int32_t x, y, z;
  std::uint32_t occupied;
  float mean[3];
  // 対称な逆共分散行列の上三角を行順で格納する。
  float precision[6];
};

static_assert(std::is_standard_layout_v<Voxel> && std::is_trivially_copyable_v<Voxel>);

ATD_NDT_HOST_DEVICE inline bool voxel_coordinate(
  double coordinate, double inverse_resolution, std::int32_t & key)
{
  const double cell = ::floor(coordinate * inverse_resolution);
  // 隣接セルの探索で各軸に ±1 を足せる範囲に制限する。
  if (!(cell >= -2147483647.0 && cell <= 2147483646.0)) {
    return false;
  }
  key = static_cast<std::int32_t>(cell);
  return true;
}

ATD_NDT_HOST_DEVICE inline std::uint32_t hash_voxel(
  std::int32_t x, std::int32_t y, std::int32_t z)
{
  auto hash = (static_cast<std::uint32_t>(x) * 0x8da6b343u) ^
    (static_cast<std::uint32_t>(y) * 0xd8163841u) ^
    (static_cast<std::uint32_t>(z) * 0xcb1ab31fu);
  hash ^= hash >> 16;
  hash *= 0x85ebca6bu;
  return hash ^ (hash >> 13);
}

// build_target() は power-of-two の長さ、使用率 1/2 以下の表を返す。
ATD_NDT_HOST_DEVICE inline const Voxel * find_voxel(
  const Voxel * table, std::uint32_t mask, std::int32_t x, std::int32_t y, std::int32_t z)
{
  auto slot = hash_voxel(x, y, z) & mask;
  while (table[slot].occupied) {
    const auto & voxel = table[slot];
    if (voxel.x == x && voxel.y == y && voxel.z == z) {
      return &voxel;
    }
    slot = (slot + 1) & mask;
  }
  return nullptr;
}
}  // namespace atd_localization::ndt::cuda_ndt

#undef ATD_NDT_HOST_DEVICE
