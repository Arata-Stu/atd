#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace atd_vo
{
struct YawRate
{
  int64_t stamp_ns;
  double rad_s;
};

// 昇順で重複のない標本を使う。区間の端は線形補間し、欠損を外挿しない。
inline std::optional<double> integrate_yaw(
  const std::vector<YawRate> & rates, int64_t start, int64_t end, double max_gap_s)
{
  if (rates.empty() || start >= end || rates.front().stamp_ns > start || rates.back().stamp_ns < end) {
    return std::nullopt;
  }
  auto right = std::upper_bound(rates.begin(), rates.end(), start,
    [](int64_t t, const YawRate & rate) {return t < rate.stamp_ns;});
  double angle = 0.;
  while (start < end) {
    const auto & left = *(right - 1);
    const auto gap = right->stamp_ns - left.stamp_ns;
    if (gap <= 0 || gap > max_gap_s * 1e9) {return std::nullopt;}
    const auto stop = std::min(end, right->stamp_ns);
    const auto rate_at = [&](int64_t t) {
      return left.rad_s + (right->rad_s - left.rad_s) * (double(t - left.stamp_ns) / gap);
    };
    angle += (rate_at(start) + rate_at(stop)) * .5e-9 * (stop - start);
    start = stop;
    ++right;
  }
  return std::isfinite(angle) ? std::optional<double>(angle) : std::nullopt;
}

enum class Match { pair, wait, skip_early };

// 先行側の次の画像がより近い場合はそちらを優先し、同じ画像を二度使わない。
inline Match stereo_match(
  int64_t early, int64_t late, std::optional<int64_t> next_early, bool eof)
{
  constexpr int64_t limit_ns = 1'000'000;  // cuVSLAM Track は 1 ms 未満
  if (early == late) {return Match::pair;}
  if (late - early >= limit_ns) {return Match::skip_early;}
  if (!next_early && !eof) {return Match::wait;}
  if (next_early && std::abs(*next_early - late) < late - early) {return Match::skip_early;}
  return Match::pair;
}
}  // namespace atd_vo
