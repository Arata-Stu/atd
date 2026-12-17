#include "../planar_vo/sample_alignment.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
void check(bool ok, const char * reason)
{
  if (!ok) {throw std::runtime_error(reason);}
}
}  // namespace

int main()
{
  using namespace atd_vo;
  check(stereo_match(20, 20, {}, false) == Match::pair, "同時刻");
  check(stereo_match(20, 21, {}, false) == Match::wait, "先行画像の次を待つ");
  check(stereo_match(20, 999'999 + 20, {}, true) == Match::pair, "末尾の有効な対");
  check(stereo_match(20, 1'000'000 + 20, {}, true) == Match::skip_early, "1 ms ちょうどは不可");
  check(stereo_match(10, 18, 20, false) == Match::skip_early, "近い時刻の画像を選ぶ");
  check(stereo_match(10, 15, 20, false) == Match::pair, "等距離では先行する画像を使う");

  constexpr int64_t t = 1'797'408'036'198'072'510;
  constexpr int64_t ms = 1'000'000;
  const std::vector<GyroRate> rates{
    {t, {-3., -2., -1.}}, {t + 10 * ms, {-3., 0., 1.}},
    {t + 20 * ms, {-3., 2., 1.}}, {t + 50 * ms, {-3., 8., 2.}}};
  const auto integral = [&](int start_ms, int end_ms, double gap_s = .03) -> std::optional<double> {
    const auto z = integrate_gyro(rates, t + start_ms * ms, t + end_ms * ms, gap_s, false);
    const auto xyz = integrate_gyro(rates, t + start_ms * ms, t + end_ms * ms, gap_s, true);
    check(z.has_value() == xyz.has_value(), "1 軸と 3 軸の有効区間は同じ");
    if (!z) {return std::nullopt;}
    check((*z)[0] == 0. && (*z)[1] == 0. && (*z)[2] == (*xyz)[2], "z 軸の積分値を保持");
    return (*z)[2];
  };
  const auto xyz = integrate_gyro(rates, t + 5 * ms, t + 35 * ms, .03, true).value();
  check(std::abs(xyz[0] + .09) < 1e-12, "x 軸は一定角速度");
  check(std::abs(xyz[1] - .06) < 1e-12, "y 軸の符号反転と線形補間");
  check(std::abs(xyz[2] - .03125) < 1e-12, "3 軸の z 成分");
  check(std::abs(integral(2, 8).value()) < 1e-12, "同一標本区間内の補間と符号");
  check(std::abs(integral(5, 35).value() - .03125) < 1e-12, "区間両端の線形補間と台形積分");
  check(std::abs(integral(0, 50).value() - .055) < 1e-12, "全区間を端点含めて積分");
  check(!integral(-1, 2) && !integral(48, 51), "外挿禁止");
  check(!integral(10, 10) && !integral(20, 10), "非正の積分区間");
  check(!integral(21, 22, .029), "短い画像間隔でも欠測標本をまたがない");
  check(integral(15, 20, .01).has_value(), "終端直後の欠測は無視");
  check(!integrate_gyro({}, t, t + ms, .03, true), "ジャイロなし");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int i = 0; i < 3; ++i) {
    auto invalid = rates;
    invalid[1].rad_s[i] = nan;
    check(!integrate_gyro(invalid, t, t + ms, .03, true), "いずれかの軸が非有限値");
    check(integrate_gyro(invalid, t, t + ms, .03, false).has_value() == (i != 2), "z 軸のみの検査");
  }
}
