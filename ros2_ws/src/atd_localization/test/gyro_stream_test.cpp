#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>

#include <Eigen/Core>
#include "../planar_vo/gyro_stream.hpp"

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) {throw std::logic_error(message);}
}

template<class F>
void rejects(F f)
{
  try {
    f();
  } catch (const std::runtime_error &) {
    return;
  }
  throw std::logic_error("入力を拒否しませんでした");
}

void run()
{
  using atd_vo::GyroStream;
  using V = Eigen::Vector3d;
  constexpr int64_t t = 1'797'408'036'198'072'510;
  constexpr int64_t ms = 1'000'000;
  constexpr double bias = -.004;
  const V still(.001, .002, bias);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  rejects([&] {GyroStream invalid(nan);});
  GyroStream explicit_z(bias);
  check(explicit_z.bias() == bias && !explicit_z.latest(), "指定バイアス");
  explicit_z.push(t, V(1., 2., bias));
  explicit_z.push(t + 30 * ms, V(1., 2., bias + 2.));
  check(std::abs(explicit_z.integrate(t + 5 * ms, t + 25 * ms).value() - .02) < 1e-12,
    "30 ms までの補間とバイアス補正");
  explicit_z.push(t + 61 * ms, still);
  check(!explicit_z.integrate(t + 30 * ms, t + 31 * ms), "欠測区間を積分しない");
  check(!explicit_z.integrate(t - 1, t) && !explicit_z.integrate(t + 61 * ms, t + 61 * ms + 1),
    "外挿しない");
  rejects([&] {explicit_z.push(t + 61 * ms, still);});
  check(!explicit_z.bias() && !explicit_z.integrate(t, t + ms), "失敗後は積分しない");
  rejects([&] {explicit_z.push(t + 62 * ms, still);});
  explicit_z.reset();
  check(explicit_z.bias() == bias && !explicit_z.latest(), "時刻リセットで指定値を保持");
  explicit_z.push(t, still);
  rejects([&] {explicit_z.push(t - 1, still);});
  explicit_z.reset();
  rejects([&] {explicit_z.push(0, still);});
  explicit_z.reset();
  rejects([&] {explicit_z.push(t, V(nan, 0., 0.));});

  GyroStream automatic(std::nullopt);
  for (int i = 0; i < 100; ++i) {automatic.push(t + 10 * i * ms, still);}
  check(!automatic.bias() && !automatic.integrate(t, t + ms), "校正開始から 1 秒未満");
  automatic.push(t + 1000 * ms, V(0., 0., bias + 1.));
  check(std::abs(automatic.bias().value() - bias) < 1e-12, "窓終端を校正から除外");
  check(std::abs(automatic.integrate(t, t + 1000 * ms).value() - .005) < 1e-12,
    "校正前に受信した標本にも同じバイアスを使う");
  for (int i = 101; i <= 400; ++i) {automatic.push(t + 10 * i * ms, V(0., 0., bias + 1.));}
  check(std::abs(automatic.integrate(t + 1000 * ms, t + 4000 * ms).value() - 3.) < 1e-12,
    "直近 3 秒を保存");
  check(!automatic.integrate(t + 1000 * ms - 1, t + 4000 * ms), "古い画像を使用しない");
  automatic.reset();
  check(!automatic.bias() && !automatic.latest(), "リセット後の再校正");

  for (int test = 0; test < 5; ++test) {
    automatic.reset();
    for (int i = 0; i < 200; ++i) {
      if (test == 0 && (i % 2 || i == 0)) {continue;}  // 99 samples
      if (test == 1 && i > 40 && i < 47) {continue;}  // 35 ms gap
      if (test == 2 && i > 193) {continue;}  // 35 ms trailing gap
      V rate = still;
      if (test == 3) {rate.x() = (i % 2 ? .01 : -.01);}  // ddof=1
      if (test == 4 && i == 40) {rate = V(.04, .04, 0.);}  // vector norm > .05
      automatic.push(t + 5 * i * ms, rate);
    }
    rejects([&] {automatic.push(t + 1010 * ms, still);});
    rejects([&] {automatic.push(t + 1020 * ms, still);});
    check(!automatic.bias(), "不正な窓で自動再試行しない");
  }
}
}  // namespace

int main()
{
  try {
    run();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
