#ifndef ATD_ESC_TRIALS__STOP_EVIDENCE_HPP_
#define ATD_ESC_TRIALS__STOP_EVIDENCE_HPP_

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <tuple>

namespace atd_esc_trials
{
class StopEvidence
{
public:
  void begin(std::int64_t now)
  {
    begin_ = now;
    previous_.reset();
  }

  bool observe(
    std::int64_t stamp, std::int64_t now, std::int64_t received,
    const std::string & state, const std::string & session, std::uint64_t epoch,
    const std::string & map, double speed, double yaw_rate)
  {
    constexpr std::int64_t gap = 250'000'000;
    constexpr std::int64_t dwell = 500'000'000;
    if (!begin_ || state != "tracking" || session.empty() || map.empty() || stamp < *begin_ ||
      stamp > now || now - stamp > gap || !std::isfinite(speed) || std::abs(speed) > .03 ||
      !std::isfinite(yaw_rate) || std::abs(yaw_rate) > .05)
    {
      previous_.reset();
      return false;
    }
    auto key = std::make_tuple(session, epoch, map);
    if (previous_ && key == key_ && stamp == *previous_) {
      return false;
    }
    if (!previous_ || key != key_ || stamp <= *previous_ || stamp - *previous_ > gap ||
      received - last_received_ > gap)
    {
      first_ = stamp;
      first_received_ = received;
    }
    previous_ = stamp;
    last_received_ = received;
    key_ = std::move(key);
    return stamp - first_ >= dwell && received - first_received_ >= dwell;
  }

private:
  std::optional<std::int64_t> begin_, previous_;
  std::int64_t first_{}, first_received_{}, last_received_{};
  std::tuple<std::string, std::uint64_t, std::string> key_;
};
}  // namespace atd_esc_trials
#endif
