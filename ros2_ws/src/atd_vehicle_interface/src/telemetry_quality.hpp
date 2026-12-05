#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace atd_vehicle_interface
{
class TelemetryQuality
{
public:
  static constexpr double window_s = 5.0;

  struct Summary
  {
    std::size_t intervals{};
    uint64_t missing{}, missing_total{};
    std::optional<double> received_hz;
    std::array<double, 2> board_ms{}, host_ms{};  // 95th percentile, maximum.
  };

  void reset()
  {
    previous_.reset();
    intervals_.clear();
  }

  // The caller passes only frames accepted by Progress from the same stream.
  void observe(uint32_t sequence, uint64_t board_us, double received_at)
  {
    prune(received_at);
    if (previous_ && received_at >= previous_->received_at) {
      const auto missing = static_cast<uint32_t>(sequence - previous_->sequence - 1U);
      missing_total_ += missing;
      intervals_.push_back({
        previous_->received_at, received_at - previous_->received_at,
        (board_us - previous_->board_us) / 1000.0,
        missing
      });
    }
    previous_ = Frame{sequence, board_us, received_at};
  }

  Summary summarize(double now)
  {
    prune(now);
    Summary result;
    result.intervals = intervals_.size();
    result.missing_total = missing_total_;
    if (intervals_.empty()) {return result;}
    std::vector<double> board_ms, host_ms;
    board_ms.reserve(intervals_.size());
    host_ms.reserve(intervals_.size());
    double elapsed = 0.;
    for (const auto & interval : intervals_) {
      result.missing += interval.missing;
      elapsed += interval.host_s;
      board_ms.push_back(interval.board_ms);
      host_ms.push_back(interval.host_s * 1000.0);
    }
    if (elapsed >= .25) {result.received_hz = intervals_.size() / elapsed;}
    result.board_ms = timing(board_ms);
    result.host_ms = timing(host_ms);
    return result;
  }

private:
  struct Frame {uint32_t sequence; uint64_t board_us; double received_at;};
  struct Interval {double start, host_s, board_ms; uint32_t missing;};

  void prune(double now)
  {
    while (!intervals_.empty() && intervals_.front().start < now - window_s) {
      intervals_.pop_front();
    }
  }

  static std::array<double, 2> timing(std::vector<double> & samples)
  {
    const auto p95 = samples.end() - (samples.size() / 20 + 1);
    std::nth_element(samples.begin(), p95, samples.end());
    return {*p95, *std::max_element(samples.begin(), samples.end())};
  }

  uint64_t missing_total_{};
  std::optional<Frame> previous_;
  std::deque<Interval> intervals_;
};
}  // namespace atd_vehicle_interface
