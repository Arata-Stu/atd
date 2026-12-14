#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace atd_monitoring::detail
{
struct Sample
{
  int64_t start_ns{};
  int64_t age_ns{-1};
  int64_t duration_ns{-1};
  uint64_t bytes{};
  bool intra{};
  int64_t delivery_ns{-1};
};

inline int64_t age(int64_t now, int64_t stamp)
{
  return stamp > 0 && now >= stamp ? now - stamp : -1;
}

// RMW timestamps on the local host use wall time, independent of /clock.
// Reject a missing source, time reversal or clearly incompatible epoch.
inline int64_t delivery(int64_t wall, int64_t source, bool intra)
{
  const auto ns = age(wall, source);
  return !intra && ns <= 60'000'000'000LL ? ns : -1;
}

// One consumer. Mutually exclusive ROS callbacks are the usual producer. A
// concurrent producer drops its own measurement instead of spinning or waiting.
template<size_t Capacity>
class Ring
{
public:
  void push(const Sample & sample) noexcept
  {
    if (writing_.test_and_set(std::memory_order_acquire)) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    const auto write = write_.load(std::memory_order_relaxed);
    if (write - read_.load(std::memory_order_acquire) < Capacity) {
      slots_[write % Capacity] = sample;
      write_.store(write + 1, std::memory_order_release);
    } else {
      dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    writing_.clear(std::memory_order_release);
  }

  template<typename Function>
  size_t drain(Function collect)
  {
    const auto end = write_.load(std::memory_order_acquire);
    auto read = read_.load(std::memory_order_relaxed);
    while (read != end) {collect(slots_[read++ % Capacity]);}
    read_.store(read, std::memory_order_release);
    return dropped_.exchange(0, std::memory_order_relaxed);
  }

private:
  static_assert(std::atomic<size_t>::is_always_lock_free);
  std::array<Sample, Capacity> slots_{};
  std::atomic_flag writing_ = ATOMIC_FLAG_INIT;
  std::atomic<size_t> read_{}, write_{}, dropped_{};
};

struct Series
{
  std::vector<double> values;
  double last{}, mean{}, m2{};

  void add(int64_t ns)
  {
    if (ns < 0) {return;}
    last = ns / 1'000'000.;
    values.push_back(last);
    const auto delta = last - mean;
    mean += delta / values.size();
    m2 += delta * (last - mean);
  }

  void sort() {std::sort(values.begin(), values.end());}
  double percentile(size_t p) const {return values[(p * values.size() - 1) / 100];}
  size_t exceeded(double limit) const
  {
    return values.end() - std::upper_bound(values.begin(), values.end(), limit);
  }
  double stddev() const {return std::sqrt(std::max(0., m2 / values.size()));}
};

struct Window
{
  size_t count{}, ipc{};
  uint64_t bytes{};
  Series age, duration, period, delivery;

  void add(const Sample & s, int64_t & previous)
  {
    ++count;
    ipc += s.intra;
    bytes += s.bytes;
    age.add(s.age_ns);
    duration.add(s.duration_ns);
    delivery.add(s.delivery_ns);
    if (previous && s.start_ns >= previous) {period.add(s.start_ns - previous);}
    previous = std::max(previous, s.start_ns);
  }
};
}  // namespace atd_monitoring::detail
