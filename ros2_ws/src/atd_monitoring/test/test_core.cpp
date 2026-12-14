#include "../src/core.hpp"
#include <cassert>
#include <thread>

using namespace atd_monitoring::detail;

int main()
{
  assert(age(0, 0) == -1 && age(5, 0) == -1 && age(1, 2) == -1 && age(2, -1) == -1);
  assert(age(5, 5) == 0 && age(5, 1) == 4);
  assert(delivery(4, 0, false) == -1 && delivery(1, 2, false) == -1);
  assert(delivery(100'000'000'000, 1, false) == -1);
  assert(delivery(4, 1, true) == -1 && delivery(4, 1, false) == 3);
  Ring<2> ring;
  Window window;
  int64_t previous = 0;
  const auto consume = [&](const Sample & sample) {window.add(sample, previous);};
  ring.push({100, -1, 10, 40, true});
  ring.push({120, 10, 20, 10, false, 8});
  ring.push({125, 30});
  assert(ring.drain(consume) == 1);
  assert(window.count == 2 && window.ipc == 1 && window.bytes == 50);
  assert(window.age.values.size() == 1 && window.duration.values.size() == 2);
  assert(window.delivery.values.size() == 1 && window.delivery.last == 8e-6);
  assert(window.period.values.size() == 1 && previous == 120);
  window = {};
  ring.push({130, 5});
  assert(ring.drain(consume) == 0);
  assert(window.count == 1 && previous == 130 && window.duration.values.empty());
  assert(window.period.last == 0.00001);
  Series series;
  for (int i = 100; i >= 1; --i) {series.add(i * 1000000);}
  series.sort();
  assert(series.last == 1 && series.mean == 50.5);
  assert(series.percentile(50) == 50 && series.percentile(95) == 95 && series.percentile(99) == 99);
  assert(series.exceeded(99.) == 1 && series.exceeded(99.5) == 1);
  assert(series.exceeded(.1) == 100 && series.exceeded(100.) == 0);
  Series edge;
  for (const auto sample : {100001, 100000, -1, 99999, 100000}) {edge.add(sample);}
  edge.sort();
  assert(edge.values.size() == 4 && edge.exceeded(.1) == 1);
  assert(std::abs(series.stddev() - std::sqrt(833.25)) < 1e-9);

  Ring<16> concurrent;
  std::atomic<int> producers{2};
  const auto produce = [&]() {
      for (int i = 1; i <= 100000; ++i) {concurrent.push({i, i});}
      --producers;
    };
  std::thread first(produce), second(produce);
  size_t received = 0, dropped = 0;
  const auto count = [&](const Sample & s) {assert(s.start_ns == s.age_ns); ++received;};
  while (producers.load()) {dropped += concurrent.drain(count);}
  first.join();
  second.join();
  dropped += concurrent.drain(count);
  assert(received > 0 && received + dropped == 200000);
}
