#include <fstream>
#include <random>
#include <stdexcept>
#include "../src/lap_tracking.hpp"

namespace
{
using namespace atd_bringup::lap;

void require(bool condition)
{
  if (!condition) {
    throw std::runtime_error("lap tracking assertion failed");
  }
}

template<typename F>
void rejects(F callback)
{
  try {
    callback();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("expected invalid lap input");
}

void coverage()
{
  Tracking track;
  for (int t = 1; t <= 6; ++t) {
    track.add_status(t * second, t == 1 ? 2 : 1);
    track.add_odometry(t * second, {double(t), 0., 0.});
  }
  require(track.ready(6 * second) && !track.ready(8 * second));
  const auto report = track.assess(3 * second, 5 * second);
  require(report["vo_distance_m"] == 2. && report["coverage"] == "continuous" &&
    report["loss_samples"] == 0);
  rejects([&]() {track.assess(second, 5 * second);});
  rejects([&]() {track.assess(3 * second, 7 * second);});
  track.add_status(8 * second, 1);
  track.add_odometry(8 * second, {7., 0., 0.});
  const auto interrupted = track.assess(5 * second, 8 * second);
  require(interrupted["coverage"] == "interrupted" && interrupted["odometry_max_gap_sim_s"] == 2. &&
    interrupted["first_gap_lap_s"] == 1. && interrupted["first_loss_lap_s"].is_null());
  rejects([&]() {track.assess(5 * second, 7 * second + 1);});
  rejects([&]() {track.add_status(3 * second, 1);});

  Tracking stopped;
  Tracking lost;
  for (int t = 1; t <= 7; ++t) {
    stopped.add_odometry(t * second, {0., 0., 0.});
    stopped.add_status(t * second, 1);
    const int state = t == 3 || t == 4 ? 2 : 1;
    lost.add_status(t * second, state);
    if (state == 1) {
      lost.add_odometry(t * second, {double(t), 0., 0.});
    }
  }
  rejects([&]() {stopped.assess(second, 3 * second);});
  const auto loss = lost.assess(second, 7 * second);
  require(loss["coverage"] == "interrupted" && loss["first_loss_lap_s"] == 2. &&
    loss["loss_samples"] == 2 && loss["first_interruption_lap_s"] == 1.);
  rejects([&]() {lost.assess(second, 4 * second);});
}
}  // namespace

int main()
{
  coverage();
  const auto directory = std::filesystem::temp_directory_path() /
    ("atd-lap-tracking-" + std::to_string(std::random_device{}()));
  if (!std::filesystem::create_directory(directory)) {
    return 1;
  }
  try {
    std::ofstream(directory / "lock.mdb") << "lock";
    rejects([&]() {map_databases(directory);});
    std::ofstream(directory / "data.mdb") << "map";
    require(map_databases(directory).at("data.mdb") == 3);
    std::filesystem::create_symlink(directory / "data.mdb", directory / "linked.mdb");
    rejects([&]() {map_databases(directory);});
    std::filesystem::remove(directory / "linked.mdb");
    std::ofstream(directory / "empty.mdb").close();
    rejects([&]() {map_databases(directory);});
  } catch (...) {
    std::filesystem::remove_all(directory);
    throw;
  }
  std::filesystem::remove_all(directory);
}
