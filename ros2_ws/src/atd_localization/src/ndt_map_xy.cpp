#include "ndt_map_io.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <utility>

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "使い方: ndt_map_xy MAP.pcd\n";
    return 2;
  }
  try {
    const auto map = atd_localization::ndt::load_xyz_map(argv[1]);
    double min_x = map->front().x, max_x = min_x, min_y = map->front().y, max_y = min_y;
    for (const auto & point : *map) {
      min_x = std::min(min_x, static_cast<double>(point.x));
      min_y = std::min(min_y, static_cast<double>(point.y));
      max_x = std::max(max_x, static_cast<double>(point.x));
      max_y = std::max(max_y, static_cast<double>(point.y));
    }
    // Retain the first XY in each raster cell. Bound the size of the exported background.
    const double step = std::max(.05, std::max(max_x - min_x, max_y - min_y) / 400.);
    std::set<std::pair<int, int>> occupied;
    std::cout << std::setprecision(12);
    for (const auto & point : *map) {
      const auto x = static_cast<int>(std::floor((point.x - min_x) / step));
      const auto y = static_cast<int>(std::floor((point.y - min_y) / step));
      if (occupied.emplace(x, y).second) {std::cout << point.x << ',' << point.y << '\n';}
    }
  } catch (const std::exception & error) {
    std::cerr << "NDT 地図: " << error.what() << '\n';
    return 1;
  }
}
