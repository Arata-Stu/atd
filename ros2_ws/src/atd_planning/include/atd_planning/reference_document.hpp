#pragma once

#include "atd_planning/reference.hpp"

#include <array>
#include <string_view>
#include <nlohmann/json.hpp>

namespace atd_planning
{
using Json = nlohmann::json;
inline constexpr std::array<std::string_view, 3> lines{"raceline", "centerline", "custom"};

inline bool close(double a, double b, double relative = 1e-6)
{
  return std::abs(a - b) <= std::max(1e-6, relative * std::max(std::abs(a), std::abs(b)));
}

inline double number(const Json & value)
{
  if (!value.is_number() || !std::isfinite(value.get<double>())) {
    throw std::invalid_argument("保存ラインには有限の数値が必要です");
  }
  return value.get<double>();
}

inline Reference reference_line(const Json & doc, const std::string & line)
{
  if (std::find(lines.begin(), lines.end(), line) == lines.end()) {
    throw std::invalid_argument("ラインには raceline / centerline / custom を指定してください");
  }
  if (doc.at("frame") != "map" || !doc.at("closed").is_boolean()) {
    throw std::invalid_argument("map 座標系の HDMap と開閉路設定が必要です");
  }
  const auto closed = doc.at("closed").get<bool>();
  const auto & saved = doc.at("lines").at(line);
  const auto & points = saved.at("points");
  const auto & rows = saved.at("profile");
  if (!points.is_array() || points.size() < (closed ? 3U : 2U) || !rows.is_array() ||
    rows.size() != points.size())
  {
    throw std::invalid_argument(line + " の点列と速度プロファイルを生成・保存してください");
  }
  std::vector<Point> positions;
  std::vector<double> speeds;
  for (size_t i = 0; i < rows.size(); ++i) {
    const auto & point = points[i];
    const auto & row = rows[i];
    if (!point.is_array() || point.size() != 2 || !row.is_array() || row.size() != 7) {
      throw std::invalid_argument(line + " の点列と速度プロファイルの値が不正です");
    }
    const auto x = number(point[0]), y = number(point[1]);
    std::array<double, 7> fields{};
    std::transform(row.begin(), row.end(), fields.begin(), number);
    if (fields[5] < 0. || !close(x, fields[1], 0.) || !close(y, fields[2], 0.)) {
      throw std::invalid_argument(line + " の点列と速度プロファイルの値が不正です");
    }
    positions.push_back({x, y});
    speeds.push_back(fields[5]);
  }
  if (saved.contains("speeds")) {
    const auto & stored = saved.at("speeds");
    if (!stored.is_array() || stored.size() != speeds.size() ||
      !std::equal(stored.begin(), stored.end(), speeds.begin(), [](const auto & a, double b) {
        return close(number(a), b);
      }))
    {
      throw std::invalid_argument(line + " の保存速度と速度プロファイルが一致しません");
    }
  }
  Reference result(positions, std::move(speeds), closed);
  for (size_t i = 0; i < rows.size(); ++i) {
    if (!close(number(rows[i][0]), result.stations()[i])) {
      throw std::invalid_argument(line + " の弧長と速度プロファイルが一致しません");
    }
  }
  return result;
}

}  // namespace atd_planning
