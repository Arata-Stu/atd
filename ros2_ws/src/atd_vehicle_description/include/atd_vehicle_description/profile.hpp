#pragma once

#include "atd_vehicle_description/layout.hpp"

#include <filesystem>
#include <set>

#include <yaml-cpp/yaml.h>

namespace atd_vehicle_description
{
namespace detail
{
inline void profile_keys(const YAML::Node & node, const std::set<std::string> & wanted)
{
  if (!node.IsMap() || node.size() != wanted.size()) {throw std::invalid_argument("invalid layout keys");}
  std::set<std::string> seen;
  for (const auto & entry : node) {
    const auto key = entry.first.as<std::string>();
    if (!wanted.contains(key) || !seen.insert(key).second) {throw std::invalid_argument("unknown or duplicate key");}
  }
}
inline std::optional<double> profile_number(const YAML::Node & node)
{
  if (node.IsNull()) {return std::nullopt;}
  if (!node.IsScalar() || node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str") {
    throw std::invalid_argument("expected numeric or null layout value");
  }
  return node.as<double>();
}
inline Layout parse_profile(const YAML::Node & root)
{
  profile_keys(root, {"version", "dimensions", "camera"});
  const auto version = root["version"];
  if (!version.IsScalar() || version.Scalar() != "1" ||
    (version.Tag() != "?" && version.Tag() != "tag:yaml.org,2002:int")) {
    throw std::invalid_argument("layout version must be integer 1");
  }
  profile_keys(root["dimensions"], std::set<std::string>(dimensions.begin(), dimensions.end()));
  Layout result;
  for (size_t i = 0; i < dimensions.size(); ++i) {
    const auto field = root["dimensions"][dimensions[i]];
    profile_keys(field, {"value_m", "source"});
    result.size[i] = {profile_number(field["value_m"]), field["source"].as<std::string>()};
  }
  const auto camera = root["camera"];
  profile_keys(camera, {"enabled", "translation_m", "rotation_rpy_rad", "source"});
  if (!camera["enabled"].IsScalar() || camera["enabled"].Tag() == "!" ||
    camera["enabled"].Tag() == "tag:yaml.org,2002:str" ||
    (camera["enabled"].Scalar() != "true" && camera["enabled"].Scalar() != "false")) {
    throw std::invalid_argument("camera.enabled must be a YAML bool");
  }
  result.camera_enabled = camera["enabled"].as<bool>();
  profile_keys(camera["translation_m"], {"x", "y", "z"});
  profile_keys(camera["rotation_rpy_rad"], {"roll", "pitch", "yaw"});
  const std::array<const char *, 6> axes{"x", "y", "z", "roll", "pitch", "yaw"};
  for (size_t i = 0; i < axes.size(); ++i) {
    result.camera[i] = profile_number(camera[i < 3 ? "translation_m" : "rotation_rpy_rad"][axes[i]]);
  }
  result.camera_source = camera["source"].as<std::string>();
  result.validate();
  return result;
}
}  // namespace detail

inline Layout load_profile(const std::filesystem::path & path)
{
  if (std::filesystem::file_size(path) > 65536) {
    throw std::invalid_argument("layout exceeds 64 KiB");
  }
  return detail::parse_profile(YAML::LoadFile(path.string()));
}
}  // namespace atd_vehicle_description
