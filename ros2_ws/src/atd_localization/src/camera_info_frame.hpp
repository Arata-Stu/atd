#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>

namespace atd_localization
{
inline bool camera_info_frame_matches(
  std::size_t side, const std::array<std::string, 2> & topics,
  const std::array<std::string, 2> & frames, std::string_view frame, double projection_tx)
{
  // The D455 stereo driver names right CameraInfo after the left optical
  // frame when P encodes the right camera baseline. Right images use their own frame.
  return frame == frames[side] ||
         (side == 1 && topics[0] == "/camera/camera/infra1/camera_info" &&
         topics[1] == "/camera/camera/infra2/camera_info" && frame == frames[0] &&
         std::isfinite(projection_tx) && projection_tx < 0.);
}
}  // namespace atd_localization
