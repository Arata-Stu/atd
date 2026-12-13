#pragma once

#include "atd_vehicle_interface/protocol.hpp"
#include <cstdio>
#include <stdexcept>

namespace atd_vehicle_interface
{
using CalibrationValues = std::array<uint16_t, 13>;
struct Calibration
{
  uint32_t revision{}, generation{};
  bool dirty{};
  CalibrationValues values{};
  bool operator==(const Calibration &) const = default;
};

inline bool valid_calibration(const CalibrationValues & v)
{
  for (size_t axis = 0; axis < 2; ++axis) {
    const auto i = 3 * axis;
    const auto band = v[6 + axis];
    if (v[i + 2] > 2047 || band > 255 || v[i] + band >= v[i + 1] ||
      v[i + 1] + band >= v[i + 2]) {return false;}
  }
  return 1000 <= v[8] && v[8] < 1500 && 1500 < v[10] && v[10] <= 2000 &&
    v[8] < v[9] && v[9] < v[10] && 1000 <= v[11] && v[11] < 1500 && 1500 < v[12] && v[12] <= 2000;
}

inline bool can_calibrate(const Telemetry & sample)
{
  return !sample.power_ready && sample.vbec_mv < 1000 && (sample.active_path == 0 || sample.active_path == 3);
}

inline std::string calibration_request(
  uint32_t id, std::string_view action, uint32_t revision = 0, const CalibrationValues & values = {})
{
  std::string body = "JPC1," + std::to_string(id) + ",";
  if (action == "get") {body += "GET";}
  else {
    if (action == "apply" && valid_calibration(values)) {body += "APPLY";}
    else if (action == "save") {body += "SAVE";}
    else if (action == "restore") {body += "RESTORE";}
    else if (action == "reset") {body += "RESET";}
    else {throw std::invalid_argument("受信機校正の操作または値が不正です");}
    body += "," + std::to_string(revision);
    if (action == "apply") {for (auto value : values) {body += "," + std::to_string(value);}}
  }
  char end[8];
  std::snprintf(end, sizeof(end), ",%04X\r\n", static_cast<unsigned>(crc16(body)));
  return body + end;
}

struct CalibrationReply
{
  uint32_t id{};
  std::string error;
  Calibration state{};
};

inline std::optional<CalibrationReply> parse_calibration_reply(std::string_view line)
{
  if (line.ends_with("\r\n")) {line.remove_suffix(2);}
  const auto last = line.rfind(',');
  if (last == line.npos || last + 5 != line.size()) {return std::nullopt;}
  uint16_t checksum{};
  auto result = std::from_chars(line.data() + last + 1, line.data() + line.size(), checksum, 16);
  if (result.ec != std::errc{} || result.ptr != line.data() + line.size() ||
    checksum != crc16(line.substr(0, last))) {return std::nullopt;}
  auto body = line.substr(0, last);
  std::array<std::string_view, 19> fields{};
  size_t n{};
  for (;;) {
    if (n == fields.size()) {return std::nullopt;}
    const auto end = body.find(',');
    fields[n++] = body.substr(0, end);
    if (end == body.npos) {break;}
    body.remove_prefix(end + 1);
  }
  uint64_t value{};
  CalibrationReply reply;
  if (fields[0] != "JPC1" || !decimal(fields[1], UINT32_MAX, value)) {return std::nullopt;}
  reply.id = static_cast<uint32_t>(value);
  if (n == 4 && fields[2] == "ERR" && !fields[3].empty() && fields[3].size() <= 24 &&
    fields[3].find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ_") == line.npos)
  {
    reply.error = fields[3];
    return reply;
  }
  if (n != fields.size() || fields[2] != "OK") {return std::nullopt;}
  for (size_t i = 3; i < n; ++i) {
    if (!decimal(fields[i], i < 5 ? UINT32_MAX : i == 5 ? 1U : 2047U, value)) {return std::nullopt;}
    if (i == 3) {reply.state.revision = static_cast<uint32_t>(value);}
    else if (i == 4) {reply.state.generation = static_cast<uint32_t>(value);}
    else if (i == 5) {reply.state.dirty = value != 0;}
    else {reply.state.values[i - 6] = static_cast<uint16_t>(value);}
  }
  if (!valid_calibration(reply.state.values)) {return std::nullopt;}
  return reply;
}
}  // namespace atd_vehicle_interface
