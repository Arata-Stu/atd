#include "atd_vehicle_interface/calibration.hpp"
#include "../src/telemetry_quality.hpp"

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using namespace atd_vehicle_interface;

void check(bool condition, const char * message)
{
  if (!condition) {std::cerr << message << '\n'; std::exit(1);}
}

std::vector<std::string> fields()
{
  // firmware send_sensors() の並び。チャンネルと各状態値を異なる値にして転記ずれを検出する。
  std::vector<std::string> result{"JPX1", "T", "12", "600000", "4", "33", "2", "1", "7", "3"};
  for (unsigned channel = 0; channel < 16; ++channel) {result.push_back(std::to_string(172 + channel * 100));}
  const std::vector<std::string> tail{"44", "500000", "10000", "1", "1", "6000", "1", "1", "1", "128", "5", "6", "8", "9"};
  result.insert(result.end(), tail.begin(), tail.end());
  return result;
}

std::string frame(const std::vector<std::string> & values)
{
  std::string payload;
  for (const auto & value : values) {if (!payload.empty()) {payload += ',';} payload += value;}
  std::ostringstream result;
  result << payload << ',' << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << crc16(payload) << "\r\n";
  return result.str();
}

void check_telemetry_quality()
{
  TelemetryQuality quality;
  check(!quality.summarize(1.).received_hz, "no duration without frames");
  quality.observe(UINT32_MAX, 1'000'000, 1.);
  quality.observe(0, 1'020'000, 1.02);
  quality.observe(2, 1'060'000, 1.02);  // Jetson accepted both frames in one read.
  for (uint32_t seq = 3; seq <= 22; ++seq) {
    quality.observe(seq, 1'060'000 + (seq - 2) * 20'000, 1.06 + (seq - 2) * .02);
  }
  const auto measured = quality.summarize(1.46);
  check(measured.intervals == 22 && measured.missing == 1 && measured.missing_total == 1,
    "only actual sequence gaps are counted, including correct handling of wrap");
  check(measured.received_hz && std::abs(*measured.received_hz - 22. / .46) < 1e-9, "receive rate");
  check(measured.board_ms[0] == 20. && measured.board_ms[1] == 40., "Pico reported P95 and max");
  check(std::abs(measured.host_ms[0] - 20.) < 1e-9 && std::abs(measured.host_ms[1] - 60.) < 1e-9,
    "batching appears in host timing, not board timing");
  const auto expired = quality.summarize(7.);
  check(!expired.intervals && !expired.received_hz && expired.missing_total == 1,
    "old data leaves the rolling window");
  quality.reset();
  quality.observe(800, 100, 7.1);
  const auto reconnected = quality.summarize(7.1);
  check(!reconnected.intervals && !reconnected.missing && reconnected.missing_total == 1,
    "new stream starts without inheriting old sequence or time");
}

void check_calibration()
{
  const CalibrationValues values{150, 990, 1840, 155, 1000, 1845, 10, 8, 1050, 1516, 1999, 1100, 1800};
  check(calibration_request(10, "apply", 4, values) ==
    frame({"JPC1,10,APPLY,4,150,990,1840,155,1000,1845,10,8,1050,1516,1999,1100,1800"}), "apply wire format");
  check(calibration_request(4, "get") == frame({"JPC1,4,GET"}), "get wire format");
  check(calibration_request(7, "save", 8) == frame({"JPC1,7,SAVE,8"}), "save only the current revision");
  const std::string payload = "JPC1,10,OK,5,34,1,150,990,1840,155,1000,1845,10,8,1050,1516,1999,1100,1800";
  auto reply = parse_calibration_reply(frame({payload}));
  check(reply && reply->id == 10 && reply->state.revision == 5 && reply->state.generation == 34 &&
    reply->state.dirty && reply->state.values == values && reply->error.empty(), "readback");
  check(!parse_calibration_reply(frame({payload + ",10"})), "extra values");
  auto corrupted = frame({payload});
  corrupted[11] = '3';
  check(!parse_calibration_reply(corrupted), "bad calibration crc");
  auto error = parse_calibration_reply(frame({"JPC1,12,ERR,POWER"}));
  check(error && error->id == 12 && error->error == "POWER", "firmware refuses");
  auto invalid = values;
  invalid[0] = 980;
  check(!valid_calibration(invalid), "deadband reaches endpoint");
  invalid = values;
  invalid[9] = 1999;
  check(!valid_calibration(invalid), "steering center at endpoint");
  const std::string base = "JPBB Rev6 Pico v0.3.0-cal; CDC1=JPX1; AUTH_CH=5; SERVO_NEUTRAL_US=1516; PWM_LIMITS=";
  const auto drive = parse_drive_settings(base + "1050,1999,1100,1800;");
  check(supported_telemetry_info(base) && drive && drive->servo_min() == 1050 && drive->esc_pulse(999) == 1101 &&
    drive->esc_pulse(-1000) == 1800 && drive->esc_pulse(0) == 1500, "variable PWM limits");
  check(!parse_drive_settings(base + "1050,1516,1100,1800;"), "invalid servo limit");
  check(!parse_drive_settings(base + "1050,1999,1500,1800;"), "invalid esc limit");
  Telemetry sample{};
  sample.active_path = 3;
  sample.vbec_mv = 999;
  check(can_calibrate(sample), "off without RC");
  sample.vbec_mv = 1000;
  check(!can_calibrate(sample), "BEC present");
  sample.vbec_mv = 0;
  sample.active_path = 2;
  check(!can_calibrate(sample), "HOST active");
}

int main()
{
  check_calibration();
  check_telemetry_quality();
  check(supported_telemetry_info("JPBB Rev6 Pico v0.1; PWM=100Hz; CDC0=JPB1; CDC1=JPX1; SBUS=100000/8E2;"),
    "original firmware INFO accepted");
  check(supported_telemetry_info("JPBB Rev6 Pico v0.2.0-led; PWM=100Hz; CDC0=JPB1; CDC1=JPX1; SBUS=100000/8E2;"),
    "LED firmware INFO accepted");
  check(!supported_telemetry_info("JPBB Rev6 Pico v0.2.0; CDC1=JPX1;"), "unknown firmware rejected");
  check(!supported_telemetry_info("JPBB Rev6 Pico v0.2.0-led; CDC0=JPX1;"), "missing CDC1 protocol rejected");
  check(!supported_telemetry_info("JPBB Rev6 Pico v0.2.0-led; CDC1=JPX10;"), "other CDC1 protocol rejected");
  check(supported_telemetry_stream("OK STREAM 100Hz; IMU=DISABLED"), "100 Hz firmware stream accepted");
  check(supported_telemetry_stream("OK STREAM 50Hz; IMU=DISABLED"), "50 Hz firmware stream accepted");
  check(supported_telemetry_stream("OK STREAM 50Hz"), "legacy stream reply without metadata accepted");
  check(!supported_telemetry_stream("OK STREAM 100Hz0; IMU=DISABLED"), "rate token must match exactly");
  const auto settings = parse_drive_settings("STATUS mode=MANUAL; AUTH_CH=5; SERVO_NEUTRAL_US=1515;\r");
  check(settings && settings->authority_channel == 5 && settings->servo_neutral_us == 1515, "configured values accepted");
  check(settings && !settings->receiver_raw, "legacy INFO has no receiver calibration");
  const std::string info = "JPBB Rev6 Pico v0.2.0-led; AUTH_CH=5; SERVO_NEUTRAL_US=1516; RX_RAW=";
  const auto calibrated = parse_drive_settings(info + "140,1002,1840,154,1006,1860; INFO");
  check(calibrated && calibrated->receiver_raw == std::array<int, 6>{140,1002,1840,154,1006,1860},
    "independent receiver calibration");
  for (auto bad : {"1,2,3,4,5", "1,2,3,4,5,6,7", "2,2,3,4,5,6", "1,2,3,4,5,2048"}) {
    check(!parse_drive_settings(info + bad + ";"), "invalid receiver calibration rejected");
  }
  const auto legacy = parse_drive_settings("STATUS mode=MANUAL");
  check(legacy && legacy->authority_channel == 3 && legacy->servo_neutral_us == 1500, "legacy settings");
  check(!parse_drive_settings("STATUS mode=MANUAL; AUTH_CH=5;"), "incomplete settings rejected");
  check(!parse_drive_settings("STATUS mode=MANUAL; AUTH_CH=2; SERVO_NEUTRAL_US=1515;"), "reserved channel rejected");
  check(!parse_drive_settings("STATUS mode=MANUAL; AUTH_CH=5; SERVO_NEUTRAL_US=2001;"), "out-of-range center rejected");
  check(!polling_gap_expired(10.0, 10.005), "regular 5ms polling gap allowed");
  const double rc_deadline = 10.0 + kRcFreshnessSeconds;
  check(!polling_gap_expired(10.0, rc_deadline), "exact 50ms polling gap allowed");
  check(polling_gap_expired(10.0, std::nextafter(rc_deadline, 11.0)), "polling gap beyond RC deadline expires");
  check(polling_gap_expired(10.0, 10.1), "100ms executor stall invalidates buffered history before 300ms transport timeout");
  check(polling_gap_expired(10.0, 9.99), "reversed host time invalidates polling epoch");
  check(crc16("123456789") == 0x29b1U, "CCITT-FALSE check vector");
  auto values = fields();
  check(values.size() == 40, "wire fixture field count");
  const auto packet = frame(values);
  auto parsed = parse_telemetry(packet);
  check(parsed.has_value(), "valid JPX1 frame");
  check(parsed->sequence == 12 && parsed->board_us == 600000 && parsed->sbus_frames == 33, "header counters");
  check(parsed->channels.front() == 172 && parsed->channels.back() == 1672, "all16 raw channels");
  check(parsed->sbus_flags == 3 && parsed->uart_errors == 7 && parsed->rpm_edges == 44, "flags and RPM indices");
  check(parsed->rpm_last_us32 == 500000 && parsed->rpm_period_us32 == 10000 && parsed->rpm_period_recent && parsed->rpm_seen, "RPM fields");
  check(parsed->vbec_mv == 6000 && parsed->power_ready && parsed->sbus_fresh && parsed->active_path == 1, "board state indices");
  check(parsed->fault_bits == 128 && parsed->tx0_dropped == 5 && parsed->tx1_dropped == 6 && parsed->rx0_rejected == 8 && parsed->rx1_rejected == 9, "diagnostic indices");
  auto damaged = packet;
  damaged[8] = damaged[8] == '0' ? '1' : '0';
  check(!parse_telemetry(damaged), "CRC rejects damaged payload");
  for (const auto & value : {"2048", "-1", "+1", " 1", "1x", ""}) {
    auto invalid = values;
    invalid[10] = value;
    check(!parse_telemetry(frame(invalid)), "bad raw value rejected even with valid CRC");
  }
  for (const size_t position : {29U, 30U, 32U, 33U}) {
    auto invalid = values;
    invalid[position] = "2";
    check(!parse_telemetry(frame(invalid)), "boolean values strict");
  }
  for (const auto & invalid_field : std::vector<std::pair<size_t, std::string>>{
    {2, "4294967296"}, {3, "18446744073709551616"}, {9, "16"}, {31, "65536"}, {34, "4"}})
  {
    auto invalid = values;
    invalid[invalid_field.first] = invalid_field.second;
    check(!parse_telemetry(frame(invalid)), "numeric overflow/range rejected");
  }
  auto missing = values;
  missing.pop_back();
  check(!parse_telemetry(frame(missing)), "missing field rejected");
  auto extra = values;
  extra.push_back("0");
  check(!parse_telemetry(frame(extra)), "extra field rejected");
  auto other = values;
  other[0] = "JPB1";
  check(!parse_telemetry(frame(other)), "other protocol rejected");

  Lines lines;
  unsigned count{};
  const auto callback = [&](std::string_view line) {check(parse_telemetry(line).has_value(), "fragments recover whole line"); ++count;};
  lines.feed(packet.data(), 13, callback);
  check(count == 0, "partial frame not emitted");
  lines.feed(packet.data() + 13, packet.size() - 13, callback);
  lines.feed(packet.data(), packet.size(), callback);
  check(count == 2, "CRLF not two frames");
  const std::string invalid_line = std::string(600, 'x') + "\r\n";
  lines.feed(invalid_line.data(), invalid_line.size(), callback);
  const std::string nul_line("JPX1\0,T,123\n", 12);
  lines.feed(nul_line.data(), nul_line.size(), callback);
  lines.feed(packet.data(), packet.size(), callback);
  check(count == 3 && lines.discarded() == 2, "overflow/NUL discarded through delimiter");

  Progress progress;
  auto sample = *parsed;
  check(progress.accept(sample, 10.0) == Progress::Result::accepted && progress.rc_valid(10.0, 0.3), "first valid frame");
  check(progress.accept(sample, 10.1) == Progress::Result::rejected, "duplicate not fresh");
  check(!progress.fresh(10.31, 0.3), "duplicate did not renew timeout");
  ++sample.sequence;
  sample.board_us += 20000;
  check(progress.accept(sample, 10.04) == Progress::Result::accepted, "new telemetry accepted with same SBUS counter");
  check(!progress.rc_valid(10.051, 0.3), "same SBUS frame cannot refresh RC deadline");
  ++sample.sequence;
  sample.board_us += 20000;
  ++sample.sbus_frames;
  sample.sbus_flags = 4;
  check(progress.accept(sample, 10.06) == Progress::Result::accepted && !progress.rc_valid(10.06, 0.3), "lost flag invalidates raw despite sbus_fresh");
  ++sample.sequence;
  sample.board_us += 20000;
  sample.sbus_flags = 0;
  check(progress.accept(sample, 10.07) == Progress::Result::accepted && !progress.rc_valid(10.07, 0.3), "clearing flag without RC progress cannot restore validity");
  ++sample.sequence;
  sample.board_us += 20000;
  ++sample.sbus_frames;
  check(progress.accept(sample, 10.08) == Progress::Result::accepted && progress.rc_valid(10.08, 0.3), "new good SBUS restores observation");
  sample.sequence -= 2;
  sample.board_us += 20000;
  check(progress.accept(sample, 10.09) == Progress::Result::rejected, "reverse seq rejected");
  sample.sequence = 0;
  sample.board_us = 100;
  sample.sbus_frames = 1;
  check(progress.accept(sample, 10.1) == Progress::Result::reset, "board clock reset starts new session");
  check(advancing(0, UINT32_MAX) && !advancing(UINT32_MAX, 0), "uint32 sequence wrap");
  std::cout << "pico protocol, range, fragmentation and freshness tests passed\n";
}
