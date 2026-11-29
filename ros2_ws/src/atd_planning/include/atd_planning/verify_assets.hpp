#pragma once

#include <array>
#include <cerrno>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

extern char ** environ;

namespace atd_planning
{
// Keep map hash and provenance checking in the same loader as localization.
inline nlohmann::json verify_assets(const std::string & root, const std::string & map)
{
  int fds[2];
  if (::pipe(fds) != 0) {throw std::system_error(errno, std::generic_category(), "地図検証用 pipe");}
  struct Pipe
  {
    int input, output;
    ~Pipe() {if (input >= 0) {::close(input);} if (output >= 0) {::close(output);}}
  } pipe{fds[0], fds[1]};
  posix_spawn_file_actions_t actions;
  auto error = posix_spawn_file_actions_init(&actions);
  if (error) {throw std::system_error(error, std::generic_category(), "地図検証用 process");}
  const auto destroy = [](posix_spawn_file_actions_t * value) {posix_spawn_file_actions_destroy(value);};
  const std::unique_ptr<posix_spawn_file_actions_t, decltype(destroy)> guard(&actions, destroy);
  if ((error = posix_spawn_file_actions_addclose(&actions, pipe.input)) ||
    (error = posix_spawn_file_actions_adddup2(&actions, pipe.output, STDOUT_FILENO)) ||
    (pipe.output != STDOUT_FILENO && (error = posix_spawn_file_actions_addclose(&actions, pipe.output))))
  {
    throw std::system_error(error, std::generic_category(), "地図検証用 process");
  }
  std::array<std::string, 5> args{"/usr/bin/python3", "-m", "atd_planning.read_assets", root, map};
  std::array<char *, 6> argv{};
  for (size_t i = 0; i < args.size(); ++i) {argv[i] = args[i].data();}
  pid_t child{};
  error = posix_spawn(&child, argv[0], &actions, nullptr, argv.data(), environ);
  if (error) {throw std::system_error(error, std::generic_category(), "地図検証を起動できません");}
  ::close(pipe.output);
  pipe.output = -1;
  std::string data;
  std::array<char, 4096> block{};
  while (true) {
    const auto count = ::read(pipe.input, block.data(), block.size());
    if (count < 0 && errno == EINTR) {continue;}
    if (count < 0) {error = errno; break;}
    if (count == 0) {break;}
    data.append(block.data(), static_cast<size_t>(count));
  }
  ::close(pipe.input);
  pipe.input = -1;
  int status{};
  pid_t waited;
  do {waited = ::waitpid(child, &status, 0);} while (waited < 0 && errno == EINTR);
  if (error) {throw std::system_error(error, std::generic_category(), "地図検証結果を読み込めません");}
  if (waited < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    throw std::runtime_error("保存地図を検証できません");
  }
  auto parsed = nlohmann::json::parse(data);
  if (parsed.contains("error")) {throw std::runtime_error(parsed.at("error").get<std::string>());}
  return parsed;
}
}  // namespace atd_planning
