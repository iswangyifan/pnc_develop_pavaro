#include "run_recorder.h"
#include "common/time/time.h"
#include <google/protobuf/struct.pb.h>
#include <google/protobuf/util/json_util.h>
#include <cassert>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <thread>
#include <sys/statvfs.h>
#include <unistd.h>

// 独立回归只替换时钟，不依赖规划算法或实际磁盘耗尽。
double deepway::pnc::Time::NowInSeconds() { return 1.0; }
using deepway::simulator::RunRecorder;
namespace fs = std::filesystem;
static bool force_low_space = false;
extern "C" int __real_statvfs(const char*, struct statvfs*);
extern "C" int __wrap_statvfs(const char* path, struct statvfs* space) {
  const int result = __real_statvfs(path, space);
  if (!result && force_low_space) space->f_bavail = 0;
  return result;
}
google::protobuf::Struct Status(const RunRecorder& recorder) {
  google::protobuf::Struct result;
  assert(google::protobuf::util::JsonStringToMessage(recorder.Status(), &result).ok());
  return result;
}
int main() {
  char temporary[] = "/tmp/run-recorder-test-XXXXXX";
  const fs::path root(mkdtemp(temporary));
  unsetenv("SIM_CASE_RECORD_DIR");
  RunRecorder disabled;
  assert(disabled.InitFromEnvironment() && !disabled.enabled());
  auto setup = [&](const char* name) {
    const fs::path directory = root / name;
    fs::create_directory(directory);
    setenv("SIM_CASE_RECORD_DIR", directory.c_str(), 1);
    setenv("SIM_CASE_RECORD_MAX_BYTES", "1048576", 1);
    setenv("SIM_CASE_RECORD_MIN_FREE_BYTES", "1", 1);
    return directory;
  };
  google::protobuf::Struct message;
  (*message.mutable_fields())["data"].set_string_value(std::string(100, 'x'));
  const auto normal_dir = setup("normal");
  RunRecorder normal;
  assert(normal.InitFromEnvironment());
  normal.Write("inputs", "/test", message);
  normal.Finalize(); normal.Finalize();
  assert(Status(normal).fields().at("finalized").bool_value());
  assert(fs::file_size(normal_dir / "inputs.jsonl") > 0);
  const auto size = fs::file_size(normal_dir / "inputs.jsonl");
  normal.Write("inputs", "/test", message);
  assert(fs::file_size(normal_dir / "inputs.jsonl") == size);

  const auto capped_dir = setup("capped");
  setenv("SIM_CASE_RECORD_MAX_BYTES", "400", 1);
  RunRecorder capped; assert(capped.InitFromEnvironment());
  for (int i = 0; i < 10; ++i) capped.Write(i % 2 ? "planning" : "inputs", "/test", message);
  assert(!capped.enabled());
  assert(Status(normal).fields().at("complete").bool_value());
  auto status = Status(capped);
  assert(status.fields().at("finalized").bool_value());
  assert(!status.fields().at("complete").bool_value());
  assert(status.fields().at("error").string_value() == "recording size limit reached");
  assert(fs::file_size(capped_dir / "inputs.jsonl") + fs::file_size(capped_dir / "planning.jsonl") <= 400);
  // 被删除文件的句柄在触发保护后也必须关闭。
  for (const auto& fd : fs::directory_iterator("/proc/self/fd")) {
    std::error_code error;
    assert(fs::read_symlink(fd.path(), error).string().find(capped_dir.string()) == std::string::npos);
  }
  capped.Finalize(); assert(Status(capped).fields().at("error").string_value() == "recording size limit reached");

  setup("low-space");
  setenv("SIM_CASE_RECORD_MIN_FREE_BYTES", "18446744073709551615", 1);
  RunRecorder low; assert(!low.InitFromEnvironment());
  assert(Status(low).fields().at("error").string_value().find("insufficient disk space") != std::string::npos);
  setup("invalid"); setenv("SIM_CASE_RECORD_MAX_BYTES", "-1", 1);
  RunRecorder invalid; assert(!invalid.InitFromEnvironment());

  const auto draining_dir = setup("space-drops-during-run");
  RunRecorder draining; assert(draining.InitFromEnvironment());
  draining.Write("inputs", "/test", message);
  const auto before = fs::file_size(draining_dir / "inputs.jsonl");
  force_low_space = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  draining.Write("inputs", "/test", message);
  assert(!draining.enabled());
  assert(fs::file_size(draining_dir / "inputs.jsonl") == before);
  assert(Status(draining).fields().at("error").string_value().find("insufficient disk space") != std::string::npos);
  force_low_space = false;

  const auto full_dir = setup("write-failure");
  fs::create_symlink("/dev/full", full_dir / "inputs.jsonl");
  RunRecorder full; assert(full.InitFromEnvironment());
  full.Write("inputs", "/test", message);
  assert(!full.enabled());
  assert(Status(full).fields().at("error").string_value() == "recording write failed: inputs");
  fs::remove_all(root);
  std::cout << "PASS recorder: disabled, normal/finalize, aggregate limit, closed handles, low space, invalid limit, write failure\n";
}
