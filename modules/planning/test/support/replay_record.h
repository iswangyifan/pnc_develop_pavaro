#ifndef PLANNING_TEST_SUPPORT_REPLAY_RECORD_H_
#define PLANNING_TEST_SUPPORT_REPLAY_RECORD_H_

#include <cstdint>
#include <string>
#include <vector>

namespace deepway {
namespace planning {
namespace test {

// Planning input messages cut from an ebag by tools/extract_frames.py.
class ReplayRecord {
 public:
  struct Message {
    std::string topic;
    uint64_t t_ns = 0;
    std::string payload;
  };

  bool Load(const std::string& path);

  uint64_t start_ns() const { return start_ns_; }
  uint64_t end_ns() const { return end_ns_; }
  // Sorted by t_ns; messages before start_ns are initial state.
  const std::vector<Message>& messages() const { return messages_; }

 private:
  uint64_t start_ns_ = 0;
  uint64_t end_ns_ = 0;
  std::vector<Message> messages_;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_REPLAY_RECORD_H_
