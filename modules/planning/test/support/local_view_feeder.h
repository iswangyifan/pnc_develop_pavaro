#ifndef PLANNING_TEST_SUPPORT_LOCAL_VIEW_FEEDER_H_
#define PLANNING_TEST_SUPPORT_LOCAL_VIEW_FEEDER_H_

#include <memory>
#include <string>

#include "common/local_view.h"

namespace deepway {
namespace planning {
namespace test {

// Raw bag message -> LocalView. Keep in sync with PlanningNode callbacks
// (interface/ros/planning_node.cc).
class LocalViewFeeder {
 public:
  LocalViewFeeder();

  // Returns false for unknown topic or unparsable payload.
  bool Feed(const std::string& topic, const std::string& payload);

  const LocalView& local_view() const { return local_view_; }
  LocalView* mutable_local_view() { return &local_view_; }

  // PlanningNode::Run clears the paddle trigger one frame after it fires.
  void AfterProcess();

 private:
  template <typename Msg>
  static std::shared_ptr<Msg> Parse(const std::string& payload) {
    auto msg = std::make_shared<Msg>();
    return msg->ParseFromString(payload) ? msg : nullptr;
  }

  LocalView local_view_;
  bool lane_change_by_paddle_flag_ = false;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_LOCAL_VIEW_FEEDER_H_
