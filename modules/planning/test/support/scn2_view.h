#ifndef PLANNING_TEST_SUPPORT_SCN2_VIEW_H_
#define PLANNING_TEST_SUPPORT_SCN2_VIEW_H_

#include <string>

#include "common/local_view.h"

namespace deepway {
namespace planning {
namespace test {

// Feeds a replay record up to one 0.1 s frame and deep-copies that LocalView.
// Does not run Planning::Process.
class Scn2View {
 public:
  static bool Capture(const std::string& record, int frame, LocalView* out);
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_SUPPORT_SCN2_VIEW_H_
