#include "common/indexed_list.h"

#include <string>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class IndexedListTest : public ::testing::Test {
 protected:
  using List = IndexedList<int, std::string>;
};

TEST_F(IndexedListTest, Add_NewIdStoresObjectAndKeepsInsertionOrder) {
  List list;
  *list.Add(3, "c");
  list.Add(1, "a");
  list.Add(2, "b");
  ASSERT_EQ(list.Items().size(), 3u);
  EXPECT_EQ(*list.Items()[0], "c");
  EXPECT_EQ(*list.Items()[2], "b");
  EXPECT_EQ(list.Dict().size(), 3u);
}

TEST_F(IndexedListTest, Add_ExistingId_OverwritesWithoutDuplicating) {
  List list;
  list.Add(1, "a");
  std::string* p = list.Add(1, "z");
  EXPECT_EQ(*p, "z");
  EXPECT_EQ(list.Items().size(), 1u);
  EXPECT_EQ(*list.Find(1), "z");
}

TEST_F(IndexedListTest, Find_MissingIdReturnsNull_ConstAndNonConst) {
  List list;
  list.Add(1, "a");
  const List& clist = list;
  EXPECT_EQ(list.Find(2), nullptr);
  EXPECT_EQ(clist.Find(2), nullptr);
  ASSERT_NE(clist.Find(1), nullptr);
  EXPECT_EQ(*clist.Find(1), "a");
  *list.Find(1) = "changed";
  EXPECT_EQ(*clist.Find(1), "changed");
  EXPECT_EQ(list.mutable_dict()->size(), 1u);
}

TEST_F(IndexedListTest, CopyAndAssign_DeepCopyWithOwnPointers) {
  List src;
  src.Add(1, "a");
  src.Add(2, "b");
  List copy(src);
  List assigned;
  assigned.Add(9, "old");
  assigned = src;
  *src.Find(1) = "mutated";
  EXPECT_EQ(*copy.Find(1), "a");
  EXPECT_EQ(*assigned.Find(1), "a");
  EXPECT_EQ(assigned.Find(9), nullptr);
  EXPECT_EQ(assigned.Items().size(), 2u);
  for (const auto* item : copy.Items()) {
    EXPECT_NE(item, src.Find(1));
    EXPECT_NE(item, src.Find(2));
  }
}

TEST_F(IndexedListTest, ThreadSafeList_BehavesLikePlainList) {
  ThreadSafeIndexedList<int, std::string> list;
  list.Add(1, "a");
  list.Add(1, "b");
  list.Add(2, "c");
  ASSERT_NE(list.Find(1), nullptr);
  EXPECT_EQ(*list.Find(1), "b");
  EXPECT_EQ(list.Find(5), nullptr);
  EXPECT_EQ(list.Items().size(), 2u);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
