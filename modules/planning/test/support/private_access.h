#ifndef MODULES_PLANNING_TEST_SUPPORT_PRIVATE_ACCESS_H_
#define MODULES_PLANNING_TEST_SUPPORT_PRIVATE_ACCESS_H_

namespace deepway {
namespace planning {
namespace test {

// Explicit instantiation can name a private member. Not `#define private public`.
template <typename Tag, typename Tag::type M>
struct PrivateAccess {
  friend typename Tag::type PrivateGet(Tag) { return M; }
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

// Binds Tag to Class::Member; read it back with PrivateGet(Tag{}).
#define PLANNING_TEST_BIND_PRIVATE(Tag, Class, Member, PtrType) \
  struct Tag {                                                  \
    using type = PtrType;                                       \
    friend type PrivateGet(Tag);                                \
  };                                                            \
  template struct PrivateAccess<Tag, &Class::Member>

#endif  // MODULES_PLANNING_TEST_SUPPORT_PRIVATE_ACCESS_H_
