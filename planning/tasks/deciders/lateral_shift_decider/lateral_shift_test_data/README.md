# PNC Project
以`DemoTask`为举例说明`planning`和`control`中的`task`单元测试的方法。

  例如为`planning`中`PathDecider`做单元测试，在`pnc/planning/tasks/deciders/path_decider`中建立`path_decider_test.cc`文件。
  在`path_decider_test.cc`文件中，将`demo_test.cc`文件行23～157代码复制到`path_decider_test.cc`。
  在`path_decider_test.cc`文件中，将`DemoTaskTest`替换为`PathDeciderTest`。
  替换文件会生成`Frame`中的数据，但是没有被测试`task`前的`task`生成的数据，因此，当需要其他数据时，在`virtual void SetUp()`函数中增加，并通过`reference_line_info`的`set`接口设置。
  例如，`StGraphDecider`需要规划路径，则需要手动增加`PathData`数据。

  参照`TEST_F(DemoTaskTest, Process)`编写测试程序，gtest中`EXPECT_TRUE`，`EXPECT_NEAR`等测试能力有限，可以通过log来测试。