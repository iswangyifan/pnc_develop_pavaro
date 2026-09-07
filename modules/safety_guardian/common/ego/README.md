# common/ego

自车模型聚合入口。由 Context 的 `WorldModelTask` / `PrimaryDriverModelTask` / `EgoSafetyEnvelopeTask` 填写，见
[设计文档-SafetyGuardian-Context.md](../../../docs/safety_guardian/设计文档-SafetyGuardian-Context.md)。

`EgoModel` 用来把一帧内与自车直接相关的数据组织到一起：

- `state`：自车定位/运动状态，对应 `EgoState`。`world_*` 来自 localization，给自车/前车历史轨迹；`loc_*` 是车体原点 `(0,0,heading 0)`，给几何、区域图、障碍物相对量。速度/加速度仍在 `state` / `chassis`。
- `chassis`：底盘和执行器状态，对应 `ChassisState`。
- `capability_limits`：当前帧自车能力边界，对应 `EgoCapabilityLimits`。
- `dynamic_envelope`：自车未来占用、动态包络和 stop corridor。

## 边界

`EgoModel` 是自车事实与派生能力的聚合，不负责判断风险，也不负责选择动作。

它可以回答：

```text
当前自车状态是什么
当前底盘状态是什么
当前自车能刹多少、能转多少
当前自车未来占用空间是什么
```

它不回答：

```text
当前是否危险
是否应该刹车
是否应该避让
最终输出什么动作
```

`Frame` 仍保留 `ego_capability_limits()` 和 `safety_envelope()` 兼容访问口；新代码应优先从 `Frame::ego_model()` 读取，并使用 `HasState()`、`HasChassis()`、`CapabilityLimitsOr()`、`SpeedMpsOr()` 等查询方法。
