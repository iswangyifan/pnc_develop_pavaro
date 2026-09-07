# common/primary_driver

主驾模型聚合入口。由 Context 的 `PrimaryDriverModelTask` 填写，见
[设计文档-SafetyGuardian-Context.md](../../../docs/safety_guardian/设计文档-SafetyGuardian-Context.md)。

`PrimaryDriverModel` 用来记录主功能驾驶行为，不负责判断风险，也不负责输出安全纠错动作。

它当前包含三类行为：

```text
planning behavior
control behavior
platoon behavior
```

它回答：

```text
主功能当前规划了什么轨迹
主功能当前处于什么场景/阶段/模式
主功能控制输出了什么制动、转向、加速度
主功能编队/跟车目标是什么
```

它不回答：

```text
主功能行为是否危险
副驾是否应该刹车
副驾是否应该避让
最终 GuardianOutput 是什么
```

后续风险模块可以基于它判断“主驾行为风险”，但风险结论仍应写入 `RiskLedger`。
