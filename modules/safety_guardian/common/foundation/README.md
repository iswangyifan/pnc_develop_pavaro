# foundation

基础运行框架，放稳定、低频改动的系统支撑代码。

## 当前代码

- `safety_internal.h/.cc`：内部运行状态和配置持有。
- `dependency_injector.h`：共享依赖注入入口。

配置结构和配置加载位于 `common/config/`。

## 负责人边界

- 维护 DependencyInjector、配置加载、内部状态等基础能力。
- 不承载具体的碰撞、风险、动作策略。

## 修改规则

- 这里是公共底座，改动要谨慎。
- 只有当多个负责人都依赖同一基础能力时，才应把能力放到这里。
