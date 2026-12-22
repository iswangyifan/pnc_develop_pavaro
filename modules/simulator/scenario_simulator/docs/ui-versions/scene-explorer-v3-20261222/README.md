# 左栏三级场景库升级（大类 / 小类·FMEA / 场景）+ 右栏常驻场景对象

- **Tag**：`pnc-console-scene-explorer-v3-20261222`
- **日期**：2026-12-22
- **参考预览稿**：[scene-explorer-v3-20261222.html](../scene-explorer-v3-20261222.html)

## 修改原因

随着 FMEA 与对照测试场景持续增长，原先的单层「场景大类下拉 + 场景平铺列表」已不足以清晰承载同一 FMEA 编号下的多组对照用例（如 `PLNTC-09-011-02`、`ADT-503-005`），且纯英文 `pb.txt` 标识符不便于日常快速检索。同时需在采纳 v3 三级场景树的同时，保留「场景对象」常驻右栏顶部的设计，避免收起左栏时丢失对象切换与障碍物添加入口，并保证左栏整列高度全给三级树。

## 改造内容

1. **伴生目录持久化模型与接口（零改动 `pb.txt` 与 C++）**：
   - 新增纯逻辑模块 `console/scene-catalog.mjs` 与单元测试 `console/scene-catalog.test.mjs`（覆盖自动初始化、三级目录 CRUD、仅空目录可删防护、移动小类/场景同步底层 `pbCategory`、ID 改号迁移与 JSON 往返）。
   - 在 `console/serve.mjs` 新增 `GET/PUT /api/scene-catalog` 原子持久化接口（写入隔离运行目录下的 `scene-catalog.json`，不触碰 `virtual_scene_library.pb.txt` 格式与 C++ 解析器）。
   - 个人偏好（最近访问、星标收藏）存入 `localStorage`，刷新保留且互不覆盖。
2. **左栏三级场景库组件（`console/SceneExplorer.tsx` + `console/scene-explorer.css`）**：
   - 顶栏提供 `场景库` 计数、一键展开/折叠全部、`＋ 新建与管理` 下拉菜单；支持跨名称/中文显示名/编号/大类/小类实时搜索与 `全部 / 最近 / 收藏` 三视图切换。
   - 三级目录树（`大类 / 小类·FMEA / 场景`）支持拖拽场景至任意大类或小类、各级 `···` 与右键行内菜单、星标收藏、空目录快捷新建以及「仅空目录可删除 / 保留默认收纳小类」防误删保护。
   - 底部固定「从模板库新建（13 套 FMEA）…」宽屏示意图弹窗入口。
3. **顶栏统一信息卡联动与右栏常驻场景对象保留**：
   - 顶栏浅蓝统一卡片实时展示「中文显示名 · #id」与「大类 / 小类 · 来源状态」，点击 `✎ 编辑信息` 可原地改中文显示名、底层 `pb.txt` 英文名、`case id` 及跨 `大类 / 小类` 移动。
   - 「场景对象」（道路 / 自车 / 领航车 / 目标 / 复制撤销重做 / ＋添加障碍物）继续常驻右栏顶部，收起左栏「场景库」仍可完整编排；非工作台独立模式（Safety Guardian）100% 保持原样。

## 验证记录

- 前端构建：`node modules/simulator/scenario_simulator/console/build.mjs` 通过。
- 控制台单测：12/12 全部通过（含新增 `scene-catalog.test.mjs`）。
- Playwright Chrome E2E（1440×900，零 Console / PageError / HTTP >= 400）：验证左栏三级树全高展示（`276px` 宽、列表高度 `511px`）、收起左栏后右栏顶部「场景对象」常驻可见、新建大类/小类与非空删目录防护、中文显示名实时同步与整页刷新持久化、收藏筛选及模板库 13 套示意图弹窗正常联动。

## 改前 / 改后对比截图

### 改前：单层大类下拉 + 平铺场景列表

![改前整体界面](./before-full.png)

### 改后：左栏三级场景树 + 顶栏二级路径编辑 + 右栏常驻场景对象

![改后整体界面（左栏三级树 + 右栏常驻场景对象）](./after-full.png)

![收起左栏场景库后右栏场景对象依然常驻](./after-left-collapsed-right-outliner.png)

![左栏「＋ 新建与管理」菜单](./after-plus-menu.png)

![顶栏统一信息卡就地编辑（含中文显示名与大类/小类选择）](./after-topbar-meta.png)

![场景行「···」菜单与刷新后持久化的中文显示名](./after-scene-menu.png)
