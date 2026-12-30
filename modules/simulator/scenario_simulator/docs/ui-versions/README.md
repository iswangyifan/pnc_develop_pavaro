# 控制台界面版本索引

按预览图识别版本。目录名对应**界面代码提交**，不是截图补充提交；每个版本附截图范围与差异说明。

| 代码提交 | 版本 | 预览 |
| --- | --- | --- |
| `pnc-console-simplify-toolbar-20261230` | 专业编排移除当前世界调试菜单和旧批跑轮询，构建时间移入帮助 | [顶栏前后对照与验证](./simplify-toolbar-20261230/README.md) |
| `pnc-console-plntc01-multi-cutin-20261230` | `PLNTC-01-002-01` 多目标 60 s 切入实战搭建反哺：`AFTER/TIME/CIRCLE` 支持叠加相对条件（AND/OR）、多车实跑曲线与触发钉跟随选中目标、可点击多目标核对胶囊、Planning 耗时/发布间隔客观统计与 5 色辨识度对齐 | [实战搭建反哺说明、0/1/2/4 组真实闭环数据与四张实页截图](./plntc01-multi-cutin-20261230/README.md) |
| `pnc-console-scene-check-lane-transition-20261230` · `855835ef4` | 批跑版本核对、多目标和领航动作核对、直道车道渐变 | [截图与复验](./scene-check-lane-transition-20261230/README.md) |
| `pnc-console-event-ux-validity-20261229` · `1c62148c` | 事件编排合体重构（三 Tab、纵向手风琴链、统一首段与后续段 WHEN→DO、单行融合规则、FMEA 预设与语义翻译）+ 画布触发热区 + 非模态试运行、真实 PNC 轨迹/曲线叠画与场景有效性自动核对 | [事件编排改造对比、实跑核对与四张实页截图](./event-ux-validity-20261229/README.md) |
| `pnc-console-relative-trigger-20261227` · `ba33dc83` | 按自车实时状态触发目标和动作段，同帧 AND/OR，可选提前打断 | [用法、截图与真实闭环核对](./relative-trigger-20261227/README.md) |
| `pnc-console-scene-explorer-v3-20261222` | 左栏升级为三级场景库（大类 / 小类·FMEA / 场景 + 全部/最近/收藏 + 拖拽与行内菜单 + 伴生 JSON 持久化中文显示名与目录），保留「场景对象」常驻右栏顶部与宽屏模板弹窗 | [改前改后与六张实页截图](./scene-explorer-v3-20261222/README.md) |
| `pnc-console-template-modal-diagrams-20261218` | 模板库宽屏弹窗示意图升级：新增 13 套俯视三车道/匝道彩色示意图（含车身角色标、轨迹箭头、锥桶/斑马线与顶部 4 色图例），卡片改为上图下文宽卡 | [改前改后与四张实页截图](./template-modal-diagrams-20261218/README.md) |
| `pnc-console-scene-manage-cd-20261218` | 场景管理与左栏布局优化（C+D 组合）：顶栏标题就地改名/改号/转大类、左栏大类旁 `⚙` 管理分类、13 套 FMEA 模板升级为宽屏筛选网格弹窗，左栏单屏零滚动 | [改前改后与六张实页截图](./scene-manage-cd-20261218/README.md) |
| `pnc-console-step3-inline-resize-20261218` | 第 3 步核对卡片改为原地展开微调（不跳出抽屉），默认收窄至 `520px` 并支持左缘拖拽缩放与双击复原 | [改前改后与三张1920宽屏截图](./step3-inline-resize-20261218/README.md) |
| `pnc-console-step3-delivery-slim-20261218` | 第 3 步「配置并运行」瘦身为纯运行与交付（4 张场景核对卡一键跳回第 2 步编辑、去重 11 个表单项、模块开关与录包前置） | [改前改后与两张实页截图](./step3-delivery-slim-20261218/README.md) |
| `pnc-console-outliner-right-dock-20261218` | 方案 A：「场景对象」大纲迁至右栏顶部常驻（支持折叠、独立滚动、角色色点），收起左栏场景库仍全局可点 | [改前改后与三张实页截图](./outliner-right-dock-20261218/README.md) |
| `pnc-console-road-inspector-20261217` | 新增右侧「道路设置」面板（1–6 车道/车宽/直道长度/真实道路限速透传），保留全部 7 真实道路预设，收掉旧假「预览道路参照」 | [改前改后与三张实页截图](./road-inspector-20261217/README.md) |
| `pnc-console-ego-inspector-20261217` | 自车升级为一等可点选对象：右侧直改自车初速/车道/带挂/质量，统一预览车速与运行初速（km/h），第 3 步字段 100% 保留同步 | [改前改后与三张实页截图](./ego-inspector-20261217/README.md) |
| `pnc-console-future-trajectory-v2-20261217` | 未来轨迹可视化升级：主画布方式 2+3 合体（默认地面前进视角、动态流光走廊、事件旗标、悬停同步纵距光标，支持切回自车相对）+ 辅助展开方式 4 规控时空双图 | [版本说明与五张实测截图](./future-trajectory-v2-20261217/README.md) |
| `pnc-console-storyboard-per-action-20261216`（含补齐 `bdaf1fba`） | 故事板无触发动作按动作拆条：专业编排与快速搭建双端逐段显示、视界截断、跨目标 `segment_done` 与 `stopTimeSec` 对齐 | [改前改后、快速搭建与回归截图](./storyboard-per-action-20261216/README.md) |
| `d388abe2`（含 `4b5729d2`） | 右侧目标属性与行为事件对称可折叠区；载入已保存完整用例时自动淘汰旧修订本地草稿 | [改前改后对比与四张截图](./inspector-accordion-20261216/README.md) |
| `3f7adbdc` | 运行记录页批量队列宽屏居中对齐、去双重边框与 4 态交付摘要 1×4 紧凑布局 | [修改原因与宽屏对照截图](./run-center-layout-fix-20261216/README.md) |
| `pnc-console-delivery-ux-20261216` | 快速搭建证据摘要与三通道核对、四态交付中心与交付包导出、时间轴关键跳转及快捷键指南 | [设计说明、真机核对与四张截图](./delivery-ux-20261216/README.md) |
| `pnc-console-quick-run-20261216` | 快速搭建直接运行 PNC、查看进度与下载 ebag | [截图和实测](./quick-run-20261216/README.md) |
| `pnc-console-mode-switch-20261216` | 快速搭建和专业编排同页切换、模板参数传递 | [截图及使用边界](./mode-switch-20261216/README.md) |
| `pnc-console-quick-start-preview-20261216` | 快速搭建独立预览，按场景图选择并联动参数和时间轴 | [预览、边界与截图](./quick-start-20261216/README.md) |
| `pnc-console-credibility-fixes-20261216` | 场景执行可信度专项修复：真实事件触发、核对统一、失效依赖防崩、后轴纵距同口径、错参阻断 | [修复明细、跨模块回归与截图](./credibility-fixes-20261216/README.md) |
| `pnc-console-lead-actions-s04-s05-20261216` | 领航车完整行为编排（加减速/急刹/变道/三触发）与 S04/S05 FMEA 模板（13 模板） | [设计原因、验证与四张截图](./lead-actions-s04-s05-20261216/README.md) |
| `pnc-console-fmea-coverage-align-20261215` | 对齐真实 FMEA：扩充至 11 模板（S03 三态、S06/S07/S08 施工锥桶、S10 挂车侧向）与徽标排序 | [设计原因、验证与四张截图](./fmea-coverage-align-20261215/README.md) |
| `pnc-console-fmea-templates-20261215` | FMEA 场景模板库：新建三入口、8 个参数化模板与画布/时间轴即时联动 | [设计原因、验证与三张截图](./fmea-templates-20261215/README.md) |
| `pnc-console-run-comparison-20261215` | 编排与真值轨迹、引擎事件定位、ebag 目标核对 | [设计原因与对照截图](./run-comparison-20261215/README.md) |
| `pnc-console-lead-actions-20261215` | 领航调速、场景对象、拖动吸附与运行抽样 | [设计原因、验证与截图](./lead-actions-20261215/README.md) |
| `pnc-console-pnc-trial-20261213` | 快速编排与独立 PNC 闭环试运行，支持暂停、事件检查与回看 | [设计原因、收益与截图](./pnc-trial-20261213/README.md) |
| `pnc-console-leader-preview-20261213` | 编队领航车、未来占用跳转、大图和运行道路预设 | [界面与验证范围](./leader-preview-20261213/README.md) |
| `pnc-console-scene-finder-20261213` | 跨分类搜索、车辆与动作编辑联动、简化属性面板 | [改前改后与操作截图](./scene-finder-20261213/README.md) |
| `pnc-console-click-recovery-20261211` | 场景库断连时保留重载入口，恢复点击与真实载入 | [截图与复测范围](./click-recovery-20261211/README.md) |
| `pnc-console-event-icons-20261211` | 恢复原分栏布局，仅精修事件动作图标、预计时刻与参数摘要 | [截图与验证范围](./event-icons-20261211/README.md) |
| `pnc-console-logic-refinement-20261211` | 编排区精修、独立角色容器与可调高度 | [截图与验证](./logic-refinement-20261211/README.md) |
| `pnc-console-record-discovery-20261211` | 运行记录突出来源号及ebag状态，历史队列折叠 | [截图与验证](./record-discovery-20261211/README.md) |
| `pnc-console-event-evidence-20261211` | 事件名称持久化、名称依赖、对照派生与真实ebag留证 | [截图与验证](./event-evidence-20261211/README.md) |
| `pnc-console-event-graph-20261210` | 正式事件编排：紧凑时间轴 + 阶段角色事件，与右侧编辑联动 | [改前改后五张截图与回退 tag](./event-graph-20261210/README.md) |
| `774843b6` | 新手简洁流程：四步入口、常用运行参数、折叠高级能力 | [版本说明与五张截图](./774843b6/README.md) |
| `0052f49d43f266892aebf1f23af47e5d755d532d` | 故事板片段编辑精简、依赖箭头修正、画布止抖；尚未进行新手流程重整 | [版本说明与四张截图](./0052f49d/README.md) |

后续有可回退的 UI 提交时，同步保留整体布局、选中编辑、运行配置等关键状态的实页截图；截图必须来自该版本的构建产物，未构建草稿不混入。截图只记录界面，不表示仿真或算法验收结果。

回退前先保留当前未提交编辑和用户数据。此索引用于识别代码版本，不应直接对整个工作区执行破坏性重置。
