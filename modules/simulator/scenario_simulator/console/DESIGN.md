---
name: PNC 合成闭环控制台
description: 沿用 SG 视觉语言的工程工作台
colors:
  primary: "#2563eb"
  canvas: "#eef2f6"
  surface: "#fff"
  text: "#172033"
  muted: "#475467"
  metadata: "#667085"
  floating-line: "#cfd8e6"
  line: "#d6dce5"
  control-line: "#c9d2df"
  editor-line: "#d0d5dd"
  card-line: "#e4e7ec"
  subtle-surface: "#f8fafc"
  selected: "#eff4ff"
  selected-text: "#1d4ed8"
  danger: "#b42318"
  warning: "#9a6700"
  success: "#157347"
typography:
  title:
    fontSize: "20px"
  navigation:
    fontSize: "17px"
  body:
    fontFamily: 'Inter, ui-sans-serif, system-ui, -apple-system, "Segoe UI", "PingFang SC", sans-serif'
    fontSize: "13px"
    lineHeight: 1.5
  runbar-title:
    fontSize: "14px"
  label:
    fontSize: "12px"
  annotation:
    fontSize: "10px"
  compact:
    fontSize: "11px"
rounded:
  floating: "7px"
  control: "6px"
  object: "8px"
  panel: "10px"
spacing:
  field: "4px"
  compact: "8px"
  panel: "12px"
  section: "16px"
components:
  button-primary:
    backgroundColor: "{colors.primary}"
    textColor: "{colors.surface}"
    rounded: "{rounded.control}"
    padding: "8px 14px"
  tab-selected:
    backgroundColor: "{colors.selected}"
    textColor: "{colors.selected-text}"
    rounded: "{rounded.control}"
    padding: "7px 14px"
  editor-input:
    backgroundColor: "{colors.surface}"
    rounded: "{rounded.control}"
    padding: "6px 8px"
  editor-panel:
    backgroundColor: "{colors.surface}"
    rounded: "{rounded.panel}"
    padding: "12px"
---

# Design System: PNC 合成闭环控制台

## Overview

**Creative North Star: "SG 工程工作台的连续扩展"**

沿用 SG 回放页既有的浅色工程工作台：冷灰背景、白色面板、深色文字和克制的蓝色操作强调。保持信息密度与参数可读性，不创建新的品牌身份。

这是既有视觉系统的源码提取记录，不是新品牌提案。范围仅为本控制台；产品约束见 [PRODUCT.md](./PRODUCT.md)。独立视觉 review 的交接结论为 **ship**；本记录阶段只做源码提取和文档结构校验，不据此宣称全部功能、浏览器或尺寸均已验证。

**Key Characteristics:**

- 浅色、低装饰、边线分区
- 运行监控与场景库编辑共用视觉语言
- 桌面并列工作区，窄屏编辑纵向展开

## Colors

### Primary

操作蓝用于主要运行按钮、焦点轮廓、选中辅助状态。语义状态沿用成功绿、告警褐、危险红；不能用状态色替代文字说明。

### Neutral

冷灰画布承载白色操作面板，正文与次级说明分层。运行监控采用主边线与控件边线；复用编辑器保留自身的输入边线、卡片边线和浅灰底，不强行统一为一个色值。frontmatter 是本记录的数值层。

## Typography

运行监控使用 Inter 加系统中文回退，不打包新字体；是否显示 Inter 取决于本机字体可用性。iframe 编辑器继承 SG 样式中的 Inter / ui-sans-serif / system-ui / -apple-system / BlinkMacSystemFont / Segoe UI / sans-serif 回退栈；不应误写为两个运行上下文完全相同。

运行监控正文沿用原样式的字号与行高；页签标题、编辑器标题、运行栏标题和字段标签使用 frontmatter 中已提取的层级，不增加展示型字体。编辑器一般正文未显式统一为运行监控的正文尺寸；数值与文本编辑区域保留 SG 自身的等宽字体规则。

## Layout

桌面运行监控为顶部页签、紧凑运行指标、中央主画布、两侧环境/检查器、底部真实车速/加速度及历史帧时间条。详细遥测为按需展开区，不长期占据画布。左侧默认 220px、右侧 290px；两侧可独立收起。运行画布沿用真实数据链和原有控制操作，增加浅色网格、状态浮层、目标列表、缩放与测距。

桌面编辑区为场景列表/道路参照（220px）、可伸缩场景画布、选中目标检查器（320px）；下方为多目标动作时间轴。选中目标后仅展示其完整属性与动作，不改变原对象 index。场景文本与批跑进度按需打开为浮层。场景库和属性可收起，让出画布空间。

850px 及以下，编辑页按场景列表、主画布与时间轴、目标属性纵向访问，画布与时间轴总高至少 560px。属性面板禁止 flex-wrap 造成横向包列。运行页侧栏改为互斥抽屉、默认收起，确保中央画布保留完整宽度；通过「环境」「检查器」访问。390px 截图与实际交互已核对，但不宣称覆盖所有设备。

## Elevation & Depth

2026-12-08 操作整合：外层导航只保留场景搭建、运行监控、运行记录。运行工具和面板开关回到运行栏；快速单例/批跑收进「临时调试」。完整用例是编辑区主入口，宽屏配置和预览并排、收起不可编辑的参考/对象侧栏，1100px 以下专注显示配置。记录页复用外层工作台，不在 iframe 内嵌套另一个控制台；切换记录不卸载编辑页。

主要依靠白色/浅灰表面与细边线分层，不为运行栏、普通面板新增阴影。运行栏固定在编辑页顶部（sticky，z-index 10）。SG 编辑器自身的浮层仍保留其既有层级与阴影；这里不推广到普通卡片。

## Shapes

轻度圆角用于输入与按钮，中等圆角用于对象卡片与面板。形状由数据分组决定，不采用大胶囊、装饰斜角或新的品牌图形。

## Components

- **页签**：有清晰选中底色、文字与边线变化；连接状态保持文字说明。
- **运行按钮**：实心蓝；未加载、无选择或提交期间禁用，提交中显示文字反馈。成功后说明本次运行与保存持久化的区别。
- **输入与选择**：白底、细边线，保留字段标签；运行监控控件有蓝色 focus-visible；编辑器本地覆盖明确补充按钮 focus-visible，不将其描述为已覆盖全部字段焦点。
- **场景面板**：沿用完整 SG 编辑器及多动作编辑，不用缩水表单替代。
- **主视图**：浅色网格、等比轮廓与方向、配置/规划轨迹分层；选中对象以对应目标色高亮。信息浮层采用 7px 圆角与细边线，避免卡片覆盖场景主体。
- **时间分析**：编辑区每目标一行动作段，点击同时定位时间与属性；运行区仅绘制真实 API 样本。历史模式明确显示只读，不能用回看画面操纵正在运行的仿真。曲线 viewBox 使用实际像素宽度，避免把文本横向拉伸。
- **运行提示**：明确预览速度和路面仅供参考，实际运行使用真实闭环自车状态和路网。
- **批跑进度**：紧邻运行按钮，主按钮为「一键运行整库」，单例按钮降为白底次操作；停止使用现有危险色。清单用原有边线、等宽数字对齐和浅蓝当前行，窄屏按钮纵排；完成数只表示执行结束，不是算法 PASS。

提取来源：[运行页视觉覆盖](../web/sg-console.css)、[运行页基础布局](../web/sim.css)、[控制台入口](../web/index.html)、[编辑页覆盖](./style.css)、[编辑页入口](./main.tsx)、[SG 共享样式](../../../safety_guardian/tools/visualizer/web/src/styles.css)。sidecar 中演示片段是静态样式示例，不承担运行或持久化行为。

## Do's and Don'ts

### Do:

- Do 沿用 SG 既有浅色、字体与控件语汇。
- Do 用明确的页签选中态和文字状态反馈表达当前工作区与运行结果。
- Do 保留编辑预览与真实闭环的区别提示；窄屏优先保持字段可读和纵向访问。

### Don't:

- Don’t 为本控制台另建品牌、装饰性大标题或全新调色板。
- Don’t 将编辑预览画面描述成真实闭环运行结果。
- Don’t 因本地适配而修改父项目或 SG 共用设计文件。

## 2026-12-10 新手任务流程

默认使用简洁模式，顶栏保留「下一步：配置并运行」，并提供选择场景、编排动作、配置运行、查看结果四个入口。「高级工具」恢复当前世界快速调试，不与独立运行并列竞争。
场景管理和预览道路参照按需展开；运行配置默认展示道路、自车初速、运行时长与 ebag，更多环境、备注说明及载入/导入导出/批量队列通过折叠区访问。不会删除原能力或自动改写场景数据。
运行明确使用当前编辑稿快照，无需先保存；保存用例快照与保存磁盘场景库仍为不同的持久化操作。提交成功后沿用自动定位运行记录的链路。界面版本图片索引见 [版本索引](../docs/ui-versions/README.md)。

## 2026-12-10 时间概览与事件编排

底部编辑区保留一条紧凑的预计时间泳道，支持展开、缩放、定位及原有拖动操作；下方改为场景初态、单阶段角色事件和预览结束节点。每个角色的动作纵向排列，事件显示触发说明和预计时刻，与右侧表单共用场景数据与选中状态。未触发动作仍可编辑，不把推算失败解释为没有事件。多阶段执行未新增，真实任务停止和算法评价语义不变。回退 tag 和实页截图见 [事件编排版](../docs/ui-versions/event-graph-20261210/README.md)。

## 2026-12-11 编排区比例精修

参考用户提供的Drawtonomy LOGIC截图组织比例，但不复制源码、图标或配色；保持SG中文工程工作台风格。工具栏、紧凑时间条固定，下方独立滚动的角色容器横排、事件纵排；上沿分隔条支持拖动和键盘调高。仅使用既有单阶段执行模型，不添加假多阶段入口。截图和回退tag见[本版索引](../docs/ui-versions/logic-refinement-20261211/README.md)。
