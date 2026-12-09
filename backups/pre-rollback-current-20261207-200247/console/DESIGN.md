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
  measurement:
    fontSize: "11px"
  plot-annotation:
    fontSize: "10px"
rounded:
  marker: "2px"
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

桌面运行监控为顶部页签、运行指标、中部画布与两侧操作面板、底部遥测。页签在“运行监控”与“场景库编辑”之间切换；完整编辑器由 iframe 承载，不复制实现一套字段。

桌面编辑区沿用 SG 三列网格：场景列表（210px）、可伸缩预览、文本栏（400–520px）；文本栏折叠时为 56px。对象编辑区横向并列，内部字段为两列；表单间距与卡片内边距以源码和 frontmatter 为准。

编辑区在 900px 及以下将网格、对象区转为纵向展开，页面允许滚动，预览最小高度为 320px；运行栏在 640px 及以下纵排。390px 目标尺寸采用这一纵向表单模式，长路径可换行，不是将桌面三列等比缩小。运行监控导航在 800px 及以下换行；原运行视图在 1050px 及以下隐藏左栏、1400px 及以下压缩侧栏，不能把编辑页的移动适配等同于运行页全功能移动布局。

## Elevation & Depth

主要依靠白色/浅灰表面与细边线分层，不为运行栏、普通面板新增阴影。运行栏固定在编辑页顶部（sticky，z-index 10）。SG 编辑器自身的浮层仍保留其既有层级与阴影；这里不推广到普通卡片。

## Shapes

轻度圆角用于输入与按钮，中等圆角用于对象卡片与面板。形状由数据分组决定，不采用大胶囊、装饰斜角或新的品牌图形。

## Components

- **页签**：有清晰选中底色、文字与边线变化；连接状态保持文字说明。
- **运行按钮**：实心蓝；未加载、无选择或提交期间禁用，提交中显示文字反馈。成功后说明本次运行与保存持久化的区别。
- **输入与选择**：白底、细边线，保留字段标签；运行监控控件有蓝色 focus-visible；编辑器本地覆盖明确补充按钮 focus-visible，不将其描述为已覆盖全部字段焦点。
- **场景面板**：沿用完整 SG 编辑器及多动作编辑，不用缩水表单替代。
- **自车系工程预览**：仅合成控制台替换绘制视图，SG 原预览保持不变。用浅灰路面、蓝色自车、琥珀/青/紫目标、稳定像素字号、比例尺和坐标刻度；默认近场聚焦，可适应完整动作轨迹。支持目标选中读数、网格/轨迹开关、平移缩放与独立播放条，禁止将编排预览说成真实闭环结果。车体按米制等比绘制，读数与图注保持 11px/10px 像素字号。缩小后车道标注合并为紧凑说明，不移动车道几何。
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
