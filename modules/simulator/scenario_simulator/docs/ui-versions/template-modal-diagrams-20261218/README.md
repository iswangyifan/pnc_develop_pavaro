# 模板库弹窗示意图升级（13 套俯视道路与轨迹标注图）

- **Tag**：`pnc-console-template-modal-diagrams-20261218`
- **日期**：2026-12-18

## 修改原因

上一版（`pnc-console-scene-manage-cd-20261218`）将 13 套 FMEA 模板迁入宽屏弹窗后，卡片左侧仍沿用原左栏的 24×24 单色线条小图标，在宽屏卡片中对车辆角色、车道关系和运动方向表达不够直观。

## 改造内容

1. **新增 13 套彩色俯视道路示意图组件**（`console/TemplateDiagram.tsx`）：
   - 沿用工作台统一配色体系（蓝=自车、绿=领航车、橙=目标车或锥桶、红=急刹或静止风险），每张卡片顶部以 `320×116` 三车道/匝道俯视图直出对应工况。
   - 明确标出车身角色文字（`自车` / `领航` / `带挂` / `切入` / `邻车` / `侧后` / `急刹` / `汇入` / `前车` / `静止` / `慢车` / `人`）、虚线运动轨迹箭头、锥桶队列、斑马线与图内场景胶囊标签。
2. **弹窗排版与顶部图例**（`console/TemplatePanel.tsx`、`console/templates.css`）：
   - 弹窗加宽至 `min(980px, 95vw)`，卡片改为「上图下文」3 列宽卡（中屏 2 列、窄屏 1 列）。
   - 弹窗标题下方新增 4 色角色图例；「快速搭建」页保持原样未改动，零后端/C++ 改动。

## 验证记录

- 前端构建：`node modules/simulator/scenario_simulator/console/build.mjs` 通过。
- 控制台单测：11/11 纯单测全部通过。
- Playwright Chrome E2E（1440×900，零 HTTP/Console/Page 错误）：确认 13 张 `.template-diagram-svg` 与 4 项图例渲染正常、点选「施工占道借道」可正常生成草稿并自动关闭弹窗。

## 改前 / 改后对比截图

### 改前：24×24 单色线条小图标

![改前单色小图标模板弹窗](./before-modal-icons.png)

### 改后：13 套彩色俯视道路与轨迹标注图 + 顶部图例

![改后整页模板弹窗效果](./after-full-modal.png)

![改后前 9 套模板示意图](./after-modal-diagrams-top.png)

![改后后 4 套模板示意图](./after-modal-diagrams-bottom.png)
