# 快速搭建 V2 交互预览

[打开隔离版预览](http://127.0.0.1:18290/design/quick-start/index.html) · 本地标签 `pnc-console-quick-start-preview-20261216` · 基线 `f9af87df`

旧入口把场景库、模板、对象和高级配置同时展开。预览先让用户按道路图选场景，再用一个表单同步预览和时间轴。保留原控制台作为专业编排入口，回退只需关闭预览页。

- [原版归档截图](../credibility-fixes-20261216/01-p2-01-invalid-param-blocked.png)
- 浏览器验证覆盖 13 个模板的默认渲染，以及邻车切入的搜索、错误拦截、参数联动、邻道保持、播放、点击事件、刷新恢复和两种交付说明。
- 每模板在当前浏览器保存一份草稿。示意车辆和匝道非等比例地图。无真实运行、录包或自动导入。搜索按模板描述及别名匹配，不解析任意 FMEA。
- 在隔离容器内从 scenario_simulator 目录使用 esbuild 打包模板和运动学模块。更新引擎后需重新打包。

```sh
../../safety_guardian/tools/visualizer/web/node_modules/.bin/esbuild console/quick-engine.ts --bundle --platform=browser --format=iife --global-name=Engine --minify >web/design/quick-start/engine.js
```

![模板选择](quickHome.png)
![邻车切入](quickEdit.png)
![运行引导](quickRun.png)
