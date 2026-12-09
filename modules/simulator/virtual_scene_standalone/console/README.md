# 虚拟场景控制台（独立服务 + virtual-scene 面板）

前端直接采用 SG visualizer 的 **virtual-scene 面板**（standalone 构建产物，已拷入 `webapp/`），
由本目录的 **独立 node 服务**（`server.mjs`）托管 + 提供场景库读写接口。
**不依赖 SG 运行时 / SG visualizer dev server**；库文件指向 `virtual_scene_standalone` 组件。

## 启动（一条命令）
```bash
cd modules/simulator/virtual_scene_standalone/console
npm run dev          # = node server.mjs
```
打开 **http://127.0.0.1:5180/?panel=virtual-scene**

后台常驻：`setsid nohup node server.mjs > /tmp/vs_console.log 2>&1 < /dev/null &`
（curl 测试加 `--noproxy '*'`，环境 HTTP 代理会干扰 localhost。）

## 界面
即 sg_replay 的 virtual-scene 面板：场景大类/case 管理、道路俯视预览（播放/复位/自车速/时间轴）、
添加障碍物、目标感知属性（type/sub_type/尺寸/fusion_state）、运动与动作编辑、`保存 pb.txt`/`重载 pb.txt`。

## 与组件联动
- `保存 pb.txt` → POST /virtual-scene-library → 写入 `../conf/virtual_scene_library.pb.txt`。
- `vs.sh` 默认 `VIRTUAL_SCENE_LIBRARY` 指向同一文件 → 重启 `./vs.sh` 组件即加载新库。
- 组件 Init 时加载库，保存后需重启；热加载为后续增量。

## 配置
- `VS_CONSOLE_LIBRARY`：库文件路径（默认 ../conf/virtual_scene_library.pb.txt）。
- `VS_CONSOLE_PORT`：端口（默认 5180）。

## 结构
- server.mjs：node http 服务（静态托管 webapp/ + /virtual-scene-library[-path] 读写）。
- webapp/：SG visualizer standalone 构建产物（index.html + assets/）。更新前端时重新
  `npm run build:standalone`（在 visualizer/web）后拷贝覆盖 webapp/。
- src/ + vite.config.ts：早期自研 vanilla 版（已被面板版取代，保留备查）。

## 后续优化方向
- 热加载（保存后组件不重启生效）。
- 合并进 Planning（虚拟目标真正作用到 Planning）。
- 面板与组件库的双向实时同步、0/1/2/4 组批量。
