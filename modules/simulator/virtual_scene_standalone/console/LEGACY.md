# LEGACY（已废弃）

本目录的 `web8090/` + `server.mjs`（端口 5180）为早期补丁式控制台，**已被仓库真实产品取代**：
- 现用控制台：`modules/simulator/scenario_simulator/console/`（React）+ `sim_virtual_scene.cc`（C++），
  经容器 pnc-synthetic-console-dev 暴露于 http://127.0.0.1:18090/（?panel=virtual-scene）。
- 该真实产品已具备：真实合成闭环、虚拟目标 merge 进 Planning、热应用、整库批跑+执行清单+停止、SG 全套字段编辑。
- 本目录的 `virtual_scene_standalone` 组件 / `vs.sh`  likewise 被 `sim_virtual_scene.cc` 取代。

保留仅作历史参考；FMEA 分析交付物见 `outputs/fmea_feasibility_20261207/`（仍有效）。
