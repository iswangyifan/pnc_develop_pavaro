# pnc

## 1 编译

### x86

* 进入docker环境，`./dev_into_x86.sh`
* 修改`version.json`，把各模块版本号与发版集成表格中的版本号对齐；连接VPN,准备拉取依赖
* 下载依赖项，`./download_deps.sh`
* 编译，`./build.sh -qpa`

### arm

* 进入docker环境，`./dev_into_cross.sh`
* 修改`version.json`，把各模块版本号与发版集成表格中的版本号对齐；连接VPN,准备拉取依赖
* 下载依赖项，`./download_deps.sh -J`
* 编译，`./build.sh -Jqpa`

## 2 logsim 用法

| 选项               | 说明               |
| ------------------ | ------------------ |
| `-b <ebag_path>` | 指定 ebag 文件路径 |
| `-s <second>`    | 从某秒开始播包     |
| `-p`             | 启用 planning 模块 |
| `-c`             | 启用 control 模块  |
| `-safe`          | 启用 safety 模块   |
| `-d`             | 启用planning绘图   |

进行logsim仿真之前需要进行编译，并安装第三方库，如下

* 运行 `./pnc_build_x86.sh`
* `output/acu-linux-x86_64/pnc/bin/`下会出现pavaro相关文件

如果ebag有多个，需要合并ebag包，如下

* `./merge_ebag.sh -b bag/3382/L4-14607/`
* 会在 `L4-14607`下面生成 `merged.ebag`

logsim会同时启动pavaro_bridge和rviz2，如下

* 播包，`./logsim.sh -b bag/a.ebag`
* 从30秒开始播包，`./logsim.sh -b bag/a.ebag -s 30`
* 规划仿真，`./logsim.sh -b bag/a.ebag -p`
* 控制仿真，`./logsim.sh -b bag/a.ebag -c`
* 安全仿真，`./logsim.sh -b bag/a.ebag -safe`
* planning绘图，`./logsim.sh -b bag/a.ebag -d`

logsim保留了pavaro播包的相关操作

* 空格，暂停和继续播放

在播包的同时，可另开一个终端查看topic

* `./cli_logsim.sh`

## 3 ros2 命令用法

若想使用ros2的相关操作，需要加载ros2环境

* `source ros_set_up.bash`
* `ros2 topic list`

需要使用plotjugglar，需要将ebag转换成ros2bag

* pnc目录下需要有软件组的 `ros2bag2ebag`
* `./ebag_convert_ros2bag.sh -b bag/0514/L4-15674/merged.ebag`
* `source debug_tool_new/setup.bash`
* `plotjuggler`
