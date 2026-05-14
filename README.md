# pnc

## 1 编译

### x86

* 进入docker环境，`./dev_into_x86.sh`
* 下载依赖项，`./download_deps.sh`
* 编译，`./build.sh -qpa`

### arm

* 进入docker环境，`./dev_into_cross.sh`
* 下载依赖项，`./download_deps.sh -J`
* 编译，`./build.sh -Jqpa`

## 2 logsim 用法

| 选项               | 说明                                                                                  |
| ------------------ | ------------------------------------------------------------------------------------- |
| `-b <ebag_path>` | 指定 ebag 文件路径，写入配置文件 `simulator_play_ebag.config` 的 `ebag_name` 字段 |
| `-p`             | 启用 planning 模块                                                                    |
| `-c`             | 启用 control 模块                                                                     |
| `-s`             | 启用 safety 模块                                                                      |

**示例**

* 播包，`/logsim.sh -b bag/a.ebag`
* 规划仿真，`/logsim.sh -b bag/a.ebag -p`
* 控制仿真，`/logsim.sh -b bag/a.ebag -c`
* 安全仿真，`/logsim.sh -b bag/a.ebag -s`
