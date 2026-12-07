# 第三方组件与参考

本项目源码以 [GPL-3.0](LICENSE) 发布。运行时依赖保留各自许可，由 `uv sync`、`uvx` 或 pip 从 PyPI 安装，不随仓库和安装包分发。

| 组件 | 锁定版本 | 许可 | 用途 |
| --- | --- | --- | --- |
| [mcp](https://github.com/modelcontextprotocol/python-sdk) | 1.30.0 | MIT | MCP 协议与 stdio 传输 |
| [pymavlink](https://github.com/ArduPilot/pymavlink) | 2.4.50 | LGPL-3.0 | MAVLink 编解码、串口/网络连接、DataFlash 日志解析 |
| [pyserial](https://github.com/pyserial/pyserial) | 3.5 | BSD-3-Clause | 串口枚举与读写 |
| [filelock](https://github.com/tox-dev/filelock) | 3.32.7 | MIT | 日志下载的文件锁 |
| [matplotlib](https://matplotlib.org) | 3.11.2 | Matplotlib License（PSF 类） | 日志曲线图和航迹图 |
| numpy、pillow 等 | 见 `uv.lock` | BSD / MIT-CMU 等 | matplotlib 的依赖 |
| [hatchling](https://github.com/pypa/hatch) | 构建时安装 | MIT | 打包 wheel 和 sdist，不进入安装包 |

完整的传递依赖和哈希见 [uv.lock](uv.lock)。

## 运行时读取、不随仓库分发的数据

- **参数说明**：`C:\ProgramData\Mission Planner\*.apm.pdef.xml`，由 Mission Planner 从 ArduPilot 官方下载并缓存，内容来自 [ArduPilot](https://github.com/ArduPilot/ardupilot) 的参数文档（GPL-3.0）。
- **日志字段说明**：`C:\ProgramData\Mission Planner\LogMessages*.xml`，来源同上。
- **SITL 模拟器**：`文档\Mission Planner\sitl\ArduRover.exe`，ArduPilot 固件的 Windows 构建（GPL-3.0），仅测试和演示使用。

## 可选的在线服务

- **OpenStreetMap 底图**：实时监视页的地图默认离线，只画航迹和航线。用户在页面上勾选“在线底图”后，浏览器直接从 `tile.openstreetmap.org` 加载图块，页面标注 “© OpenStreetMap contributors”。地图数据以 [ODbL](https://www.openstreetmap.org/copyright) 授权，图块服务遵守 [OSMF 图块使用政策](https://operations.osmfoundation.org/policies/tiles/)，只适合个人少量使用；本工具不缓存、不预取图块。

## 协议与行为参考

- [MAVLink 参数协议](https://mavlink.io/en/services/parameter.html)、[任务协议](https://mavlink.io/en/services/mission.html)、[MAVFTP](https://mavlink.io/en/services/ftp.html)
- [ArduPilot MAVFTP burst 读取实现](https://github.com/ArduPilot/ardupilot/blob/master/libraries/GCS_MAVLink/GCS_FTP.cpp)
- [Mission Planner](https://github.com/ArduPilot/MissionPlanner) 的 `.param`、`.waypoints`（QGC WPL 110）、`.tlog` 文件格式，以及 Survey (Grid)、Motor Test、罗盘与遥控器校准的交互
- [ArduPilot Rover 文档](https://ardupilot.org/rover/)中电机测试、罗盘校准（含 Large Vehicle MagCal）和遥控器校准的说明

代码为独立编写，没有复制 Mission Planner 的源码或图形资源。本项目与 ArduPilot、Mission Planner 及其作者均无隶属关系。
