<!-- mcp-name: io.github.JACOO-17/missionplanner-mcp -->

<h1 align="center">Mission Planner MCP</h1>

<p align="center">让 AI 助手像 Mission Planner 一样操作 ArduPilot 飞控。</p>

<p align="center"><a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/README.md">English</a> · <strong>简体中文</strong></p>

<p align="center">
  <a href="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml"><img src="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-1E5AA8" alt="GPL-3.0"></a>
  <a href="https://pypi.org/project/missionplanner-mcp/"><img src="https://img.shields.io/pypi/v/missionplanner-mcp?color=3775A9" alt="PyPI"></a>
  <a href="https://www.python.org/downloads/"><img src="https://img.shields.io/badge/Python-3.11%2B-3776AB" alt="Python 3.11+"></a>
  <a href="https://modelcontextprotocol.io"><img src="https://img.shields.io/badge/MCP-stdio-6E56CF" alt="MCP stdio"></a>
</p>

<p align="center"><a href="#快速开始">快速开始</a> · <a href="#工具一览">工具一览</a> · <a href="#使用须知">使用须知</a> · <a href="#开发与测试">开发与测试</a></p>

调参数要在 Mission Planner 的参数表里一个个找，改完还要逐个核对；看日志要打开日志浏览器挑字段画图。Mission Planner MCP 把这些地面站操作做成 [MCP](https://modelcontextprotocol.io) 工具，Claude、Codex 等 AI 助手可以直接通过 MAVLink 连接飞控，用一句话完成：

> 把 CRUISE_SPEED 改成 2，WP_RADIUS 改成 3，读回来核对，再告诉我这两个参数是什么意思。
> 从当前位置往北 50 米、再往东 50 米，然后返航，限速 1.5 m/s，上传。
> 下水前做一次自检，告诉我还有什么不能解锁。
> 前面有障碍，先往北开 30 米，再从第 3 个航点接回航线。
> 下载最新的板载日志，自动诊断一遍，再画出 GPS.Spd、BAT.Volt 和航迹。
> 这片水域按 10 米间距生成测区航线，航速 2 m/s，最后返航，上传。
> 推进器 15% 油门转 2 秒，告诉我是哪个输出通道在动。

截图和下方图片来自 ArduRover SITL 模拟船的实际运行，位于 ArduPilot 的 CMAC 测试场，不含真实载具数据。

## 主要功能

- **飞行数据**：模式、锁定、位置、航速、航向、GPS、电池、航点距离和 EKF 摘要，另有本机实时监视页，地图上显示载具、航迹和航线。数传速率可按数据流或单条消息调整，并可写入飞控。
- **参数**：搜索全参数表；单个或批量写入，逐个回读核对；查看显示名、说明、单位、范围、枚举值和是否需重启。
- **参数文件**：导出、对比、导入 Mission Planner 的 `.param` 文件；导入先预览差异，写入前自动备份，默认跳过传感器 ID 等板卡专属参数。
- **任务规划**：上传、下载航线、围栏和集结点，读回核对；自动补 Home 点和围栏顶点数；兼容 `.waypoints` 文件。
- **测区航线**：类似 Mission Planner 的 Survey (Grid)，按间距和方向在多边形内生成往返航线，从离船最近的角开始，用于测深、声呐扫测和巡检。
- **控制**：切换模式、解锁上锁、重启，或发送任意 MAVLink 命令；失败时附带飞控给出的原因。
- **自检**：让飞控立即运行解锁前检查，列出全部 PreArm 失败原因，并解读传感器健康、GPS、EKF、振动、供电和数传信号。
- **引导控制**：按坐标或「往北 30 米」开到指定点，随时改航速，再从指定航点切回 AUTO 接上航线。
- **调试与校准**：电机测试和舵机输出测试，按飞控回报的输出核对；机载罗盘校准（显示进度和拟合度）、按已知航向的大型载具罗盘校准，以及先预览再写入的遥控器校准。
- **飞控文件**：通过 MAVFTP 浏览、上传、下载、删除 SD 卡文件，Lua 脚本可直接以文本写入，按 CRC32 核对。
- **板载日志**：MAVFTP burst 连续读取，可续传，按飞控端 CRC32 校验。
- **数传日志**：每次实时连接都录成 Mission Planner 格式的 `.tlog`。
- **看日志**：日志概览、字段曲线与统计、日志内参数、曲线图和 GPS 航迹图，支持飞控 `.BIN` 和 `.tlog`；`.tlog` 概览还给出数传丢包率和信号强度。
- **日志诊断**：类似 Mission Planner 的 Auto Analysis，逐项检查振动、罗盘电机干扰、GPS、EKF、电池压降、飞控供电、CPU 和失控保护，给出结论和数值依据。

<p align="center"><img src="https://raw.githubusercontent.com/JACOO-17/missionplanner-mcp/main/docs/track-demo.png" width="420" alt="SITL 模拟船跑完 AUTO 航线后的 GPS 航迹，颜色表示航速，叠加任务航点和模式切换"> <img src="https://raw.githubusercontent.com/JACOO-17/missionplanner-mcp/main/docs/plot-demo.png" width="420" alt="同一份日志的航速、电压、电流和舵机输出曲线"></p>

## 快速开始

需要 Windows 和 [uv](https://docs.astral.sh/uv/)，uv 会自动准备 Python 3.11+。

1. 注册到 AI 客户端。Claude Code：

   ```powershell
   claude mcp add missionplanner -- uvx missionplanner-mcp
   ```

   第一次启动要下载几十 MB 依赖。客户端提示连接超时的话，先在终端运行一次 `uvx missionplanner-mcp`，装完后按 Ctrl+C 退出，再重新连接。

2. 连接飞控。USB 或数传电台说「列出串口，连接 COM3，波特率 57600」；SITL 模拟器说「连接 tcp:127.0.0.1:5762」。
3. 之后直接描述要做的事。涉及解锁、切模式和上传航线时，先让 AI 复述将要执行的操作。

<details>
<summary><strong>Claude Desktop、Codex 和 .mcp.json 配置</strong></summary>

Claude Code 项目级 `.mcp.json`，或 Claude Desktop 的 `%APPDATA%\Claude\claude_desktop_config.json`：

```json
{
  "mcpServers": {
    "missionplanner": {
      "command": "uvx",
      "args": ["missionplanner-mcp"]
    }
  }
}
```

Codex 的 `~/.codex/config.toml`。下载日志单次最长约 25 秒，超时需调大：

```toml
[mcp_servers.missionplanner]
command = "uvx"
args = ["missionplanner-mcp"]
tool_timeout_sec = 90
```

`uvx missionplanner-mcp@0.5.0` 可固定版本；`uv tool install missionplanner-mcp` 可长期安装，之后命令直接写 `missionplanner-mcp`。

</details>

<details>
<summary><strong>从源码运行</strong></summary>

```powershell
git clone https://github.com/JACOO-17/missionplanner-mcp.git
cd missionplanner-mcp
uv sync --locked
claude mcp add missionplanner -- uv --directory C:\path\to\missionplanner-mcp run missionplanner-mcp
```

</details>

## 连接方式

| 场景 | port | 说明 |
| --- | --- | --- |
| USB 或数传电台 | `COM3` | 先用 `list_serial_ports` 查串口。数传通常 57600，USB 通常 115200 |
| 与 Mission Planner 同时使用 | `udpin:127.0.0.1:14551` | 串口同一时间只能被一个程序打开。在 Mission Planner 中开启双向 MAVLink 转发到该端口 |
| SITL、机载 mavlink-router | `tcp:127.0.0.1:5762` | 也可填局域网地址。断线后自动重连，重连后重新同步参数 |

### 没有飞控时

Mission Planner 的 Simulation 页启动过一次 Rover 后，模拟器保存在 `文档\Mission Planner\sitl\ArduRover.exe`。它运行真实的 ArduRover 固件，可以完整体验所有工具：

```powershell
cd "$([Environment]::GetFolderPath('MyDocuments'))\Mission Planner\sitl"; .\ArduRover.exe --model motorboat --home -35.363261,149.165230,584,0 --serial0 udpclient:127.0.0.1:14550
```

`--model rover` 为模拟小车。SITL 的 SERIAL0 断开后进程会退出，所以 SERIAL0 指向 UDP 14550（Mission Planner 可同时连入），本工具连 SERIAL1 的 TCP 5762。

## 工具一览

| 类别 | 工具 |
| --- | --- |
| 连接 | `list_serial_ports` `start_live`（默认录 `.tlog`）`stop_live` |
| 飞行数据 | `get_live_state`（`include_raw` 附原始遥测）`get_live_messages` `set_telemetry_rate` |
| 参数 | `list_parameters` `read_parameter` `refresh_parameters` `describe_parameters` `set_parameter` `set_parameters` |
| 参数文件 | `save_parameter_file` `compare_parameter_file` `apply_parameter_file`（默认仅预览） |
| 任务 | `upload_mission` `download_mission` `clear_mission` `set_current_waypoint` `save_mission_file` `plan_survey` |
| 控制 | `set_mode` `arm_disarm` `reboot_autopilot` `send_command` |
| 自检 | `preflight_check` |
| 调试与校准 | `motor_test` `servo_test` `compass_calibration` `rc_calibration` |
| 引导控制 | `guided_goto` `change_speed` `resume_mission` |
| 飞控文件 | `list_board_files` `download_board_file` `upload_board_file` `delete_board_file` `make_board_dir` |
| 板载日志 | `list_board_logs` `download_board_log` |
| 看日志 | `list_local_logs` `log_overview` `log_series` `log_parameters` `plot_log` `plot_log_track` `diagnose_log` `analyze_log` |

航点用命令名描述，如 `WAYPOINT`、`LOITER_TIME`、`DO_CHANGE_SPEED`、`RETURN_TO_LAUNCH`、`DO_SET_SERVO`；围栏用 `FENCE_POLYGON_VERTEX_INCLUSION`、`FENCE_CIRCLE_INCLUSION`，集结点用 `RALLY_POINT`，其他 `MAV_CMD_*` 同样可用。日志字段写作 `消息.字段`，如 `GPS.Spd`、`RCOU.C3`、`XKF1[0].Roll`；`.tlog` 用 MAVLink 名和原始数值，如 `VFR_HUD.groundspeed`、`GPS_RAW_INT.lat`（单位 degE7）。

参数说明和日志字段说明读取 Mission Planner 缓存在 `C:\ProgramData\Mission Planner\` 的官方文件，按飞控类型和固件版本选择。没有这些文件时参数读写照常，只缺少说明；Lua 脚本创建的参数只返回当前值。

## 使用须知

- 飞控解锁时拒绝写参数；已解锁并在 AUTO 执行任务时拒绝上传航线。读写板载日志需先上锁。
- `arm_disarm` 解锁后电机可能立即响应。台架调试请拆桨或断开动力电源；`force=true` 仅在你明确要求时使用。
- 已解锁时 `guided_goto` 和 `resume_mission` 会让载具立即开动。目标点距当前位置超过 `max_distance_m`（默认 1000 米）时拒绝执行。
- `motor_test` 会真实转动推进器或打舵，油门最大 60%、最长 10 秒，须在上锁状态进行，并要通过飞控的解锁检查。人、缆绳和手要远离桨；多旋翼务必拆桨。
- 校准需先上锁。罗盘校准开始后即使取消，ArduPilot 也要求重启才能解锁。`rc_calibration` 只写入实际拨动过的通道，`apply` 逐个回读核对。
- 凹形测区的航线之间的连接段可能穿出边界，`plan_survey` 会给出提示；执行前在实时页地图上核对航线。
- 读写飞控文件需先上锁。`delete_board_file` 删除后不可恢复，同名上传会直接覆盖。会话被占用时工具会重置 MAVFTP 会话，可能打断地面站同时进行的文件传输。
- 日志诊断的阈值参考 ArduPilot 文档和 Mission Planner。罗盘干扰按磁场强度随电流的变化估算，是下限；准确数值请用 compassmot 测量。
- 不要对本工具开启自动批准，保留客户端在调用工具前的确认。
- ArduPilot 上锁后仍会记录十几秒日志，期间下载会提示等待。建议设置 `LOG_FILE_DSRMROT=1`，上锁即关闭当前日志。
- 57600 波特率数传下载日志约每秒几 KB；大日志建议 USB 直连或复制 SD 卡后用 `log_overview` 分析。

## 数据与隐私

本工具只在本机运行，不访问互联网。实时监视页只监听 `127.0.0.1`，网址带随机令牌。页面地图离线绘制航迹和航线；OpenStreetMap 在线底图默认关闭，在页面上勾选后，浏览器才会向 OpenStreetMap 服务器请求当前区域的图块。导出和下载的文件保存在用户数据目录（Windows 为 `%LOCALAPPDATA%\missionplanner-mcp`，Linux/macOS 为 `~/.local/share/missionplanner-mcp`）：

```text
missionplanner-mcp/            MPMCP_DATA_DIR 可改
├── 00000012-xxxxxxxx.BIN  板载日志，文件名带 CRC32（MPMCP_LOG_DIR 可单独指定）
├── params/                导出的参数和导入前的自动备份
├── files/                 从飞控下载的文件
├── plots/                 曲线图和航迹图
└── tlogs/                 每次实时连接的数传日志（start_live 设 record_tlog=false 可不录）
```

| 环境变量 | 用途 |
| --- | --- |
| `MPMCP_DATA_DIR` | 参数、航点、图片的保存目录 |
| `MPMCP_LOG_DIR` | 板载日志的保存目录 |
| `MPMCP_PARAM_XML` | 指定参数说明文件 |
| `MPMCP_SITL_EXE` | 端到端测试使用的模拟器 |

## 开发与测试

```powershell
uv sync --locked
uv run --locked python -m unittest discover -s tests -v
uv build
```

`test_sitl.py` 会自动启动 ArduRover 船模 SITL，只通过 MCP 工具调用完成全流程：参数与参数文件，数传速率，航线、围栏、集结点和测区航线（并在实时页地图核对），自检，电机和舵机测试，用第二条链路发 RC 覆盖完成遥控器校准，解锁并实际跑 AUTO 航线，中途引导绕行再接回航线，上传 Lua 脚本，下载、分析和诊断日志，两种罗盘校准，重启飞控并确认自动重连、参数重新同步、脚本开始运行，最后分析本次会话录下的 `.tlog`。全程约 4 分钟，找不到模拟器时自动跳过。GitHub Actions 运行其余测试。

测试覆盖范围和尚未验证的场景见 [验证范围](https://github.com/JACOO-17/missionplanner-mcp/blob/main/VALIDATION.md)。目前只在 ArduRover SITL 上完整验证；真实 Pixhawk、数传电台以及 Copter / Plane 尚未实测。

## 致谢与许可

基于 [pymavlink](https://github.com/ArduPilot/pymavlink) 和 [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk)。文件格式与交互参考 [Mission Planner](https://github.com/ArduPilot/MissionPlanner)，代码独立编写。依赖与来源见 [第三方说明](https://github.com/JACOO-17/missionplanner-mcp/blob/main/THIRD_PARTY.md)。

源码采用 [GPL-3.0](https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE)。本项目与 ArduPilot、Mission Planner 无隶属关系。
