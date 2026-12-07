<!-- mcp-name: io.github.JACOO-17/missionplanner-mcp -->

<h1 align="center">Mission Planner MCP</h1>

<p align="center">Let AI assistants operate ArduPilot autopilots the way Mission Planner does.</p>

<p align="center"><strong>English</strong> · <a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/README.zh-CN.md">简体中文</a></p>

<p align="center">
  <a href="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml"><img src="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-1E5AA8" alt="GPL-3.0"></a>
  <a href="https://pypi.org/project/missionplanner-mcp/"><img src="https://img.shields.io/pypi/v/missionplanner-mcp?color=3775A9" alt="PyPI"></a>
  <a href="https://www.python.org/downloads/"><img src="https://img.shields.io/badge/Python-3.11%2B-3776AB" alt="Python 3.11+"></a>
  <a href="https://modelcontextprotocol.io"><img src="https://img.shields.io/badge/MCP-stdio-6E56CF" alt="MCP stdio"></a>
</p>

<p align="center"><a href="#quick-start">Quick start</a> · <a href="#tools">Tools</a> · <a href="#safety-notes">Safety notes</a> · <a href="#development-and-tests">Development</a></p>

Tuning means hunting through Mission Planner's parameter list and checking each change; reviewing a flight means opening the log browser and picking fields to plot. Mission Planner MCP exposes those ground-station tasks as [MCP](https://modelcontextprotocol.io) tools, so assistants such as Claude or Codex can talk MAVLink to the autopilot and do them from one sentence:

> Set CRUISE_SPEED to 2 and WP_RADIUS to 3, read them back, and explain what both do.
> From here go 50 m north, then 50 m east, then return home at 1.5 m/s. Upload it.
> Run a preflight check and tell me what still blocks arming.
> There is an obstacle ahead: go 30 m north, then rejoin the mission at waypoint 3.
> Download the newest onboard log, diagnose it, then plot GPS.Spd, BAT.Volt and the track.
> Cover this pond with survey lines 10 m apart at 2 m/s, return home at the end, and upload it.
> Spin the thruster at 15 % for two seconds and tell me which output moved.

The screenshot and plots come from a real ArduRover SITL motorboat run at ArduPilot's CMAC test site. They contain no real vehicle data. The tool descriptions returned to the assistant are written in Chinese; assistants handle them fine in English conversations.

## Features

- **Flight data**: mode, arming, position, speed, heading, GPS, battery, waypoint distance and EKF summary, plus a local live monitor page with a map of the vehicle, its track and the mission. Telemetry rates can be raised or lowered per stream or per message and saved to the autopilot.
- **Parameters**: search the full table; write one or many and read each back; show display name, description, units, range, enum values and reboot requirement.
- **Parameter files**: export, compare and import Mission Planner `.param` files. Import previews the diff first, backs up before writing and skips board-specific values such as sensor IDs.
- **Mission planning**: upload and download missions, fences and rally points with read-back; Home and fence vertex counts are filled in; `.waypoints` files are supported.
- **Survey grid**: like Mission Planner's Survey (Grid), covers a polygon with back-and-forth lines at a set spacing and angle, starting from the corner nearest the vehicle, for depth surveys, sonar sweeps and inspections.
- **Control**: change mode, arm and disarm, reboot, or send any MAVLink command. Failures include the autopilot's own reason.
- **Preflight check**: make the autopilot run its arming checks now, list every PreArm failure, and read out sensor health, GPS, EKF, vibration, power and telemetry radio signal.
- **Guided control**: go to coordinates or "30 m north", change speed on the fly, then switch back to AUTO at a chosen waypoint.
- **Setup and calibration**: motor test and servo output test, checked against the outputs the autopilot reports; onboard compass calibration with progress and fitness, large-vehicle compass calibration from one known heading, and RC calibration with a preview before writing.
- **Onboard files**: browse, upload, download and delete SD card files over MAVFTP. Lua scripts can be written straight from text; every transfer is checked by CRC32.
- **Onboard logs**: MAVFTP burst download with resume and a CRC32 check against the autopilot.
- **Telemetry logs**: every live session is recorded as a Mission Planner-style `.tlog`.
- **Log review**: overview, field series with statistics, logged parameters, line plots and GPS track maps, for onboard `.BIN` logs and `.tlog` files; `.tlog` overviews add link packet loss and radio signal.
- **Log diagnosis**: like Mission Planner's Auto Analysis, checks vibration, compass motor interference, GPS, EKF, battery sag, board power, CPU and failsafes, with a verdict and the numbers behind it.

<p align="center"><img src="https://raw.githubusercontent.com/JACOO-17/missionplanner-mcp/main/docs/track-demo.png" width="420" alt="GPS track of the SITL motorboat after an AUTO mission, coloured by speed with waypoints and mode changes"> <img src="https://raw.githubusercontent.com/JACOO-17/missionplanner-mcp/main/docs/plot-demo.png" width="420" alt="Speed, voltage, current and servo output from the same log"></p>

## Quick start

Requires Windows and [uv](https://docs.astral.sh/uv/); uv provides Python 3.11+ itself.

1. Register it with your MCP client. Claude Code:

   ```powershell
   claude mcp add missionplanner -- uvx missionplanner-mcp
   ```

   The first start downloads a few tens of MB of dependencies. If your client reports a connection timeout, run `uvx missionplanner-mcp` once in a terminal, press Ctrl+C when it has installed, and reconnect.

2. Connect: "list serial ports and connect to COM3 at 57600" for USB or a telemetry radio, or "connect to tcp:127.0.0.1:5762" for SITL.
3. Describe what you want. Before arming, mode changes or mission uploads, ask the assistant to restate what it is about to do.

<details>
<summary><strong>Claude Desktop, Codex and .mcp.json</strong></summary>

Project `.mcp.json` for Claude Code, or `%APPDATA%\Claude\claude_desktop_config.json` for Claude Desktop:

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

Codex `~/.codex/config.toml`. One log download call can take about 25 s, so raise the timeout:

```toml
[mcp_servers.missionplanner]
command = "uvx"
args = ["missionplanner-mcp"]
tool_timeout_sec = 90
```

Use `uvx missionplanner-mcp@0.5.0` to pin a version, or `uv tool install missionplanner-mcp` to install it permanently and use `missionplanner-mcp` as the command.

</details>

<details>
<summary><strong>Run from source</strong></summary>

```powershell
git clone https://github.com/JACOO-17/missionplanner-mcp.git
cd missionplanner-mcp
uv sync --locked
claude mcp add missionplanner -- uv --directory C:\path\to\missionplanner-mcp run missionplanner-mcp
```

</details>

## Connections

| Situation | port | Notes |
| --- | --- | --- |
| USB or telemetry radio | `COM3` | Use `list_serial_ports` first. Radios are usually 57600, USB 115200 |
| Alongside Mission Planner | `udpin:127.0.0.1:14551` | A serial port can be opened by one program only. Enable two-way MAVLink forwarding to this port in Mission Planner |
| SITL, onboard mavlink-router | `tcp:127.0.0.1:5762` | LAN addresses work too. Reconnects automatically and resyncs parameters |

### No autopilot at hand

After you start a Rover once from Mission Planner's Simulation tab, the simulator lives at `Documents\Mission Planner\sitl\ArduRover.exe`. It runs real ArduRover firmware, so every tool works against it:

```powershell
cd "$([Environment]::GetFolderPath('MyDocuments'))\Mission Planner\sitl"; .\ArduRover.exe --model motorboat --home -35.363261,149.165230,584,0 --serial0 udpclient:127.0.0.1:14550
```

Use `--model rover` for a ground rover. SITL exits when SERIAL0 disconnects, so SERIAL0 points at UDP 14550 (Mission Planner can join there) and this tool uses SERIAL1 on TCP 5762.

## Tools

| Area | Tools |
| --- | --- |
| Connection | `list_serial_ports` `start_live` (records a `.tlog` by default) `stop_live` |
| Flight data | `get_live_state` (`include_raw` for raw telemetry) `get_live_messages` `set_telemetry_rate` |
| Parameters | `list_parameters` `read_parameter` `refresh_parameters` `describe_parameters` `set_parameter` `set_parameters` |
| Parameter files | `save_parameter_file` `compare_parameter_file` `apply_parameter_file` (preview by default) |
| Missions | `upload_mission` `download_mission` `clear_mission` `set_current_waypoint` `save_mission_file` `plan_survey` |
| Control | `set_mode` `arm_disarm` `reboot_autopilot` `send_command` |
| Preflight | `preflight_check` |
| Setup | `motor_test` `servo_test` `compass_calibration` `rc_calibration` |
| Guided control | `guided_goto` `change_speed` `resume_mission` |
| Onboard files | `list_board_files` `download_board_file` `upload_board_file` `delete_board_file` `make_board_dir` |
| Onboard logs | `list_board_logs` `download_board_log` |
| Log review | `list_local_logs` `log_overview` `log_series` `log_parameters` `plot_log` `plot_log_track` `diagnose_log` `analyze_log` |

Mission items use command names such as `WAYPOINT`, `LOITER_TIME`, `DO_CHANGE_SPEED`, `RETURN_TO_LAUNCH` and `DO_SET_SERVO`; fences use `FENCE_POLYGON_VERTEX_INCLUSION` and `FENCE_CIRCLE_INCLUSION`, rally points `RALLY_POINT`; any other `MAV_CMD_*` works too. Log fields are written `MESSAGE.Field`, e.g. `GPS.Spd`, `RCOU.C3`, `XKF1[0].Roll`; in a `.tlog` they are MAVLink names with raw values, e.g. `VFR_HUD.groundspeed`, `GPS_RAW_INT.lat` (degE7).

Parameter and log-field documentation is read from the official files Mission Planner caches in `C:\ProgramData\Mission Planner\`, matched to the vehicle type and firmware version. Without them, parameters still read and write, just without descriptions. Parameters created by Lua scripts return their current value only.

## Safety notes

- Parameter writes are refused while armed; mission uploads are refused while armed in AUTO. Onboard log access requires the vehicle to be disarmed.
- Motors may respond as soon as `arm_disarm` arms. Remove propellers or disconnect motor power on the bench. Use `force=true` only when you explicitly ask for it.
- When armed, `guided_goto` and `resume_mission` set the vehicle moving at once. Targets farther than `max_distance_m` (default 1000 m) are refused.
- `motor_test` really spins the thruster or moves the rudder, up to 60 % for at most 10 s; it requires the vehicle to be disarmed and passes the autopilot's arming checks. Keep people, lines and hands clear of the propeller; remove propellers on multicopters.
- Calibrations require the vehicle to be disarmed. After a compass calibration, even a cancelled one, ArduPilot asks for a reboot before it will arm. `rc_calibration` only writes channels you actually moved, and `apply` reads every value back.
- `plan_survey` connects the lines of a concave polygon with legs that can leave the area; it says so. Check the route on the live map before running it.
- File access requires the vehicle to be disarmed. `delete_board_file` cannot be undone, and uploading to an existing name overwrites it. If a session is busy the tool resets MAVFTP sessions, which can interrupt a ground station's transfer in progress.
- Diagnosis thresholds follow the ArduPilot docs and Mission Planner. Compass interference is estimated from how field strength changes with current, so it is a lower bound; measure it with compassmot for an exact figure.
- Keep your client's per-call confirmation for this server; do not auto-approve it.
- ArduPilot keeps logging for some seconds after disarming, and downloads during that time ask you to wait. Setting `LOG_FILE_DSRMROT=1` closes the log on disarm.
- A 57600-baud radio downloads logs at a few KB/s. For large logs use USB or copy the SD card and run `log_overview` on the file.

## Data and privacy

Everything runs locally and nothing contacts the internet. The live monitor listens on `127.0.0.1` only, behind a random URL token. Its map draws the track and mission offline; the optional OpenStreetMap base map is off until you tick it on the page, and then your browser requests map tiles for the area shown from OpenStreetMap's servers. Exported and downloaded files go to the per-user data folder (`%LOCALAPPDATA%\missionplanner-mcp` on Windows, `~/.local/share/missionplanner-mcp` on Linux and macOS):

```text
missionplanner-mcp/            change with MPMCP_DATA_DIR
├── 00000012-xxxxxxxx.BIN  onboard logs, named with their CRC32 (MPMCP_LOG_DIR)
├── params/                exported parameters and pre-import backups
├── files/                 files downloaded from the autopilot
├── plots/                 line plots and track maps
└── tlogs/                 telemetry logs of each live session (start_live record_tlog=false to skip)
```

| Variable | Purpose |
| --- | --- |
| `MPMCP_DATA_DIR` | Where parameters, waypoints and images are saved |
| `MPMCP_LOG_DIR` | Where onboard logs are saved |
| `MPMCP_PARAM_XML` | Use a specific parameter metadata file |
| `MPMCP_SITL_EXE` | Simulator used by the end-to-end test |

## Development and tests

```powershell
uv sync --locked
uv run --locked python -m unittest discover -s tests -v
uv build
```

`test_sitl.py` starts an ArduRover motorboat SITL and, using only MCP tool calls, goes through parameters and parameter files; telemetry rates; missions, fences, rally points and a survey grid shown on the live map; a preflight check; motor and servo tests; RC calibration with sticks moved by RC overrides from a second link; arming and a real AUTO mission with a guided detour that rejoins the route; a Lua script upload; log download, analysis and diagnosis; both compass calibrations; a reboot, checking that the link reconnects, parameters resync and the script runs; and finally analysis of the session's own `.tlog`. It takes about four minutes and skips itself when no simulator is found. GitHub Actions runs the other tests.

See [VALIDATION.md](https://github.com/JACOO-17/missionplanner-mcp/blob/main/VALIDATION.md) for what is covered and what is not. So far it has been fully exercised only on ArduRover SITL; real Pixhawk hardware, telemetry radios, Copter and Plane are untested.

## Credits and license

Built on [pymavlink](https://github.com/ArduPilot/pymavlink) and the [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk). File formats and workflows follow [Mission Planner](https://github.com/ArduPilot/MissionPlanner); the code is written independently. See [THIRD_PARTY.md](https://github.com/JACOO-17/missionplanner-mcp/blob/main/THIRD_PARTY.md) for dependencies.

Source code is licensed under [GPL-3.0](https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE). This project is not affiliated with ArduPilot or Mission Planner.
