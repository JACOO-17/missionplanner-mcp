<!-- mcp-name: io.github.JACOO-17/missionplanner-mcp -->

<h1 align="center">Mission Planner MCP</h1>

<p align="center">A full ArduPilot ground station for AI assistants: tune, plan, calibrate, deploy scripts and review logs from one sentence.</p>

<p align="center"><strong>English</strong> · <a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/README.zh-CN.md">简体中文</a></p>

<p align="center">
  <a href="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml"><img src="https://github.com/JACOO-17/missionplanner-mcp/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-1E5AA8" alt="GPL-3.0"></a>
  <a href="https://pypi.org/project/missionplanner-mcp/"><img src="https://img.shields.io/pypi/v/missionplanner-mcp?color=3775A9" alt="PyPI"></a>
  <a href="https://www.python.org/downloads/"><img src="https://img.shields.io/badge/Python-3.11%2B-3776AB" alt="Python 3.11+"></a>
  <a href="https://modelcontextprotocol.io"><img src="https://img.shields.io/badge/MCP-stdio-6E56CF" alt="MCP stdio"></a>
</p>

<p align="center"><a href="#quick-start">Quick start</a> · <a href="#tools">Tools</a> · <a href="#built-in-safeguards">Safeguards</a> · <a href="#development-and-tests">Development</a></p>

Tuning means hunting through Mission Planner's parameter list and checking each change; swapping an autopilot means re-entering hundreds of settings; reviewing a run means opening the log browser and picking fields to plot. Mission Planner MCP turns those ground-station jobs into [MCP](https://modelcontextprotocol.io) tools, so assistants such as Claude or Codex talk MAVLink to the autopilot and get them done from one sentence:

> Set CRUISE_SPEED to 2 and WP_RADIUS to 3, read them back, and explain what both do.
> I replaced the autopilot. Import the old parameters without the old board's calibration, rebooting until everything sticks.
> Deploy this Lua script and show me the parameters it adds to the full parameter list.
> Calibrate the compass over the telemetry radio and keep me posted on the progress.
> Cover this pond with survey lines 10 m apart at 2 m/s, return home at the end, and upload it.
> There is an obstacle ahead: go 30 m north, then rejoin the mission at waypoint 3.
> Download the newest onboard log, diagnose it, then plot GPS.Spd, BAT.Volt and the track.

## Why Mission Planner MCP

- **The whole ground station, 49 tools**: parameters, parameter files, missions, survey grids, guided control, preflight checks, motor and servo tests, compass and RC calibration, onboard files and Lua scripts, onboard and telemetry logs, plots and automatic log diagnosis.
- **Boats, rovers, copters and planes**: every tool is exercised end to end against real ArduRover firmware, ArduCopter and ArduPlane fly full missions in the simulator under its control, and it runs Pixhawk boats over USB and SiK telemetry radios.
- **Fast**: the full parameter table arrives in one MAVFTP transfer in seconds, the way Mission Planner does it; onboard logs download in burst mode with resume.
- **Live progress**: log downloads, file transfers, reboots, parameter imports and compass calibration stream MCP progress notifications, so your client can show how far along they are.
- **Hands-off reliability**: a USB autopilot that re-enumerates after a reboot is reconnected automatically; reboots are recognised even when the link never drops, and parameters resync on their own.
- **Safe by design**: previews before writing, automatic backups, read-back of every value, CRC32 on every file, and refusals while armed.
- **Local and private**: nothing leaves your computer; the live map is served on `127.0.0.1` only.

## Features

- **Flight data**: mode, arming, position, speed, heading, GPS, battery, waypoint distance and EKF summary, plus a local live monitor page with a map of the vehicle, its track and the mission. Telemetry rates can be raised or lowered per stream or per message and saved to the autopilot.
- **Parameters**: the full table loaded over MAVFTP in seconds (with automatic fallback to the classic stream); search it, write one or many values and read each back; display name, description, units, range, enum values and reboot requirement for every parameter.
- **Parameter files and autopilot replacement**: export, compare and import Mission Planner `.param` files. Import previews the diff first, backs up before writing and skips board-specific values such as sensor IDs. Moving to a new board, `exclude_calibration` leaves the old board's sensor calibration behind, and `reboot_and_retry` reboots and fills in parameters that only appear once a feature is enabled, until nothing is left to write.
- **Mission planning**: upload and download missions, fences and rally points with read-back; Home and fence vertex counts are filled in; `.waypoints` files are supported.
- **Survey grid**: like Mission Planner's Survey (Grid), covers a polygon with back-and-forth lines at a set spacing and angle, starting from the corner nearest the vehicle, for depth surveys, sonar sweeps and inspections.
- **Control**: change mode, arm and disarm, reboot (optionally waiting until the vehicle is back with its parameters), or send any MAVLink command. Failures include the autopilot's own reason.
- **Preflight check**: make the autopilot run its arming checks now, list every PreArm failure, and read out sensor health, GPS, EKF, vibration, power and telemetry radio signal.
- **Guided control**: go to coordinates or "30 m north", change speed on the fly, then switch back to AUTO at a chosen waypoint.
- **Setup and calibration**: motor test and servo output test, checked against the outputs the autopilot reports; RC calibration with a preview before writing; large-vehicle compass calibration from one known heading; and onboard compass calibration with live progress even over a telemetry radio. It names each compass (sensor, bus, internal or external), coaches you while you turn the vehicle ("hardly moving", "stuck at 85 %: try nose down"), explains a failure in plain words (fitness over `COMPASS_CAL_FIT`, wrong orientation, field strength, offsets) and spots a board too short of memory to start the calibration, with the fix.
- **Lua scripts**: `deploy_lua_script` enables scripting if needed, uploads with a CRC32 check, reboots, then reports script errors, the parameters the script added (adjustable in the full parameter list) and the autopilot's free memory.
- **Onboard files**: browse, upload, download and delete SD card files over MAVFTP; every transfer is checked by CRC32.
- **Onboard logs**: MAVFTP burst download with resume and a CRC32 check against the autopilot.
- **Telemetry logs**: every live session is recorded as a Mission Planner-style `.tlog`.
- **Log review**: overview, field series with statistics, logged parameters, line plots and GPS track maps, for onboard `.BIN` logs and `.tlog` files; `.tlog` overviews add link packet loss and radio signal.
- **Log diagnosis**: like Mission Planner's Auto Analysis, checks vibration, compass motor interference, GPS, EKF, battery sag, board power, CPU and failsafes, with a verdict and the numbers behind it.

<p align="center">An AUTO mission of an ArduRover motorboat at ArduPilot's CMAC test site: GPS track coloured by speed, and the speed, voltage, current and servo output plotted from the same log.</p>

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

Talk to it in any language: the assistant reads the English tool descriptions and answers in yours.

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

Use `uvx missionplanner-mcp@0.7.0` to pin a version, or `uv tool install missionplanner-mcp` to install it permanently and use `missionplanner-mcp` as the command.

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
| USB or telemetry radio | `COM3` | Use `list_serial_ports` first. Radios are usually 57600, USB 115200. A USB autopilot that reboots or is re-plugged is reopened automatically |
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
| Parameters | `list_parameters` (`wait_complete_s`) `read_parameter` `refresh_parameters` `describe_parameters` `set_parameter` `set_parameters` |
| Parameter files | `save_parameter_file` `compare_parameter_file` `apply_parameter_file` (preview by default; `exclude_calibration`, `reboot_and_retry`) |
| Missions | `upload_mission` `download_mission` `clear_mission` `set_current_waypoint` `save_mission_file` `plan_survey` |
| Control | `set_mode` `arm_disarm` `reboot_autopilot` (`wait_s`) `send_command` |
| Preflight | `preflight_check` |
| Setup | `motor_test` `servo_test` `compass_calibration` (`wait_s`) `rc_calibration` |
| Guided control | `guided_goto` `change_speed` `resume_mission` |
| Lua scripts | `deploy_lua_script` |
| Onboard files | `list_board_files` `download_board_file` `upload_board_file` `delete_board_file` `make_board_dir` |
| Onboard logs | `list_board_logs` `download_board_log` |
| Log review | `list_local_logs` `log_overview` `log_series` `log_parameters` `plot_log` `plot_log_track` `diagnose_log` `analyze_log` |

Mission items use command names such as `WAYPOINT`, `LOITER_TIME`, `DO_CHANGE_SPEED`, `RETURN_TO_LAUNCH` and `DO_SET_SERVO`; fences use `FENCE_POLYGON_VERTEX_INCLUSION` and `FENCE_CIRCLE_INCLUSION`, rally points `RALLY_POINT`; any other `MAV_CMD_*` works too. Log fields are written `MESSAGE.Field`, e.g. `GPS.Spd`, `RCOU.C3`, `XKF1[0].Roll`; in a `.tlog` they are MAVLink names with raw values, e.g. `VFR_HUD.groundspeed`, `GPS_RAW_INT.lat` (degE7).

Parameter and log-field documentation is read from the official files Mission Planner caches in `C:\ProgramData\Mission Planner\`, matched to the vehicle type and firmware version. Parameters created by Lua scripts show their current value.

## Built-in safeguards

- Parameter writes are refused while armed; mission uploads are refused while armed in AUTO; calibrations, file access and onboard logs require a disarmed vehicle.
- Every parameter write is read back, every import is previewed and backed up first, and every file transfer is checked by CRC32.
- `arm_disarm` uses the autopilot's own arming checks; `force=true` is used only when you explicitly ask for it. Motors may respond as soon as the vehicle arms, so keep propellers off or motor power disconnected on the bench.
- `guided_goto` refuses targets farther than `max_distance_m` (default 1000 m); when armed, it and `resume_mission` set the vehicle moving at once.
- `motor_test` caps output at 60 % for at most 10 s and passes the autopilot's arming checks. Keep people, lines and hands clear of the propeller.
- `rc_calibration` writes only the channels you actually moved. After a compass calibration ArduPilot asks for a reboot before it will arm; `reboot_autopilot` with `wait_s` brings everything back in one step.
- `plan_survey` flags any connecting leg of a concave area that runs outside it, and the live map shows the route for a final look before you run it.
- `delete_board_file` is permanent and uploading to an existing name replaces it. A busy MAVFTP session is reset automatically, which also ends a transfer another ground station has in progress.
- Log diagnosis thresholds follow the ArduPilot docs and Mission Planner; for an exact compass-motor interference figure, run compassmot.
- Keep your client's per-call confirmation for this server rather than auto-approving it.
- Tips: `LOG_FILE_DSRMROT=1` closes the onboard log on disarm so it downloads straight away; for large logs USB or the SD card is quickest.

## Data and privacy

Everything runs locally and nothing contacts the internet. The live monitor listens on `127.0.0.1` only, behind a random URL token. Its map draws the track and mission offline; the optional OpenStreetMap base map is off until you tick it on the page, and then your browser requests map tiles for the area shown from OpenStreetMap's servers. Exported and downloaded files go to the per-user data folder (`%LOCALAPPDATA%\missionplanner-mcp` on Windows, `~/.local/share/missionplanner-mcp` on Linux and macOS):

```text
missionplanner-mcp/            change with MPMCP_DATA_DIR
├── 00000012-xxxxxxxx.BIN  onboard logs, named with their CRC32 (MPMCP_LOG_DIR)
├── params/                exported parameters and pre-import backups
├── files/                 files downloaded from the autopilot
├── plots/                 line plots and track maps
└── tlogs/                 telemetry logs of each live session (start_live record_tlog=false to skip),
                           with the parameter tables read over MAVFTP saved beside them
```

| Variable | Purpose |
| --- | --- |
| `MPMCP_DATA_DIR` | Where parameters, waypoints and images are saved |
| `MPMCP_LOG_DIR` | Where onboard logs are saved |
| `MPMCP_PARAM_XML` | Use a specific parameter metadata file |
| `MPMCP_PARAM_FTP` | `0` loads parameters over the classic PARAM_VALUE stream instead of MAVFTP |
| `MPMCP_SITL_EXE` | Simulator used by the end-to-end test |

## Development and tests

```powershell
uv sync --locked
uv run --locked python -m unittest discover -s tests -v
uv build
```

`test_sitl.py` starts an ArduRover motorboat SITL and, using only MCP tool calls, runs the complete workflow: the parameter table over MAVFTP, parameter files with and without the old board's calibration; telemetry rates; missions, fences, rally points and a survey grid shown on the live map; a preflight check; motor and servo tests; RC calibration with sticks moved by RC overrides from a second link; arming and a real AUTO mission with a guided detour that rejoins the route; Lua script upload; log download, analysis and diagnosis; both compass calibrations with live progress; an import that reboots and fills in a parameter created by a script; a one-step script deployment that reports the parameters it added; and finally analysis of the session's own `.tlog`. It takes about two and a half minutes. `test_sitl_vehicles.py` flies ArduCopter (a quad) and ArduPlane the same way: parameters over MAVFTP with the right vehicle's metadata, mode names, preflight, mission upload, arming, takeoff, a guided reposition, rejoining the mission and coming home. Unit and protocol tests cover the rest, including progress notifications, automatic USB reconnection and reboot detection; GitHub Actions runs them on every push.

The full test matrix is in [VALIDATION.md](https://github.com/JACOO-17/missionplanner-mcp/blob/main/VALIDATION.md).

## Credits and license

Built on [pymavlink](https://github.com/ArduPilot/pymavlink) and the [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk). File formats and workflows follow [Mission Planner](https://github.com/ArduPilot/MissionPlanner); the code is written independently. See [THIRD_PARTY.md](https://github.com/JACOO-17/missionplanner-mcp/blob/main/THIRD_PARTY.md) for dependencies.

Source code is licensed under [GPL-3.0](https://github.com/JACOO-17/missionplanner-mcp/blob/main/LICENSE). This project is not affiliated with ArduPilot or Mission Planner.
