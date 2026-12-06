# Validation

Verification date: 2026-12-06. Version: 0.2.0. Windows 11, Python 3.12.10.

- 12 local tests pass: 11 unit and protocol tests plus the end-to-end SITL test. GitHub Actions runs the 11 that need no simulator on `windows-latest`; `test_sitl.py` skips itself there.
- `test_live.py` drives the real MCP stdio transport against a scripted MAVLink peer over UDP loopback. It covers the full parameter list with a lost index being re-requested, a verified write, a refused write read back unchanged, refusal while armed, STATUSTEXT capture and the local viewer endpoint.
- `test_flightlog.py` covers MAVFTP listing, per-block reads with a lost reply and resume, burst reads that recover a dropped block, CRC rejection of corrupted data, and clean-up with a warning when a log changes between calls.
- `test_mission.py` covers command-name resolution, `.waypoints` round trips, route length with an unset Home, fence vertex counts, `.param` parsing, board-specific skips and float32 text formatting.
- `test_sitl.py` starts Mission Planner's ArduRover SITL (motorboat model, ArduRover V4.8.0-dev) and talks to it only through MCP tool calls: parameter sync (1296 parameters), metadata lookup, batch writes, out-of-range warnings, int8 range refusal, `.param` save/compare/apply with backup, mission/fence/rally upload with read-back, mode changes, arming after GPS and EKF are ready, a real AUTO mission run, `set_current_waypoint`, refusal to write parameters while armed, `send_command`, MAVFTP burst download over the live link, log overview/series/parameters/plots, parameter search, and a reboot with automatic TCP reconnect and parameter resync.
- Burst download was checked byte-for-byte against the SITL log on disk (1.5 MB, 456 KiB/s over local TCP). The demo run behind the README images downloaded at 578 KiB/s.
- The README screenshot of the live monitor and both plots come from that demo run: a motorboat at ArduPilot's CMAC test location, about 404 m of AUTO mission. They contain no real vehicle data.
- The `uv --directory … run python server.py` registration shown in the README was started as an MCP stdio server and listed all 32 tools.

Not verified: real Pixhawk hardware, serial telemetry radios, USB disconnects during reboot, UDP forwarding from Mission Planner, ArduCopter / ArduPlane / ArduSub vehicles, Linux and macOS. Per-vehicle parameter metadata and mode names are implemented for those vehicles but have only been exercised with ArduRover.
