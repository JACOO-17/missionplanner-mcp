import atexit
import contextlib
import inspect
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Annotated, Literal

import anyio
from pydantic import Field
from mcp.server.fastmcp import Context, FastMCP, Image
from . import flightlog
from .flightlog import connected, directory, download, list_ports
from .analysis import summarize
from .diagnose import diagnose
from .live import Live
from .viewer import Viewer
from . import logtools
from . import mission as missions
from . import paramfiles
from . import progress
from . import survey

@contextlib.asynccontextmanager
async def quiet_stdout(app):
    """The stdio transport has already wrapped the real stdout. pymavlink and DFReader print
    diagnostics with print(); send those to stderr so they never corrupt protocol frames."""
    sys.stdout = sys.stderr
    yield {}


mcp = FastMCP("missionplanner-mcp", lifespan=quiet_stdout)
CALLS = threading.Lock()  # one tool at a time, as before; the event loop stays free for pings and progress


def tool(fn):
    """Register fn as an MCP tool that runs in a worker thread. Whatever it reports through progress.report
    is sent to the client as progress notifications, at most twice a second. Returns fn unchanged."""
    signature = inspect.signature(fn)

    async def call(ctx, **kwargs):
        latest, finished, result = {}, anyio.Event(), {}

        def work():
            with CALLS, progress.reporting(lambda *value: latest.__setitem__("value", value)):
                return fn(**kwargs)

        async def run():
            try:
                result["value"] = await anyio.to_thread.run_sync(work)
            except BaseException as exc:  # handed back to FastMCP below, which reports it to the client
                result["error"] = exc
            finally:
                finished.set()

        sent = None
        async with anyio.create_task_group() as group:
            group.start_soon(run)
            while not finished.is_set():
                with anyio.move_on_after(.5):
                    await finished.wait()
                value = latest.get("value")
                if value is not None and value != sent and not finished.is_set():
                    sent = value
                    await ctx.report_progress(*value)
        if "error" in result:
            raise result["error"]
        return result["value"]

    ctx = inspect.Parameter("ctx", inspect.Parameter.KEYWORD_ONLY, annotation=Context)
    call.__signature__ = signature.replace(parameters=[*signature.parameters.values(), ctx])
    call.__annotations__ = {**fn.__annotations__, "ctx": Context}
    call.__name__, call.__qualname__, call.__module__ = fn.__name__, fn.__qualname__, fn.__module__
    mcp.tool(name=fn.__name__, description=inspect.getdoc(fn))(call)
    return fn


Port = Annotated[str, Field(min_length=1, max_length=80,
                            description="Serial port (e.g. COM3), udpin:127.0.0.1:14551 or tcp:127.0.0.1:5760")]
Baud = Annotated[int, Field(ge=1200, le=3000000, description="Baud rate configured on the autopilot and radio; ignored for network links")]
Name = Annotated[str, Field(pattern=r"^[A-Za-z0-9_]{1,16}$")]
Value = Annotated[float, Field(allow_inf_nan=False)]
MissionType = Literal["mission", "fence", "rally"]
LocalPath = Annotated[str, Field(min_length=3, max_length=400, description="Absolute path on this computer")]


def default_data_dir():
    """Installed packages must not write next to their code; use the per-user data folder."""
    if os.name == "nt":
        return Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local")) / "missionplanner-mcp"
    return Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local" / "share")) / "missionplanner-mcp"


DATA = Path(os.environ.get("MPMCP_DATA_DIR") or default_data_dir()).resolve()
LOGS = Path(os.environ.get("MPMCP_LOG_DIR", DATA)).resolve()
session = None
viewer = None


def current():
    if session is None:
        raise ValueError("请先调用 start_live 建立实时连接。")
    return session


def stamp():
    return time.strftime("%Y%m%d-%H%M%S")


def absolute(path):
    path = Path(path)
    if not path.is_absolute():
        raise ValueError("请输入本机绝对路径。")
    return path


# ---------------- connection & flight data ----------------
@tool
def list_serial_ports() -> list[dict]:
    """List the serial ports on this computer with their device descriptions."""
    return [{"port": p.device, "description": p.description} for p in list_ports.comports()]


@tool
def start_live(port: Port, baud: Baud = 57600, record_tlog: bool = True) -> dict:
    """Open a persistent link to the autopilot: telemetry, autopilot messages and the full parameter table.
    The parameter, mission, mode, file and log tools then use this link. port is a serial port,
    udpin:127.0.0.1:PORT (forwarded by a ground station) or tcp:HOST:PORT (SITL, onboard router).
    Returns a local live-monitor URL with a map. Like Mission Planner it records a .tlog by default (data folder
    tlogs); after stop_live analyse it with log_overview / log_series / plot_log_track. Calling again with the
    same link returns the URL.
    """
    global session, viewer
    if session and (session.port != port or session.baud != baud):
        raise ValueError("已有实时会话，请先 stop_live 再切换。")
    if session is None:
        new = Live(port, baud, DATA / "tlogs" / f"{stamp()}.tlog" if record_tlog else None)
        try:
            viewer = Viewer(new)
        except Exception:
            new.close()
            raise
        session = new
        threading.Thread(target=fetch_route, args=(new,), daemon=True).start()
    with session.cv:
        session.cv.wait_for(lambda: session.fresh() or session.error, timeout=5)
    return {"viewer_url": viewer.url, "tlog": str(session.tlog) if session.tlog else None, **session.state(raw=False)}


def fetch_route(live):
    """Read the mission once in the background so the map can draw it; any tool call simply waits its turn."""
    with live.cv:
        live.cv.wait_for(lambda: live.fresh() or live.error or live.stop.is_set(), timeout=15)
    try:
        live.mission_download("mission", tries=1)
    except Exception:
        pass  # no mission support, or the link is busy: the map fills in on the next download or upload


@tool
def stop_live() -> dict:
    """Close the live monitor and release the serial or network port of the live session."""
    global session, viewer
    if viewer:
        viewer.close()
        viewer = None
    out = {"stopped": True}
    if session:
        session.close()
        if session.tlog and session.tlog.exists():
            out["tlog"] = {"path": str(session.tlog), "size_mb": round(session.tlog.stat().st_size / 2**20, 2)}
        session = None
    return out


atexit.register(stop_live)


@tool
def get_live_state(include_raw: bool = False) -> dict:
    """Flight data: mode, armed state, position, speed, heading, GPS, battery, waypoint distance, current
    waypoint and the age of each data source. include_raw=true adds every raw MAVLink telemetry field.
    """
    return current().state(raw=include_raw)


@tool
def get_live_messages(after: Annotated[int, Field(ge=0)] = 0,
                      max_severity: Annotated[int, Field(ge=0, le=7)] = 7,
                      limit: Annotated[int, Field(ge=1, le=200)] = 60) -> dict:
    """Autopilot messages (STATUSTEXT) of this session from a cursor; max_severity=4 returns warnings and worse."""
    return current().messages(after, max_severity, limit)


# ---------------- parameters ----------------
@tool
def list_parameters(search: str = "", offset: Annotated[int, Field(ge=0)] = 0,
                    limit: Annotated[int, Field(ge=1, le=250)] = 100,
                    wait_complete_s: Annotated[int, Field(ge=0, le=180, description=(
                        "If the table is still loading, wait up to this many seconds for it; 0 returns at once"))] = 0) -> dict:
    """The autopilot's full parameter table, searchable by name fragment and paged. Right after connecting or a
    reboot pass wait_complete_s (e.g. 60). The table is read over MAVFTP in one transfer (seconds), falling back
    to the PARAM_VALUE stream on autopilots without it."""
    live = current()
    if wait_complete_s:
        live.wait_parameters(wait_complete_s)
    return live.table(search, offset, limit)


@tool
def refresh_parameters(wait_complete_s: Annotated[int, Field(ge=0, le=180)] = 0) -> dict:
    """Drop the cached parameters and read the full table again; with wait_complete_s, return once it is complete."""
    live = current()
    with live.cv:
        live.require_link()
        live.load_parameters()
    out = {"requested": True}
    if wait_complete_s:
        out["complete"] = live.wait_parameters(wait_complete_s)
        with live.cv:
            out.update(parameters=len(live.indices), parameter_source=live.param_source)
    return out


@tool
def read_parameter(name: Name) -> dict:
    """Ask the autopilot for one parameter's current value and MAVLink type."""
    return current().parameter(name)


def vehicle_and_version():
    """Parameter metadata differs per vehicle; pick the file for the connected firmware."""
    return (session.vehicle(), session.firmware()) if session else ("Rover", None)


def metadata_for(names):
    vehicle, version = vehicle_and_version()
    return paramfiles.describe(names, version, vehicle)


@tool
def describe_parameters(names: Annotated[list[Name], Field(max_length=60)] = [], search: str = "") -> dict:
    """Parameter documentation from Mission Planner's metadata: display name, description, units, range, values,
    bitmask and whether a reboot is needed. Give names, or search by name fragment across the metadata and the
    autopilot's parameters (up to 60). Includes current values when connected. Parameters created by Lua scripts
    have no metadata; only their value is returned.
    """
    if not names and not search:
        raise ValueError("请提供 names 或 search。")
    vehicle, version = vehicle_and_version()
    source = paramfiles.metadata_file(vehicle, version)
    if source is None:
        raise ValueError("本机未找到 Mission Planner 参数说明库（C:\\ProgramData\\Mission Planner\\*.apm.pdef.xml）。"
                         "联网打开一次 Mission Planner 并连接过该类飞控后会自动下载。")
    wanted = [n.upper() for n in names]
    if search:
        found = set(paramfiles.load_metadata(source))
        if session:
            with session.cv:
                found |= set(session.params)
        wanted += sorted(n for n in found if search.upper() in n and n not in wanted)
        wanted = wanted[:60]
    _, table = metadata_for(wanted)
    values = {}
    if session:
        with session.cv:
            values = {n: session.params[n][1] for n in wanted if n in session.params}
    if not wanted:
        return {"metadata_file": str(source), "parameters": [], "note": f"说明库和飞控参数中都没有包含 {search} 的名称。"}
    return {"metadata_file": str(source),
            "parameters": [{"name": n, "current": values.get(n), **(table.get(n) or {"note": "说明库中没有该参数"})}
                           for n in wanted]}


def annotate(results):
    _, table = metadata_for([r["name"] for r in results])
    for r in results:
        warnings = paramfiles.check_value(table.get(r["name"]), r.get("requested", 0))
        if warnings:
            r["warnings"] = warnings
        if (table.get(r["name"]) or {}).get("rebootrequired") == "True":
            r["reboot_required"] = True
    return results


@tool
def set_parameter(name: Name, value: Value) -> dict:
    """Set one parameter (vehicle disarmed). Reads the old value, writes, reads back independently and returns
    verified; adds warnings when the value is outside the documented range."""
    return annotate([current().parameter(name, value)])[0]


@tool
def set_parameters(values: Annotated[dict[Name, Value], Field(min_length=1, max_length=300)]) -> dict:
    """Set several parameters, e.g. {"CRUISE_SPEED": 2, "WP_RADIUS": 3}. Each is written and read back."""
    results = annotate(current().parameters(values))
    return {"verified_all": all(r.get("verified") for r in results), "results": results,
            "reboot_required": sorted(r["name"] for r in results if r.get("reboot_required"))}


@tool
def save_parameter_file(path: LocalPath | None = None) -> dict:
    """Save all parameters to a Mission Planner .param file (NAME,VALUE); without path it goes to the data folder's params."""
    live = current()
    values = live.snapshot()
    target = absolute(path) if path else DATA / "params" / f"params-{stamp()}.param"
    summary = live.summary()
    paramfiles.write_param_file(target, values, f"saved by missionplanner-mcp {stamp()} from {live.port}, "
                                f"firmware {summary.get('firmware')}")
    return {"path": str(target), "count": len(values)}


ExcludeCalibration = Annotated[bool, Field(description=(
    "true when importing into another (new) board: skips accelerometer/gyro/compass offsets and scales, temperature "
    "calibration, AHRS_TRIM and compass USE/EXTERNAL/ORIENT (a new board may enumerate compasses differently). "
    "Keep false when restoring a backup to the same board"))]


@tool
def compare_parameter_file(path: LocalPath, exclude_calibration: ExcludeCalibration = False) -> dict:
    """Compare a .param/.parm file with the autopilot: values that differ, names not on the vehicle, board-specific skips."""
    wanted, problems = paramfiles.read_param_file(absolute(path))
    result = paramfiles.diff(current().snapshot(), wanted, exclude_calibration=exclude_calibration)
    return {"file_count": len(wanted), "unreadable_lines": problems[:20], **result}


@tool
def apply_parameter_file(path: LocalPath, apply: bool = False, include_board_specific: bool = False,
                         exclude_calibration: ExcludeCalibration = False,
                         reboot_and_retry: Annotated[bool, Field(description=(
                             "When written parameters need a reboot or some are not on the vehicle yet (e.g. SCR_* "
                             "that appear after SCR_ENABLE=1), reboot, wait for the table and write the rest; up to 3 rounds"))] = False,
                         only: Annotated[list[Name], Field(max_length=300)] = []) -> dict:
    """Write a parameter file to the autopilot. apply=false (default) previews the changes; apply=true writes and
    reads back each one, after an automatic backup. Board-specific values (sensor IDs, counters) are skipped by
    default. For a replacement board use exclude_calibration=true, and reboot_and_retry=true to finish in one call.
    only limits the write to the listed names.
    """
    live = current()
    wanted, problems = paramfiles.read_param_file(absolute(path))
    names = {n.upper() for n in only}

    def plan_now():
        before = live.snapshot()
        plan = paramfiles.diff(before, wanted, include_board_specific, exclude_calibration)
        return before, plan, {c["name"]: c["file"] for c in plan["changed"] if not names or c["name"] in names}

    before, plan, changes = plan_now()
    out = {"file_count": len(wanted), "unreadable_lines": problems[:20], "to_change": len(changes), **plan}
    if not apply or not changes:
        out["applied"] = False
        return out
    backup = DATA / "params" / f"backup-before-apply-{stamp()}.param"
    paramfiles.write_param_file(backup, before, f"automatic backup before applying {path}")
    rounds, failed = [], []
    for n in range(1, 4):
        results = annotate(live.parameters(changes))
        failed += [r for r in results if not r.get("verified")]
        step = {"round": n, "written": len(results), "verified": sum(1 for r in results if r.get("verified")),
                "reboot_required": sorted(r["name"] for r in results if r.get("reboot_required")),
                "not_on_vehicle": len(plan["not_on_vehicle"])}
        rounds.append(step)
        # Reboot after the first round if anything is missing (enabling a feature adds its parameters at boot),
        # and after any round that wrote a parameter that only takes effect on reboot.
        if not reboot_and_retry or n == 3 or not (step["reboot_required"] or n == 1 and plan["not_on_vehicle"]):
            break
        step["reboot"] = {k: v for k, v in live.reboot(wait=120).items() if k != "messages"}
        if not step["reboot"].get("parameters_complete"):
            break
        _, plan, changes = plan_now()
        if not changes:
            break
    last = rounds[-1]
    out.update(applied=True, backup=str(backup), verified_all=not failed, failed=failed,
               reboot_required=[] if "reboot" in last else last["reboot_required"])
    if reboot_and_retry:
        _, final, pending = plan_now()
        out.update(rounds=rounds, remaining_changes=len(pending), still_not_on_vehicle=final["not_on_vehicle"])
    return out


MessageName = Annotated[str, Field(pattern=r"^[A-Za-z0-9_]{3,40}$")]
STREAM_PARAMS = ("EXT_STAT", "RC_CHAN", "POSITION", "EXTRA1", "EXTRA2", "EXTRA3")  # the groups start_live requests


@tool
def set_telemetry_rate(hz: Annotated[int | None, Field(ge=1, le=50, description="One rate for all telemetry streams")] = None,
                       message_rates: Annotated[dict[MessageName, Annotated[float, Field(ge=-1, le=100)]],
                                                Field(max_length=20, description="Per-message rates, e.g. {\"ATTITUDE\": 10}; 0 stops, -1 restores the default")] = {},
                       persist_channel: Annotated[int | None, Field(ge=1, le=8, description=(
                           "Also save the rate in parameters so it survives a reboot: MAVn_* (4.7 and later) or "
                           "SR(n-1)_*. 1 is usually USB (SERIAL0), 2 is the TELEM1 radio"))] = None) -> dict:
    """Telemetry rates (Mission Planner's Telemetry Rates): request status, position, attitude, RC and other streams
    at hz, or set single messages; re-requested after every reconnect. Returns the measured rates (measured_hz).
    Use 2-4 Hz on narrow radios (57600 baud SiK) and 10 Hz or more on USB or network. When Mission Planner forwards
    the link it also requests rates, and the last request wins."""
    live = current()
    if hz is None and not message_rates:
        raise ValueError("请给 hz 或 message_rates。")
    out = live.set_rates(hz, message_rates)
    if persist_channel is not None:
        if hz is None:
            raise ValueError("persist_channel 需要同时给 hz。")
        with live.cv:
            names = set(live.params)
        prefix = f"MAV{persist_channel}_" if f"MAV{persist_channel}_EXTRA1" in names else f"SR{persist_channel - 1}_"
        values = {prefix + p: hz for p in STREAM_PARAMS if prefix + p in names}
        if not values:
            raise ValueError(f"飞控上没有 MAV{persist_channel}_* 或 SR{persist_channel - 1}_* 参数，请检查通道号。")
        results = live.parameters(values)
        out["persisted"] = {"verified_all": all(r.get("verified") for r in results),
                            "parameters": {r["name"]: r.get("actual") for r in results}}
    return out


# ---------------- vehicle commands ----------------
@tool
def set_mode(mode: Annotated[str, Field(description="MANUAL, HOLD, AUTO, GUIDED, RTL, SMART_RTL, LOITER, ACRO, STEERING, ...")]) -> dict:
    """Change the flight mode and confirm it from the heartbeat."""
    return current().set_mode(mode)


@tool
def arm_disarm(arm: bool, force: bool = False) -> dict:
    """Arm (arm=true) or disarm. Motors may respond as soon as the vehicle arms: it must be in a safe place, with
    propellers off or someone watching. force=true skips arming checks or forces a disarm; use it only when the
    user explicitly asks. On failure the recent autopilot messages give the reason.
    """
    return current().arm(arm, force)


@tool
def reboot_autopilot(wait_s: Annotated[int, Field(ge=0, le=180, description=(
        "If above 0, wait until the autopilot is back and the parameter table is complete (USB is reopened "
        "automatically), and include the messages after the reboot"))] = 0) -> dict:
    """Reboot the autopilot (disarmed), e.g. after changing reboot_required parameters; wait_s (e.g. 90) waits for it."""
    return current().reboot(wait_s)


@tool
def preflight_check() -> dict:
    """Preflight check: makes the autopilot run its arming checks now, collects every PreArm failure, and explains
    sensor health, GPS, EKF, vibration, battery, board power and radio signal. ready_to_arm true means the
    autopilot would arm right now; problems lists what to fix."""
    return current().preflight()


@tool
def guided_goto(lat: Annotated[float | None, Field(ge=-90, le=90)] = None,
                lon: Annotated[float | None, Field(ge=-180, le=180)] = None,
                north_m: Annotated[float | None, Field(ge=-20000, le=20000)] = None,
                east_m: Annotated[float | None, Field(ge=-20000, le=20000)] = None,
                alt_m: Annotated[float, Field(ge=-100, le=10000, description="Altitude above Home; ignored by boats and rovers")] = 0,
                speed_ms: Annotated[float | None, Field(gt=0, le=100)] = None,
                max_distance_m: Annotated[float, Field(gt=0, le=50000)] = 1000) -> dict:
    """Go to a point in GUIDED mode: lat/lon, or north_m/east_m from the current position (e.g. 50 m north).
    Switches to GUIDED if needed. When armed the vehicle sets off at once and holds at the point (a boat loiters
    around it). Targets beyond max_distance_m are refused. confirmed means the autopilot echoed the same target.
    Use resume_mission afterwards to rejoin the mission."""
    live = current()
    if (lat is None) != (lon is None) or (north_m is None) != (east_m is None) or (lat is None) == (north_m is None):
        raise ValueError("请二选一：同时给 lat 和 lon，或同时给 north_m 和 east_m。")
    if lat is None:
        here = live.position()
        lat = here[0] + north_m / 111319.49
        lon = here[1] + east_m / (111319.49 * math.cos(math.radians(here[0])))
    out = live.guided_goto(lat, lon, alt_m, max_distance_m)
    if speed_ms is not None and out.get("sent"):
        out["speed"] = live.change_speed(speed_ms)
    return out


@tool
def change_speed(speed_ms: Annotated[float, Field(gt=0, le=100)]) -> dict:
    """Change the target speed (m/s, MAV_CMD_DO_CHANGE_SPEED) in AUTO, GUIDED, RTL and other auto modes. A later
    DO_CHANGE_SPEED in the mission overrides it; for a permanent change set CRUISE_SPEED (boats, rovers),
    WPNAV_SPEED or similar."""
    return current().change_speed(speed_ms)


@tool
def resume_mission(seq: Annotated[int, Field(ge=1, le=65535, description="Next mission item to run; 1 is the first real waypoint")]) -> dict:
    """Rejoin the mission: set the next item to seq and switch to AUTO, e.g. after a guided detour. When armed
    it starts at once. resumed true means both the mode and the current item were confirmed."""
    return current().resume_mission(seq)


@tool
def compass_calibration(action: Literal["start", "status", "accept", "cancel", "fixed_yaw"],
                        compass_mask: Annotated[int, Field(ge=0, le=255, description="Bitmask of compasses to calibrate; 0 means all")] = 0,
                        autosave: bool = True,
                        yaw_deg: Annotated[float | None, Field(ge=0, lt=360, description="For fixed_yaw: the vehicle's true heading (from true north)")] = None,
                        lat: Annotated[float | None, Field(ge=-90, le=90)] = None,
                        lon: Annotated[float | None, Field(ge=-180, le=180)] = None,
                        wait_s: Annotated[int, Field(ge=0, le=60, description=(
                            "For status: wait up to this many seconds, returning as soon as there is a result"))] = 0) -> dict:
    """Compass calibration (disarmed). Onboard: action=start, then slowly rotate the autopilot or the whole vehicle
    about every axis; status (optionally with wait_s) reports progress and the result. start requests progress at
    2 Hz (live progress even over a radio), lists the compasses (sensor, bus, internal/external) and detects an
    autopilot too short of memory to start the calibration thread. status shows data freshness, how fast the
    vehicle is turning and stalled progress, and on failure explains why (fitness over the limit, orientation,
    field strength, offsets too large). With autosave=false, accept saves a success and cancel discards it.
    For a vehicle too large to rotate use fixed_yaw (Mission Planner's Large Vehicle MagCal): hold it still on a
    known true heading yaw_deg and the autopilot computes offsets from the local field model; needs a GPS fix or
    lat/lon. Reboot the autopilot after either method."""
    live = current()
    if action == "fixed_yaw":
        if yaw_deg is None:
            raise ValueError("fixed_yaw 需要 yaw_deg（船头真实航向）。")
        if (lat is None) != (lon is None):
            raise ValueError("lat 和 lon 要同时给。")
        return live.compass_fixed_yaw(yaw_deg, compass_mask, lat or 0, lon or 0)
    return live.compass_cal(action, compass_mask, autosave, wait_s)


@tool
def rc_calibration(action: Literal["start", "status", "apply", "cancel"]) -> dict:
    """RC calibration (Mission Planner's Radio Calibration, disarmed): after start move every stick and switch to
    both ends, then centre the sticks. status previews each channel's min/max/trim and the RCn_MIN/MAX/TRIM to
    write; apply writes and reads them back; cancel stops. Channels not moved (range under 300 us) are left alone.
    Multicopter and plane throttle trims are set to the minimum."""
    live = current()
    if action in ("start", "cancel"):
        return live.rc_cal(action)
    (rows, values), chancount = live.rc_cal("status")
    out = {"chancount": chancount, "channels": rows, "to_write": values}
    if not rows:
        out["note"] = "还没收到遥控器通道数据（RC_CHANNELS）：检查遥控器已开机、接收机已对频并接到飞控。"
    if action == "apply":
        if not values:
            raise ValueError("没有拨动过的通道可写入；先把摇杆和开关推到两头。")
        results = live.parameters(values)
        live.rc_cal("cancel")
        out.update(applied=True, verified_all=all(r.get("verified") for r in results),
                   failed=[r for r in results if not r.get("verified")])
    return out


ROVER_MOTORS = {"throttle": 1, "steering": 2, "throttle_left": 3, "throttle_right": 4, "mainsail": 5}


@tool
def motor_test(motor: Annotated[str, Field(pattern=r"^(throttle|steering|throttle_left|throttle_right|mainsail|[1-9]|1[0-2])$",
                                           description="Boat/rover: throttle, steering, throttle_left, throttle_right, mainsail; "
                                                       "multicopter or QuadPlane: motor test number 1-12 (1 is motor A, clockwise)")],
               throttle_pct: Annotated[float | None, Field(ge=-60, le=60, description="Throttle percent; negative is reverse on boats and rovers, steering left/right")] = None,
               pwm: Annotated[int | None, Field(ge=900, le=2100)] = None,
               seconds: Annotated[float, Field(gt=0, le=10)] = 2) -> dict:
    """Motor test (Mission Planner's Motor Test), disarmed: run one thruster or steering servo at the given
    throttle for seconds and check the output changes. Keep the propeller clear of people and lines; remove
    multicopter propellers. Give throttle_pct or pwm (default 10 %). outputs_moved lists the outputs that changed,
    their function and peak PWM; on failure the autopilot's reason is returned."""
    if throttle_pct is not None and pwm is not None:
        raise ValueError("throttle_pct 和 pwm 二选一。")
    number = ROVER_MOTORS.get(motor) or int(motor)
    live = current()
    if motor in ROVER_MOTORS and live.vehicle() != "Rover":
        raise ValueError(f"{motor} 只用于船和车；{live.vehicle()} 请用电机序号 1–12。")
    if live.vehicle() == "Plane":
        with live.cv:
            quadplane = live.params.get("Q_ENABLE", (0, 0))[1]
        if not quadplane:
            raise ValueError("ArduPlane 只有 QuadPlane（Q_ENABLE=1）的升力电机支持电机测试；固定翼的推进和舵面请用 "
                             "MANUAL 模式下的遥控输入或 servo_test（只对 SERVOn_FUNCTION 为 0 的输出有效）检查。")
    kind, value = (1, pwm) if pwm is not None else (0, 10 if throttle_pct is None else throttle_pct)
    return live.motor_test(number, kind, value, seconds)


@tool
def servo_test(channel: Annotated[int, Field(ge=1, le=16)], pwm: Annotated[int, Field(ge=800, le=2200)],
               hold_s: Annotated[float | None, Field(gt=0, le=30, description="Restore the previous PWM after this many seconds; omit to hold")] = None) -> dict:
    """Servo/relay output test (DO_SET_SERVO, Mission Planner's Servo Output page): set one output to a PWM and
    confirm it from SERVO_OUTPUT_RAW. Works on outputs whose SERVOn_FUNCTION is 0 or RCIN passthrough, such as
    gimbals, grippers, samplers and lights."""
    return current().servo_test(channel, pwm, hold_s)


@tool
def send_command(command: Annotated[str, Field(description="MAV_CMD name or number, e.g. DO_SET_SERVO, PREFLIGHT_CALIBRATION")],
                 params: Annotated[list[Value], Field(max_length=7)] = []) -> dict:
    """Send any MAVLink COMMAND_LONG (up to 7 params) and return the ACK; for anything the other tools don't cover."""
    return current().generic(missions.command_id(command), params)


# ---------------- missions ----------------
def mission_result(kind, items, start=None):
    out = {"mission_type": kind, "count": len(items), "items": items}
    if kind == "mission":
        out["route"] = missions.route_length(items[1:], (items[0]["lat"], items[0]["lon"]) if items else start)
    return out


@tool
def download_mission(mission_type: MissionType = "mission", save_path: LocalPath | None = None) -> dict:
    """Read the mission, fence or rally points from the autopilot; mission item 0 is Home.
    With save_path it is also saved as a Mission Planner .waypoints file.
    """
    items = current().mission_download(mission_type)
    out = mission_result(mission_type, items)
    if save_path:
        missions.write_waypoints(absolute(save_path), items)
        out["saved"] = str(absolute(save_path))
    return out


def fill_fence_counts(items):
    """Polygon vertices carry the vertex count in param1; fill it for each run that omitted it."""
    i = 0
    while i < len(items):
        j = i + 1
        if items[i]["command"].startswith("NAV_FENCE_POLYGON_VERTEX"):
            while j < len(items) and items[j]["command"] == items[i]["command"]:
                j += 1
            if all(item["param1"] == 0 for item in items[i:j]):
                for item in items[i:j]:
                    item["param1"] = float(j - i)
        i = j
    return items


@tool
def upload_mission(items: Annotated[list[dict], Field(max_length=700, description=(
                       "Items such as {\"command\":\"WAYPOINT\",\"lat\":-35.3632,\"lon\":149.1652}; optional "
                       "alt, param1-4, frame, autocontinue. Common commands: WAYPOINT, LOITER_TIME (param1 s), "
                       "DO_CHANGE_SPEED (param2 m/s), RETURN_TO_LAUNCH, DO_SET_SERVO (param1 channel, param2 PWM); "
                       "fence: FENCE_POLYGON_VERTEX_INCLUSION/EXCLUSION, FENCE_CIRCLE_INCLUSION (param1 radius); "
                       "rally: RALLY_POINT"))] = [],
                   path: LocalPath | None = None, mission_type: MissionType = "mission") -> dict:
    """Upload a mission, fence or rally points and read them back to verify. items exclude Home (it is added as
    item 0); or give path to upload a Mission Planner .waypoints file as is (its first row is Home).
    An empty list clears it.
    """
    live = current()
    if path and items:
        raise ValueError("items 和 path 只能二选一。")
    if path:
        plan = missions.read_waypoints(absolute(path))
    else:
        plan = with_home(live.home(), items, mission_type)
    return upload_plan(live, mission_type, plan)


def with_home(home, items, mission_type="mission"):
    """Friendly items -> canonical plan; a mission gets Home (or the first waypoint) in slot 0."""
    plan = [missions.normalize(item, seq) for seq, item in enumerate(items, 1 if mission_type == "mission" else 0)]
    if mission_type == "mission":
        if home is None and plan:
            home = (plan[0]["lat"], plan[0]["lon"], 0)
        plan.insert(0, missions.normalize({"command": "WAYPOINT", "lat": home[0], "lon": home[1],
                                           "alt": home[2], "frame": "GLOBAL"}, 0) if home else
                    missions.normalize({"command": "WAYPOINT", "frame": "GLOBAL"}, 0))
    if mission_type == "fence":
        plan = fill_fence_counts(plan)
    return plan


def upload_plan(live, mission_type, plan):
    for seq, item in enumerate(plan):
        item["seq"] = seq
    upload = live.mission_upload(mission_type, plan)
    back = live.mission_download(mission_type)
    mismatches = []
    for want, got in zip(plan, back):
        if want["seq"] == 0 and mission_type == "mission":
            continue  # ArduPilot keeps its own Home in slot 0
        if want["command_id"] != got["command_id"] or abs(want["lat"] - got["lat"]) > 2e-7 \
                or abs(want["lon"] - got["lon"]) > 2e-7 or abs(want["param1"] - (got["param1"] or 0)) > 1e-3:
            mismatches.append({"seq": want["seq"], "sent": want, "read_back": got})
    out = mission_result(mission_type, back)
    out.update(upload=upload, verified=len(back) == len(plan) and not mismatches, mismatches=mismatches[:10])
    return out


@tool
def clear_mission(mission_type: MissionType = "mission") -> dict:
    """Clear the mission, fence or rally points on the autopilot."""
    return current().mission_clear(mission_type)


@tool
def set_current_waypoint(seq: Annotated[int, Field(ge=0, le=65535)]) -> dict:
    """Set the next mission item for AUTO (1 is the first real waypoint)."""
    return current().mission_set_current(seq)


@tool
def save_mission_file(items: list[dict], path: LocalPath, mission_type: MissionType = "mission") -> dict:
    """Save items as a Mission Planner .waypoints file without an autopilot, to plan now and upload later.
    For a mission the first item is Home."""
    plan = [missions.normalize(item, seq) for seq, item in enumerate(items)]
    if mission_type == "fence":
        plan = fill_fence_counts(plan)
    missions.write_waypoints(absolute(path), plan)
    return {"path": str(absolute(path)), **mission_result(mission_type, plan)}


Vertex = Annotated[list[Annotated[float, Field(allow_inf_nan=False)]], Field(min_length=2, max_length=2)]


@tool
def plan_survey(polygon: Annotated[list[Vertex], Field(min_length=3, max_length=100,
                                                       description="Area vertices [[lat, lon], ...] in boundary order")],
                spacing_m: Annotated[float, Field(ge=0.5, le=2000, description="Distance between lines; for sonar or camera surveys, the swath width minus overlap")],
                angle_deg: Annotated[float | None, Field(ge=0, lt=180, description="Line direction (0 north-south, 90 east-west); default along the longest edge")] = None,
                margin_m: Annotated[float, Field(ge=0, le=1000, description="Margin from the boundary at both ends of each line")] = 0,
                speed_ms: Annotated[float | None, Field(gt=0, le=50)] = None,
                alt_m: Annotated[float, Field(ge=-100, le=10000, description="Altitude above Home; ignored by boats and rovers")] = 0,
                return_home: bool = False,
                save_path: LocalPath | None = None,
                upload: bool = False) -> dict:
    """Survey grid (like Mission Planner's Survey Grid): back-and-forth "lawnmower" lines inside a polygon for
    bathymetry, scanning or inspection. When connected it starts at the corner nearest the vehicle. Returns a
    preview by default; save_path saves a .waypoints file, upload=true uploads and verifies it. speed_ms adds
    DO_CHANGE_SPEED at the start, return_home adds RTL at the end."""
    start = home = None
    if session:
        home = session.home()
        try:
            start = session.position()
        except ValueError:
            start = home[:2] if home else None
    grid = survey.grid(polygon, spacing_m, angle_deg, margin_m, start)
    items = [{"command": "DO_CHANGE_SPEED", "param1": 1, "param2": speed_ms, "param3": -1}] if speed_ms else []
    items += [{"command": "WAYPOINT", "lat": lat, "lon": lon, "alt": alt_m} for lat, lon in grid["waypoints"]]
    if return_home:
        items.append({"command": "RETURN_TO_LAUNCH"})
    if len(items) > 700:
        raise ValueError(f"生成了 {len(items)} 个航点，超过 700。请加大 spacing_m 或把测区拆开。")
    out = {**grid, "mission_items": len(items)}
    if speed_ms:
        out["duration_min"] = round(grid["route_m"] / speed_ms / 60, 1)
    plan = with_home(home, items)
    if save_path:
        missions.write_waypoints(absolute(save_path), [dict(item, seq=seq) for seq, item in enumerate(plan)])
        out["saved"] = str(absolute(save_path))
    if upload:
        result = upload_plan(current(), "mission", plan)
        out["upload"] = {k: result[k] for k in ("upload", "verified", "mismatches", "count")}
    return out


# ---------------- onboard logs ----------------
@contextlib.contextmanager
def board_for(port, baud, action="读取日志"):
    if port is None or (session and session.port == port):
        with current().ftp(action) as board:
            yield board
    else:
        if session:
            raise ValueError("实时会话占用了另一条链路；省略 port 使用当前连接，或先 stop_live。")
        with connected(port, baud) as board:
            yield board


@tool
def list_board_logs(port: Port | None = None, baud: Baud = 57600,
                    offset: Annotated[int, Field(ge=0, le=4294967295)] = 0) -> dict:
    """List the onboard logs in /APM/LOGS (disarmed). Without port the live link is used.
    Start with offset 0, then pass next_offset until it is null.
    """
    with board_for(port, baud) as board:
        return directory(board, offset)


@tool
def download_board_log(filename: Annotated[str, Field(pattern=r"^[0-9]{1,10}\.[bB][iI][nN]$")],
                       port: Port | None = None, baud: Baud = 57600,
                       seconds: Annotated[int, Field(ge=1, le=25)] = 15) -> dict:
    """Download a finished onboard log from a disarmed autopilot (live link without port). seconds is the time
    budget of this call; while complete is false call again to resume; when true, the local path has passed the
    autopilot's CRC check.
    """
    with board_for(port, baud) as board:
        return download(board, filename, LOGS, seconds)


# ---------------- onboard files (MAVFTP) ----------------
RemotePath = Annotated[str, Field(min_length=1, max_length=200, description=(
    "Path on the autopilot, e.g. /APM/scripts/rudder.lua; a bare file name goes in the scripts folder"))]
FILE_LIMIT = 2 * 2**20
TEXT_TYPES = {".lua", ".txt", ".param", ".parm", ".json", ".csv", ".log", ".cfg", ".waypoints", ".md"}


@tool
def list_board_files(path: RemotePath | None = None, offset: Annotated[int, Field(ge=0, le=4294967295)] = 0,
                     port: Port | None = None, baud: Baud = 57600) -> dict:
    """List files and folders on the autopilot's SD card (MAVFTP, disarmed). Without path it lists the Lua scripts
    folder /APM/scripts (scripts on SITL); / is the root, /APM holds LOGS, scripts and more. Page with next_offset."""
    with board_for(port, baud, "访问飞控文件") as board:
        if path is None:
            folder = flightlog.find_dir(board, flightlog.SCRIPT_DIRS)
            if folder is None:
                return {"path": None, "entries": [], "next_offset": None,
                        "note": "飞控上还没有 scripts 目录；用 make_board_dir 创建 /APM/scripts，或 SCR_ENABLE=1 后重启。"}
        else:
            folder = flightlog.remote_path(path)
        return flightlog.list_dir(board, folder, offset)


@tool
def download_board_file(path: RemotePath, save_path: LocalPath | None = None,
                        seconds: Annotated[int, Field(ge=1, le=60)] = 25,
                        port: Port | None = None, baud: Baud = 57600) -> dict:
    """Download one file (up to 2 MB, disarmed) from the SD card, checked against the autopilot's CRC32. Text files
    such as Lua scripts are also returned in text. For logs use download_board_log."""
    with board_for(port, baud, "访问飞控文件") as board:
        remote = flightlog.resolve(board, path)
        data = flightlog.read_file(board, remote, seconds, FILE_LIMIT)
    target = absolute(save_path) if save_path else DATA / "files" / Path(remote).name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)
    out = {"remote": remote, "path": str(target), "bytes": len(data), "crc32": f"{flightlog.crc_bytes(data):08x}"}
    if Path(remote).suffix.lower() in TEXT_TYPES and len(data) <= 60000:
        try:
            out["text"] = data.decode("utf-8")
        except UnicodeDecodeError:
            pass
    return out


@tool
def upload_board_file(path: RemotePath, local_path: LocalPath | None = None,
                      text: Annotated[str | None, Field(max_length=200000)] = None,
                      seconds: Annotated[int, Field(ge=1, le=60)] = 30,
                      port: Port | None = None, baud: Baud = 57600) -> dict:
    """Write a local file (local_path) or text (e.g. a Lua script) to the SD card (disarmed), replacing a file of the
    same name, and verify it by the autopilot's CRC32. Lua needs SCR_ENABLE=1 and runs after a reboot or
    send_command SCRIPTING [3]; deploy_lua_script does all of this in one step."""
    if (local_path is None) == (text is None):
        raise ValueError("local_path 和 text 二选一。")
    data = absolute(local_path).read_bytes() if local_path else text.encode("utf-8")
    if len(data) > FILE_LIMIT:
        raise ValueError("文件超过 2 MB，请复制 SD 卡。")
    with board_for(port, baud, "写入飞控文件") as board:
        remote = flightlog.resolve(board, path)
        result = flightlog.write_file(board, remote, data, seconds)
    out = {"remote": remote, "bytes": len(data), **result}
    if remote.lower().endswith(".lua") and session:
        with session.cv:
            enabled = session.params.get("SCR_ENABLE", (0, None))[1]
        if not enabled:
            out["note"] = "SCR_ENABLE 当前不是 1，脚本不会运行。设为 1 并重启飞控后生效。"
    return out


LOW_MEMORY = 40 * 1024  # below this, on F4 boards, tasks that start a thread later (compass calibration) can fail
SCRIPT_WORDS = ("lua", "script")


@tool
def deploy_lua_script(local_path: LocalPath | None = None,
                      text: Annotated[str | None, Field(max_length=200000)] = None,
                      name: Annotated[str | None, Field(pattern=r"^[A-Za-z0-9_.\-]{1,60}\.lua$", description=(
                          "Script file name on the autopilot; defaults to the local file name"))] = None,
                      enable_scripting: bool = True,
                      wait_s: Annotated[int, Field(ge=20, le=180)] = 90) -> dict:
    """Deploy a Lua script in one step (disarmed, live link): set SCR_ENABLE=1 if needed, make sure the scripts
    folder exists, upload with a CRC32 check, reboot and wait for the parameter table, then report script errors,
    the messages after the reboot, parameters the script added (e.g. via param:add_table, editable in the full
    parameter list) and free memory, warning when it is too low for compass calibration to start its thread."""
    live = current()
    if (local_path is None) == (text is None):
        raise ValueError("local_path 和 text 二选一。")
    data = absolute(local_path).read_bytes() if local_path else text.encode("utf-8")
    filename = name or (Path(local_path).name if local_path else None)
    if not filename or not filename.lower().endswith(".lua"):
        raise ValueError("给 text 时请用 name 指定脚本文件名，如 rudder.lua。")
    flightlog.remote_path(filename)
    with live.cv:
        before = set(live.params) if live.complete() else None
    out = {}
    if not live.parameter("SCR_ENABLE")["value"]:
        if not enable_scripting:
            raise ValueError("SCR_ENABLE 为 0，脚本不会运行；去掉 enable_scripting=false 让本工具打开它。")
        out["scr_enable"] = live.parameter("SCR_ENABLE", 1)
    with board_for(None, 57600, "写入飞控文件") as board:
        folder = flightlog.find_dir(board, flightlog.SCRIPT_DIRS)
        if folder is None:
            # A Pixhawk SD card has /APM; SITL keeps scripts in its working directory.
            candidate = flightlog.SCRIPT_DIRS[0] if flightlog.find_dir(board, ("/APM",)) else flightlog.SCRIPT_DIRS[1]
            try:
                flightlog.make_dir(board, candidate)
            except flightlog.RemoteError as exc:
                raise ValueError(f"飞控上没有 scripts 目录且无法创建（{exc}），请确认已插 SD 卡。") from exc
            folder = out["created_dir"] = candidate
        remote = f"{folder}/{filename}"
        written = flightlog.write_file(board, remote, data, 60)
    out["upload"] = {"remote": remote, "bytes": len(data), **written}
    if not written["verified"]:
        out["note"] = "飞控上的文件与本机内容校验不一致，没有重启；请重试。"
        return out
    mark = live.event_id
    out["reboot"] = {k: v for k, v in live.reboot(wait_s).items() if k != "messages"}
    time.sleep(2)  # MEMINFO and late script output after the parameter table is in
    with live.cv:
        events = [e for e in live.events if e["id"] > mark]
        free = live.free_memory()
        after = {n: live.params[n][1] for n in live.indices.values()} if live.complete() else None
    stem = Path(filename).stem.lower()
    out["script_errors"] = [e["text"] for e in events if e["severity"] <= 3
                            and any(w in e["text"].lower() for w in (*SCRIPT_WORDS, stem))]
    out["messages_after_reboot"] = [e["text"] for e in events][-25:]
    if before is not None and after is not None:
        out["new_parameters"] = {n: after[n] for n in sorted(set(after) - before)}
    out["free_memory_bytes"] = free
    notes = []
    if out["script_errors"]:
        notes.append("脚本报错，见 script_errors。")
    if not out["reboot"].get("parameters_complete"):
        notes.append("重启后参数还没收齐，新增参数稍后用 list_parameters 查看。")
    if free is not None and free < LOW_MEMORY:
        notes.append(f"飞控剩余内存约 {free // 1024} KB：需要临时开线程的功能（如罗盘校准）可能启动失败，"
                     "届时先 SCR_ENABLE=0 重启再做，或调小 SCR_HEAP_SIZE。")
    out["note"] = " ".join(notes) or "脚本已部署，未发现脚本报错。"
    return out


@tool
def delete_board_file(path: RemotePath, directory: bool = False,
                      port: Port | None = None, baud: Baud = 57600) -> dict:
    """Delete one file from the SD card (disarmed, permanent). directory=true removes an empty folder."""
    with board_for(port, baud, "删除飞控文件") as board:
        remote = flightlog.resolve(board, path)
        flightlog.remove(board, remote, directory)
    return {"deleted": remote}


@tool
def make_board_dir(path: RemotePath, port: Port | None = None, baud: Baud = 57600) -> dict:
    """Create a folder on the SD card (disarmed), e.g. /APM/scripts; created is false if it already exists."""
    with board_for(port, baud, "写入飞控文件") as board:
        remote = flightlog.remote_path(path)
        return {"path": remote, "created": flightlog.make_dir(board, remote)}


# ---------------- local log analysis ----------------
@tool
def list_local_logs() -> list[dict]:
    """List local logs: downloaded .BIN files (MPMCP_LOG_DIR, default the data folder) and .tlog files from start_live."""
    found = {p.resolve() for folder in (LOGS, DATA / "tlogs") if folder.exists()
             for pattern in ("*.BIN", "*.bin", "*.tlog") for p in folder.glob(pattern)}
    files = sorted(found, key=lambda p: p.stat().st_mtime, reverse=True)
    return [{"path": str(p), "format": "tlog" if p.suffix.lower() == ".tlog" else "bin",
             "size_mb": round(p.stat().st_size / 2**20, 2),
             "modified": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(p.stat().st_mtime))} for p in files[:100]]


@tool
def log_overview(path: LocalPath) -> dict:
    """Overview of a .BIN or .tlog: duration, start time, firmware, mode changes, arming, error codes, messages,
    GPS and battery statistics, distance, and every message type and field (for log_series / plot_log).
    A .tlog also gives radio packet loss and signal strength."""
    return logtools.overview(absolute(path))


@tool
def log_series(path: LocalPath,
               fields: Annotated[list[str], Field(min_length=1, max_length=12, description="e.g. GPS.Spd, BAT.Volt, RCOU.C3, XKF1[0].Roll; for .tlog use MAVLink names such as VFR_HUD.groundspeed, SYS_STATUS.voltage_battery")],
               start_s: float | None = None, end_s: float | None = None,
               max_points: Annotated[int, Field(ge=2, le=2000)] = 200) -> dict:
    """Time series of .BIN or .tlog fields (seconds from log start) with units, descriptions, min/max/mean and
    downsampled points."""
    summary, _ = logtools.series(absolute(path), fields, start_s, end_s, max_points)
    return summary


@tool
def log_parameters(path: LocalPath, search: str = "") -> dict:
    """Parameters recorded in a log, filtered by name fragment; for a .tlog, those synced while connected."""
    values = logtools.parameters(absolute(path), search)
    return {"count": len(values), "parameters": values}


@tool
def plot_log(path: LocalPath,
             fields: Annotated[list[str], Field(min_length=1, max_length=12)],
             start_s: float | None = None, end_s: float | None = None):
    """Plot log fields (fields with the same unit share a panel); returns the image and its saved path."""
    out = DATA / "plots" / f"{Path(path).stem}-{stamp()}.png"
    stats = logtools.plot(absolute(path), fields, out, start_s, end_s)
    return [Image(path=out), {"path": str(out), "stats": stats}]


@tool
def plot_log_track(path: LocalPath):
    """Plot the GPS track of a .BIN or .tlog coloured by speed, with mission waypoints and mode changes."""
    out = DATA / "plots" / f"{Path(path).stem}-track-{stamp()}.png"
    stats = logtools.plot_track(absolute(path), out)
    return [Image(path=out), {"path": str(out), **stats}]


@tool
def diagnose_log(path: LocalPath) -> dict:
    """Automatic log diagnosis (like Mission Planner's Auto Analysis): vibration and clipping, compass (field,
    offsets, motor-current interference), GPS (fix loss, glitches, satellites, HDOP), EKF innovations, battery sag
    and resistance, board Vcc, CPU and loop time, error codes and failsafes. Each check gives OK/WARN/FAIL/NA,
    a one-line verdict and the numbers behind it. Onboard .BIN logs only (a .tlog is sampled too slowly)."""
    return diagnose(absolute(path))


@tool
def analyze_log(path: LocalPath) -> dict:
    """Summarise GPS, compass offsets, calibration and arming messages from a local .BIN or .tlog (compass troubleshooting)."""
    with contextlib.redirect_stdout(sys.stderr):
        return summarize(absolute(path))


def main():
    mcp.run(transport="stdio")


if __name__ == "__main__":
    main()
