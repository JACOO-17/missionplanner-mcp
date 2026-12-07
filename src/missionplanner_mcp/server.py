import atexit
import contextlib
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Annotated, Literal

from pydantic import Field
from mcp.server.fastmcp import FastMCP, Image
from . import flightlog
from .flightlog import connected, directory, download, list_ports
from .analysis import summarize
from .diagnose import diagnose
from .live import Live
from .viewer import Viewer
from . import logtools
from . import mission as missions
from . import paramfiles
from . import survey

@contextlib.asynccontextmanager
async def quiet_stdout(app):
    """The stdio transport has already wrapped the real stdout. pymavlink and DFReader print
    diagnostics with print(); send those to stderr so they never corrupt protocol frames."""
    sys.stdout = sys.stderr
    yield {}


mcp = FastMCP("missionplanner-mcp", lifespan=quiet_stdout)
Port = Annotated[str, Field(min_length=1, max_length=80,
                            description="串口名（如 COM3）、udpin:127.0.0.1:14551 或 tcp:127.0.0.1:5760")]
Baud = Annotated[int, Field(ge=1200, le=3000000, description="飞控与接收端配置的波特率，网络连接时忽略")]
Name = Annotated[str, Field(pattern=r"^[A-Za-z0-9_]{1,16}$")]
Value = Annotated[float, Field(allow_inf_nan=False)]
MissionType = Literal["mission", "fence", "rally"]
LocalPath = Annotated[str, Field(min_length=3, max_length=400, description="本机绝对路径")]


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
@mcp.tool()
def list_serial_ports() -> list[dict]:
    """列出本机可用串口和设备描述。"""
    return [{"port": p.device, "description": p.description} for p in list_ports.comports()]


@mcp.tool()
def start_live(port: Port, baud: Baud = 57600, record_tlog: bool = True) -> dict:
    """建立持续连接：接收遥测、飞控消息和全部参数，之后参数、航点、模式、日志工具都走这条链路。
    port 可为串口、udpin:127.0.0.1:端口（地面站转发）或 tcp:主机:端口（SITL 模拟器、机载转发）。
    返回仅本机可打开的实时监视页（含地图）。默认像 Mission Planner 一样把收发的遥测录成 .tlog（数据目录 tlogs），
    stop_live 后可用 log_overview / log_series / plot_log_track 分析。重复调用同一连接可取回网址。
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


@mcp.tool()
def stop_live() -> dict:
    """关闭本地监视页并释放实时会话的串口或网络端口。"""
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


@mcp.tool()
def get_live_state(include_raw: bool = False) -> dict:
    """飞行数据：模式、锁定、位置、航速、航向、GPS、电池、航点距离、当前航点及各类数据年龄。
    include_raw=true 时附带全部原始 MAVLink 遥测字段。
    """
    return current().state(raw=include_raw)


@mcp.tool()
def get_live_messages(after: Annotated[int, Field(ge=0)] = 0,
                      max_severity: Annotated[int, Field(ge=0, le=7)] = 7,
                      limit: Annotated[int, Field(ge=1, le=200)] = 60) -> dict:
    """按游标获取本次连接的飞控消息；max_severity=4 包含警告和更严重的消息。"""
    return current().messages(after, max_severity, limit)


# ---------------- parameters ----------------
@mcp.tool()
def list_parameters(search: str = "", offset: Annotated[int, Field(ge=0)] = 0,
                    limit: Annotated[int, Field(ge=1, le=250)] = 100,
                    wait_complete_s: Annotated[int, Field(ge=0, le=180, description=(
                        "参数表还没收齐时最多等这么多秒再返回，0 表示立即返回"))] = 0) -> dict:
    """查询当前飞控的全部参数表，可按名称片段搜索和分页。连接或重启后先给 wait_complete_s（如 60）等参数收齐。
    参数默认经 MAVFTP 一次读取整张表（数秒），飞控不支持时自动改为逐条同步。"""
    live = current()
    if wait_complete_s:
        live.wait_parameters(wait_complete_s)
    return live.table(search, offset, limit)


@mcp.tool()
def refresh_parameters(wait_complete_s: Annotated[int, Field(ge=0, le=180)] = 0) -> dict:
    """清空本次参数缓存，重新向飞控读取完整参数表；wait_complete_s 大于 0 时等到收齐再返回。"""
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


@mcp.tool()
def read_parameter(name: Name) -> dict:
    """向飞控查询一个参数的当前值和 MAVLink 类型。"""
    return current().parameter(name)


def vehicle_and_version():
    """Parameter metadata differs per vehicle; pick the file for the connected firmware."""
    return (session.vehicle(), session.firmware()) if session else ("Rover", None)


def metadata_for(names):
    vehicle, version = vehicle_and_version()
    return paramfiles.describe(names, version, vehicle)


@mcp.tool()
def describe_parameters(names: Annotated[list[Name], Field(max_length=60)] = [], search: str = "") -> dict:
    """查参数说明（Mission Planner 参数说明库）：显示名、说明、单位、范围、可选值、位掩码和是否需重启。
    给 names 查指定参数；或给 search 按名称片段搜索说明库和飞控当前参数（最多 60 条）。连接时附带当前值。
    Lua 脚本创建的参数不在说明库中，只返回当前值。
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


@mcp.tool()
def set_parameter(name: Name, value: Value) -> dict:
    """修改一个飞控参数。读取原值，在上锁状态写入，独立回读并返回 verified；超出说明库范围时附 warnings。"""
    return annotate([current().parameter(name, value)])[0]


@mcp.tool()
def set_parameters(values: Annotated[dict[Name, Value], Field(min_length=1, max_length=300)]) -> dict:
    """批量修改参数，如 {"CRUISE_SPEED": 2, "WP_RADIUS": 3}。逐个写入并回读，返回每项 verified。"""
    results = annotate(current().parameters(values))
    return {"verified_all": all(r.get("verified") for r in results), "results": results,
            "reboot_required": sorted(r["name"] for r in results if r.get("reboot_required"))}


@mcp.tool()
def save_parameter_file(path: LocalPath | None = None) -> dict:
    """把飞控全部参数保存为 Mission Planner 格式的 .param 文件（NAME,VALUE）。不给 path 时存到数据目录的 params 子目录。"""
    live = current()
    values = live.snapshot()
    target = absolute(path) if path else DATA / "params" / f"params-{stamp()}.param"
    summary = live.summary()
    paramfiles.write_param_file(target, values, f"saved by missionplanner-mcp {stamp()} from {live.port}, "
                                f"firmware {summary.get('firmware')}")
    return {"path": str(target), "count": len(values)}


ExcludeCalibration = Annotated[bool, Field(description=(
    "导入到另一块（新）飞控时设为 true：不写加速度计/陀螺仪/罗盘的偏移和比例、温度校准、AHRS_TRIM，"
    "以及罗盘 USE/EXTERNAL/ORIENT（新板识别罗盘的顺序可能不同）。恢复同一块飞控的备份时保持 false"))]


@mcp.tool()
def compare_parameter_file(path: LocalPath, exclude_calibration: ExcludeCalibration = False) -> dict:
    """把 .param/.parm 文件与飞控当前参数对比，列出不同的值、飞控上没有的参数和按板卡跳过的参数。"""
    wanted, problems = paramfiles.read_param_file(absolute(path))
    result = paramfiles.diff(current().snapshot(), wanted, exclude_calibration=exclude_calibration)
    return {"file_count": len(wanted), "unreadable_lines": problems[:20], **result}


@mcp.tool()
def apply_parameter_file(path: LocalPath, apply: bool = False, include_board_specific: bool = False,
                         exclude_calibration: ExcludeCalibration = False,
                         reboot_and_retry: Annotated[bool, Field(description=(
                             "写入后若有需重启的参数或飞控上暂时没有的参数（如 SCR_ENABLE=1 后才出现的 SCR_*），"
                             "自动重启、等参数重新收齐后补写，最多 3 轮，直到没有可补的为止"))] = False,
                         only: Annotated[list[Name], Field(max_length=300)] = []) -> dict:
    """把参数文件写入飞控。默认 apply=false 只预览差异；确认后 apply=true 逐个写入并回读。
    默认跳过传感器 ID、统计计数等板卡相关参数；换新飞控时加 exclude_calibration=true，
    一次写完再加 reboot_and_retry=true。only 可限定只写其中某些参数。写入前会自动备份当前参数。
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


@mcp.tool()
def set_telemetry_rate(hz: Annotated[int | None, Field(ge=1, le=50, description="各数据流的统一速率")] = None,
                       message_rates: Annotated[dict[MessageName, Annotated[float, Field(ge=-1, le=100)]],
                                                Field(max_length=20, description="单独设置某些消息，如 {\"ATTITUDE\": 10}；0 停发，-1 恢复默认")] = {},
                       persist_channel: Annotated[int | None, Field(ge=1, le=8, description=(
                           "同时写入飞控参数让速率重启后保持：MAVn_*（4.7 及以后）或 SR(n-1)_*。"
                           "1 通常是 USB（SERIAL0），2 是 TELEM1 数传"))] = None) -> dict:
    """数传速率（Mission Planner 的 Telemetry Rates）：请求飞控按 hz 发送状态、位置、姿态、遥控等数据流，
    或单独调某条消息的速率；之后每次重连都会重新请求。返回实测速率 measured_hz。
    窄带数传（如 57600 波特 SiK）建议 2–4 Hz；USB 和网络可到 10 Hz 以上。经 Mission Planner 转发时它也会请求速率，以后到者为准。"""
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
@mcp.tool()
def set_mode(mode: Annotated[str, Field(description="MANUAL、HOLD、AUTO、GUIDED、RTL、SMART_RTL、LOITER、ACRO、STEERING 等")]) -> dict:
    """切换飞行模式，并用心跳确认。"""
    return current().set_mode(mode)


@mcp.tool()
def arm_disarm(arm: bool, force: bool = False) -> dict:
    """解锁（arm=true）或上锁（arm=false）。解锁后电机可能立即响应，载具须在安全位置并拆桨或有人看护。
    force=true 跳过解锁检查或强制上锁，仅在用户明确要求时使用。失败时返回最近飞控消息说明原因。
    """
    return current().arm(arm, force)


@mcp.tool()
def reboot_autopilot(wait_s: Annotated[int, Field(ge=0, le=180, description=(
        "大于 0 时等飞控重新上线、参数表重新收齐再返回（USB 串口会自动重连），并附带重启后的飞控消息"))] = 0) -> dict:
    """重启飞控（须已上锁）。修改 reboot_required 参数后使用；给 wait_s（如 90）一步等到重启完成。"""
    return current().reboot(wait_s)


@mcp.tool()
def preflight_check() -> dict:
    """下水/起飞前自检：让飞控立即运行解锁前检查，收集所有 PreArm 失败原因，并解读传感器健康、GPS、EKF、
    振动、电池、飞控供电和数传信号。ready_to_arm 为 true 表示飞控此刻允许解锁；problems 列出需要处理的项。"""
    return current().preflight()


@mcp.tool()
def guided_goto(lat: Annotated[float | None, Field(ge=-90, le=90)] = None,
                lon: Annotated[float | None, Field(ge=-180, le=180)] = None,
                north_m: Annotated[float | None, Field(ge=-20000, le=20000)] = None,
                east_m: Annotated[float | None, Field(ge=-20000, le=20000)] = None,
                alt_m: Annotated[float, Field(ge=-100, le=10000, description="相对 Home 高度，船和车忽略")] = 0,
                speed_ms: Annotated[float | None, Field(gt=0, le=100)] = None,
                max_distance_m: Annotated[float, Field(gt=0, le=50000)] = 1000) -> dict:
    """引导模式去一个点：给 lat/lon，或给相对当前位置的 north_m/east_m（如北 50 米）。不在 GUIDED 时先切换。
    已解锁时载具会立即开过去，到点后原地保持（船会在点附近徘徊）。目标远于 max_distance_m 时拒绝。
    返回 confirmed 表示飞控已回报同一目标点。之后可用 resume_mission 回到航线。"""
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


@mcp.tool()
def change_speed(speed_ms: Annotated[float, Field(gt=0, le=100)]) -> dict:
    """修改当前目标航速（m/s，MAV_CMD_DO_CHANGE_SPEED）。在 AUTO、GUIDED、RTL 等自动模式下生效，
    AUTO 中会被后续航点里的 DO_CHANGE_SPEED 覆盖；永久修改巡航速度请改 CRUISE_SPEED（船/车）或 WPNAV_SPEED 等参数。"""
    return current().change_speed(speed_ms)


@mcp.tool()
def resume_mission(seq: Annotated[int, Field(ge=1, le=65535, description="下一个要执行的航点序号，第 1 项是第一个真实航点")]) -> dict:
    """回到航线：把下一个航点设为 seq，再切到 AUTO，从该航点继续执行。用于引导绕行后从指定航点接回任务。
    已解锁时会立即开始执行。resumed 为 true 表示模式和当前航点都已确认。"""
    return current().resume_mission(seq)


@mcp.tool()
def compass_calibration(action: Literal["start", "status", "accept", "cancel", "fixed_yaw"],
                        compass_mask: Annotated[int, Field(ge=0, le=255, description="要校准的罗盘位掩码，0 表示全部")] = 0,
                        autosave: bool = True,
                        yaw_deg: Annotated[float | None, Field(ge=0, lt=360, description="fixed_yaw 用：船头真实航向（相对真北）")] = None,
                        lat: Annotated[float | None, Field(ge=-90, le=90)] = None,
                        lon: Annotated[float | None, Field(ge=-180, le=180)] = None,
                        wait_s: Annotated[int, Field(ge=0, le=60, description=(
                            "status 用：最多等这么多秒，校准出结果就立即返回"))] = 0) -> dict:
    """罗盘校准（须上锁）。机载校准：action=start 后把飞控或整船绕各轴缓慢翻转，status（可带 wait_s）查看进度和结果。
    start 自动请求 2 Hz 进度（数传链路也能看到实时进度），列出参与校准的罗盘（型号、总线、内置/外置），
    并识别飞控内存不足开不了校准线程的情况；status 给出数据新鲜度、飞控转动速度、进度停滞提示，
    失败时在 why 中说明原因（拟合误差超门槛、方向不符、磁场强度不符、偏移过大）。
    autosave=false 时成功后用 accept 保存，cancel 放弃。
    船太大无法翻转时用 fixed_yaw（Mission Planner 的 Large Vehicle MagCal）：船头对准已知真航向静止，给 yaw_deg，
    飞控按当地地磁模型一次算出偏移；需要 GPS 定位，或给 lat/lon。两种方式完成后都要重启飞控。"""
    live = current()
    if action == "fixed_yaw":
        if yaw_deg is None:
            raise ValueError("fixed_yaw 需要 yaw_deg（船头真实航向）。")
        if (lat is None) != (lon is None):
            raise ValueError("lat 和 lon 要同时给。")
        return live.compass_fixed_yaw(yaw_deg, compass_mask, lat or 0, lon or 0)
    return live.compass_cal(action, compass_mask, autosave, wait_s)


@mcp.tool()
def rc_calibration(action: Literal["start", "status", "apply", "cancel"]) -> dict:
    """遥控器校准（Mission Planner 的 Radio Calibration，须上锁）：start 后把每个摇杆和开关推到两头，再让摇杆回中；
    status 预览每个通道记录到的最小/最大/中位和将写入的 RCn_MIN/MAX/TRIM；apply 写入并回读核对，cancel 放弃。
    没有拨动过（范围小于 300 µs）的通道不会改。多旋翼和固定翼的油门通道中位取最低值。"""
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


@mcp.tool()
def motor_test(motor: Annotated[str, Field(pattern=r"^(throttle|steering|throttle_left|throttle_right|mainsail|[1-9]|1[0-2])$",
                                           description="船/车：throttle、steering、throttle_left、throttle_right、mainsail；"
                                                       "多旋翼：电机测试序号 1–12（1 是 A 号电机，按顺时针）")],
               throttle_pct: Annotated[float | None, Field(ge=-60, le=60, description="油门百分比；船/车负值为倒车，转向为左右打舵比例")] = None,
               pwm: Annotated[int | None, Field(ge=900, le=2100)] = None,
               seconds: Annotated[float, Field(gt=0, le=10)] = 2) -> dict:
    """电机测试（Mission Planner 的 Motor Test）：在上锁状态让一个推进器或舵机按给定油门转 seconds 秒，核对输出是否变化。
    船在岸上测试时推进器会空转，请让桨远离人和缆绳；多旋翼务必拆桨。throttle_pct 和 pwm 二选一，默认 10%。
    返回 outputs_moved 列出实际变化的输出通道、功能和峰值 PWM；失败时返回飞控给出的原因。"""
    if throttle_pct is not None and pwm is not None:
        raise ValueError("throttle_pct 和 pwm 二选一。")
    number = ROVER_MOTORS.get(motor) or int(motor)
    live = current()
    if motor in ROVER_MOTORS and live.vehicle() != "Rover":
        raise ValueError(f"{motor} 只用于船和车；{live.vehicle()} 请用电机序号 1–12。")
    kind, value = (1, pwm) if pwm is not None else (0, 10 if throttle_pct is None else throttle_pct)
    return live.motor_test(number, kind, value, seconds)


@mcp.tool()
def servo_test(channel: Annotated[int, Field(ge=1, le=16)], pwm: Annotated[int, Field(ge=800, le=2200)],
               hold_s: Annotated[float | None, Field(gt=0, le=30, description="保持几秒后恢复原 PWM；不给则一直保持")] = None) -> dict:
    """舵机/继电器输出测试（DO_SET_SERVO，Mission Planner 的 Servo Output 页）：把一个输出通道设为指定 PWM，
    用 SERVO_OUTPUT_RAW 确认。只对 SERVOn_FUNCTION 为 0 或 RCIN 直通的通道有效，常用于云台、抓手、采样器、灯。"""
    return current().servo_test(channel, pwm, hold_s)


@mcp.tool()
def send_command(command: Annotated[str, Field(description="MAV_CMD 名称或编号，如 DO_SET_SERVO、PREFLIGHT_CALIBRATION")],
                 params: Annotated[list[Value], Field(max_length=7)] = []) -> dict:
    """发送任意 MAVLink COMMAND_LONG（最多 7 个参数）并返回飞控 ACK 结果。用于其他工具没覆盖的操作。"""
    return current().generic(missions.command_id(command), params)


# ---------------- missions ----------------
def mission_result(kind, items, start=None):
    out = {"mission_type": kind, "count": len(items), "items": items}
    if kind == "mission":
        out["route"] = missions.route_length(items[1:], (items[0]["lat"], items[0]["lon"]) if items else start)
    return out


@mcp.tool()
def download_mission(mission_type: MissionType = "mission", save_path: LocalPath | None = None) -> dict:
    """从飞控读取航线（mission）、围栏（fence）或集结点（rally）。mission 的第 0 项是 Home。
    给 save_path 时同时保存为 Mission Planner .waypoints 文件。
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


@mcp.tool()
def upload_mission(items: Annotated[list[dict], Field(max_length=700, description=(
                       "航点列表，每项如 {\"command\":\"WAYPOINT\",\"lat\":-35.3632,\"lon\":149.1652}；"
                       "可选 alt、param1-4、frame、autocontinue。常用命令：WAYPOINT、LOITER_TIME(param1 秒)、"
                       "DO_CHANGE_SPEED(param2 m/s)、RETURN_TO_LAUNCH、DO_SET_SERVO(param1 通道,param2 PWM)、"
                       "fence 用 FENCE_POLYGON_VERTEX_INCLUSION/EXCLUSION、FENCE_CIRCLE_INCLUSION(param1 半径)，"
                       "rally 用 RALLY_POINT"))] = [],
                   path: LocalPath | None = None, mission_type: MissionType = "mission") -> dict:
    """上传航线/围栏/集结点并读回核对。items 是不含 Home 的航点（会自动在第 0 项补 Home）；
    或给 path 上传 Mission Planner .waypoints 文件（文件第 0 行即 Home，按原样上传）。空列表即清空。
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


@mcp.tool()
def clear_mission(mission_type: MissionType = "mission") -> dict:
    """清空飞控上的航线、围栏或集结点。"""
    return current().mission_clear(mission_type)


@mcp.tool()
def set_current_waypoint(seq: Annotated[int, Field(ge=0, le=65535)]) -> dict:
    """设置 AUTO 模式下一个要执行的航点序号（第 1 项是第一个真实航点）。"""
    return current().mission_set_current(seq)


@mcp.tool()
def save_mission_file(items: list[dict], path: LocalPath, mission_type: MissionType = "mission") -> dict:
    """不连接飞控，把航点列表存为 Mission Planner .waypoints 文件，便于先规划后上传。
    mission 类型时第一项视为 Home。"""
    plan = [missions.normalize(item, seq) for seq, item in enumerate(items)]
    if mission_type == "fence":
        plan = fill_fence_counts(plan)
    missions.write_waypoints(absolute(path), plan)
    return {"path": str(absolute(path)), **mission_result(mission_type, plan)}


Vertex = Annotated[list[Annotated[float, Field(allow_inf_nan=False)]], Field(min_length=2, max_length=2)]


@mcp.tool()
def plan_survey(polygon: Annotated[list[Vertex], Field(min_length=3, max_length=100,
                                                       description="测区顶点 [[lat, lon], ...]，按边界顺序排列")],
                spacing_m: Annotated[float, Field(ge=0.5, le=2000, description="相邻航线间距，测深/扫测时取声呐或相机覆盖宽度减去重叠")],
                angle_deg: Annotated[float | None, Field(ge=0, lt=180, description="航线方向（0 为南北向，90 为东西向）；默认沿最长边")] = None,
                margin_m: Annotated[float, Field(ge=0, le=1000, description="每条航线两端距边界的余量")] = 0,
                speed_ms: Annotated[float | None, Field(gt=0, le=50)] = None,
                alt_m: Annotated[float, Field(ge=-100, le=10000, description="相对 Home 高度，船和车忽略")] = 0,
                return_home: bool = False,
                save_path: LocalPath | None = None,
                upload: bool = False) -> dict:
    """测区航线（类似 Mission Planner 的 Survey Grid）：在多边形内生成平行往返的“割草机”航线，用于测深、扫测、巡检。
    已连接时从离船最近的角开始。默认只返回航点预览；给 save_path 存成 .waypoints，upload=true 上传到飞控并读回核对。
    speed_ms 会在开头插入 DO_CHANGE_SPEED，return_home 在末尾加返航。"""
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


@mcp.tool()
def list_board_logs(port: Port | None = None, baud: Baud = 57600,
                    offset: Annotated[int, Field(ge=0, le=4294967295)] = 0) -> dict:
    """列出飞控 SD 卡 /APM/LOGS 的日志（须上锁）。省略 port 时使用实时连接。
    首次 offset 取 0，之后使用 next_offset，到 null 为止。
    """
    with board_for(port, baud) as board:
        return directory(board, offset)


@mcp.tool()
def download_board_log(filename: Annotated[str, Field(pattern=r"^[0-9]{1,10}\.[bB][iI][nN]$")],
                       port: Port | None = None, baud: Baud = 57600,
                       seconds: Annotated[int, Field(ge=1, le=25)] = 15) -> dict:
    """从已上锁的飞控下载已结束的日志，省略 port 时使用实时连接。seconds 是本次读取时间预算。
    complete 为 false 时重复调用续传，true 时返回已通过飞控 CRC 校验的本地路径。
    """
    with board_for(port, baud) as board:
        return download(board, filename, LOGS, seconds)


# ---------------- onboard files (MAVFTP) ----------------
RemotePath = Annotated[str, Field(min_length=1, max_length=200, description=(
    "飞控上的路径，如 /APM/scripts/rudder.lua；只写文件名（如 rudder.lua）时放在 scripts 目录"))]
FILE_LIMIT = 2 * 2**20
TEXT_TYPES = {".lua", ".txt", ".param", ".parm", ".json", ".csv", ".log", ".cfg", ".waypoints", ".md"}


@mcp.tool()
def list_board_files(path: RemotePath | None = None, offset: Annotated[int, Field(ge=0, le=4294967295)] = 0,
                     port: Port | None = None, baud: Baud = 57600) -> dict:
    """列出飞控 SD 卡上的文件和目录（MAVFTP，须上锁）。不给 path 时列 Lua 脚本目录 /APM/scripts（SITL 为 scripts）；
    / 为根目录，/APM 下有 LOGS、scripts 等。首次 offset 取 0，之后用 next_offset 翻页。"""
    with board_for(port, baud, "访问飞控文件") as board:
        if path is None:
            folder = flightlog.find_dir(board, flightlog.SCRIPT_DIRS)
            if folder is None:
                return {"path": None, "entries": [], "next_offset": None,
                        "note": "飞控上还没有 scripts 目录；用 make_board_dir 创建 /APM/scripts，或 SCR_ENABLE=1 后重启。"}
        else:
            folder = flightlog.remote_path(path)
        return flightlog.list_dir(board, folder, offset)


@mcp.tool()
def download_board_file(path: RemotePath, save_path: LocalPath | None = None,
                        seconds: Annotated[int, Field(ge=1, le=60)] = 25,
                        port: Port | None = None, baud: Baud = 57600) -> dict:
    """从飞控 SD 卡下载一个文件（最大 2 MB，须上锁），按飞控端 CRC32 校验后保存到本机。
    Lua 脚本等文本文件同时在 text 中返回内容。日志请用 download_board_log。"""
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


@mcp.tool()
def upload_board_file(path: RemotePath, local_path: LocalPath | None = None,
                      text: Annotated[str | None, Field(max_length=200000)] = None,
                      seconds: Annotated[int, Field(ge=1, le=60)] = 30,
                      port: Port | None = None, baud: Baud = 57600) -> dict:
    """把本机文件（local_path）或直接给出的文本内容（text，如一段 Lua 脚本）写到飞控 SD 卡（须上锁），
    同名文件会被覆盖，写完按飞控端 CRC32 核对。Lua 脚本需 SCR_ENABLE=1，上传后重启飞控或
    send_command SCRIPTING [3]（重启脚本引擎）才会运行；用 get_live_messages 看脚本输出和报错。"""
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


@mcp.tool()
def deploy_lua_script(local_path: LocalPath | None = None,
                      text: Annotated[str | None, Field(max_length=200000)] = None,
                      name: Annotated[str | None, Field(pattern=r"^[A-Za-z0-9_.\-]{1,60}\.lua$", description=(
                          "飞控上的脚本文件名；给 local_path 时默认用本机文件名"))] = None,
                      enable_scripting: bool = True,
                      wait_s: Annotated[int, Field(ge=20, le=180)] = 90) -> dict:
    """一步部署 Lua 脚本（须上锁，走实时连接）：需要时把 SCR_ENABLE 设为 1，确保 scripts 目录存在，上传并按飞控端
    CRC32 校验，重启飞控并等参数重新收齐，然后报告脚本报错、重启后的飞控消息、脚本新增的参数（如 param:add_table
    建的参数，可在全部参数表里修改）和飞控剩余内存。内存紧张时提醒罗盘校准可能开不了线程。"""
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


@mcp.tool()
def delete_board_file(path: RemotePath, directory: bool = False,
                      port: Port | None = None, baud: Baud = 57600) -> dict:
    """删除飞控 SD 卡上的一个文件（须上锁，不可恢复）。directory=true 删除空目录。"""
    with board_for(port, baud, "删除飞控文件") as board:
        remote = flightlog.resolve(board, path)
        flightlog.remove(board, remote, directory)
    return {"deleted": remote}


@mcp.tool()
def make_board_dir(path: RemotePath, port: Port | None = None, baud: Baud = 57600) -> dict:
    """在飞控 SD 卡上创建目录（须上锁），如 /APM/scripts。目录已存在时 created 为 false。"""
    with board_for(port, baud, "写入飞控文件") as board:
        remote = flightlog.remote_path(path)
        return {"path": remote, "created": flightlog.make_dir(board, remote)}


# ---------------- local log analysis ----------------
@mcp.tool()
def list_local_logs() -> list[dict]:
    """列出本机日志：下载的飞控 .BIN（MPMCP_LOG_DIR，默认为数据目录）和 start_live 录的 .tlog（数据目录 tlogs）。"""
    found = {p.resolve() for folder in (LOGS, DATA / "tlogs") if folder.exists()
             for pattern in ("*.BIN", "*.bin", "*.tlog") for p in folder.glob(pattern)}
    files = sorted(found, key=lambda p: p.stat().st_mtime, reverse=True)
    return [{"path": str(p), "format": "tlog" if p.suffix.lower() == ".tlog" else "bin",
             "size_mb": round(p.stat().st_size / 2**20, 2),
             "modified": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(p.stat().st_mtime))} for p in files[:100]]


@mcp.tool()
def log_overview(path: LocalPath) -> dict:
    """看 .BIN 或 .tlog 日志全貌：时长、开始时间、固件、模式切换、解锁/上锁、错误码、飞控消息、GPS 与电池统计、
    航程，以及日志里的所有消息类型和字段（供 log_series / plot_log 选字段）。tlog 还给出数传丢包率和信号强度。"""
    return logtools.overview(absolute(path))


@mcp.tool()
def log_series(path: LocalPath,
               fields: Annotated[list[str], Field(min_length=1, max_length=12, description="如 GPS.Spd、BAT.Volt、RCOU.C3、XKF1[0].Roll；.tlog 用 MAVLink 名，如 VFR_HUD.groundspeed、SYS_STATUS.voltage_battery")],
               start_s: float | None = None, end_s: float | None = None,
               max_points: Annotated[int, Field(ge=2, le=2000)] = 200) -> dict:
    """读取 .BIN 或 .tlog 字段的时间序列（相对日志开始的秒数），返回单位、说明、最小/最大/平均值和降采样数据点。"""
    summary, _ = logtools.series(absolute(path), fields, start_s, end_s, max_points)
    return summary


@mcp.tool()
def log_parameters(path: LocalPath, search: str = "") -> dict:
    """读取日志里记录的参数（可按名称片段筛选），用于事后核对当时的参数。tlog 里是连接时同步到的参数。"""
    values = logtools.parameters(absolute(path), search)
    return {"count": len(values), "parameters": values}


@mcp.tool()
def plot_log(path: LocalPath,
             fields: Annotated[list[str], Field(min_length=1, max_length=12)],
             start_s: float | None = None, end_s: float | None = None):
    """把日志字段画成曲线图（同单位的画在同一栏），返回图片和保存路径。"""
    out = DATA / "plots" / f"{Path(path).stem}-{stamp()}.png"
    stats = logtools.plot(absolute(path), fields, out, start_s, end_s)
    return [Image(path=out), {"path": str(out), "stats": stats}]


@mcp.tool()
def plot_log_track(path: LocalPath):
    """把 .BIN 或 .tlog 的 GPS 航迹画在经纬度图上（颜色表示航速），叠加任务航点和模式切换位置。"""
    out = DATA / "plots" / f"{Path(path).stem}-track-{stamp()}.png"
    stats = logtools.plot_track(absolute(path), out)
    return [Image(path=out), {"path": str(out), **stats}]


@mcp.tool()
def diagnose_log(path: LocalPath) -> dict:
    """日志自动诊断（类似 Mission Planner 的 Auto Analysis）：逐项检查振动与削顶、罗盘（磁场、偏移、电机电流干扰）、
    GPS（定位丢失、跳点、星数、HDOP）、EKF 创新比、电池压降与内阻、飞控供电 Vcc、CPU 与主循环、错误码和失控保护。
    每项给出 OK/WARN/FAIL/NA、一句结论和数值依据。只支持飞控 .BIN（tlog 采样率太低）。"""
    return diagnose(absolute(path))


@mcp.tool()
def analyze_log(path: LocalPath) -> dict:
    """读取本地 .BIN 或 .tlog，汇总 GPS、罗盘偏移及校准和解锁提示（罗盘排查专用）。"""
    with contextlib.redirect_stdout(sys.stderr):
        return summarize(absolute(path))


def main():
    mcp.run(transport="stdio")


if __name__ == "__main__":
    main()
