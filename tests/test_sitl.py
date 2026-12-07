"""End-to-end against real ArduRover firmware running as SITL (Mission Planner's simulator binary).

Skipped when ArduRover.exe is not found. Set MPMCP_SITL_EXE to point at it.
Runs for three to four minutes: it sets telemetry rates, tests motors and servos, calibrates the RC inputs
(stick movements sent as RC overrides from a second ground-station link), plans and uploads a survey, runs the
preflight check, arms a simulated motorboat, drives a mission with a guided detour, uploads a Lua script,
downloads, plots and diagnoses the log, runs both compass calibrations, reboots the autopilot, checks the session
reconnects and the script runs, and finally reads back the session's own telemetry log.
"""
import asyncio
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from pymavlink import mavutil


def documents():
    """The real Documents folder, which users often move off C:."""
    try:
        import winreg
        key = r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders"
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, key) as handle:
            return Path(os.path.expandvars(winreg.QueryValueEx(handle, "Personal")[0]))
    except (ImportError, OSError):
        return Path.home() / "Documents"


def find_sitl():
    # Mission Planner downloads the simulator here the first time you use its Simulation tab.
    candidates = [os.environ.get("MPMCP_SITL_EXE", ""),
                  documents() / "Mission Planner" / "sitl" / "ArduRover.exe",
                  Path.home() / "Documents" / "Mission Planner" / "sitl" / "ArduRover.exe"]
    return next((Path(c) for c in candidates if c and Path(c).is_file()), None)


SITL = find_sitl()
HOME = (-35.363261, 149.165230)  # ArduPilot's usual SITL location (CMAC, Canberra)
LUA = """function update()
  gcs:send_text(6, "hello from mpmcp lua")
  return update, 2000
end
return update()
"""
LUA_TABLE = """assert(param:add_table(48, "MPT_", 2), "MPT table")
assert(param:add_param(48, 1, "GAIN", 1.5), "MPT_GAIN")
"""
LUA_DEPLOY = """assert(param:add_table(49, "MPU_", 1), "MPU table")
assert(param:add_param(49, 1, "ON", 1), "MPU_ON")
function update()
  gcs:send_text(6, "deployed by mpmcp")
  return update, 1000
end
return update()
"""


@unittest.skipUnless(SITL, "ArduRover SITL not found; set MPMCP_SITL_EXE")
class SitlTests(unittest.TestCase):
    def test_full_ground_station_workflow(self):
        work = Path(tempfile.mkdtemp(prefix="mpmcp-sitl-"))
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        sim = subprocess.Popen([str(SITL), "--model", "motorboat", "--speedup", "1", "-w", "-I", "1",
                                "--home", f"{HOME[0]},{HOME[1]},20,0",
                                "--serial0", "udpclient:127.0.0.1:14598"],
                               cwd=work, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(3)
            asyncio.run(self.exercise(work))
        finally:
            # A reboot re-execs the cygwin SITL as a child process; kill the whole tree.
            subprocess.run(["taskkill", "/PID", str(sim.pid), "/T", "/F"], capture_output=True, check=False)
            sim.wait(10)
            # A rebooted simulator can outlive its parent; stop copies of this binary started by this test.
            subprocess.run(["powershell", "-NoProfile", "-Command",
                            f"Get-CimInstance Win32_Process | Where-Object {{ $_.ExecutablePath -eq '{SITL}' -and "
                            f"$_.CreationDate -ge [datetime]'{started}' }} | "
                            "ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"],
                           capture_output=True, check=False)
            time.sleep(1)
            shutil.rmtree(work, ignore_errors=True)

    async def exercise(self, work):
        env = {**os.environ, "MPMCP_DATA_DIR": str(work / "data")}
        spec = StdioServerParameters(command=sys.executable, args=["-m", "missionplanner_mcp"], env=env)
        async with stdio_client(spec) as pipes, ClientSession(*pipes) as client:
            await client.initialize()

            async def call(name, args=None, ok=True):
                out = await client.call_tool(name, args or {})
                if ok:
                    self.assertFalse(out.isError, f"{name}: {out.content}")
                texts = [c.text for c in out.content if c.type == "text"]
                images = [c for c in out.content if c.type == "image"]
                structured = out.structuredContent or {}
                if list(structured) == ["result"]:
                    data = structured["result"]
                else:
                    data = json.loads(texts[-1]) if texts and texts[-1][:1] in "[{" else (texts[-1] if texts else None)
                return (data, images) if images else data

            async def until(check, seconds, step=1.0):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    value = await check()
                    if value:
                        return value
                    await asyncio.sleep(step)
                self.fail(f"condition not reached in {seconds}s")

            start = await call("start_live", {"port": "tcp:127.0.0.1:5772"})
            self.assertTrue(start["online"], start)

            # ---- parameters: the whole table as one MAVFTP file ----
            table = await call("list_parameters", {"limit": 1, "wait_complete_s": 90})
            self.assertTrue(table["complete"], table)
            self.assertGreater(table["expected"], 500)
            self.assertEqual((await call("get_live_state"))["parameter_source"], "ftp")
            info = await call("describe_parameters", {"names": ["FRAME_CLASS", "CRUISE_SPEED"]})
            frame = info["parameters"][0]
            self.assertEqual(frame["values"]["2"], "Boat")
            self.assertEqual(frame["current"], 2)
            self.assertEqual(info["parameters"][1]["units"], "m/s")
            batch = await call("set_parameters", {"values": {"CRUISE_SPEED": 3, "WP_RADIUS": 2.5, "LOG_FILE_DSRMROT": 1}})
            self.assertTrue(batch["verified_all"], batch)
            warn = await call("set_parameter", {"name": "CRUISE_SPEED", "value": 150})
            self.assertIn("warnings", warn)  # outside documented 0..100; firmware decides
            int8 = await client.call_tool("set_parameter", {"name": "CRUISE_THROTTLE", "value": 150})
            self.assertTrue(int8.isError)  # int8 on the wire, refused before sending
            await call("set_parameter", {"name": "CRUISE_SPEED", "value": 3})
            saved = await call("save_parameter_file")
            self.assertEqual(saved["count"], table["expected"])
            same = await call("compare_parameter_file", {"path": saved["path"]})
            self.assertEqual(same["changed"], [])
            edited = work / "edited.param"
            edited.write_text(Path(saved["path"]).read_text().replace("CRUISE_SPEED,3\n", "CRUISE_SPEED,4.2\n"))
            preview = await call("apply_parameter_file", {"path": str(edited)})
            self.assertEqual((preview["applied"], preview["to_change"]), (False, 1))
            applied = await call("apply_parameter_file", {"path": str(edited), "apply": True})
            self.assertTrue(applied["verified_all"], applied)
            self.assertTrue(Path(applied["backup"]).is_file())
            self.assertAlmostEqual((await call("read_parameter", {"name": "CRUISE_SPEED"}))["value"], 4.2, 5)
            # Another board's calibration is left alone when importing to a replacement board.
            other = work / "other-board.param"
            other.write_text("CRUISE_SPEED,4.2\nCOMPASS_OFS_X,321\nINS_ACCOFFS_X,0.2\n")
            same_board = await call("apply_parameter_file", {"path": str(other)})
            self.assertEqual(same_board["to_change"], 2)
            new_board = await call("apply_parameter_file", {"path": str(other), "exclude_calibration": True})
            self.assertEqual((new_board["to_change"], new_board["skipped_calibration"]),
                             (0, ["COMPASS_OFS_X", "INS_ACCOFFS_X"]))

            # ---- telemetry rates: this link is the simulator's SERIAL1, MAVLink channel 2 ----
            rates = await call("set_telemetry_rate", {"hz": 5, "message_rates": {"ATTITUDE": 10}, "persist_channel": 2})
            self.assertEqual(rates["message_acks"], {"ATTITUDE": "ACCEPTED"})
            self.assertGreater(rates["measured_hz"]["GLOBAL_POSITION_INT"], 3.5, rates)
            self.assertGreater(rates["measured_hz"]["ATTITUDE"], 8, rates)
            self.assertTrue(rates["persisted"]["verified_all"], rates)
            self.assertEqual(rates["persisted"]["parameters"]["MAV2_POSITION"], 5)


            # ---- missions, fence, rally ----
            plan = [{"command": "WAYPOINT", "lat": HOME[0] + 0.0003, "lon": HOME[1]},
                    {"command": "DO_CHANGE_SPEED", "param2": 3},
                    {"command": "WAYPOINT", "lat": HOME[0] + 0.0003, "lon": HOME[1] + 0.0004},
                    {"command": "WAYPOINT", "lat": HOME[0], "lon": HOME[1] + 0.0004},
                    {"command": "RETURN_TO_LAUNCH"}]
            up = await call("upload_mission", {"items": plan})
            self.assertTrue(up["verified"], up)
            self.assertEqual(up["count"], 6)
            # Three ~35 m legs, plus the Home leg once the boat has a fix; never a leg from 0,0.
            self.assertTrue(60 < up["route"]["total_m"] < 150, up["route"])
            wp_file = work / "plan.waypoints"
            down = await call("download_mission", {"save_path": str(wp_file)})
            self.assertEqual([i["command"] for i in down["items"][1:]],
                             ["NAV_WAYPOINT", "DO_CHANGE_SPEED", "NAV_WAYPOINT", "NAV_WAYPOINT", "NAV_RETURN_TO_LAUNCH"])
            self.assertTrue((await call("upload_mission", {"path": str(wp_file)}))["verified"])
            fence = [{"command": "FENCE_POLYGON_VERTEX_INCLUSION", "lat": HOME[0] + dy, "lon": HOME[1] + dx}
                     for dy, dx in ((-.001, -.001), (.001, -.001), (.001, .001), (-.001, .001))]
            fence_up = await call("upload_mission", {"items": fence, "mission_type": "fence"})
            self.assertTrue(fence_up["verified"], fence_up)
            self.assertEqual([i["param1"] for i in fence_up["items"]], [4, 4, 4, 4])
            rally = await call("upload_mission", {"items": [{"command": "RALLY_POINT", "lat": HOME[0], "lon": HOME[1] - .0002}],
                                                  "mission_type": "rally"})
            self.assertTrue(rally["verified"], rally)
            await call("clear_mission", {"mission_type": "fence"})
            self.assertEqual((await call("download_mission", {"mission_type": "fence"}))["count"], 0)

            # ---- survey grid: plan, save, upload, and see it on the live map ----
            d = 1 / 111195.08
            area = [[HOME[0] + n * d, HOME[1] + e * d / .8149] for n, e in ((20, 10), (20, 130), (90, 150), (100, 30))]
            grid = await call("plan_survey", {"polygon": area, "spacing_m": 15, "speed_ms": 3, "return_home": True,
                                              "save_path": str(work / "survey.waypoints"), "upload": True})
            self.assertEqual(grid["lines"], 5)
            self.assertTrue(grid["upload"]["verified"], grid)
            self.assertEqual(grid["mission_items"], 1 + 10 + 1)
            self.assertTrue((work / "survey.waypoints").read_text().startswith("QGC WPL 110"))
            with urllib.request.urlopen(start["viewer_url"] + "state?track=0", timeout=5) as reply:
                shown = json.load(reply)["map"]
            self.assertEqual(len(shown["mission"]), 10)
            self.assertTrue((await call("upload_mission", {"path": str(wp_file)}))["verified"])  # back to the test route

            # ---- modes, arming and a real mission run ----
            self.assertTrue((await call("set_mode", {"mode": "HOLD"}))["confirmed_by_heartbeat"])
            bad = await client.call_tool("set_mode", {"mode": "ALT_HOLD"})
            self.assertTrue(bad.isError)

            async def positioned():  # 3D fix and EKF absolute horizontal position
                s = (await call("get_live_state"))["summary"]
                return s.get("gps", {}).get("fix_type", 0) >= 3 and s.get("ekf_flags", 0) & 16
            await until(positioned, 120, 2)

            async def ready():
                result = await call("preflight_check")
                return result if result["ready_to_arm"] else None
            check = await until(ready, 60, 3)
            self.assertEqual(check["problems"], [], check)
            self.assertGreaterEqual(check["gps"]["fix_type"], 3)
            self.assertIn("罗盘", [s["name"] for s in check["sensors"]])

            # ---- motor and servo output tests (disarmed; motor tests pass the same arming checks) ----
            throttle = await call("motor_test", {"motor": "throttle", "throttle_pct": 20, "seconds": 2})
            self.assertEqual(throttle["ack"], "ACCEPTED", throttle)
            self.assertEqual(throttle["outputs_moved"]["3"], {"function": "Throttle", "before": 1500, "peak": 1600})
            steer = await call("motor_test", {"motor": "steering", "throttle_pct": -30, "seconds": 1})
            self.assertEqual(list(steer["outputs_moved"]), ["1"], steer)
            self.assertEqual(steer["outputs_moved"]["1"]["peak"], 1350)
            skid = await call("motor_test", {"motor": "throttle_left", "seconds": 1})
            self.assertEqual(skid["outputs_moved"], {})  # a single-motor boat has no left/right thrusters
            self.assertIn("note", skid)
            servo = await call("servo_test", {"channel": 9, "pwm": 1800, "hold_s": 1})
            self.assertTrue(servo["confirmed"], servo)
            busy = await call("servo_test", {"channel": 3, "pwm": 1800})
            self.assertEqual(busy["ack"], "FAILED")
            self.assertTrue(any("in use" in m for m in busy["recent_messages"]), busy)

            # ---- RC calibration: a second ground station moves the "sticks" with RC overrides ----
            self.assertTrue((await call("rc_calibration", {"action": "start"}))["recording"])
            sticks = mavutil.mavlink_connection("tcp:127.0.0.1:5773", source_system=255)  # MAV_GCS_SYSID
            try:
                sticks.wait_heartbeat(timeout=10)
                for frame in ((1100, 1500, 1500), (1900, 1500, 1500), (1500, 1120, 1880),
                              (1500, 1880, 1120), (1504, 1496, 1500)):
                    for _ in range(6):
                        sticks.mav.rc_channels_override_send(sticks.target_system, sticks.target_component,
                                                             *frame, 1500, 0, 0, 0, 0)
                        await asyncio.sleep(.1)
            finally:
                sticks.close()
            preview = await call("rc_calibration", {"action": "status"})
            self.assertEqual([c["channel"] for c in preview["channels"] if c["moved"]], [1, 2, 3])
            self.assertEqual((preview["to_write"]["RC1_MIN"], preview["to_write"]["RC1_MAX"],
                              preview["to_write"]["RC1_TRIM"]), (1100, 1900, 1504))
            rc_done = await call("rc_calibration", {"action": "apply"})
            self.assertTrue(rc_done["verified_all"], rc_done)
            self.assertEqual((await call("read_parameter", {"name": "RC2_MAX"}))["value"], 1880)


            async def armed():
                result = await call("arm_disarm", {"arm": True})
                return result if result["armed"] else None
            await until(armed, 60, 3)

            async def auto():
                result = await call("set_mode", {"mode": "AUTO"})
                return result if result["confirmed_by_heartbeat"] else None
            await until(auto, 30, 2)

            async def moving():
                state = await call("get_live_state")
                s = state["summary"]
                return s if s.get("mission_current_seq", 0) >= 3 and s.get("groundspeed_ms", 0) > 0.5 else None
            summary = await until(moving, 90)
            self.assertEqual(summary["mode"], "AUTO")
            self.assertGreater(summary["gps"]["satellites"], 5)
            jump = await call("set_current_waypoint", {"seq": 4})
            self.assertTrue(jump["confirmed"], jump)

            # ---- guided detour, then rejoin the mission ----
            far = await client.call_tool("guided_goto", {"north_m": 5000, "east_m": 0})
            self.assertTrue(far.isError)  # beyond max_distance_m
            goto = await call("guided_goto", {"north_m": 40, "east_m": -20, "speed_ms": 2})
            self.assertTrue(goto["confirmed"], goto)
            self.assertEqual((goto["mode"], goto["speed"]["ack"]), ("GUIDED", "ACCEPTED"))

            async def heading_there():
                s = (await call("get_live_state"))["summary"]
                nav = s.get("navigation", {})
                return s if s["mode"] == "GUIDED" and nav.get("wp_dist_m", 999) < goto["distance_m"] - 5 else None
            await until(heading_there, 40)
            self.assertEqual((await call("change_speed", {"speed_ms": 3}))["ack"], "ACCEPTED")
            back = await call("resume_mission", {"seq": 2})
            self.assertTrue(back["resumed"], back)
            self.assertEqual((await call("get_live_state"))["summary"]["mode"], "AUTO")
            refused = await client.call_tool("set_parameter", {"name": "CRUISE_SPEED", "value": 2})
            self.assertTrue(refused.isError)  # never write parameters while armed
            await call("set_mode", {"mode": "HOLD"})
            self.assertFalse((await call("arm_disarm", {"arm": False}))["armed"])
            events = await call("get_live_messages")
            self.assertTrue(any("Mission" in e["text"] or "航点" in e["text"] for e in events["events"]), events)
            ack = await call("send_command", {"command": "DO_SET_SERVO", "params": [5, 1500]})
            self.assertEqual(ack["ack"], "ACCEPTED")

            # ---- onboard files: a Lua script that runs after the reboot below ----
            empty = await call("list_board_files")
            self.assertEqual(empty["entries"], [])  # SITL keeps scripts in its working directory
            self.assertTrue((await call("make_board_dir", {"path": "scripts"}))["created"])
            up = await call("upload_board_file", {"path": "hello.lua", "text": LUA})
            self.assertEqual((up["remote"], up["verified"]), ("scripts/hello.lua", True))
            self.assertIn("SCR_ENABLE", up["note"])
            blob = work / "blob.bin"
            blob.write_bytes(os.urandom(5000))
            self.assertTrue((await call("upload_board_file", {"path": "scripts/blob.bin", "local_path": str(blob)}))["verified"])
            files = await call("list_board_files", {"path": "scripts"})
            self.assertEqual(sorted(e["name"] for e in files["entries"]), ["blob.bin", "hello.lua"])
            got = await call("download_board_file", {"path": "hello.lua"})
            self.assertEqual(got["text"], LUA)
            copy = await call("download_board_file", {"path": "scripts/blob.bin", "save_path": str(work / "copy.bin")})
            self.assertEqual(Path(copy["path"]).read_bytes(), blob.read_bytes())
            self.assertEqual((await call("delete_board_file", {"path": "scripts/blob.bin"}))["deleted"], "scripts/blob.bin")
            gone = await client.call_tool("download_board_file", {"path": "scripts/blob.bin"})
            self.assertTrue(gone.isError)
            self.assertTrue((await call("set_parameter", {"name": "SCR_ENABLE", "value": 1}))["verified"])

            # ---- onboard logs over the live link, then analysis ----
            await asyncio.sleep(3)
            listing = await call("list_board_logs")
            self.assertEqual(listing["folder"], "logs")
            newest = max(listing["logs"], key=lambda log: int(log["filename"].split(".")[0]))
            result = {"complete": False}
            for _ in range(20):  # ArduPilot keeps writing for a while after disarm; the tool must say so
                out = await client.call_tool("download_board_log", {"filename": newest["filename"], "seconds": 25})
                text = out.content[0].text
                if out.isError:
                    self.assertIn("仍在记录", text)
                    await asyncio.sleep(5)
                    continue
                result = json.loads(text)
                if result["complete"]:
                    break
            self.assertTrue(result["complete"], result)
            self.assertGreater(result["rate_kib_s"], 20)  # burst mode, not one block per round trip
            local = await call("list_local_logs")
            self.assertEqual([l["path"] for l in local if l["format"] == "bin"][0], result["path"])
            self.assertIn("tlog", {l["format"] for l in local})  # this session is being recorded
            overview = await call("log_overview", {"path": result["path"]})
            self.assertIn("AUTO", [m["mode"] for m in overview["mode_changes"]])
            # The log opens at arming (ARMED_AT_LOG_START) or, once motor tests have started logging, before it.
            self.assertTrue({"ARMED", "ARMED_AT_LOG_START"} & {e["event"] for e in overview["events"]}, overview["events"])
            self.assertGreater(overview["gps"]["distance_m"], 20)
            self.assertIn("Spd", overview["message_types"]["GPS"]["fields"])
            series = await call("log_series", {"path": result["path"], "fields": ["GPS.Spd", "BAT.Volt"], "max_points": 20})
            self.assertGreater(series["GPS.Spd"]["max"], 0.5)
            self.assertEqual(series["GPS.Spd"]["units"], "m/s")
            self.assertLessEqual(len(series["GPS.Spd"]["points"]), 21)
            logged = await call("log_parameters", {"path": result["path"], "search": "WP_RADIUS"})
            self.assertAlmostEqual(logged["parameters"]["WP_RADIUS"], 2.5, 5)
            stats, images = await call("plot_log", {"path": result["path"], "fields": ["GPS.Spd", "BAT.Volt", "BAT.Curr"]})
            self.assertEqual(images[0].mimeType, "image/png")
            self.assertTrue(Path(stats["path"]).is_file())
            track, images = await call("plot_log_track", {"path": result["path"]})
            self.assertGreater(track["gps_points"], 10)
            diagnosis = await call("diagnose_log", {"path": result["path"]})
            self.assertEqual(len(diagnosis["checks"]), 8)
            self.assertIn(diagnosis["overall"], ("OK", "WARN"), diagnosis)
            by_name = {c["check"]: c for c in diagnosis["checks"]}
            self.assertEqual(by_name["振动"]["status"], "OK")
            self.assertEqual(by_name["GPS"]["status"], "OK")
            searched = await call("describe_parameters", {"search": "WP_RAD"})
            self.assertEqual([p["name"] for p in searched["parameters"]], ["WP_RADIUS"])
            with urllib.request.urlopen(start["viewer_url"] + "state?track=0", timeout=5) as reply:
                shown = json.load(reply)["map"]
            self.assertGreater(len(shown["track"]), 20)  # the boat's path, a point every metre or more
            self.assertEqual(len(shown["mission"]), 3)

            # ---- compass: onboard calibration starts and reports progress; large-vehicle calibration ----
            cal = await call("compass_calibration", {"action": "start"})
            self.assertEqual((cal["ack"], cal["started"], cal["progress_stream_2hz"]), ("ACCEPTED", True, "ACCEPTED"), cal)
            self.assertTrue(cal["compasses"] and {"sensor", "bus", "use", "external"} <= set(cal["compasses"][0]), cal)
            progress = await call("compass_calibration", {"action": "status", "wait_s": 3})
            self.assertEqual(progress["state"], "running", progress)
            self.assertLess(progress["compasses"]["0"]["age_s"], 2)  # fresh progress at the requested 2 Hz
            self.assertIn("motion_dps", progress)
            self.assertEqual((await call("compass_calibration", {"action": "cancel"}))["ack"], "ACCEPTED")
            fixed = await call("compass_calibration", {"action": "fixed_yaw", "yaw_deg": 0})
            self.assertEqual(fixed["ack"], "ACCEPTED", fixed)
            self.assertIn("COMPASS_OFS_X", fixed["offsets_after"])

            # ---- a parameter that only exists once a script runs: write, reboot, wait, write again ----
            self.assertTrue((await call("upload_board_file", {"path": "table.lua", "text": LUA_TABLE}))["verified"])
            later = work / "later.param"
            later.write_text("CRUISE_SPEED,3.5\nMPT_GAIN,2.5\n")
            retry = await call("apply_parameter_file", {"path": str(later), "apply": True, "reboot_and_retry": True})
            self.assertTrue(retry["verified_all"], retry)
            self.assertEqual([r["written"] for r in retry["rounds"]], [1, 1], retry)
            self.assertTrue(retry["rounds"][0]["reboot"]["parameters_complete"], retry)  # TCP link dropped and came back
            self.assertEqual((retry["remaining_changes"], retry["still_not_on_vehicle"]), (0, []))
            self.assertEqual((await call("read_parameter", {"name": "MPT_GAIN"}))["value"], 2.5)
            self.assertAlmostEqual((await call("read_parameter", {"name": "WP_RADIUS"}))["value"], 2.5, 5)

            # ---- one-step script deployment: upload, reboot, report new parameters and errors ----
            deployed = await call("deploy_lua_script", {"text": LUA_DEPLOY, "name": "deployed.lua"})
            self.assertTrue(deployed["upload"]["verified"], deployed)
            self.assertTrue(deployed["reboot"]["back_online"] and deployed["reboot"]["parameters_complete"], deployed)
            self.assertEqual(deployed["new_parameters"], {"MPU_ON": 1.0})
            self.assertEqual(deployed["script_errors"], [])
            self.assertIn("deployed by mpmcp", deployed["messages_after_reboot"])
            again = await call("list_parameters", {"limit": 1, "wait_complete_s": 60})
            self.assertTrue(again["online"])

            cursor = {"after": 0}

            async def lua_running():
                page = await call("get_live_messages", {"after": cursor["after"], "limit": 200})
                cursor["after"] = page["cursor"]
                return any("hello from mpmcp lua" in e["text"] for e in page["events"])
            await until(lua_running, 30)
            stopped = await call("stop_live")
            self.assertTrue(stopped["stopped"])

            # ---- the session's own telemetry log ----
            tlog = stopped["tlog"]["path"]
            seen = await call("log_overview", {"path": tlog})
            self.assertEqual(seen["format"], "tlog")
            self.assertTrue({"AUTO", "GUIDED", "HOLD"} <= {m["mode"] for m in seen["mode_changes"]}, seen["mode_changes"])
            self.assertIn("ARMED", [e["event"] for e in seen["events"]])
            self.assertGreater(seen["gps"]["distance_m"], 20)
            self.assertLess(seen["link"]["loss_pct"], 1)
            self.assertGreater(seen["parameter_records"], 1000)
            speed = await call("log_series", {"path": tlog, "fields": ["VFR_HUD.groundspeed"]})
            self.assertGreater(speed["VFR_HUD.groundspeed"]["max"], 0.5)
            path, _ = await call("plot_log_track", {"path": tlog})
            self.assertGreater(path["gps_points"], 50)
            self.assertGreater(path["mission_points"], 0)

    @staticmethod
    async def _complete(call):
        table = await call("list_parameters", {"limit": 1})
        return table if table["complete"] else None


if __name__ == "__main__":
    unittest.main()
