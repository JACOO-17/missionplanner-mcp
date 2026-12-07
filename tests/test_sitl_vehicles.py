"""End-to-end flights on ArduCopter and ArduPlane SITL (Mission Planner's simulator binaries), through MCP tool
calls only: parameters over MAVFTP with the right vehicle metadata, mode names, preflight, motor test, mission
upload, arming, takeoff, a guided reposition, rejoining the mission and coming home.

Each vehicle is skipped when its binary is not next to ArduRover.exe (Mission Planner's sitl folder) or named
by MPMCP_SITL_COPTER / MPMCP_SITL_PLANE.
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
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


def documents():
    try:
        import winreg
        key = r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders"
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, key) as handle:
            return Path(os.path.expandvars(winreg.QueryValueEx(handle, "Personal")[0]))
    except (ImportError, OSError):
        return Path.home() / "Documents"


def find(variable, name):
    candidates = [os.environ.get(variable, ""), documents() / "Mission Planner" / "sitl" / name,
                  Path.home() / "Documents" / "Mission Planner" / "sitl" / name]
    return next((Path(c) for c in candidates if c and Path(c).is_file()), None)


COPTER = find("MPMCP_SITL_COPTER", "ArduCopter.exe")
PLANE = find("MPMCP_SITL_PLANE", "ArduPlane.exe")
HOME = (-35.363261, 149.165230)


class Flight:
    """One simulator plus one MCP server session talking to it."""

    def __init__(self, test, exe, model, instance):
        self.test, self.exe, self.model, self.instance = test, exe, model, instance

    def run(self, scenario):
        work = Path(tempfile.mkdtemp(prefix=f"mpmcp-{self.model}-"))
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        sim = subprocess.Popen([str(self.exe), "--model", self.model, "-w", "-I", str(self.instance),
                                "--home", f"{HOME[0]},{HOME[1]},584,0",
                                "--serial0", f"udpclient:127.0.0.1:{14600 + self.instance}"],
                               cwd=work, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(3)
            asyncio.run(self.session(work, scenario))
        finally:
            subprocess.run(["taskkill", "/PID", str(sim.pid), "/T", "/F"], capture_output=True, check=False)
            sim.wait(10)
            subprocess.run(["powershell", "-NoProfile", "-Command",
                            f"Get-CimInstance Win32_Process | Where-Object {{ $_.ExecutablePath -eq '{self.exe}' -and "
                            f"$_.CreationDate -ge [datetime]'{started}' }} | "
                            "ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"],
                           capture_output=True, check=False)
            time.sleep(1)
            shutil.rmtree(work, ignore_errors=True)

    async def session(self, work, scenario):
        env = {**os.environ, "MPMCP_DATA_DIR": str(work / "data")}
        spec = StdioServerParameters(command=sys.executable, args=["-m", "missionplanner_mcp"], env=env)
        async with stdio_client(spec) as pipes, ClientSession(*pipes) as client:
            await client.initialize()
            self.client = client
            start = await self.call("start_live", {"port": f"tcp:127.0.0.1:{5762 + 10 * self.instance}"})
            self.test.assertTrue(start["online"], start)
            try:
                await scenario(self)
            finally:
                await self.call("stop_live")

    async def call(self, name, args=None, ok=True):
        out = await self.client.call_tool(name, args or {})
        if ok:
            self.test.assertFalse(out.isError, f"{name}: {out.content}")
        texts = [c.text for c in out.content if c.type == "text"]
        structured = out.structuredContent or {}
        if list(structured) == ["result"]:
            return structured["result"]
        return json.loads(texts[-1]) if texts and texts[-1][:1] in "[{" else (texts[-1] if texts else None)

    async def until(self, check, seconds, step=1.0, what="condition"):
        end = time.monotonic() + seconds
        value = None
        while time.monotonic() < end:
            value = await check()
            if value:
                return value
            await asyncio.sleep(step)
        self.test.fail(f"{what} not reached in {seconds}s (last: {value})")

    async def summary(self):
        return (await self.call("get_live_state"))["summary"]

    async def parameters_over_ftp(self, vehicle, name):
        table = await self.call("list_parameters", {"limit": 1, "wait_complete_s": 90})
        self.test.assertTrue(table["complete"], table)
        self.test.assertGreater(table["expected"], 500)
        self.test.assertEqual((await self.call("get_live_state"))["parameter_source"], "ftp")
        info = await self.call("describe_parameters", {"names": [name]})
        self.test.assertIn(vehicle, Path(info["metadata_file"]).name)
        return info["parameters"][0]

    async def level_accelerometers(self):
        # A fresh SITL asks for an accelerometer calibration before it will arm; the simple one levels it.
        async def levelled():  # refused for a few seconds after boot while the sensors start
            cal = await self.call("send_command", {"command": "PREFLIGHT_CALIBRATION", "params": [0, 0, 0, 0, 4]})
            return cal if cal["ack"] == "ACCEPTED" else None
        await self.until(levelled, 45, step=3, what="accelerometer levelling")

    async def ready_to_arm(self):
        last = {}

        async def ready():
            last["check"] = await self.call("preflight_check")
            return last["check"] if last["check"].get("ready_to_arm") else None
        try:
            return await self.until(ready, 120, step=3, what="ready_to_arm")
        except AssertionError as exc:
            raise AssertionError(f"{exc}; problems: {last.get('check', {}).get('problems')}") from None

    async def guided_and_rejoin(self, north, east, alt, seq):
        goto = await self.call("guided_goto", {"north_m": north, "east_m": east, "alt_m": alt})
        self.test.assertEqual((goto["mode"], goto["confirmed"]), ("GUIDED", True), goto)
        back = await self.call("resume_mission", {"seq": seq})
        self.test.assertTrue(back["resumed"], back)
        self.test.assertEqual((await self.summary())["mode"], "AUTO")


class VehicleSitlTests(unittest.TestCase):
    @unittest.skipUnless(COPTER, "ArduCopter SITL not found; set MPMCP_SITL_COPTER")
    def test_copter_flight(self):
        async def scenario(f):
            frame = await f.parameters_over_ftp("Copter", "FRAME_CLASS")
            self.assertEqual(frame["values"]["1"], "Quad")
            # A fresh copter SITL has no frame: set it, then reboot and wait in one call.
            written = await f.call("set_parameter", {"name": "FRAME_CLASS", "value": 1})
            self.assertTrue(written["verified"] and written.get("reboot_required"), written)
            reboot = await f.call("reboot_autopilot", {"wait_s": 90})
            self.assertTrue(reboot["back_online"] and reboot["parameters_complete"], reboot)
            await f.level_accelerometers()

            for mode in ("STABILIZE", "ALT_HOLD", "LOITER"):
                self.assertTrue((await f.call("set_mode", {"mode": mode}))["confirmed_by_heartbeat"], mode)
            mission = await f.call("upload_mission", {"items": [
                {"command": "TAKEOFF", "alt": 10},
                {"command": "WAYPOINT", "lat": HOME[0] + 0.0004, "lon": HOME[1], "alt": 15},
                {"command": "WAYPOINT", "lat": HOME[0] + 0.0004, "lon": HOME[1] + 0.0005, "alt": 15},
                {"command": "RETURN_TO_LAUNCH"}]})
            self.assertTrue(mission["verified"], mission)
            self.assertEqual([i["command"] for i in mission["items"][1:]],
                             ["NAV_TAKEOFF", "NAV_WAYPOINT", "NAV_WAYPOINT", "NAV_RETURN_TO_LAUNCH"])

            await f.ready_to_arm()
            test = await f.call("motor_test", {"motor": "1", "throttle_pct": 10, "seconds": 2})
            self.assertEqual(test["ack"], "ACCEPTED", test)
            self.assertTrue(test["outputs_moved"], test)

            await f.call("set_mode", {"mode": "GUIDED"})
            armed = await f.call("arm_disarm", {"arm": True})
            self.assertTrue(armed["armed"], armed)
            takeoff = await f.call("send_command", {"command": "NAV_TAKEOFF", "params": [0, 0, 0, 0, 0, 0, 10]})
            self.assertEqual(takeoff["ack"], "ACCEPTED", takeoff)

            async def airborne():
                s = await f.summary()
                return s if s.get("relative_alt_m", 0) > 8 else None
            await f.until(airborne, 60, what="10 m takeoff")
            await f.guided_and_rejoin(30, 0, 12, 2)

            self.assertTrue((await f.call("set_mode", {"mode": "LAND"}))["confirmed_by_heartbeat"])

            async def landed():
                s = await f.summary()
                return s if s["armed"] is False else None
            await f.until(landed, 90, what="landing and disarm")

        Flight(self, COPTER, "quad", 2).run(scenario)

    @unittest.skipUnless(PLANE, "ArduPlane SITL not found; set MPMCP_SITL_PLANE")
    def test_plane_flight(self):
        async def scenario(f):
            info = await f.parameters_over_ftp("Plane", "TKOFF_THR_MAX")
            self.assertTrue(info.get("description"), info)
            await f.level_accelerometers()

            for mode in ("MANUAL", "FBWA", "CRUISE"):
                self.assertTrue((await f.call("set_mode", {"mode": mode}))["confirmed_by_heartbeat"], mode)
            mission = await f.call("upload_mission", {"items": [
                {"command": "TAKEOFF", "param1": 15, "alt": 50},
                {"command": "WAYPOINT", "lat": HOME[0] + 0.004, "lon": HOME[1], "alt": 80},
                {"command": "WAYPOINT", "lat": HOME[0] + 0.004, "lon": HOME[1] + 0.005, "alt": 80},
                {"command": "WAYPOINT", "lat": HOME[0], "lon": HOME[1] + 0.005, "alt": 80},
                {"command": "RETURN_TO_LAUNCH"}]})
            self.assertTrue(mission["verified"], mission)

            await f.ready_to_arm()
            refused = await f.client.call_tool("motor_test", {"motor": "1", "throttle_pct": 10})
            self.assertTrue(refused.isError)  # fixed-wing ArduPlane has no motor test; the tool says so up front
            self.assertIn("QuadPlane", refused.content[0].text)

            self.assertTrue((await f.call("set_mode", {"mode": "AUTO"}))["confirmed_by_heartbeat"])
            armed = await f.call("arm_disarm", {"arm": True})
            self.assertTrue(armed["armed"], armed)

            async def climbing():
                s = await f.summary()
                return s if s.get("relative_alt_m", 0) > 40 and s.get("mission_current_seq", 0) >= 2 else None
            await f.until(climbing, 120, what="AUTO takeoff to 40 m")
            await f.guided_and_rejoin(250, 250, 80, 3)

            self.assertTrue((await f.call("set_mode", {"mode": "RTL"}))["confirmed_by_heartbeat"])
            refused = await f.client.call_tool("set_parameter", {"name": "TKOFF_THR_MAX", "value": 90})
            self.assertTrue(refused.isError)  # never write parameters while armed

        Flight(self, PLANE, "plane", 3).run(scenario)


if __name__ == "__main__":
    unittest.main()
