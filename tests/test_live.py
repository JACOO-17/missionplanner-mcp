"""Exercise stdio MCP, the local viewer and real MAVLink frames on loopback."""
import asyncio
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest
import urllib.request

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from missionplanner_mcp.flightlog import DIALECT as M, mavutil


class LiveProtocolTests(unittest.TestCase):
    def test_real_time_and_parameter_roundtrip(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        radio = mavutil.mavlink_connection("udpin:127.0.0.1:0", source_system=17, source_component=1)
        radio.clients.add(("127.0.0.1", port))
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            radio.port.ioctl(socket.SIO_UDP_CONNRESET, False)
        params = {"TEST_GAIN": 1.5, "TEST_MODE": 3}
        armed = threading.Event()
        done = threading.Event()
        writes = []

        def air():
            last = 0
            while not done.is_set():
                if time.monotonic()-last > .20:
                    radio.mav.heartbeat_send(M.MAV_TYPE_SURFACE_BOAT, M.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                             1 | (128 if armed.is_set() else 0), 4, 3)
                    radio.mav.statustext_send(4, b"Test warning")
                    last = time.monotonic()
                try:
                    msg = radio.recv_match()
                except ConnectionResetError:  # Windows ICMP before start_live binds its port.
                    done.wait(.02)
                    continue
                if not msg:
                    done.wait(.01)
                    continue
                kind = msg.get_type()
                if kind == "PARAM_REQUEST_LIST":
                    row = 0  # The second index is lost; the server must request it.
                elif kind == "PARAM_REQUEST_READ":
                    row = msg.param_index if msg.param_index >= 0 else list(params).index(msg.param_id)
                elif kind == "PARAM_SET":
                    writes.append(msg.param_id)
                    if msg.param_id == "TEST_GAIN":
                        params[msg.param_id] = msg.param_value
                    row = list(params).index(msg.param_id)
                else:
                    continue
                name = list(params)[row]
                radio.mav.param_value_send(name.encode(), params[name], 9 if row == 0 else 4, 2, row)

        async def exercise():
            env = {**os.environ, "MPMCP_DATA_DIR": data}
            spec = StdioServerParameters(command=sys.executable, args=["-m", "missionplanner_mcp"], env=env)
            async with stdio_client(spec) as pipes, ClientSession(*pipes) as client:
                await client.initialize()

                async def call(name, args=None):
                    out = await client.call_tool(name, args or {})
                    self.assertFalse(out.isError, out.content)
                    return json.loads(out.content[0].text)

                start = await call("start_live", {"port": f"udpin:127.0.0.1:{port}"})
                self.assertTrue(start["online"])
                # No AUTOPILOT_VERSION with the MAVFTP capability: the table comes over the PARAM_VALUE stream.
                table = await call("list_parameters", {"wait_complete_s": 15})
                self.assertEqual([r["name"] for r in table["rows"]], list(params))
                self.assertTrue(table["complete"])
                self.assertTrue((await call("get_live_state"))["parameter_source"].startswith("stream"))
                self.assertEqual((await call("list_parameters", {"search":"MODE"}))["matched"], 1)
                events = await call("get_live_messages", {"max_severity":4})
                self.assertIn("Test warning", [e["text"] for e in events["events"]])
                with urllib.request.urlopen(start["viewer_url"]+"state", timeout=3) as reply:
                    self.assertEqual(json.load(reply)["state"]["system"], 17)
                self.assertEqual((await call("read_parameter", {"name":"TEST_MODE"}))["value"], 3)
                changed = await call("set_parameter", {"name":"TEST_GAIN","value":2.25})
                self.assertEqual((changed["before"],changed["actual"],changed["verified"]), (1.5,2.25,True))
                refused = await call("set_parameter", {"name":"TEST_MODE","value":4})
                self.assertFalse(refused["verified"])
                self.assertEqual(refused["actual"], 3)
                armed.set()
                for _ in range(20):
                    if (await call("get_live_state"))["summary"]["armed"]:
                        break
                    await asyncio.sleep(.06)
                blocked = await client.call_tool("set_parameter", {"name":"TEST_GAIN","value":0})
                self.assertTrue(blocked.isError)
                self.assertEqual(writes, ["TEST_GAIN","TEST_MODE"])
                stopped = await call("stop_live")
                self.assertTrue(stopped["stopped"])
                # The session was recorded as a telemetry log that the log tools can read back.
                tlog = stopped["tlog"]["path"]
                self.assertEqual(tlog, start["tlog"])
                logs = (await client.call_tool("list_local_logs", {})).structuredContent["result"]
                self.assertEqual([(l["path"], l["format"]) for l in logs], [(tlog, "tlog")])
                seen = await call("log_overview", {"path": tlog})
                self.assertEqual(seen["format"], "tlog")
                self.assertIn("Test warning", [m["text"] for m in seen["messages"]])
                self.assertEqual(seen["parameter_records"], 2)
                self.assertEqual(seen["events"][0]["event"], "ARMED")
                self.assertNotIn("PARAM_SET", seen["message_types"])  # sent by this side, kept out of vehicle data
                with open(tlog, "rb") as handle:
                    self.assertIn(b"TEST_GAIN", handle.read())

        thread = threading.Thread(target=air, daemon=True)
        thread.start()
        data = tempfile.mkdtemp(prefix="mpmcp-live-")
        try:
            asyncio.run(exercise())
        finally:
            done.set()
            thread.join()
            radio.close()

