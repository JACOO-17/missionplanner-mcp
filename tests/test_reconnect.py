"""The live session's own recovery: a USB autopilot that disappears and comes back, and a reboot that never
dropped the link (seen from the vehicle clock going back)."""
import io
import time
import unittest
from unittest import mock

from serial import SerialException

from missionplanner_mcp import flightlog, live as live_mod
from missionplanner_mcp.flightlog import DIALECT as M

VEHICLE = M.MAVLink(io.BytesIO(), srcSystem=1, srcComponent=1)


def packed(msg):
    msg.pack(VEHICLE)
    return msg


def heartbeat():
    return packed(VEHICLE.heartbeat_encode(M.MAV_TYPE_SURFACE_BOAT, M.MAV_AUTOPILOT_ARDUPILOTMEGA, 1, 0, 4, 3))


def attitude(boot_ms):
    return packed(VEHICLE.attitude_encode(boot_ms, 0, 0, 0, 0, 0, 0))


class FakeLink:
    """Sends a heartbeat every 0.1 s (plus whatever extra() returns); raises once fail_at has passed."""

    def __init__(self, fail_at=None, extra=None):
        self.mav = M.MAVLink(io.BytesIO(), srcSystem=254, srcComponent=191)
        self.fail_at, self.extra, self.closed, self.last = fail_at, extra, False, 0
        self.pending = []

    def recv_match(self, blocking=True, timeout=None):
        if self.closed:
            raise SerialException("handle closed")
        if self.fail_at and time.monotonic() > self.fail_at:
            raise SerialException("ClearCommError failed (device removed)")
        if not self.pending and time.monotonic() - self.last >= .1:
            self.last = time.monotonic()
            self.pending.append(heartbeat())
            if self.extra:
                self.pending += self.extra()
        if self.pending:
            return self.pending.pop(0)
        time.sleep(.02)
        return None

    def close(self):
        self.closed = True


class ReconnectTests(unittest.TestCase):
    def wait(self, check, seconds=5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if check():
                return True
            time.sleep(.05)
        return False

    def test_serial_port_reopened_after_usb_disappears(self):
        first = FakeLink(fail_at=time.monotonic() + .6)
        second = FakeLink()
        opened = []

        def reopen(port, baud):
            opened.append((port, baud))
            if len(opened) == 1:
                raise ValueError("串口未找到")  # still re-enumerating
            return second

        with mock.patch.object(live_mod, "open_link", lambda port, baud: first), \
                mock.patch.object(flightlog, "open_serial", reopen):
            session = live_mod.Live("COM99", 115200)
            try:
                self.assertTrue(self.wait(session.fresh))
                self.assertTrue(self.wait(lambda: session.link is second and session.fresh(), 8))
                self.assertTrue(first.closed)
                self.assertEqual(session.reconnects, 1)
                self.assertEqual(opened, [("COM99", 115200)] * 2)
                self.assertGreaterEqual(session.connects, 2)  # parameters reloaded for the board that came back
                self.assertIn("已重新打开 COM99（第 1 次自动重连）", [e["text"] for e in session.events])
                self.assertEqual(session.state(raw=False)["serial_reconnects"], 1)
            finally:
                session.close()

    def test_network_link_errors_are_reported_not_retried(self):
        link = FakeLink(fail_at=time.monotonic() + .3)
        with mock.patch.object(live_mod, "open_link", lambda port, baud: link):
            session = live_mod.Live("tcp:127.0.0.1:5760", 0)
            try:
                self.assertTrue(self.wait(lambda: session.error is not None))
                self.assertIn("ClearCommError", session.error)
                self.assertEqual(session.reconnects, 0)
            finally:
                session.close()

    def test_reboot_seen_from_vehicle_clock(self):
        clock = {"ms": 200000}

        def extra():
            clock["ms"] += 100
            return [attitude(clock["ms"])]

        link = FakeLink(extra=extra)
        with mock.patch.object(live_mod, "open_link", lambda port, baud: link):
            session = live_mod.Live("COM98", 57600)
            try:
                self.assertTrue(self.wait(lambda: session.connects == 1 and session.boot_epoch))
                clock["ms"] = 800  # the board restarted while heartbeats kept coming
                self.assertTrue(self.wait(lambda: session.connects == 2))
                self.assertTrue(session.fresh())
            finally:
                session.close()


if __name__ == "__main__":
    unittest.main()
