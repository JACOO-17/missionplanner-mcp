"""MAVFTP file management against a scripted autopilot that follows ArduPilot's session and retry rules."""
import unittest
from types import SimpleNamespace

from missionplanner_mcp import flightlog
from missionplanner_mcp.flightlog import (ACK, BURST, CREATE, CRC, EOF, HEADER, LIST, MKDIR, NAK, OPEN, REMOVE, RESET, TERMINATE,
                       WRITE, Board, RemoteError)


class Autopilot:
    source_system = 254
    source_component = 191

    def __init__(self):
        self.mav = self
        self.files = {}
        self.dirs = {"/", "logs"}
        self.fd = None
        self.owner = None  # session holding ArduPilot's single file/directory slot
        self.last = None
        self.resets = 0
        self.replies = []

    def file_transfer_protocol_send(self, network, system, component, packet):
        seq, sid, op, count, _, _, _, offset = HEADER.unpack_from(packet)
        if self.last and seq + 1 == self.last[0]:
            # ArduPilot treats this as a retry of the previous request and re-sends its last reply.
            self.replies.append(self.last[1])
            return
        payload = bytes(packet[HEADER.size:HEADER.size + count])
        path = payload.decode("ascii", "replace")
        reply = lambda data=b"", status=ACK: self.push(seq + 1, sid, status, data, op, offset)
        fail = lambda code: reply(bytes([code]), NAK)
        folder = path.rpartition("/")[0] or "/"
        if op in (LIST, OPEN, CREATE):
            if self.owner not in (None, sid):
                return fail(5)  # NoSessionsAvailable
            self.owner = sid
        if op == LIST:
            if path not in self.dirs:
                return fail(10)
            if offset:
                return fail(EOF)
            names = [f"F{p.rpartition('/')[2]}\t{len(d)}" for p, d in self.files.items() if p.rpartition("/")[0] == path]
            return reply("\0".join(["S", *names]).encode() + b"\0")
        if op == MKDIR:
            if path in self.dirs:
                return fail(8)
            self.dirs.add(path)
            return reply()
        if op == CREATE:
            if self.fd:
                return fail(1)  # a file is still open in this session
            if folder not in self.dirs:
                return fail(10)
            self.files[path] = bytearray()
            self.fd = path
            return reply()
        if op == OPEN:
            if path not in self.files:
                return fail(10)
            self.fd = path
            return reply(len(self.files[path]).to_bytes(4, "little"))
        if op == WRITE:
            data = self.files[self.fd]
            data[offset:offset + count] = payload
            return reply()
        if op == BURST:
            data, pos = self.files[self.fd], offset
            while pos < len(data):
                seq += 1
                self.push(seq, sid, ACK, bytes(data[pos:pos + 239]), op, pos)
                pos += 239
            return self.push(seq + 1, sid, NAK, bytes([EOF]), op, pos, complete=1)
        if op in (TERMINATE, RESET):
            self.resets += op == RESET
            self.fd = self.owner = None
            return reply()
        if op == CRC:
            if path not in self.files:
                return fail(10)
            return reply(flightlog.crc_bytes(bytes(self.files[path])).to_bytes(4, "little"))
        if op == REMOVE:
            if path not in self.files:
                return fail(10)
            del self.files[path]
            return reply()
        raise AssertionError(op)

    def push(self, seq, sid, status, data, op, offset, complete=0):
        msg = SimpleNamespace(
            payload=HEADER.pack(seq & 0xffff, sid, status, len(data), op, complete, 0, offset) + data,
            target_system=254, target_component=191, get_srcSystem=lambda: 1,
            get_srcComponent=lambda: 1, get_type=lambda: "FILE_TRANSFER_PROTOCOL")
        self.last = (seq & 0xffff, msg)
        self.replies.append(msg)

    def recv_match(self, **kwargs):
        return self.replies.pop(0) if self.replies else None


class FileTests(unittest.TestCase):
    def test_script_roundtrip_in_sitl_layout(self):
        ap = Autopilot()
        board = Board(ap, 1, 1)
        with self.assertRaisesRegex(ValueError, "make_board_dir"):
            flightlog.resolve(board, "rudder.lua")
        self.assertTrue(flightlog.make_dir(board, "scripts"))
        self.assertFalse(flightlog.make_dir(board, "scripts"))
        remote = flightlog.resolve(board, "rudder.lua")
        self.assertEqual(remote, "scripts/rudder.lua")
        script = b"-- dual rudder\n" + bytes(range(256)) * 3
        self.assertTrue(flightlog.write_file(board, remote, script, 5)["verified"])
        listing = flightlog.list_dir(board, "scripts")
        self.assertEqual(listing["entries"], [{"name": "rudder.lua", "type": "file", "size_bytes": len(script)}])
        tiny = "scripts/one-block.lua"
        flightlog.write_file(board, tiny, b"return\n", 5)
        self.assertEqual(flightlog.read_file(board, tiny, 5, 10_000), b"return\n")
        # The single-block burst leaves the vehicle's reply counter one ahead; the session must still close.
        self.assertIsNone(ap.fd)
        self.assertEqual(flightlog.read_file(board, remote, 5, 10_000), script)
        self.assertTrue(flightlog.write_file(board, remote, b"x", 5)["verified"])
        self.assertEqual(ap.resets, 0)
        flightlog.remove(board, remote)
        with self.assertRaisesRegex(RemoteError, "不存在"):
            flightlog.remove(board, remote)
        with self.assertRaisesRegex(ValueError, "上限"):
            flightlog.read_file(board, tiny, 5, 3)

    def test_left_open_session_is_reset(self):
        ap = Autopilot()
        ap.dirs.add("/APM/scripts")
        ap.fd = "/APM/scripts/old.lua"
        board = Board(ap, 1, 1)
        remote = flightlog.resolve(board, "new.lua")
        self.assertEqual(remote, "/APM/scripts/new.lua")
        self.assertTrue(flightlog.write_file(board, remote, b"print('x')", 5)["verified"])
        self.assertEqual(ap.resets, 1)

    def test_session_from_an_earlier_call_is_reset(self):
        ap = Autopilot()
        ap.dirs.add("scripts")
        first, second = Board(ap, 1, 1), Board(ap, 1, 1)
        first.session, second.session = 7, 8  # each tool call opens its own session
        flightlog.list_dir(first, "scripts")
        self.assertEqual(flightlog.resolve(second, "a.lua"), "scripts/a.lua")
        self.assertEqual(ap.resets, 1)

    def test_remote_path_rules(self):
        self.assertEqual(flightlog.remote_path("/APM/scripts/"), "/APM/scripts")
        self.assertEqual(flightlog.remote_path("\\APM\\scripts\\a.lua"), "/APM/scripts/a.lua")
        for bad in ("../eeprom.bin", "/APM/../x", "脚本.lua", "a\0b", ""):
            with self.assertRaises(ValueError):
                flightlog.remote_path(bad)


if __name__ == "__main__":
    unittest.main()
