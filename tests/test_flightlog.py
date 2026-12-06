import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from missionplanner_mcp.flightlog import (ACK, BURST, CRC, EOF, HEADER, LIST, NAK, OPEN, READ, TERMINATE,
                       Board, directory, download)


class Link:
    source_system = 254
    source_component = 191

    def __init__(self):
        self.mav = self
        self.contents = b"123456789" * 90
        self.block_at = 239
        self.replies = []
        self.read_offsets = []
        self.burst_supported = False
        self.drop_once = None
        self.bursts = []

    def file_transfer_protocol_send(self, network, system, component, packet):
        seq, sid, op, count, _, _, _, offset = HEADER.unpack_from(packet)
        status = ACK
        if op == OPEN:
            data = len(self.contents).to_bytes(4, "little")
        elif op == READ:
            self.read_offsets.append(offset)
            if offset == self.block_at:
                return
            data = self.contents[offset:offset+count]
        elif op == LIST:
            if offset == 0:
                data = b"S\0F00000110.BIN\t810\0"
            else:
                data, status = bytes([EOF]), NAK
        elif op == CRC:
            value = 0
            for byte in b"123456789" * 90:
                value ^= byte
                for _ in range(8):
                    value = (value >> 1) ^ (0xedb88320 if value & 1 else 0)
            data = value.to_bytes(4, "little")
        elif op == TERMINATE:
            data = b""
        elif op == BURST:
            if not self.burst_supported:
                data, status = bytes([4]), NAK
            else:
                self.bursts.append(offset)
                for pos in range(offset, len(self.contents), 239):
                    if pos == self.drop_once:
                        self.drop_once = None
                        continue
                    block = self.contents[pos:pos+239]
                    last = pos + 239 >= len(self.contents)
                    self.push(seq, sid, ACK, block, op, pos, int(last))
                return
        else:
            raise AssertionError(op)
        self.push(seq, sid, status, data, op, offset)

    def push(self, seq, sid, status, data, op, offset, complete=0):
        self.replies.append(SimpleNamespace(
            payload=HEADER.pack((seq+1) & 0xffff, sid, status, len(data), op, complete, 0, offset)+data,
            target_system=254, target_component=191, get_srcSystem=lambda: 1,
            get_srcComponent=lambda: 1, get_type=lambda: "FILE_TRANSFER_PROTOCOL"))

    def recv_match(self, **kwargs):
        return self.replies.pop(0) if self.replies else None


class TransferTests(unittest.TestCase):
    def test_lost_packet_resume_and_crc(self):
        link = Link()
        board = Board(link, 1, 1)
        page = directory(board, 0)
        self.assertEqual(page["next_offset"], 2)
        self.assertIsNone(directory(board, 2)["next_offset"])
        name = page["logs"][0]["filename"]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            first = download(board, name, folder, 2)
            self.assertFalse(first["complete"])
            self.assertEqual(first["bytes"], 239)
            self.assertFalse(list(folder.glob("*.BIN")))
            link.block_at = None
            link.read_offsets.clear()
            second = download(board, name, folder, 2)
            self.assertEqual(link.read_offsets[0], 239)
            self.assertEqual(Path(second["path"]).read_bytes(), link.contents)

    def test_burst_recovers_lost_block(self):
        link = Link()
        link.burst_supported = True
        link.drop_once = 478
        with tempfile.TemporaryDirectory() as tmp:
            result = download(Board(link, 1, 1), "110.BIN", Path(tmp), 5)
            self.assertTrue(result["complete"], result)
            self.assertEqual(Path(result["path"]).read_bytes(), link.contents)
            self.assertEqual(link.bursts, [0, 478])
            self.assertEqual(link.read_offsets, [])

    def test_changed_log_cleans_stale_partial(self):
        link = Link()
        with tempfile.TemporaryDirectory() as tmp:
            stale = Path(tmp) / "00000110-deadbeef.part"
            stale.write_bytes(b"old")
            result = download(Board(link, 1, 1), "00000110.BIN", Path(tmp), 2)
            self.assertFalse(stale.exists())
            self.assertIn("LOG_FILE_DSRMROT", result["warning"])

    def test_reject_corruption(self):
        link = Link()
        link.block_at = None
        link.contents = b"X" + link.contents[1:]
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, "校验失败"):
                download(Board(link, 1, 1), "110.BIN", Path(tmp), 2)
            self.assertFalse(list(Path(tmp).glob("*.BIN")))


if __name__ == "__main__":
    unittest.main()

