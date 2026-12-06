"""Read ArduPilot SD logs over MAVFTP. The public file identifier is the SD filename."""
import os
import re
import secrets
import struct
import time
import zlib
from contextlib import contextmanager, nullcontext
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from filelock import FileLock
from pymavlink import mavutil
from serial import SerialException
from serial.tools import list_ports

HEADER = struct.Struct("<H6BI")
REMOTE = "/APM/LOGS"
LOG_DIRS = (REMOTE, "logs")  # Pixhawk SD card first, then the SITL working directory
LOG_NAME = re.compile(r"[0-9]{1,10}\.bin", re.I)
DIALECT = mavutil.mavlink
TERMINATE, LIST, OPEN, READ, CRC, BURST = 1, 3, 4, 5, 14, 15
ACK, NAK, EOF = 128, 129, 6


class TransferTimeout(TimeoutError):
    pass


class RemoteError(OSError):
    def __init__(self, opcode, data):
        self.code = data[0] if data else None
        super().__init__(f"MAVFTP 操作 {opcode} 失败，错误码 {list(data)}")


class Board:
    def __init__(self, link, system, component, recv=None, lock=None):
        """recv(timeout) supplies replies when another thread owns the link; lock guards sends."""
        self.link = link
        self.system = system
        self.component = component
        self.recv = recv or (lambda timeout: link.recv_match(
            type=["HEARTBEAT", "FILE_TRANSFER_PROTOCOL"], blocking=True, timeout=timeout))
        self.lock = lock or nullcontext()
        self.log_dir = None
        self.session = secrets.randbelow(255)
        self.seq = secrets.randbelow(60000)

    def request(self, opcode, payload=b"", *, offset=0, count=0, timeout=1.2, tries=3):
        self.seq = (self.seq + 1) & 0xffff
        packet = HEADER.pack(self.seq, self.session, opcode, count or len(payload),
                             0, 0, 0, offset) + payload
        for _ in range(tries):
            with self.lock:
                self.link.mav.file_transfer_protocol_send(
                    0, self.system, self.component, packet.ljust(251, b"\0"))
            end = time.monotonic() + timeout
            while (remaining := end - time.monotonic()) > 0:
                msg = self.recv(remaining)
                if msg is None:
                    break
                if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.system, self.component):
                    continue
                if msg.get_type() == "HEARTBEAT":
                    check_disarmed(msg)
                    continue
                if msg.target_system not in (0, self.link.source_system) or msg.target_component not in (0, self.link.source_component):
                    continue
                raw = bytes(msg.payload)
                seq, sid, reply, n, req, _, _, pos = HEADER.unpack_from(raw)
                if (seq, sid, req) != ((self.seq + 1) & 0xffff, self.session, opcode):
                    continue
                data = raw[HEADER.size:HEADER.size+n]
                if reply == NAK:
                    raise RemoteError(opcode, data)
                if reply == ACK and (opcode != READ or pos == offset):
                    return data
        raise TransferTimeout(f"MAVFTP 操作 {opcode} 等待回复超时")

    def crc(self, path):
        return struct.unpack("<I", self.request(CRC, path, timeout=5))[0]


def check_disarmed(msg):
    if msg.base_mode & DIALECT.MAV_MODE_FLAG_SAFETY_ARMED:
        raise ValueError("飞控已解锁，请靠岸上锁后读取日志。")


def open_link(port, baud):
    """COMx serial, udpin:127.0.0.1:PORT (ground-station forward) or tcp:HOST:PORT (SITL, mavlink-router)."""
    if port.startswith("udpin:"):
        if not re.fullmatch(r"udpin:127\.0\.0\.1:[0-9]{1,5}", port) or not 1 <= int(port.rsplit(":", 1)[1]) <= 65535:
            raise ValueError("UDP 转发地址格式为 udpin:127.0.0.1:14551")
        return mavutil.mavlink_connection(port, source_system=254, source_component=191)
    if port.startswith("tcp:"):
        match = re.fullmatch(r"tcp:([A-Za-z0-9.\-]{1,63}):([0-9]{1,5})", port)
        if not match or not 1 <= int(match[2]) <= 65535:
            raise ValueError("TCP 地址格式为 tcp:127.0.0.1:5760")
        try:
            link = mavutil.mavlink_connection(port, source_system=254, source_component=191,
                                              autoreconnect=False, retries=1)
        except OSError as exc:
            raise OSError(f"无法连接 {port}：{exc}") from exc
        # Without this pymavlink spins on EOF forever; with it a rebooting SITL or router is
        # re-dialled for ~10 s and a gone peer surfaces as an error in the live session.
        link.autoreconnect, link.retries = True, 10
        return link
    return open_serial(port, baud)


def open_serial(port, baud):
    ports = {p.device.casefold(): p.device for p in list_ports.comports()}
    if port.casefold() not in ports:
        raise ValueError("串口未找到，请先调用 list_serial_ports。")
    # Use the serial transport explicitly, including for Windows COM names.
    try:
        return mavutil.mavserial(ports[port.casefold()], baud=baud, source_system=254,
                                 source_component=191, autoreconnect=False)
    except (SerialException, OSError) as exc:
        raise OSError(f"无法打开 {port}，请检查地面站是否占用串口。系统提示：{exc}") from exc


@contextmanager
def connected(port, baud):
    link = open_link(port, baud)
    try:
        end = time.monotonic() + 5
        while (remaining := end - time.monotonic()) > 0:
            msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=remaining)
            if msg and msg.get_srcComponent() == 1 and msg.autopilot == DIALECT.MAV_AUTOPILOT_ARDUPILOTMEGA:
                check_disarmed(msg)
                yield Board(link, msg.get_srcSystem(), msg.get_srcComponent())
                return
        raise TransferTimeout("未收到 ArduPilot 飞控心跳，请检查串口和波特率。")
    finally:
        link.close()


def find_log_dir(board):
    if board.log_dir is None:
        for folder in LOG_DIRS:
            try:
                board.request(LIST, folder.encode(), offset=0)
            except RemoteError as exc:
                if exc.code != EOF:
                    continue
            board.log_dir = folder
            break
        else:
            raise ValueError("飞控上没有找到 /APM/LOGS（SITL 为 logs），请确认已插 SD 卡并产生过日志。")
    return board.log_dir


def directory(board, offset):
    folder = find_log_dir(board)
    try:
        data = board.request(LIST, folder.encode(), offset=offset)
    except RemoteError as exc:
        if exc.code == EOF:
            return {"folder": folder, "logs": [], "next_offset": None}
        raise
    entries = [item for item in data.split(b"\0") if item]
    logs = []
    for item in entries:
        if item.startswith(b"F"):
            name, _, size = item[1:].decode("ascii", "replace").partition("\t")
            if LOG_NAME.fullmatch(name):
                logs.append({"filename": name, "size_bytes": int(size) if size.isdigit() else None})
    return {"folder": folder, "logs": logs, "next_offset": offset + len(entries) if entries else None}


def file_crc(path):
    value = 0xffffffff
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            value = zlib.crc32(chunk, value)
    return value ^ 0xffffffff


def download(board, name, folder: Path, seconds):
    if not LOG_NAME.fullmatch(name):
        raise ValueError("请输入列表中数字命名的 .BIN 文件。")
    path = f"{find_log_dir(board)}/{name}".encode("ascii")
    crc = board.crc(path)
    folder.mkdir(exist_ok=True, parents=True)
    dest = folder / f"{Path(name).stem}-{crc:08x}.BIN"
    partial = dest.with_suffix(".part")
    with FileLock(str(dest) + ".lock", timeout=0):
        if dest.exists():
            if file_crc(dest) != crc:
                raise ValueError("本地已有同名文件但校验失败，请移走后重试。")
            return {"complete": True, "bytes": dest.stat().st_size, "path": str(dest), "crc32": f"{crc:08x}"}
        # A partial of the same log under another CRC means the file changed between calls.
        stale = [p for p in folder.glob(f"{Path(name).stem}-*.part") if p != partial]
        for old in stale:
            old.unlink(missing_ok=True)
        response = board.request(OPEN, path)
        started = time.monotonic()
        try:
            size, = struct.unpack("<I", response)
            end = started + seconds
            with partial.open("ab") as out:
                start = out.tell()
                if not burst(board, out, size, end):
                    while out.tell() < size and time.monotonic() < end:
                        count = min(239, size-out.tell())
                        try:
                            data = board.request(READ, count=count, offset=out.tell())
                        except TransferTimeout:
                            break
                        if len(data) != count:
                            raise ValueError("文件长度在读取期间发生变化，请重新列出板载日志。")
                        out.write(data)
                received = out.tell()
        finally:
            try:
                board.request(TERMINATE, tries=1)
            except (TransferTimeout, RemoteError):
                pass
        rate = round((received - start) / 1024 / max(time.monotonic() - started, .001), 1)
        if received < size:
            out = {"complete": False, "bytes": received, "total_bytes": size, "rate_kib_s": rate,
                   "next": "使用相同文件名再次调用 download_board_log 即可续传。"}
            if stale:
                out["warning"] = STILL_RECORDING
            return out
        if received != size or file_crc(partial) != crc:
            partial.unlink()
            raise ValueError("完整性校验失败，已丢弃本次缓存。" + STILL_RECORDING)
        partial.replace(dest)
        return {"complete": True, "bytes": size, "path": str(dest), "crc32": f"{crc:08x}", "rate_kib_s": rate}


STILL_RECORDING = ("该日志在读取期间发生了变化，仍在记录。ArduPilot 上锁后还会继续记录十几秒，请等约 30 秒再下载；"
                   "若一直变化，把 LOG_FILE_DSRMROT 设为 1（上锁后关闭当前日志）再解锁上锁一次，或改下载上一个编号的日志。")


def burst(board, out, size, end):
    """MAVFTP BurstReadFile: the vehicle streams consecutive blocks. Returns False if unsupported."""
    while out.tell() < size and time.monotonic() < end:
        board.seq = (board.seq + 1) & 0xffff
        offset = out.tell()
        packet = HEADER.pack(board.seq, board.session, BURST, 239, 0, 0, 0, offset)
        with board.lock:
            board.link.mav.file_transfer_protocol_send(0, board.system, board.component, packet.ljust(251, b"\0"))
        progressed = False
        while out.tell() < size and time.monotonic() < end:
            msg = board.recv(1.0)
            if msg is None:
                break
            if (msg.get_srcSystem(), msg.get_srcComponent()) != (board.system, board.component):
                continue
            if msg.get_type() == "HEARTBEAT":
                check_disarmed(msg)
                continue
            raw = bytes(msg.payload)
            _, sid, reply, n, req, complete, _, pos = HEADER.unpack_from(raw)
            if sid != board.session or req != BURST:
                continue
            if reply == NAK:
                code = raw[HEADER.size] if n else None
                if code == EOF:
                    break
                if not progressed and out.tell() == offset:
                    return False  # firmware without burst support
                break
            if pos == out.tell():
                out.write(raw[HEADER.size:HEADER.size + min(n, size - pos)])
                progressed = True
            # pos > out.tell(): a block was lost. Let this burst run out, then restart from the gap.
            if complete:
                break
        if not progressed and time.monotonic() >= end:
            break
    return True
