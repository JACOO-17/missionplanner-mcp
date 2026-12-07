"""Read ArduPilot SD logs over MAVFTP. The public file identifier is the SD filename."""
import io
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

from .progress import report

HEADER = struct.Struct("<H6BI")
REMOTE = "/APM/LOGS"
LOG_DIRS = (REMOTE, "logs")  # Pixhawk SD card first, then the SITL working directory
LOG_NAME = re.compile(r"[0-9]{1,10}\.bin", re.I)
DIALECT = mavutil.mavlink
TERMINATE, RESET, LIST, OPEN, READ, CREATE, WRITE, REMOVE, MKDIR, RMDIR, CRC, BURST = 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 14, 15
ACK, NAK, EOF = 128, 129, 6
NO_SESSIONS, EXISTS, NOT_FOUND = 5, 8, 10
OPERATIONS = {TERMINATE: "结束会话", RESET: "重置会话", LIST: "列目录", OPEN: "打开文件", READ: "读取",
              CREATE: "创建文件", WRITE: "写入", REMOVE: "删除文件", MKDIR: "创建目录", RMDIR: "删除目录",
              CRC: "计算 CRC", BURST: "连续读取"}
ERRORS = {1: "失败", 2: "系统错误", 3: "数据长度无效", 4: "会话无效", 5: "没有空闲会话", 6: "已到文件末尾",
          7: "飞控不支持该命令", 8: "文件已存在", 9: "文件受保护", 10: "文件或目录不存在"}
SCRIPT_DIRS = ("/APM/scripts", "scripts")  # Pixhawk SD card, then the SITL working directory


class TransferTimeout(TimeoutError):
    pass


class RemoteError(OSError):
    def __init__(self, opcode, data):
        self.code = data[0] if data else None
        detail = ERRORS.get(self.code, f"错误码 {list(data)}")
        if self.code == 2 and len(data) > 1:
            detail += f"（errno {data[1]}）"
        super().__init__(f"MAVFTP {OPERATIONS.get(opcode, opcode)}失败：{detail}")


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

    def request(self, opcode, payload=b"", **kwargs):
        try:
            return self._request(opcode, payload, **kwargs)
        except RemoteError as exc:
            # Each tool call uses a fresh session ID; ArduPilot refuses it while an earlier session still
            # holds its single file/directory slot. Reset the sessions once and retry.
            if exc.code != NO_SESSIONS or opcode in (RESET, TERMINATE):
                raise
        self._request(RESET, tries=2)
        return self._request(opcode, payload, **kwargs)

    def _request(self, opcode, payload=b"", *, offset=0, count=0, timeout=1.2, tries=3):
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
        board.log_dir = find_dir(board, LOG_DIRS)
        if board.log_dir is None:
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
        response = open_session(board, OPEN, path)
        started = time.monotonic()
        try:
            size, = struct.unpack("<I", response)
            end = started + seconds
            with partial.open("ab") as out:
                start = out.tell()
                read_into(board, out, size, end)
                received = out.tell()
        finally:
            close_session(board)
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


def open_session(board, opcode, path):
    """Open a file for reading or writing. A file left open in this session by an interrupted transfer
    makes ArduPilot answer a bare Fail; reset the sessions once and retry."""
    try:
        return board.request(opcode, path)
    except RemoteError as exc:
        if exc.code != 1:
            raise
    board.request(RESET, tries=2)
    return board.request(opcode, path)


def close_session(board):
    # Right after a burst the autopilot may still be draining it; one lost reply would leave the file open.
    try:
        board.request(TERMINATE, tries=3)
    except (TransferTimeout, RemoteError):
        pass


def read_into(board, out, size, end):
    """Copy the open file from out.tell() to size: burst first, single blocks if burst is unsupported."""
    if burst(board, out, size, end):
        return
    while out.tell() < size and time.monotonic() < end:
        count = min(239, size-out.tell())
        try:
            data = board.request(READ, count=count, offset=out.tell())
        except TransferTimeout:
            break
        if len(data) != count:
            raise ValueError("文件长度在读取期间发生变化，请重新读取。")
        out.write(data)
        report(out.tell(), size, "reading")


def crc_bytes(data):
    return zlib.crc32(data, 0xffffffff) ^ 0xffffffff


def remote_path(path):
    """Validate a path on the autopilot's filesystem; a bare file name goes to the scripts folder."""
    path = path.strip().replace("\\", "/")
    if not path or not path.isascii() or any(c < " " for c in path) or len(path) > 200:
        raise ValueError("飞控路径须为不超过 200 字符的 ASCII 路径，如 /APM/scripts/rudder.lua。")
    if ".." in path.split("/"):
        raise ValueError("飞控路径不能包含 ..")
    return path.rstrip("/") or "/"


def find_dir(board, candidates):
    for folder in candidates:
        try:
            board.request(LIST, folder.encode(), offset=0)
            return folder
        except RemoteError as exc:
            if exc.code == EOF:
                return folder
    return None


def resolve(board, path):
    """'rudder.lua' -> '<scripts folder>/rudder.lua'; anything with a slash is used as given."""
    path = remote_path(path)
    if "/" in path:
        return path
    folder = find_dir(board, SCRIPT_DIRS)
    if folder is None:
        raise ValueError("飞控上没有 scripts 目录。先用 make_board_dir 创建 /APM/scripts（SITL 为 scripts），"
                         "或把 SCR_ENABLE 设为 1 后重启，飞控会自动创建。")
    return f"{folder}/{path}"


def list_dir(board, path, offset=0):
    try:
        data = board.request(LIST, path.encode(), offset=offset)
    except RemoteError as exc:
        if exc.code == EOF:
            return {"path": path, "entries": [], "next_offset": None}
        raise
    raw = [item for item in data.split(b"\0") if item]
    entries = []
    for item in raw:
        kind, text = item[:1], item[1:].decode("ascii", "replace")
        if kind == b"F":
            name, _, size = text.partition("\t")
            entries.append({"name": name, "type": "file", "size_bytes": int(size) if size.isdigit() else None})
        elif kind == b"D" and text not in (".", ".."):
            entries.append({"name": text, "type": "dir"})
    return {"path": path, "entries": entries, "next_offset": offset + len(raw) if raw else None}


def read_file(board, path, seconds, limit):
    response = open_session(board, OPEN, path.encode())
    try:
        size, = struct.unpack("<I", response)
        if size > limit:
            raise ValueError(f"文件有 {size} 字节，超过 {limit} 字节上限；日志请用 download_board_log。")
        out = io.BytesIO()
        read_into(board, out, size, time.monotonic() + seconds)
    finally:
        close_session(board)
    data = out.getvalue()
    if len(data) < size:
        raise TransferTimeout(f"{seconds} 秒内只读到 {len(data)}/{size} 字节，请调大 seconds 或改用 USB。")
    if crc_bytes(data) != board.crc(path.encode()):
        raise ValueError("读取的内容与飞控端 CRC32 不一致，请重试。")
    return data


def read_virtual(board, path, seconds, limit=2 * 2**20):
    """Read one of ArduPilot's generated files (such as @PARAM/param.pck) to end of file. They have no CRC and
    the size open reports is only an upper bound (the parameter pack comes out shorter); the caller checks
    the content."""
    response = open_session(board, OPEN, path.encode())
    try:
        size, = struct.unpack("<I", response[:4]) if len(response) >= 4 else (0,)
        out, end, want = io.BytesIO(), time.monotonic() + seconds, size or limit
        if not burst(board, out, want, end):
            while out.tell() < want and time.monotonic() < end:
                try:
                    data = board.request(READ, count=min(239, want - out.tell()), offset=out.tell())
                except RemoteError as exc:
                    if exc.code == EOF:
                        break
                    raise
                out.write(data)
                report(out.tell(), want, "reading")
                if len(data) < 239:
                    break
    finally:
        close_session(board)
    if time.monotonic() > end:
        raise TransferTimeout(f"{seconds} 秒内没有读完 {path}（已读 {out.tell()} 字节）。")
    return out.getvalue()


def write_file(board, path, data, seconds):
    """Create (or truncate) the file, write it block by block, then compare the autopilot's CRC32."""
    end = time.monotonic() + seconds
    open_session(board, CREATE, path.encode())
    try:
        for offset in range(0, len(data), 239):
            if time.monotonic() > end:
                raise TransferTimeout(f"{seconds} 秒内只写入 {offset}/{len(data)} 字节，飞控上的文件不完整，请重试。")
            block = data[offset:offset+239]
            board.request(WRITE, block, offset=offset)
            report(offset + len(block), len(data), "writing")
    finally:
        close_session(board)
    remote = board.crc(path.encode())
    return {"verified": remote == crc_bytes(data), "crc32": f"{remote:08x}"}


def remove(board, path, directory=False):
    board.request(RMDIR if directory else REMOVE, path.encode())


def make_dir(board, path):
    try:
        board.request(MKDIR, path.encode())
        return True
    except RemoteError as exc:
        if exc.code == EXISTS:
            return False
        raise


STILL_RECORDING = ("该日志在读取期间发生了变化，仍在记录。ArduPilot 上锁后还会继续记录十几秒，请等约 30 秒再下载；"
                   "若一直变化，把 LOG_FILE_DSRMROT 设为 1（上锁后关闭当前日志）再解锁上锁一次，或改下载上一个编号的日志。")


def burst(board, out, size, end):
    """MAVFTP BurstReadFile: the vehicle streams consecutive blocks. Returns False if unsupported."""
    board.reply_seq = None
    try:
        return _burst(board, out, size, end)
    finally:
        # Each burst reply advances the vehicle's sequence number. If the next request's number + 1 equals
        # the last reply's, ArduPilot takes it for a retry and re-sends that stale reply instead.
        board.seq = ((board.seq if board.reply_seq is None else board.reply_seq) + 8) & 0xffff


def _burst(board, out, size, end):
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
            seq, sid, reply, n, req, complete, _, pos = HEADER.unpack_from(raw)
            if sid != board.session or req != BURST:
                continue
            board.reply_seq = seq
            if reply == NAK:
                code = raw[HEADER.size] if n else None
                if code == EOF:
                    return True  # nothing past here; the caller compares what arrived with the size it expects
                if not progressed and out.tell() == offset:
                    return False  # firmware without burst support
                break
            if pos == out.tell():
                out.write(raw[HEADER.size:HEADER.size + min(n, size - pos)])
                progressed = True
                report(out.tell(), size, "reading")
            # pos > out.tell(): a block was lost. Let this burst run out, then restart from the gap.
            if complete:
                break
        if not progressed and time.monotonic() >= end:
            break
    return True
