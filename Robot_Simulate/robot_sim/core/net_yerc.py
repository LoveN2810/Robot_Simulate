# -*- coding: utf-8 -*-
"""
Giao thức Ethernet YRC1000micro (Bài 4) — khung HSES 32 byte thật.

Khung HSES (High Speed Ethernet Server) của Yaskawa:

    offset 0   "YERC"                      4 byte
    offset 4   header size = 0x20          2 byte (LE)
    offset 6   data size                   2 byte (LE)
    offset 8   reserve1 = 0x03             1 byte
    offset 9   processing division         1 byte
    offset 10  ACK                         1 byte
    offset 11  Request ID                  1 byte
    offset 12  Block No                    4 byte (LE)
    offset 16  "99999999"                  8 byte
    offset 24  Command No                  2 byte (LE)
    offset 26  Instance                    2 byte (LE)
    offset 28  Attribute                   1 byte
    offset 29  Service                     1 byte
    offset 30  padding                     2 byte
    -------------------------------------------------
    offset 32  data (data size byte)

Service: 0x01 = GET, 0x02 = SET; phản hồi = Service | 0x80 (ACK).
Data của phản hồi bắt đầu bằng:
    Status (1) | Added status size = 2 (1) | Added status (2)
rồi tới dữ liệu của lệnh.

Bộ lệnh mô phỏng (Command No. 2 byte):
  0x0081 ĐỌC TRẠNG THÁI   → 8 byte: servo, mode, alarm, job, OT, 0,0,0
  0x0082 ĐỌC VỊ TRÍ       → 6 float32: X,Y,Z,Roll,Pitch,Yaw (mm/deg)
  0x0083 SERVO ON/OFF     → body 1 byte
  0x0084 CHẾ ĐỘ           → body 1 byte (0 TEACH, 1 PLAY, 2 REMOTE)
  0x0085 ĐỌC KHỚP         → 6 int32: xung S,L,U,R,B,T
  0x0086 CHẠY JOB         → body ASCII tên job
  0x0087 DỪNG JOB
  0x0088 GHI OUT          → body: số bit (1..8), giá trị 0/1
  0x0089 ĐỌC IN            → 8 byte IN#1..8
  0x008A DI CHUYỂN        → 6 float32 đích + 2 byte cờ + 1 float32 tốc độ
  0x008B VỀ HOME
  0x008C TÍNH FK          → 6 float32 góc khớp → 6 float32 vị trí

Cờ lệnh MOVE: bit0 = 0 MOVJ / 1 MOVL; bit1 = 0 tuyệt đối / 1 tương đối.
Tốc độ: MOVJ = % (0..100); MOVL = mm/s.

Có thể dùng từ UI (biên soạn + gửi khung cho robot) hoặc qua UDP thật:
mở listener 127.0.0.1:10040 — tiến trình ngoài gửi khung HSES. Thread chỉ
thu/gửi socket; lệnh được xử lý ở vòng lặp mô phỏng (Qt) qua pop_inbox().
"""
from __future__ import annotations

import socket
import struct
import threading

HDR_BYTES = b"YERC"
HEADER_SIZE = 0x20
RESERVE1 = 0x03
DEFAULT_ID = b"99999999"

SERVICE_GET = 0x01
SERVICE_SET = 0x02
SERVICE_ACK = 0x80

CMD_READ_STATUS = 0x81
CMD_READ_POSITION = 0x82
CMD_SERVO = 0x83
CMD_MODE = 0x84
CMD_READ_JOINTS = 0x85
CMD_RUN_JOB = 0x86
CMD_STOP = 0x87
CMD_WRITE_OUT = 0x88
CMD_READ_IN = 0x89
CMD_MOVE = 0x8A
CMD_HOME = 0x8B
CMD_READ_FK = 0x8C

MODES = ["TEACH", "PLAY", "REMOTE"]

# cmd: (tên hiển thị, service, mô tả body)
CMNDS = {
    CMD_READ_STATUS: ("ĐỌC TRẠNG THÁI", SERVICE_GET, ""),
    CMD_READ_POSITION: ("ĐỌC VỊ TRÍ", SERVICE_GET, ""),
    CMD_SERVO: ("SERVO ON/OFF", SERVICE_SET, "1 = ON, 0 = OFF"),
    CMD_MODE: ("CHẾ ĐỘ", SERVICE_SET, "0 TEACH / 1 PLAY / 2 REMOTE"),
    CMD_READ_JOINTS: ("ĐỌC KHỚP", SERVICE_GET, ""),
    CMD_RUN_JOB: ("CHẠY JOB", SERVICE_SET, "tên job (ASCII)"),
    CMD_STOP: ("DỪNG JOB", SERVICE_SET, ""),
    CMD_WRITE_OUT: ("GHI OUT", SERVICE_SET, "số bit, giá trị  (vd 3,1)"),
    CMD_READ_IN: ("ĐỌC IN", SERVICE_GET, ""),
    CMD_MOVE: ("DI CHUYỂN", SERVICE_SET,
               "X Y Z Roll Pitch Yaw tốc độ [0/1]  (0=MOVJ,1=MOVL)"),
    CMD_HOME: ("VỀ HOME", SERVICE_SET, ""),
    CMD_READ_FK: ("TÍNH FK", SERVICE_GET, "J1 J2 J3 J4 J5 J6 (deg)"),
}


class HsesPacket:
    """Một khung HSES đã tách header."""

    __slots__ = ("cmd", "body", "service", "req_id", "block_no",
                 "instance", "attribute", "ack", "division")

    def __init__(self, cmd, body, service, req_id=0, block_no=0,
                 instance=0, attribute=0, ack=0, division=0x01):
        self.cmd = int(cmd)
        self.body = bytes(body)
        self.service = int(service)
        self.req_id = int(req_id)
        self.block_no = int(block_no)
        self.instance = int(instance)
        self.attribute = int(attribute)
        self.ack = int(ack)
        self.division = int(division)

    def __repr__(self):
        return (f"HsesPacket(cmd=0x{self.cmd:04X}, service=0x{self.service:02X}, "
                f"req={self.req_id}, len={len(self.body)})")


# ------------------------------------------------------------------ codec
def frame(cmd: int, body: bytes = b"", service: int = SERVICE_GET,
          req_id: int = 0, block_no: int = 0, instance: int = 0,
          attribute: int = 0, ack: int = 0, division: int = 0x01) -> bytes:
    """Dựng khung HSES 32 byte + data."""
    body = bytes(body)
    header = struct.pack(
        "<4sHHBBBB I 8s HHBB 2x",
        HDR_BYTES, HEADER_SIZE, len(body),
        RESERVE1, division & 0xFF, ack & 0xFF, req_id & 0xFF,
        block_no & 0xFFFFFFFF, DEFAULT_ID,
        cmd & 0xFFFF, instance & 0xFFFF,
        attribute & 0xFF, service & 0xFF)
    return header + body


def parse(buf: bytes):
    """Tách khung HSES. Trả về (HsesPacket, None) hoặc (None, lý do lỗi)."""
    if len(buf) < HEADER_SIZE:
        return None, f"khung ngắn ({len(buf)} < {HEADER_SIZE} byte)"
    if buf[:4] != HDR_BYTES:
        return None, "sai header (phải là 'YERC')"
    (hsize,) = struct.unpack_from("<H", buf, 4)
    if hsize != HEADER_SIZE:
        return None, f"sai header size (0x{hsize:04X}, phải 0x20)"
    (dsize,) = struct.unpack_from("<H", buf, 6)
    if len(buf) < HEADER_SIZE + dsize:
        return None, f"data thiếu {HEADER_SIZE + dsize - len(buf)} byte"
    (block_no,) = struct.unpack_from("<I", buf, 12)
    (cmd,) = struct.unpack_from("<H", buf, 24)
    (instance,) = struct.unpack_from("<H", buf, 26)
    attribute = buf[28]
    service = buf[29]
    pkt = HsesPacket(cmd, buf[HEADER_SIZE:HEADER_SIZE + dsize], service,
                     req_id=buf[11], block_no=block_no, instance=instance,
                     attribute=attribute, ack=buf[10], division=buf[9])
    return pkt, None


def status_body(code: int = 0, msg: bytes = b"") -> bytes:
    """Data của phản hồi: Status | Added status size | Added status | dữ liệu."""
    return bytes([code & 0xFF, 2, 0, 0]) + bytes(msg)


def hexdump(buf: bytes):
    out = []
    for i in range(0, len(buf), 16):
        chunk = buf[i:i + 16]
        hexes = " ".join(f"{b:02X}" for b in chunk)
        text = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        out.append(f"{i:04X}  {hexes:<47}  |{text}|")
    return "\n".join(out)


# ------------------------------------------------------------------ server
class YercServer:
    """UDP listener 127.0.0.1:10040 nhận khung HSES từ ngoài, đẩy vào
    inbox để vòng lặp mô phỏng xử lý dần (pop_inbox)."""

    def __init__(self, port=10040):
        self.port = port
        self.sock = None
        self.thread = None
        self.inbox = []                  # (addr, HsesPacket | None, lỗi | None)
        self.log = []                    # ("TX"/"RX", chuỗi hex)
        self.running = False
        self.lock = threading.Lock()

    # ------------------------------------------------------------------
    def start(self, port=None) -> bool:
        if self.running:
            return True
        if port:
            self.port = port
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind(("127.0.0.1", self.port))
            self.sock.settimeout(0.25)
        except OSError:
            self.sock = None
            return False
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        return True

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
            self.thread = None
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def _loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            pkt, err = parse(data)
            with self.lock:
                self.inbox.append((addr, pkt, err))
                self.log.append(("RX", self._dump(data)))
                del self.log[:-400]

    def answer(self, addr, data: bytes):
        """Gửi khung phản hồi (nếu addr là tuple — từ socket thật)."""
        if self.sock is None or not isinstance(addr, tuple):
            return
        try:
            self.sock.sendto(data, addr)
        except OSError:
            pass
        with self.lock:
            self.log.append(("TX", self._dump(data)))
            del self.log[:-400]

    def pop_inbox(self):
        with self.lock:
            got = self.inbox[:]
            self.inbox.clear()
        return got

    @staticmethod
    def _dump(buf: bytes) -> str:
        return " ".join(f"{b:02X}" for b in buf)


# ----------------------------------------------------- bộ xử lý khung robot
class YercHandler:
    """Thi hành lệnh HSES cho RobotController — dùng chung cho UI và UDP."""

    def __init__(self, robot):
        self.robot = robot

    # ------------------------------------------------------------------
    def _reply(self, pkt: HsesPacket, data: bytes = b"", code: int = 0,
               msg: bytes = b"") -> bytes:
        body = status_body(code, msg) + bytes(data)
        return frame(pkt.cmd, body, service=pkt.service | SERVICE_ACK,
                     req_id=pkt.req_id, block_no=pkt.block_no,
                     instance=pkt.instance, attribute=pkt.attribute,
                     ack=1, division=pkt.division)

    def _error(self, pkt: HsesPacket, text: str) -> bytes:
        return self._reply(pkt, b"", code=1,
                           msg=text.encode("utf-8", "ignore")[:120])

    # ------------------------------------------------------------------
    def handle(self, pkt: HsesPacket):
        """Thi hành lệnh; trả về khung phản hồi HSES (bytes)."""
        if pkt is None:
            return None
        r = self.robot
        cmd = pkt.cmd
        body = pkt.body
        try:
            if cmd == CMD_READ_STATUS:
                return self._reply(pkt, self.status_body())
            if cmd == CMD_READ_POSITION:
                return self._reply(pkt, self.position_body())
            if cmd == CMD_READ_JOINTS:
                return self._reply(pkt, self.joints_body())
            if cmd == CMD_SERVO:
                if not body:
                    return self._error(pkt, "thiếu body servo")
                r.set_servo(bool(body[0] & 1))
                return self._reply(pkt)
            if cmd == CMD_MODE:
                if not body:
                    return self._error(pkt, "thiếu body chế độ")
                r.set_mode(MODES[min(2, body[0])])
                return self._reply(pkt)
            if cmd == CMD_RUN_JOB:
                name = body.decode("ascii", "ignore").strip() or "MAIN"
                if not r.run_program(name):
                    return self._error(pkt, f"không chạy được job {name}")
                return self._reply(pkt)
            if cmd == CMD_STOP:
                r.stop_program()
                return self._reply(pkt)
            if cmd == CMD_WRITE_OUT:
                if len(body) < 2:
                    return self._error(pkt, "body OUT phải 2 byte")
                bit, val = body[0], 1 if body[1] else 0
                if not 1 <= bit <= 8:
                    return self._error(pkt, "số bit OUT phải 1..8")
                r.io.rb_out_write(bit - 1, val)
                return self._reply(pkt)
            if cmd == CMD_READ_IN:
                return self._reply(pkt, bytes(r.io.rb_in[:8]))
            if cmd == CMD_MOVE:
                return self._move(pkt, body)
            if cmd == CMD_HOME:
                if not r.servo:
                    return self._error(pkt, "servo chưa ON")
                if r.mode != "REMOTE":
                    return self._error(pkt, "phải ở chế độ REMOTE")
                if not r.move_joints(r.home_joints, kind="MOVJ", v_pct=30.0):
                    return self._error(pkt, "không thể về home (bận/va chạm)")
                return self._reply(pkt)
            if cmd == CMD_READ_FK:
                return self._fk(pkt, body)
            return self._error(pkt, f"lệnh 0x{cmd:04X} không hỗ trợ")
        except Exception as e:                            # noqa: BLE001
            return self._error(pkt, f"{type(e).__name__}: {e}")

    # ------------------------------------------------------------------
    def _move(self, pkt: HsesPacket, body: bytes) -> bytes:
        if len(body) < 30:
            return self._error(pkt, "body MOVE phải 30 byte (6f + 2B + f)")
        x, y, z, roll, pitch, yaw, mode, inc, speed = struct.unpack_from(
            "<6fBBf", body, 0)
        r = self.robot
        if not r.servo:
            return self._error(pkt, "servo chưa ON")
        if r.mode != "REMOTE":
            return self._error(pkt, "phải ở chế độ REMOTE")
        mode = 1 if mode else 0       # 0 MOVJ, 1 MOVL
        inc = 1 if inc else 0         # 0 tuyệt đối, 1 tương đối
        if inc:
            px, py, pz = r.tcp_cell
            rx, ry, rz = r.rpy
            x, y, z = px + x, py + y, pz + z
            roll, pitch, yaw = rx + roll, ry + pitch, rz + yaw
        import numpy as np
        from . import kinematics as K
        R = K.rpy_to_mat(roll, pitch, yaw)
        th, ok = K.KIN.ik_full(np.array([x, y, z], float), R, r.joints)
        if not ok:
            return self._error(pkt, "IK không đạt — điểm ngoài tầm với")
        if mode == 0:
            v = speed if speed > 0 else 50.0
            v = max(1.0, min(100.0, v))
            ok = r.move_joints(th, kind="MOVJ", v_pct=v)
        else:
            v = speed if speed > 0 else 100.0
            v = max(5.0, min(1000.0, v))
            ok = r.move_joints(th, kind="MOVL", v_pct=v / 10.0)
        if not ok:
            return self._error(pkt, "không thể di chuyển (bận/va chạm)")
        return self._reply(pkt)

    def _fk(self, pkt: HsesPacket, body: bytes) -> bytes:
        if len(body) < 24:
            return self._error(pkt, "body FK phải 6 float32")
        th = list(struct.unpack_from("<6f", body, 0))
        import numpy as np
        from . import kinematics as K
        p, rpy, _R = K.KIN.pose_for(th)
        return self._reply(pkt, struct.pack("<6f", *p, *rpy))

    # ------------------------------------------------------------------
    def position_body(self) -> bytes:
        r = self.robot
        x, y, z = r.tcp_cell
        rx, ry, rz = r.rpy
        return struct.pack("<6f", x, y, z, rx, ry, rz)

    def joints_body(self) -> bytes:
        r = self.robot
        return struct.pack("<6i", *[int(round(v)) for v in r.pulses])

    def status_body(self) -> bytes:
        r = self.robot
        # alarm = trình đang dừng VÌ LỖI (điểm chưa dạy / IK / va chạm) —
        # trình đã kết thúc bình thường KHÔNG tính là alarm
        aborted = getattr(r, "job_aborted", False)
        alarm = 1 if (r.pc == -1 and r.program and aborted) else 0
        jb = [n for n, _ in r.user_jobs.items()]
        jidx = jb.index(r.job_name) if r.job_name in jb else 0xFF
        ot = 0
        for i, v in enumerate(r.io.rb_out[:8]):
            ot |= (v & 1) << i
        moving = 1 if getattr(r, "segs", None) else 0
        return bytes([0x01 if r.servo else 0x00,
                      MODES.index(r.mode) if r.mode in MODES else 0,
                      alarm, jidx & 0xFF, ot, moving, 0, 0])