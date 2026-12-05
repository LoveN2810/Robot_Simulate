# -*- coding: utf-8 -*-
"""
Machine Controller MP3300 (chỉnh động cơ servo) — theo Bài 2/Bài 3:
- 3 trục servo: A (bàn xoay, deg), B (trượt ngang, mm), C (héo đứng, mm)
- Homing bằng công tắc home (HOME_A/B/C), giới hạn mềm + cảm biến biên
  NOT_x / POT_x (công tắc hành trình âm/dương).
- Điều khiển băng tải DO_0, nam châm MAG2 DO_5, lệnh robot DO_1..4.
- "Mini ladder" — thông dịch kịch bản lệnh kiểu LD (thay Ethernet khi mô phỏng):
    SET DOx=1|0      | PULSE DOx T=t      | WAIT DIx|DOx[=0] T=t
    TIMER t          | JUMP *nhãn         | *nhãn | END
"""
from __future__ import annotations

import math
import re

from .io_bus import IOBus


class Axis:
    """Trục servo đơn giản: vị trí chạy về đích theo tốc độ đặt."""

    __slots__ = ("name", "unit", "lo", "hi", "pos", "home", "target",
                 "speed", "homing", "homed", "jog")

    def __init__(self, name, unit, lo, hi, home, v_home):
        self.name, self.unit = name, unit
        self.lo, self.hi = lo, hi
        self.home = home                  # vị trí home (mm/deg)
        self.pos = home                   # khởi đầu tại home
        self.target = home
        self.speed = 0.0                  # deg/s | mm/s
        self.homing = False               # đang thực thi home
        self.homed = False
        self.jog = 0.0                    # −1/0/+1 khi giữ nút jog

    # ------------------------------------------------------------------
    def clamp(self, v: float) -> float:
        return min(self.hi, max(self.lo, v))

    def at_target(self) -> bool:
        return abs(self.pos - self.target) < 0.15

    def step(self, dt: float):
        if self.jog:
            self.pos += self.jog * self.speed * dt
        elif self.speed > 0.0:
            d = self.target - self.pos
            if abs(d) > 1e-6:
                self.pos += math.copysign(min(abs(d), self.speed * dt), d)
        self.pos = self.clamp(self.pos)
        if not self.jog and self.at_target():
            self.pos = self.target
            if self.homing:
                self.homing = False
                self.homed = True

    # cảm biến vị trí (mô phỏng công tắc)
    def at_home(self) -> int:            # công tắc HOME_x (vùng ±2 quanh home)
        return 1 if abs(self.pos - self.home) < 2.0 else 0

    def sen_not(self) -> int:            # biên âm — NOT_x
        return 1 if self.pos <= self.lo + 0.6 else 0

    def sen_pot(self) -> int:            # biên dương — POT_x
        return 1 if self.pos >= self.hi - 0.6 else 0


class TinyLadder:
    """Thông dịch ladder mini (kịch bản MC) — 1 lệnh/dòng, có nhãn:

    lệnh: SET DOx=1|0 · PULSE DOx T=t · WAIT DIx|DOx[=0][ T=t] · TIMER t ·
          JUMP *nhãn · *nhãn · MOVE A|B|C=<giá>[ V=<tốc>] · WAIT A|B|C · END
    (MOVE/WAIT trục cần tham chiếu MCController — mc.attach_ladder(self))."""
    CMD = re.compile(r"^\s*(SET|PULSE|WAIT|TIMER|JUMP|END|MOVE)\b(.*)", re.I)

    def __init__(self, mc=None):
        self.mc = mc
        self.prog = []
        self.labels = {}
        self.pc = 0
        self.t_wait = 0.0
        self.t_now = 0.0
        self.running = False
        self.done = False
        self.fault = ""                 # chu trình dừng vì WAIT quá hạn
        self.pulses = []                 # (t_hết, idx DO)

    # ------------------------------------------------------------------
    def load(self, text: str):
        labels, prog = {}, []
        for raw in text.splitlines():
            ln = raw.split("//")[0].strip()
            if not ln or ln.startswith("("):
                continue
            if ln.startswith("*"):
                labels[ln[1:].strip().upper()] = len(prog)
                continue
            prog.append(ln)
        self.prog, self.labels = prog, labels
        self.pc, self.t_wait = 0, 0.0
        self.done = False
        return True

    def run(self, text: str):
        self.load(text)
        self.start()

    def start(self):
        self.pc, self.t_wait, self.done = 0, 0.0, False
        self.fault = ""
        self.pulses.clear()
        self.running = True

    def stop(self):
        """Dừng kịch bản + GIẢI PHÓNG các DO do PULSE đang giữ (tủ reset)."""
        self.running = False
        self.done = False
        if self.mc is not None:
            io = self.mc.io
            for _tend, idx in self.pulses:
                io.mc_do_write(idx, 0)
        self.pulses.clear()

    # ------------------------------------------------------------------ tick
    def tick(self, dt: float, io, log=None, t_now=0.0):
        self.t_now += dt
        # nhả các PULSE đã hết hạn
        for i in range(len(self.pulses) - 1, -1, -1):
            t_end, idx = self.pulses[i]
            if self.t_now >= t_end:
                io.mc_do_write(idx, 0)
                self.pulses.pop(i)
        if not self.running:
            return
        guard = 0
        while guard < 60:
            guard += 1
            if self.pc >= len(self.prog):
                self.running = False
                self.done = True
                if log:
                    log.event(t_now, "MC ladder", "kết thúc kịch bản")
                return
            ln = self.prog[self.pc]
            m = TinyLadder.CMD.match(ln)
            if not m:
                self.pc += 1
                continue
            cmd, arg = m.group(1).upper(), m.group(2).strip().upper()
            if cmd == "END":
                self.running = False
                self.done = True
                if log:
                    log.event(t_now, "MC ladder", "END — kết thúc")
                return
            if cmd == "MOVE":
                ma = re.match(r"^\s*([ABC])\s*[=]?\s*(-?[0-9.]+)", arg, re.I)
                if ma and self.mc is not None:
                    ax = ma.group(1).upper()
                    self.mc.set_axis_target(ax, float(ma.group(2)),
                                            _numv(arg, 30.0))
                    if log:
                        log.event(t_now, "MC ladder",
                                  f"MOVE {ax} → {ma.group(2)} "
                                  f"{self.mc.axes[ax].unit}")
                self.pc += 1
            elif cmd == "SET":
                k, i = self._addr(arg)
                if k == "DO" and i is not None:
                    io.mc_do_write(i, 0 if self._toff(arg) else 1)
                self.pc += 1
            elif cmd == "PULSE":
                k, i = self._addr(arg)
                if k == "DO" and i is not None:
                    io.mc_do_write(i, 1)
                    self.pulses.append((self.t_now + _num(arg, 0.5), i))
                self.pc += 1
            elif cmd == "TIMER":
                self.t_wait += dt
                if self.t_wait < _num(arg, 0.5):
                    return
                self.t_wait = 0.0
                self.pc += 1
            elif cmd == "WAIT":
                # WAIT <A|B|C> — chờ trục servo về tới đích
                if re.match(r"^[ABC]\s*$", arg) and self.mc is not None:
                    if self.mc.axes[arg[0]].at_target():
                        self.pc += 1
                    continue
                self.t_wait += dt
                ok, over = self._wait_ok(arg, io), self.t_wait >= _num(arg, 15.0)
                if not ok and not over:
                    return
                if not ok:
                    # QUA HẠN như tủ PLC thật khi bị lỗi chu trình: DỪNG và
                    # TẮT SẠCH toàn bộ DO (băng tải đứng, START nhả) — lần
                    # bấm ▶ RUN sau luôn có cạnh IN#1 sạch, không kẹt cặn 1
                    self.fault = f"WAIT {arg} quá hạn — dừng kịch bản"
                    for _tend, idx in self.pulses:
                        io.mc_do_write(idx, 0)
                    self.pulses.clear()
                    for i in range(len(io.mc_do)):
                        io.mc_do[i] = 0
                    self.running = False
                    self.done = False
                    if log:
                        log.event(t_now, "MC ladder ⚠", self.fault)
                    return
                self.t_wait = 0.0
                self.pc += 1
            elif cmd == "JUMP":
                lbl = arg.lstrip("*")
                if lbl in self.labels:
                    self.pc = self.labels[lbl]
                else:
                    if log:
                        log.event(t_now, "MC ladder ⚠", f"JUMP *{lbl} không có")
                    self.pc += 1

    # ------------------------------------------------------------ helpers
    @staticmethod
    def _addr(arg: str):
        """'DO5'/'DI11' → (kind, chỉ số). Chỉ số Việt đúng theo bảng I/O:
        DO_0 = băng tải …, DI_0 = START — KHÔNG trừ 1."""
        m = re.search(r"\b(D[IO])\s*\#?\s*(\d+)", arg, re.I)
        if not m:
            return None, None
        kind = "DO" if m.group(1).upper() == "DO" else "DI"
        return kind, int(m.group(2))

    @staticmethod
    def _toff(arg: str) -> bool:
        return bool(re.search(r"=\s*0\b|\bOFF\b", arg, re.I))

    def _get(self, kind, idx, io):
        if kind is None:
            return 1
        return io.mc_do[idx] if kind == "DO" and idx < len(io.mc_do) \
            else io.mc_di_read(idx)

    def _wait_ok(self, arg, io):
        k, i = self._addr(arg)
        want = 0 if TinyLadder._toff(arg) else 1
        return self._get(k, i, io) == want


def _num(arg: str, default=None):
    m = re.search(r"T\s*=\s*([0-9.]+)", arg, re.I)
    if m:
        return float(m.group(1))
    return default


def _numv(arg: str, default=None):
    """Tốc độ MOVE V=... (mm/s hoặc deg/s) trong lệnh ladder MOVE."""
    m = re.search(r"\bV\s*=\s*([0-9.]+)", arg, re.I)
    if m:
        return float(m.group(1))
    return default


class MCController:
    """Toàn bộ logic phía MP3300: 3 trục servo + băng tải + ladder."""

    HOME = {"A": 0.0, "B": 0.0, "C": 60.0}   # A/B/C vị trí home

    def __init__(self, io: IOBus | None = None):
        self.io = io or IOBus()
        self.axes = {
            "A": Axis("A", "deg", -360.0, 360.0, 0.0, 60.0),
            "B": Axis("B", "mm", 0.0, 230.0, 0.0, 80.0),
            "C": Axis("C", "mm", 0.0, 60.0, 60.0, 45.0),
        }
        self.ladder = TinyLadder(mc=self)
        self.servo = False
        self.cell = None                  # nhét sau qua attach()

    # ------------------------------------------------------------ nối cell
    def attach(self, cell):
        self.cell = cell
        # gán vị trí cell tương ứng trục hiện tại
        # C.pos = quãng NÂNG (0 = mặt nam châm chạm phôi, 60 = nâng hết) —
        # không thể hạ nam châm xuyên qua đĩa xoay (vật lý an toàn)
        cell.a_angle = self.axes["A"].pos
        cell.b_mm = self.axes["B"].pos
        cell.c_mm = self.axes["C"].pos

    # ------------------------------------------------------------ lệnh trục
    def set_axis_target(self, ax: str, val: float, speed=30.0) -> bool:
        a = self.axes[ax]
        if not self.servo or a.homing:
            return False
        a.target = a.clamp(val)
        a.speed = max(1.0, speed)
        a.jog = 0.0
        return True

    def axis_jog(self, ax: str, direction: float, speed=30.0) -> bool:
        a = self.axes[ax]
        if not self.servo:
            return False
        a.jog = direction
        a.speed = max(1.0, speed)
        a.target = a.pos
        return True

    def axis_jog_release(self, ax: str):
        self.axes[ax].jog = 0.0

    def home_axis(self, ax: str) -> bool:
        a = self.axes[ax]
        if not self.servo:
            return False
        a.target = a.home
        a.speed = a.speed or {"A": 60.0, "B": 80.0, "C": 45.0}[ax]
        a.homing = True
        return True

    def home_all(self):
        return all(self.home_axis(ax) for ax in self.axes)

    def axis_state(self, ax: str):
        a = self.axes[ax]
        return (a.pos, a.target, bool(a.homed), bool(a.jog))

    # ------------------------------------------------------------ robot lệnh
    def robot_remote(self, on: bool):
        """DO_1 → IN#1: cạnh lên START trình REMOTE; cạnh xuống STOP."""
        self.io.mc_do_write(1, 1 if on else 0)

    def robot_servo(self, on: bool):
        self.io.mc_do_write(2, 1 if on else 0)   # DI? (lệnh servo qua DO_3)
        self.io.mc_do_write(3, 1 if on else 0)

    def conveyor(self, on: bool):
        self.io.mc_do_write(0, 1 if on else 0)

    def mag2(self, on: bool):
        self.io.mc_do_write(5, 1 if on else 0)

    # ------------------------------------------------------------ stepping
    def step(self, dt: float, cell=None, log=None, t_now=0.0):
        cell = cell or self.cell
        for a in self.axes.values():
            a.step(dt)
        # phản chiếu trạng thái trục sang cell (mô hình vật lý)
        if cell is not None:
            cell.a_angle = self.axes["A"].pos
            cell.b_mm = self.axes["B"].pos
            cell.c_mm = self.axes["C"].pos
        # cập nhật DI cảm biến trục
        io = self.io
        A, B, C = self.axes["A"], self.axes["B"], self.axes["C"]
        io.mc_di_write(4, C.sen_not())            # NOT_C
        io.mc_di_write(5, C.at_home())            # HOME_C
        io.mc_di_write(6, C.sen_pot())            # POT_C
        io.mc_di_write(7, B.sen_not())            # NOT_B
        io.mc_di_write(8, B.at_home())            # HOME_B
        io.mc_di_write(9, B.sen_pot())            # POT_B
        io.mc_di_write(10, A.at_home())           # HOME_A
        # mini ladder chạy nền
        self.ladder.tick(dt, io, log=log, t_now=t_now)
