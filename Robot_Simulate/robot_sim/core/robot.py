# -*- coding: utf-8 -*-
"""
Mô hình điều khiển robot YRC1000micro + MotoMINI:
- mode TEACH / PLAY / REMOTE; servo on/off
- Jog từng khớp và jog theo tọa độ (với Jacobian + DLS)
- Điểm dạy P000..P999 (đủ: góc khớp, TCP, RPY, xung)
- Bộ thi hành chương trình INFORM hợp với robot_sim.core.inform:
  MOVJ, MOVL, DOUT, PULSE, TIMER, WAIT, IF..THEN, JUMP, CALL, END, *label
- Trajectory S-curve 5 bậc; giới hạn tốc độ khớp; trả lỗi khi IK không đạt
- Phối hợp cell: nam châm robot = OT#1 (bắt/thả phôi), OT#3 = báo hoàn tất job
"""
from __future__ import annotations

import math
import re
import time

import numpy as np

from . import kinematics as K
from .kinematics import SHOWCASE_JOINTS
from .inform import parse_job, Instr, ParseError
from .cell import (PART_H, ROBOT_BASE, B_X_AT_0,
                   GANTRY_Y)   # ROBOT_BASE một nguồn duy nhất = cell.py

VMAX = K.J_MAX_SPEED                     # deg/s tối đa từng khớp
# chân robot trong tọa cell (0,0,80) — đúng như gl3d dựng hình: robot đứng
# trên bàn cao 80; gửi ROBOT_BASE để capsule va chạm khớp tọa HÌNH VẼ.

MODE_TEACH, MODE_PLAY, MODE_REMOTE = "TEACH", "PLAY", "REMOTE"
MAGNETOT = 0        # OT#1
DONEOT = 2          # OT#3


def scurve(u: float) -> float:
    """Hồ sơ chuyển động CƠ KHÍ (giống servo thật): ramp gia tốc/diệt tốc
    dạng cong S, giữa là đoạn plateau TỐC ĐỘ HẰNG — không phải smoothstep
    mượt suốt. u ∈ [0..1] → [0..1]. ra = tỉ lệ thời gian ramp (2 đầu)."""
    u = min(1.0, max(0.0, u))
    ra = RA_S            # 20% thời gian ramp mỗi đầu
    peak = S_PEAK        # tốc độ đỉnh (chuẩn hoá) = 1/(1−ra)
    if u <= ra:
        m = u / ra
        return peak * ra * (m * m * m * (1.0 - 0.5 * m))
    if u < 1.0 - ra:
        return peak * ra * 0.5 + peak * (u - ra)
    m = (1.0 - u) / ra
    return 1.0 - peak * ra * (m * m * m * (1.0 - 0.5 * m))


SETTLE_F = 0.10                 # 10% cuối: GIỮ NGUYÊN vị trí (servo chốt)
RA_S = 0.20                     # tỉ lệ thời gian ramp 2 đầu của hồ sơ S
S_PEAK = 1.0 / (1.0 - RA_S)     # tốc đỉnh = 1.25 × tốc trung bình của hồ sơ
EXIT_F = 1.0 - SETTLE_F         # phần chạy vị trí (90% đầu — 10% cuối chốt)
S_TPK = S_PEAK / EXIT_F         # tốc đỉnh THỰC trên T: Δ·S_TPK/T → kè T đúng

# ================================================================== VA CHẠM
# Capsule (đoạn trục + bán kính) cho từng phần thân robot theo FK frames —
# giống cách gl3d dựng hình datasheet, tọa CELL (cộng ROBOT_BASE).
LNAMES = ["thân đế S", "cánh tay dưới L", "cánh tay trên U",
          "cổ tay R", "cổ tay B", "công cụ/nam châm"]
# Bán kính bao ngoài lưới 3D (URDF): trống S Ø101, cánh tay Ø72/Ø70,
# trống R Ø60, thân cổ tay B Ø54, nam châm Ø19.6.
LRAD = (51.0, 38.0, 36.0, 30.0, 27.0, 10.0)
# KHÔNG xét các cặp thuộc CỤM CỔ TAY (2..5: U—R—B—T—công cụ): R/B/T ĐỒNG TÂM
# tại một điểm nên đương nhiên kề nhau. Chỉ xét cặp cách nhau ít nhất một
# CÁNH TAY trọn vẹn; R đại diện cho cả cụm cổ tay (bán kính lớn nhất).
SELF_PAIRS = [(0, 2), (0, 3), (1, 3)]
# vật cản cố định trong cell: (tên, lo, hi, các capsule được xét)
# lo/hi = (x0,y0,z0)-(x1,y1,z1) — khớp đúng các thiết bị vẽ trong gl3d
OBST = [
    ("mặt bàn lắp robot", (-212, -80, -10), (218, 320, 80), (1, 2, 3, 4, 5)),
    ("thân băng tải", (-350, -266, -10), (185, -204, 150), (1, 2, 3, 4, 5)),
    ("bàn xoay", (-20, 140, -10), (110, 270, 130), (1, 2, 3, 4, 5)),
    ("thanh ngang gantry", (70, 188, 222), (330, 229, 238), (1, 2, 3, 4, 5)),
    ("cột gantry trái", (B_X_AT_0 - 24, GANTRY_Y - 22, 80),
     (B_X_AT_0 + 24, GANTRY_Y + 22, 222), (1, 2, 3, 4, 5)),
    ("cột gantry phải", (291, GANTRY_Y - 22, 0),
     (339, GANTRY_Y + 22, 222), (1, 2, 3, 4, 5)),
    ("thanh nối gantry trái", (B_X_AT_0 - 17, 229, 222),
     (B_X_AT_0 + 17, GANTRY_Y, 238), (1, 2, 3, 4, 5)),
    ("thanh nối gantry phải", (298, 229, 222),
     (332, GANTRY_Y, 238), (1, 2, 3, 4, 5)),
    ("tủ điều khiển", (-395, -22, -10), (-285, 62, 252), (1, 2, 3, 4, 5)),
    ("hộp I/O trên bàn", (137, 233, 80), (233, 297, 132), (1, 2, 3, 4, 5)),
    ("khay phôi 3×2", (-85, -333, -10), (85, -242, 90), (1, 2, 3, 4, 5)),
    ("tường thùng rác N", (294, 243, 0), (386, 251, 90), (1, 2, 3, 4, 5)),
    ("tường thùng rác S", (294, 159, 0), (386, 167, 90), (1, 2, 3, 4, 5)),
    ("tường thùng rác W", (294, 167, 0), (302, 243, 90), (1, 2, 3, 4, 5)),
    ("tường thùng rác E", (378, 167, 0), (386, 243, 90), (1, 2, 3, 4, 5)),
    ("sàn nhà", (-3000, -3000, -2000), (3000, 3000, 8), (0, 1, 2, 3, 4, 5)),
]
COLLIDE_HIT = 2.0       # mm xâm nhập được coi là chạm (da mềm)
ESC_GAP = 25.0          # mm độ hở tối thiểu khi AUTO-thoát xong (an toàn để
                        # về home mà không cọ lại vật lần nữa)


def _seg_seg_dist(a1, b1, a2, b2):
    """Khoảng cách ngắn nhất giữa 2 đoạn thẳng 3D (thuật toán clamped chuẩn)."""
    a1 = np.asarray(a1, float); b1 = np.asarray(b1, float)
    a2 = np.asarray(a2, float); b2 = np.asarray(b2, float)
    d1 = b1 - a1
    d2 = b2 - a2
    r = a1 - a2
    a = float(d1 @ d1)
    e = float(d2 @ d2)
    f = float(d2 @ r)
    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(a1 - a2))
    if a <= 1e-12:
        s = min(1.0, max(0.0, f / e))
        return float(np.linalg.norm(a2 + s * d2 - a1))
    if e <= 1e-12:
        s = min(1.0, max(0.0, -float(d1 @ r) / a))
        return float(np.linalg.norm(a1 + s * d1 - a2))
    c = float(d1 @ r)
    b = float(d1 @ d2)
    den = a * e - b * b
    if den > 1e-12:
        s = min(1.0, max(0.0, (b * f - c * e) / den))
    else:
        s = 0.0
    t = (b * s + f) / e
    if t < 0.0:
        t = 0.0
        s = min(1.0, max(0.0, -c / a))
    elif t > 1.0:
        t = 1.0
        s = min(1.0, max(0.0, (b - c) / a))
    pa = a1 + d1 * s
    pb = a2 + d2 * t
    return float(np.linalg.norm(pa - pb))


def _seg_box_dist(a, b, lo, hi):
    """Khoảng cách đoạn (a→b) tới hộp AABB [lo..hi]: lấy min theo mẫu dọc
    đoạn (9 điểm) rồi chia nhỏ 2 vòng quanh điểm gần nhất — đủ chính xác
    cho độ dày capsule ~10..49 mm."""
    a = np.asarray(a, float); b = np.asarray(b, float)
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    d = b - a

    def pbox(p):
        c = np.minimum(np.maximum(p, lo), hi)
        return float(np.linalg.norm(p - c))

    best_d, best_t = pbox(a), 0.0
    N = 9
    for k in range(1, N + 1):
        t = k / N
        dt = pbox(a + d * t)
        if dt < best_d:
            best_d, best_t = dt, t
    step = 1.0 / N
    for _ in range(2):                       # tinh chỉnh chia đôi quanh best_t
        tin = max(0.0, best_t - step)
        tix = min(1.0, best_t + step)
        step *= 0.5
        for t in (tin, best_t - step, best_t, best_t + step, tix):
            if 0.0 <= t <= 1.0:
                dt = pbox(a + d * t)
                if dt < best_d:
                    best_d, best_t = dt, t
    return best_d


def _caps_box_gap_far(a, b, r, lo, hi, margin):
    """Bỏ qua chắc chắn KHÔNG gây tranh chấp: trả về độ hở bề mặt tối thiểu
    theo một trục (mm, > margin) nếu chắc chắn hở đủ xa; None nếu cần xét
    thật (còn nằm trong vùng nguy hiểm ± margin)."""
    a = np.asarray(a, float); b = np.asarray(b, float)
    cmin = np.minimum(a, b)
    cmax = np.maximum(a, b)
    for k in range(3):
        if cmin[k] > hi[k] + r + margin + 0.5:
            return float(cmin[k] - hi[k] - r)
        if cmax[k] < lo[k] - r - margin - 0.5:
            return float(lo[k] - cmax[k] - r)
    return None


class Point:
    __slots__ = ("pid", "joints", "pos", "rpy", "pulse")

    def __init__(self, pid: int, joints):
        j = K.clamp_joints(list(joints))
        self.pid = pid
        self.joints = j
        p, rp, _R = K.KIN.pose_for(j)
        self.pos = tuple(float(x) for x in p)
        self.rpy = tuple(float(x) for x in rp)
        self.pulse = K.KIN.pulse(j)

    @property
    def name(self):
        return f"P{self.pid:03d}"


class Seg:
    """Một bước trong hàng đợi vận động."""
    __slots__ = ("kind", "t", "T", "a", "b", "wps", "io_idx", "io_val",
                 "dur", "params", "meta")

    def __init__(self, kind, T=0.0, a=None, b=None, wps=None, **kw):
        self.kind = kind        # JOINT/LINE/TIMER/WAIT_IO/DOUT/PULSE
        self.t = 0.0
        self.T = T
        self.a = a              # joints đầu (list,float)
        self.b = b              # joints cuối
        self.wps = wps or []
        self.io_idx = kw.get("io_idx", None)
        self.io_val = kw.get("io_val", 0)
        self.dur = kw.get("dur", 0.0)
        self.params = kw.get("params", {})
        self.meta = kw.get("meta", "")


class RobotController:
    def __init__(self, cell, io, logger=None):
        self.cell = cell
        self.io = io
        self.log = logger
        self.mode = MODE_TEACH
        self.servo = False
        self.speed_pct = 50.0          # jog runtime
        self.play_speed_override = None  # % nhấn đè (0=không)
        self.play_speed_pct = 60.0

        self.joints = list(SHOWCASE_JOINTS)   # khởi động giống ảnh mẫu
        self._jog_cmd = {}             # ax → hướng nút đang giữ (−1/0/+1)
        self._jog_vel = np.zeros(6)    # tốc jog hiện tại (phân số |1|)
        self.segs = []
        self.points = {}               # pid → Point
        self.vl_default = 25.0         # cm/s mặc định cho MOVL

        self.program = []
        self.pc = -1
        self.paused = False               # chế độ chạy từng lệnh (Bước)
        self.job_stack = []
        self.job_name = "MAIN"
        self.user_jobs = {}            # name → list[Instr]
        self._label_cache = {}         # id(prog) → {label: idx}
        self._lbl_key = 0

        self.tcp_cell = (0.0, 0.0, 100.0)   # TCP trong tọa cell (mm)
        self.tcp_world = (0.0, 0.0, 190.0)
        self.rpy = (0.0, 0.0, 0.0)
        self.pulses = [0] * 6
        self.motion_time_total = 0.0   # tích luỹ
        # ---- trạng thái va chạm (alarm thật của bộ điều khiển)
        self.collide = False
        self.alarm = ""                # mô tả cặp/vật đang đâm nhau
        self._prev_in1 = 0              # mức IN#1 tick trước (REMOTE)
        self._start_req = False         # yêu cầu START đang chờ (khi cạnh lên
                                        #  lúc robot còn bận)
        self._started_remote = False    # trình do IN#1 khởi động → hết trình
                                        #  trở về chế độ REMOTE (chờ nhịp sau)
        self.job_aborted = False        # trình dừng vì LỖI (POINT/IK/va chạm)
                                        #  — bit alarm trong YERC status
        self.home_joints = list(self.joints)   # pose ban đầu cho nút RESET

        # hooks UI
        self.on_event = lambda s: None
        self.on_line = lambda s: None
        self.on_job_done = lambda name: None

        self._apply_posture()

    # ------------------------------------------------------------ events/log
    def info(self, txt):
        self.on_event(txt)

    def warn(self, txt):
        self.on_event("⚠ " + txt)
        if self.log:
            self.log.event(time.time(), "CẢNH BÁO", txt)

    # ------------------------------------------------------------ servo/mode
    def set_servo(self, on: bool):
        if self.segs:
            self.segs.clear()
            self.warn("Servo OFF giữa chuyển động — huỷ chuyển động")
        self.servo = bool(on)
        self.info("SERVO " + ("ON" if on else "OFF"))
        if not on:
            self.pc = -1
            self.mode = MODE_TEACH
            self._start_req = False
            self._started_remote = False

    def set_mode(self, m):
        if m in (MODE_TEACH, MODE_PLAY, MODE_REMOTE) and self.mode != m:
            self.mode = m
            self.info(f"Chế độ {m}")

    # ------------------------------------------------------------ posture
    def _apply_posture(self):
        p, R = K.KIN.fk(self.joints, False)
        world = np.asarray(ROBOT_BASE, float) + p
        self.tcp_cell = tuple(float(x) for x in p)
        self.cell.tcp_cell = self.tcp_cell      # cell cần biết TCP hiện thời
        self.tcp_world = tuple(float(x) for x in world)
        self.rpy = K.mat_to_rpy(R)
        self.pulses = K.KIN.pulse(self.joints)

    # ------------------------------------------------------------ va chạm
    def _link_capsules(self, joints=None):
        """6 capsule thân robot theo FK frames (tọa CELL)."""
        if joints is None:
            joints = self.joints
        _p_tcp, _R, fr = K.KIN.fk(joints, True)
        base = np.asarray(ROBOT_BASE, float)
        P = [np.asarray(fr[i][0], float) + base for i in range(6)]
        return [(P[0], P[1]), (P[1], P[2]), (P[2], P[3]),
                (P[3], P[4]), (P[4], P[5]),
                (P[5], np.asarray(_p_tcp, float) + base)]

    def _obst_dynamic(self):
        """Vật cản có vị trí động: cụm cần/nam châm MAG2 trên gantry."""
        out = []
        c = self.cell
        if c is not None:
            mx, mz = 85.0 + c.b_mm, 141.0 + c.c_mm
            out.append(("cụm cần nam châm gantry MC",
                        (mx - 16.0, 188.0, mz),
                        (mx + 16.0, 222.0, 240.0),
                        (0, 1, 2, 3, 4, 5)))
        return out

    def _collide(self, joints=None):
        """(độ xâm nhập tối đa mm, mô tả nơi va chạm). >0 = đâm vào,
        <0 = còn khoảng trống gần nhất (âm càng lớn càng thoáng).
        depth > COLLIDE_HIT (2 mm) coi như chạm — alarm thật."""
        caps = self._link_capsules(joints)
        worst = -1e9
        where = ""
        # ---- tự va chạm giữa các cặp khớp KHÔNG kề nhau
        for i, j in SELF_PAIRS:
            r = LRAD[i] + LRAD[j]
            a0, b0 = caps[i]
            a1, b1 = caps[j]
            # lọc nhanh AABB: lệch trục chắc chắn ≥ r+ESC_GAP → bỏ (đủ xa)
            lo_i = np.minimum(a0, b0); hi_i = np.maximum(a0, b0)
            lo_j = np.minimum(a1, b1); hi_j = np.maximum(a1, b1)
            skip_gap = None
            for k in range(3):
                if lo_i[k] > hi_j[k] + r + ESC_GAP:
                    skip_gap = float(lo_i[k] - hi_j[k] - r)
                elif lo_j[k] > hi_i[k] + r + ESC_GAP:
                    skip_gap = float(lo_j[k] - hi_i[k] - r)
                if skip_gap is not None:
                    break
            if skip_gap is not None:
                continue
            d = _seg_seg_dist(a0, b0, a1, b1)
            pen = r - d
            if pen > worst + 1e-9:
                worst = pen
                where = f"nội bộ: {LNAMES[i]} ↔ {LNAMES[j]}"
        # ---- va chạm với thiết bị cell
        for nm, lo, hi, ids in tuple(OBST) + tuple(self._obst_dynamic()):
            lo = np.asarray(lo, float)
            hi = np.asarray(hi, float)
            for i in ids:
                if i == 0:
                    continue          # đế robot gá cứng trên bàn — bỏ
                r = LRAD[i]
                a0, b0 = caps[i]
                g = _caps_box_gap_far(a0, b0, r, lo, hi, ESC_GAP)
                if g is not None:
                    continue          # chắc chắn hở > ESC_GAP — vô hại
                d = _seg_box_dist(a0, b0, lo, hi)
                pen = r - d
                if pen > worst + 1e-9:
                    worst = pen
                    where = f"{LNAMES[i]} đâm {nm}"
        # mọi cặp/thiết bị đều đủ xa (≥ ESC_GAP) → sentinel "thoáng sâu"
        if worst < -1000.0:
            worst = -1000.0
        return worst, where

    def escape_collision(self, max_iter=6000):
        """AUTO-thoát va chạm: mỗi vòng rà cả 12 hướng khớp (±0.2°), đi theo
        hướng giảm độ xâm nhập nhanh nhất (tie → giữ hướng cũ, đi đều),
        tới khi MỞ KHỎI mọi vật ≥ ESC_GAP (25 mm — đủ sạch để về home
        không cọ lại). Trả True thoát đủ sạch, False nếu kẹt (jog tay)."""
        if not self.collide:
            return True
        prev_dir = None            # (ax, s) để tie → đi đều, không loang
        for _ in range(max_iter):
            depth, _loc = self._collide()
            if depth <= -ESC_GAP:
                self.collide = False
                self.alarm = ""
                self.joints = K.clamp_joints(self.joints)
                self._apply_posture()
                return True
            # rà 12 hướng, chọn giảm sâu nhất; tie → hướng vòng trước (đi đều)
            best = None
            for ax in range(6):
                for s in (+1.0, -1.0):
                    cand = list(self.joints)
                    cand[ax] += s * 0.2
                    d, _ = self._collide(cand)
                    if prev_dir == (ax, s):
                        d -= 1e-9        # ưu tiên hướng cũ khi ngang nhau
                    if best is None or d < best[0]:
                        best = (d, ax, s)
            if best is None or best[0] > depth + 1e-6:
                return False       # kẹt: mọi hướng đều sâu hơn → phải jog tay
            ax, s = best[1], best[2]
            self.joints[ax] += s * 0.2
            self.joints = K.clamp_joints(self.joints)
            prev_dir = (ax, s)
        return False

    def _clear_collision_if_free(self):
        """Gọi mỗi tick khi đang alarm: thoát alarm khi không còn xâm nhập."""
        depth, _ = self._collide()
        if depth <= 0.0:
            self.collide = False
            self.alarm = ""
            self.info("ĐÃ THOÁT VA CHẠM — jog/chạy bình thường")

    # ------------------------------------------------------------ jog
    def jog_step(self, ax: int, direction: int, dt: float, frame="joint"):
        """Jog liên tục khi giữ nút: ax 0..5, dir=±1.
        frame: 'joint' | 'base' (tọa đế) | 'tool' (tọa công cụ)"""
        if not self.servo or self.segs:
            return
        dt = min(dt, 0.06)
        spd = self.speed_pct / 100.0
        if frame == "joint":
            self.joints[ax] += direction * VMAX[ax] * spd * dt
            self.joints = K.clamp_joints(self.joints)
            self._apply_posture()
            return
        v = np.zeros(6)
        cur = np.radians(self.joints)
        if frame == "base":
            if ax <= 2:
                v[ax % 3] = direction * 120.0 * spd          # mm/s
            else:
                axi = ((ax - 3) % 3)
                axis = [np.array([0.0, 0.0, 1.0]),
                        np.array([0.0, 1.0, 0.0]),
                        np.array([1.0, 0.0, 0.0])][axi]
                v[3 + 0] = np.radians(direction * 45.0 * spd) * (1 if axi == 0 else 0)
                v[3 + 1] = np.radians(direction * 45.0 * spd) * (1 if axi == 1 else 0)
                v[3 + 2] = np.radians(direction * 45.0 * spd) * (1 if axi == 2 else 0)
        else:  # tool
            _, R, _fr = K.KIN.fk(np.degrees(cur), True)
            if ax <= 2:
                vt = np.zeros(3)
                vt[ax % 3] = direction * 120.0 * spd
                v[0:3] = R @ vt                # tịnh tiến theo trục công cụ
            else:
                axi = (ax - 3) % 3
                wt = np.zeros(3)
                wt[axi] = np.radians(direction * 45.0 * spd)
                v[3:6] = R @ wt                # quay quanh trục CÔNG CỤ
        self._dls(v, dt)

    def _dls(self, v, dt):
        th = np.radians(self.joints)
        J = K.KIN.jacobian_rad(th)
        # hệ số dòng: mm vs rad
        scale = np.array([1.0, 1.0, 1.0, 25.0, 25.0, 25.0])
        v_ = v.copy()
        lam = 0.05
        dq = J.T @ np.linalg.solve(J @ J.T + lam * np.diag(1.0 / scale), v_)
        self.joints = K.clamp_joints(np.degrees(th + dq * dt))
        self._apply_posture()

    # ---------------------------------------------- jog cơ khí (ramp servo)
    JOG_ACC_T = 0.25          # s: thời gian đạt/duỗi tốc jog (cảm giác servo)

    def jog_cmd(self, ax: int, direction: int):
        """UI gọi mỗi tick: lệnh hướng (−1/0/+1); tốc độ sẽ ramp theo."""
        self._jog_cmd[ax] = direction

    def jog_tick(self, dt: float, frame: str = "joint"):
        """Ramp gia tốc/giảm tốc cơ khí — jog KHÔNG bật/tắt tức thời:
        đạt tốc đặt sau ~0.25 s, nhả nút giảm tốc dần rồi dừng hẳn.
        Khi đang ALARM VA CHẠM: chặn mọi hướng làm TĂNG độ xâm nhập
        (các hướng đi đều/giảm — tức hướng thoát — vẫn cho phép)."""
        g = dt / self.JOG_ACC_T
        depth_now = None
        if self.collide:
            depth_now, _ = self._collide()
            if depth_now <= 0.0:
                self.collide = False
                self.alarm = ""
                self.info("ĐÃ THOÁT VA CHẠM — jog/chạy bình thường")
                depth_now = None
        for ax in range(6):
            t = float(self._jog_cmd.get(ax, 0))
            v = float(self._jog_vel[ax])
            v = min(t, v + g) if v < t else max(t, v - g)
            if depth_now is not None and abs(v) > 1e-4:
                # dự kiến vị trí kế: chỉ ý hướng này làm sâu hơn → chặn
                cand = list(self.joints)
                cand[ax] += (1.0 if v > 0 else -1.0)
                d_c, _ = self._collide(cand)
                if d_c > depth_now + 0.05:
                    v = 0.0
            self._jog_vel[ax] = v
            if abs(v) > 1e-4:
                self.jog_step(ax, v, dt, frame)

    # ------------------------------------------------------------ điểm
    def teach_point(self, pid: int):
        pt = Point(pid, self.joints)
        old = pt.joints
        if pid == 0:
            old = tuple(self.joints)
        self.points[pid] = pt
        self.info(f"Dạy {pt.name} ✓ joints dot [{', '.join(f'{v:.1f}' for v in pt.joints)}]")
        if self.log:
            self.log.event(time.time(), "Dạy điểm",
                           f"{pt.name} TCP=({pt.pos[0]:.0f},{pt.pos[1]:.0f},{pt.pos[2]:.0f})")
        return pt

    def delete_point(self, pid):
        self.points.pop(pid, None)

    def add_point(self, pid, joints):
        pt = Point(pid, joints)
        self.points[pid] = pt
        return pt

    def get_point(self, pid):
        if pid == 0:
            return self.points.setdefault(0, Point(0, [0.0] * 6))
        return self.points.get(pid)

    # ------------------------------------------------------------ khối động tác
    def move_joints(self, target, kind="MOVJ", v_pct=None, via_current=True):
        if not self.servo:
            self.warn("Servo chưa ON")
            return False
        if self.collide:
            self.warn("Đang VA CHẠM — jog hướng RA khỏi va chạm hoặc ⛔ RESET")
            return False
        # chặn khi đang có MỘT chuyển động khác; cho phép xếp sau lệnh IO/TIMER
        if any(s.kind in ("JOINT", "LINE") for s in self.segs):
            self.warn("Robot đang chuyển động/khám khác — không xếp được")
            return False
        tgt = np.asarray(K.clamp_joints(list(target)), float)
        cur = np.asarray(self.joints, float)
        if kind == "MOVJ":
            vp = ((v_pct if v_pct is not None else self.play_speed_override
                   if self.play_speed_override else self.play_speed_pct) or 50.0) / 100.0
            dmax = max(abs(tgt[i] - cur[i]) / VMAX[i] for i in range(6))
            # hồ sơ có tốc đỉnh = S_TPK × tốc trung bình → nhân vào thời gian
            # để khớp nhanh nhất KHÔNG VƯỢT VMAX×vp (datasheet)
            T = max(0.3, dmax * S_TPK / max(0.03, vp))
            self.segs.append(Seg("JOINT", T=T, a=list(cur), b=list(tgt),
                                 meta=kind))
            self._seg_start_log(tgt)
            return True
        return self._move_linear(tgt, v_pct)

    def _seg_start_log(self, tgt):
        if self.log:
            p, rp, _ = K.KIN.pose_for(list(tgt))
            self.log.event(time.time(), "MOVE", self.segs[-1].meta)

    def _move_linear(self, tgt, v_pct):
        cur = np.asarray(self.joints, float)
        p0, R0 = K.KIN.fk(cur, False)
        p1, R1 = K.KIN.fk(tgt, False)
        dist = float(np.linalg.norm(np.asarray(p1) - np.asarray(p0)))
        v_pct = v_pct if v_pct is not None else (
            self.play_speed_override if self.play_speed_override else None)
        # V= tính bằng cm/s (tài liệu Bài 1) → mm/s = V*10; không có V → mặc định vl_default
        v_cm = v_pct if v_pct is not None else self.vl_default
        if self.play_speed_override:
            v_cm *= self.play_speed_override / 100.0
        v_mm = max(5.0, v_cm * 10.0)
        # nhân S_TPK để tốc đỉnh TCP đúng V (cm/s), không vượt 39% như bản cũ
        T = dist * S_TPK / v_mm if dist > 1.5 else 0.15
        n = max(2, int(dist / 6.0) + 2)
        wps = [cur.copy()]
        cur = np.array(cur, float)
        for i in range(1, n + 1):
            s = i / n
            pk = p0 + s * (p1 - p0)
            Rk = K.rot_interp(R0, R1, s)
            thr, ok = K.KIN.ik_full(pk, Rk, cur)     # seed nối tiếp từng bước
            if not ok:
                self.warn(f"MOVL bước {i}/{n}: IK lỗi tại {[round(float(x),1) for x in pk]} "
                          f"— đường thẳng có thể vượt tầm robot")
                return False
            cur = np.asarray(thr, float)
            wps.append(cur)
        T = max(0.25, T)
        self.segs.append(Seg("LINE", T=T, a=wps[0], b=wps[-1], wps=wps,
                             meta="MOVL"))
        self._seg_start_log(tgt)
        return True

    # ------------------------------------------------------------ jobs
    def load_job(self, text: str, name="MAIN"):
        try:
            prog = parse_job(text)
        except ParseError as e:
            self.warn(f"Lỗi cú pháp {name}: {e}")
            return False
        self.user_jobs[name] = prog
        self._label_cache = {}
        self.info(f"Nạp job {name} ({sum(1 for i in prog if i.op not in ('LABEL',))} lệnh)")
        return True

    def run_program(self, name="MAIN"):
        prog = self.user_jobs.get(name)
        if prog is None:
            self.warn(f"Không có job tên '{name}'")
            return False
        if not self.servo:
            self.warn("Servo chưa ON — không thể chạy")
            return False
        self.set_mode(MODE_PLAY)
        self.segs.clear()
        self.paused = False               # F5 sau "Bước" phải chạy được ngay
        self.job_name = name
        self.program = prog
        self.pc = 0
        self.job_stack = []
        self.job_aborted = False          # chạy mới = xóa cờ lỗi cũ
        self.info(f"▶ Chạy {name}")
        self.log_ev2("Chạy trình", name)
        return True

    def log_ev2(self, name, detail=""):
        if self.log:
            self.log.event(time.time(), name, detail)

    def stop_program(self):
        self.pc = -1
        self.program = []
        self.job_stack = []
        self._start_req = False           # dừng trình = hủy cả yêu cầu chờ
        self._started_remote = False
        self.info("■ Dừng")

    # ------------------------------------------------------------ step
    def step(self, dt: float, t_now=0.0):
        # a) logic REMOTE (nút điều khiển từ MC qua IN#1)
        if self.mode == MODE_REMOTE:
            self._remote_edge(t_now)
        # b) trình
        if self.mode in (MODE_PLAY, MODE_REMOTE):
            self._program_tick(dt, t_now)
        # c) vận động
        self._advance_motion(dt, t_now)
        # d) cập nhật posture + nam châm IO + mang phôi
        self._apply_posture()
        self.cell.robot_magnet_maybe(self.io, self.log, t_now)
        part = self.cell.robot_magnet_attached_part()
        if part is not None:
            tx, ty, tz = self.tcp_cell
            part.x, part.y = tx, ty
            # tz ở hệ chân robot (FK) → mặt nam châm ở hệ cell = tz + ROBOT_BASE[2];
            # tâm phôi = mô hình như _snap_to_grip_point: mặt trên CHẠM nam châm
            part.z = tz + ROBOT_BASE[2] - PART_H / 2.0
        # d) va chạm máy thật: dừng NGAY + alarm, chỉ jog hướng thoát
        depth, where = self._collide()
        if not self.collide:
            if depth > COLLIDE_HIT:
                self.collide = True
                self.alarm = where
                self.segs.clear()
                for ax in range(6):
                    self._jog_vel[ax] = 0.0
                self.pc = -1
                self.paused = False
                self.job_aborted = True
                self.warn(f"VA CHẠM — {where} (xâm nhập {depth:.0f} mm). "
                          "Chỉ jog được hướng RA khỏi va chạm hoặc ⛔ RESET.")
                self.log_ev2("ALARM VA CHẠM", where)
        else:
            self._clear_collision_if_free()
        # e) log
        if self.log:
            self.log.tick(t_now, self.joints, self.tcp_world,
                          self.servo, bool(self.io.rb_out[MAGNETOT]))

    # ------------------------------------------------------------ motion
    def _advance_motion(self, dt, t_now):
        if not self.segs:
            return
        s = self.segs[0]
        s.t += dt
        done = False
        if s.kind == "JOINT":
            u = s.t / max(s.T, 1e-6)
            # 90% đầu: hồ sơ cơ khí; 10% cuối giữ nguyên vị trí (settle)
            e = scurve(min(1.0, u / (1.0 - SETTLE_F)))
            self.joints = list((1 - e) * np.asarray(s.a) + e * np.asarray(s.b))
            if u >= 1.0:
                self.joints = list(s.b)
                done = True
        elif s.kind == "LINE":
            u = s.t / max(s.T, 1e-6)
            e = scurve(min(1.0, u / (1.0 - SETTLE_F)))
            pos = e * (len(s.wps) - 1)
            i = min(int(pos), len(s.wps) - 2)
            f = pos - i
            self.joints = list(s.wps[i] * (1 - f) + s.wps[i + 1] * f)
            self.joints = K.clamp_joints(self.joints)
            if u >= 1.0:
                self.joints = list(s.wps[-1])
                done = True
        elif s.kind == "DOUT":
            if s.io_idx is not None:
                self.io.rb_out_write(s.io_idx, s.io_val)
                self.log_ev2("DOUT", f"OT#{s.io_idx + 1} = {bool(s.io_val)}")
            done = True
        elif s.kind == "PULSE":
            if not s.params.get("fired") and s.io_idx is not None:
                self.io.rb_out_write(s.io_idx, s.io_val)
                s.params["fired"] = True
                self.log_ev2("PULSE", f"OT#{s.io_idx + 1} = {bool(s.io_val)} {s.dur}s")
            if s.t >= s.dur:
                self.io.rb_out_write(s.io_idx, 1 if s.io_val == 0 else 0)
                done = True
        elif s.kind == "TIMER":
            done = s.t >= s.T
        elif s.kind == "WAIT_IO":
            idx, want, side = s.io_idx, s.io_val, s.params.get("side", "IN")
            cur = (self.io.rb_in_read(idx) if side == "IN"
                   else (self.io.rb_out[idx] if idx is not None
                         and idx < len(self.io.rb_out) else 0))
            if cur == want or s.t >= s.dur:
                if cur != want:
                    self.warn(f"WAIT {s.meta} quá hạn")
                done = True
        else:
            done = True
        if done:
            self.motion_time_total += s.T
            self.segs.pop(0)

    # ------------------------------------------------------------ program
    def _labels(self, prog):
        key = id(prog)
        if self._lbl_key != key:
            m = {}
            for idx, ins in enumerate(prog):
                if ins.op == "LABEL":
                    m[ins.label] = idx
            self._label_cache = m
            self._lbl_key = key
        return self._label_cache

    def _program_tick(self, dt, t_now):
        if self.pc < 0 or not self.program or self.paused:
            return
        if self.segs:                      # chuyển động đang chạy → đợi
            return
        loop_guard = 0
        while loop_guard < 40:
            loop_guard += 1
            if self.pc < 0 or self.pc >= len(self.program):
                self._finish_program()
                return
            ins = self.program[self.pc]
            self.on_line(f"{ins.lineno}: {ins.line}")
            nxt = self.pc + 1
            op = ins.op

            if op in ("LABEL", "NOP"):
                pass
            elif op in ("MOVJ", "MOVL"):
                pid = self._parse_point(ins.arg)
                if pid is None:
                    self.warn(f"{ins.lineno}: {op} không có số điểm")
                else:
                    pt = self.get_point(pid)
                    if pt is None:
                        # như YRC1000 thật: POINT ERROR → ALARM dừng trình
                        self.warn(f"{ins.lineno}: P{pid:03d} chưa được dạy")
                        self.pc = -1
                        self._end_to_remote()
                        self.job_aborted = True
                        self.log_ev2("ALARM", f"P{pid:03d} chưa được dạy")
                        return
                    elif self.move_joints(pt.joints, kind=op, v_pct=ins.speed):
                        self.pc = nxt        # chỉ thị kế sau khi chuyển động xong
                        return               # đợi chuyển động
                    else:
                        # MOVL thất bại (IK lỗi) — dừng trình như alarm thật
                        self.warn(f"Dòng {ins.lineno}: dừng trình vì lỗi chuyển động")
                        self.pc = -1
                        self._end_to_remote()
                        self.job_aborted = True
                        self.log_ev2("ALARM", f"Dòng {ins.lineno}")
                        return
            elif op == "DOUT":
                r = self._parse_out(ins.arg)
                if r:
                    self.segs.append(Seg("DOUT", io_idx=r[0], io_val=r[1]))
                    self.pc = nxt            # 1 lệnh DOUT = 1 bấm "Bước"
                    return                   # (đúng docstring "hoàn thành
                                             #  đúng dòng rồi tạm dừng")
            elif op == "PULSE":
                r = self._parse_pulse(ins.arg)
                if r:
                    self.segs.append(Seg("PULSE", io_idx=r[0], io_val=r[1],
                                         dur=r[2]))
                    self.pc = nxt
                    return
            elif op == "TIMER":
                T = self._parse_timer(ins.arg)
                self.segs.append(Seg("TIMER", T=T, meta=f"TIMER T={T}"))
                self.pc = nxt
                return
            elif op == "WAIT":
                r = self._parse_wait(ins.arg)
                if r:
                    self.segs.append(Seg("WAIT_IO", T=0.0, io_idx=r[0],
                                         io_val=r[1],
                                         params={"side": r[2]},
                                         dur=r[3] or 20.0, meta=ins.line))
                    self.pc = nxt
                    return
            elif op == "JUMP":
                lbl = ins.arg.strip()
                if lbl.startswith("*") is False:
                    m = re.search(r"\*(\w+)", lbl.upper())
                    lbl = "*" + m.group(1) if m else lbl
                labels = self._labels(self.program)
                key = ins.arg.strip().lstrip("*")
                if key in labels:
                    nxt = labels[key]
                else:
                    self.warn(f"Dòng {ins.lineno}: JUMP *{key} không tồn tại")
            elif op == "CALL":
                sub = ins.arg.split()[0] if ins.arg else ""
                if sub in self.user_jobs:
                    self.job_stack.append((self.program, self.pc + 1, self.job_name))
                    self.program = self.user_jobs[sub]
                    self.job_name = sub
                    self.pc = 0
                    self.info(f"↳ CALL {sub}")
                    return
                else:
                    self.warn(f"Dòng {ins.lineno}: CALL {sub} không tồn tại")
            elif op == "IF":
                con = self._parse_if(ins.arg)
                then_lbl = con[1] if con else None
                con_val = con[0] if con else True
                if not con_val:
                    # tìmIndexOf THEN cùng dòng hoặc sau đó
                    j = self.pc + 1
                    while j < len(self.program):
                        cur_ins = self.program[j]
                        if cur_ins.op == "IF":       # IF lồng — Supportolve mặc định bỏ
                            j += 1
                        elif cur_ins.op == "THEN":
                            break
                        j += 1
                    if j < len(self.program):
                        tl = self.program[j].line
                        lbl = re.search(r"\*(\w+)", tl.upper())
                        if lbl:
                            labels = self._labels(self.program)
                            k = lbl.group(1)
                            if k in labels:
                                nxt = labels[k]
                            else:
                                self.warn(f"THEN *{k} không tồn tại")
                        nxt = max(nxt, j + 1)
                else:
                    pass
            elif op == "END":
                nxt = len(self.program)      # kết thúc
            else:
                pass  # chỉ thị khác — bỏ qua an toàn

            self.pc = nxt

    def _finish_program(self):
        """Kết thúc chương trình hiện hành (cả khi hết lệnh lẫn gặp END)."""
        if self.job_stack:
            self.program, self.pc, self.job_name = self.job_stack.pop()
            self.info(f"↲ trở lại {self.job_name}")
        else:
            self.io.rb_out_write(DONEOT, 1)
            self.segs.append(Seg("PULSE", io_idx=DONEOT, io_val=1, dur=0.25))
            self.pc = -1
            self.info(f"■ Kết thúc {self.job_name}")
            self.on_job_done(self.job_name)
            self.log_ev2("Kết thúc trình", self.job_name)
            self._end_to_remote()

    # ---------------------------------------------------------------- REMOTE
    def _remote_edge(self, t_now):
        """REMOTE như tủ điều khiển thật: IN#1 (MC DO_1) là tín hiệu START
        được MC GIỮ MỨC 1 cho tới khi nhịp xong (DO1=0 sau DI12).
        - Cạnh 0→1 lúc robot rảnh → chạy MAIN ngay.
        - Cạnh 0→1 lúc robot còn bận (vụ trả hover cuối trình) → YÊU CẦU
          START được nhốt, khởi động ngay khi robot rảnh — cạnh không bị nuốt.
        - IN#1 về 0 → dừng trình (MC đã chủ động nhả START).
        - Trình INIT/I/O lỗi dừng giữa chừng: cũng trở về REMOTE để nhận
          nhịp kế (không kẹt ở PLAY "điếc" tín hiệu điều khiển)."""
        v = self.io.rb_in_read(0)
        prev = self._prev_in1
        if bool(v) and not prev:
            if self._ready_for_start():
                ok = self.run_program("MAIN")
                self._started_remote = bool(ok)
            elif self.collide or not self.servo:
                self.warn("IN#1 START: robot va chạm/servo OFF — không chạy")
            else:
                self._start_req = True    # nhốt yêu cầu, sẵn sàng sẽ chạy
        elif prev and not v:
            self._start_req = False       # MC nhả START — hủy yêu cầu chờ
            self.stop_program()
        elif v and self._start_req and self._ready_for_start():
            self._start_req = False
            ok = self.run_program("MAIN")
            self._started_remote = bool(ok)
        self._prev_in1 = v

    def _ready_for_start(self) -> bool:
        """Robot sẵn sàng nhận nhịp START từ MC: rảnh, không Step, servo ON."""
        return (self.pc < 0 and not self.segs and not self.paused
                and self.servo and not self.collide
                and self.mode == MODE_REMOTE)

    def _end_to_remote(self):
        """Trình do IN#1 khởi động vừa dừng (kết thúc/hết lệnh/lỗi IO) →
        trở về REMOTE để tiếp tục nhận nhịp điều khiển từ MC."""
        if self._started_remote:
            self._started_remote = False
            self.mode = MODE_REMOTE
            self.info("Chế độ REMOTE")

    def step_one(self, dt=0.03, t_now=0.0):
        """Chạy "Bước 1 lệnh": hoàn thành đúng dòng hiện hành rồi tạm dừng."""
        if not self.program:
            return False
        if self.pc < 0:
            self.pc = 0                    # bắt đầu lại từ dòng đầu
        tgt = self.pc
        self.paused = False
        if self.pc == tgt and not self.segs:
            self._program_tick(dt, t_now)
        while self.segs:                   # chạy trọn chuyển động/IO đang xếp
            self._advance_motion(dt, t_now)
            self._apply_posture()
            self.cell.robot_magnet_maybe(self.io, self.log, t_now)
        self.paused = True
        return True

    # ---------------------------------------------------------------- parse
    @staticmethod
    def _parse_point(arg):
        m = re.match(r"\s*P\s*(\d+)", arg.strip(), re.I)
        return int(m.group(1)) if m else None

    @staticmethod
    def _parse_out(arg):
        m = re.search(r"OT\s*#?\s*(\d+)\s*[=~]?\s*(ON|OFF|1|0)?", arg, re.I)
        if not m or int(m.group(1)) > 8:
            return None
        val = 1
        txt = m.group(2)
        if txt is not None:
            val = 0 if txt.upper() in ("OFF", "0") else 1
        else:
            m1 = re.search(r"[=~]\s*(\d+)", arg, re.I)
            if m1:
                val = 1 if m1.group(1) != "0" else 0
        return int(m.group(1)) - 1, val

    @staticmethod
    def _parse_pulse(arg):
        m = re.search(r"OT\s*#?\s*(\d+)", arg, re.I)
        if not m:
            return None
        idx = int(m.group(1)) - 1
        val = 0 if re.search(r"\bOFF\b", arg, re.I) else 1
        mt = re.search(r"T\s*=\s*([0-9.]+)", arg, re.I)
        dur = float(mt.group(1)) if mt else 0.3
        return idx, val, dur

    @staticmethod
    def _parse_timer(arg):
        m = re.search(r"([0-9.]+)", arg)
        return float(m.group(1)) if m else 0.0

    @staticmethod
    def _parse_wait(arg):
        m = re.search(r"(OT|IN)\s*#?\s*(\d+)\s*[=!]=?\s*(ON|OFF|1|0)?", arg, re.I)
        if not m:
            return None
        idx = int(m.group(2)) - 1
        want = 0
        if m.group(3):
            want = 1 if m.group(3).upper() in ("ON", "1") else 0
        side = "IN" if m.group(1).upper() == "IN" else "OUT"
        mt = re.search(r"T\s*=\s*([0-9.]+)", arg, re.I)
        timeout = float(mt.group(1)) if mt else 20.0
        return idx, want, side, timeout

    def _parse_if(self, arg):
        m = re.search(r"(OT|IN)\s*#?\s*(\d+)\s*[=!]=?\s*(ON|OFF|1|0)?", arg, re.I)
        lbl = re.search(r"\*(\w+)", arg.upper())
        if not m:
            return (True, lbl.group(1) if lbl else None)
        idx = int(m.group(2)) - 1
        want = 1 if (m.group(3) or "").upper() in ("ON", "1") else 0
        side = m.group(1).upper()
        if side == "IN":
            cur = self.io.rb_in_read(idx)
        else:
            cur = self.io.rb_out[idx] if idx < len(self.io.rb_out) else 0
        return (cur == want, lbl.group(1) if lbl else None)
