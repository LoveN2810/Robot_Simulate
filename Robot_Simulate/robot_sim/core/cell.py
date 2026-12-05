# -*- coding: utf-8 -*-
"""
Mô hình toàn sàn thí nghiệm (cell) — tọa độ mm, gốc tại chân robot,
X hướng phải, Y hướng "trước" robot, Z hướng lên. Robot gắn trên bàn
ở (0, 0, 90) — bàn cao 80 + đế gắn 10.

Thiết bị:
- Băng tải: dài x∈[−350..185] tại y=−235, mặt băng z=150, chạy theo +X (DO_0).
  Cảm biến còn phôi tại x=STOP_X (DI_11); phôi dừng để robot nhặt.
- Bàn xoay A: tâm (45,205), đĩa r62, mặt z=130. 3 ô μ+ch r40: góc
  −90°=(45,165) ô robot thả, 0°=(85,205) ô gantry nhặt, 90°=(45,245).
- Gantry B/C (MP3300 điều khiển): 2 cột x 85 & 315, y=290 (sau bàn xoay/
  thùng), thanh nối ra trước tới dầm chính y 188..229, z=230; B chạy 85→315
  (giá trị B_mm 0..230), C NÂNG nam châm MAG2 (DO_5): mặt nam châm
  z = 141 + C_mm, dải C_mm 0..60 (0 = CHẠM phôi trên bàn xoay, 60 = nâng
  hết — nam châm luôn ở trên mặt đĩa, không thể xuyên vào đĩa).
- Khay (palette) 5 ô A1/A2/A3/B/C tại hàng trước y=−265, hàng sau y=−310.
- Thùng rác/phế phẩm (bin): hộp mở từ trên tại x≈340, y=205.
Phôi: trụ d28 h10; sonam châm nhặt từ mặt trên.
"""
from __future__ import annotations

import math

ROBOT_BASE = (0.0, 0.0, 80.0)   # mặt gắn robot = mặt bàn (đế cao 44 đặt phía trên)
STOP_X = 20.0               # vị trí phôi chờ trên băng tải (x)
BELT_Y = -235.0
BELT_X0, BELT_X1 = -350.0, 185.0
BELT_TOP = 150.0
CONV_SPEED = 45.0           # mm/s khi DO_0 = 1
BELT_GAP = 36.0             # khoảng cách hàng đợi trên băng tải (mm)
START_X = BELT_X0 + 10.0

TT_C = (45.0, 205.0)        # tâm bàn xoay
TT_R = 62.0
TT_TOP = 130.0
TT_CELLS = {                # góc ban đầu: độ
    -90: (45.0, 165.0),     # ô robot thả
    0: (85.0, 205.0),       # ô gantry nhặt
    90: (45.0, 245.0),      # ô thứ 3
}

PART_R, PART_H = 14.0, 10.0

PALETTE_NAMES = ["A1", "A2", "A3", "B", "C"]
PALETTE_CELLS = [(-55.0, -265.0), (0.0, -265.0), (55.0, -265.0),
                 (-27.0, -310.0), (27.0, -310.0)]
PALETTE_TOP = 90.0          # chỗ ngồi phần (rìa 10 mm)

BIN_C = (340.0, 205.0)

GBEAM_Z = 230.0             # thanh ngang B/C
B_X_AT_0, C_Z_AT_0 = 85.0, 141.0   # CHẠM nam châm khi B=0, C=0 (quãng nâng 0)
# 2 cột gantry đặt SAU bàn xoay/thùng rác (y=290) — không thiết bị nào bị
# cột xuyên qua; cột trái dựng trên mặt bàn, cột phải trên sàn. Thanh nối
# đưa dầm chính (y=205) ra trước, nên nam châm vẫn chạy đúng y=TT_C[1].
GANTRY_Y = 290.0
MAG_FACE_DROP = 1.0         # hởnh nam châm dưới mặt đầu MO


class Part:
    __slots__ = ("pid", "x", "y", "z", "loc", "held", "held_by", "tt_cell")

    def __init__(self, pid):
        self.pid = pid
        self.x = self.y = self.z = 0.0
        self.loc = "spawn"          # spawn|belt|tt|palette|bin|world
        self.held = False
        self.held_by = None         # 'robot' | 'mc'
        self.tt_cell = None         # góc gốc của ô trên bàn xoay (None=mid-plate)


class CellModel:
    """Trạng thái vật lý của toàn cell. Được `step()` theo mỗi tick."""

    def __init__(self):
        self.n_pid = 0
        self.parts = []             # Part đang sống (trên băng/xoay/khay)
        self.bins = []              # các phôi đã vào bin (nguồn đếm)
        self.belt_run = False
        self.a_angle = 0.0          # góc bàn xoay (deg)
        self.b_mm = 0.0             # trượt ngang (0..230) → x = 85+B
        self.c_mm = 0.0             # trượt dọc (0..60) → z = 141 + C (quãng nâng)
        # state nội bộ
        self._tt_spin_speed = 0.0   # deg/s home/jog của A (MC thiết lập)
        self.spawned = 0
        self.tcp_cell = (0.0, 0.0, 100.0)   # TCP robot trong tọa cell (mm)

    # ------------------------------------------------------------ tạo/xóa phôi
    def spawn_part(self):
        p = Part(self.n_pid + 1)
        self.n_pid += 1
        p.loc = "belt"
        p.x = START_X
        p.y = BELT_Y
        p.z = BELT_TOP + PART_H / 2.0
        self.parts.append(p)
        return p

    def parts_on_belt(self):
        return [p for p in self.parts if p.loc == "belt"]

    def spawn_palette(self, names=("A1", "A2", "A3")):
        """Đặt phôi sẵn vào các ô palette theo Hình 12 Bài 1 (A1..A3/B/C)."""
        out = []
        for nm in names:
            i = PALETTE_NAMES.index(nm)
            p = self.spawn_part()
            p.loc = "palette"
            p.x, p.y = PALETTE_CELLS[i]
            p.z = PALETTE_TOP + PART_H / 2.0
            out.append(p)
        return out

    def clear_palette(self):
        """Dọn phôi trên khay (giữ phôi robot đang cầm và phôi trên băng)."""
        self.parts = [p for p in self.parts
                      if p.loc != "palette" or p.held]

    def belt_sensor(self) -> bool:
        """DI_11 — có phôi trong vùng nhét (|x−STOP_X|<6)."""
        for p in self.parts:
            if p.loc == "belt" and not p.held and abs(p.x - STOP_X) < 6.0:
                return True
        return False

    # ------------------------------------------------------------ bước thời gian
    def step(self, dt: float, io, log=None, t_now=0.0):
        # 1) nối dây chung I/O
        io.wire()
        self.belt_run = bool(io.mc_do[0])

        # 2) A — xoay theo tốc độ do MC-kịch bản thiết lập (_tt_spin_speed)
        self.a_angle = (self.a_angle + self._tt_spin_speed * dt) % 360.0

        # 3) B/C gantry nội suy nhanh đơn giản (MC đặt b_mm/c_mm mục tiêu mềm
        #    qua kịch bản; Step chỉ ràng buộc biên)
        self.b_mm = min(230.0, max(0.0, self.b_mm))
        self.c_mm = min(60.0, max(0.0, self.c_mm))

        # 4) phôi trên bàn xoay quay CÙNG đĩa (mỗi phôi gắn 1 ô/pha gốc)
        self._co_rotate_tt()

        # 5) Băng tải vận chuyển phôi, chặn tại STOP_X — có GIÃN CÁCH hàng đợi
        if self.belt_run:
            belt_parts = sorted(
                (p for p in self.parts if p.loc == "belt" and not p.held),
                key=lambda q: q.x, reverse=True)
            prev = None
            for p in belt_parts:
                if p.x >= BELT_X1 - 2:      # đã qua điểm dừng → ra hết băng
                    self.parts.remove(p)
                    if log:
                        log.event(t_now, "Phôi ra hết băng",
                                  f"#{p.pid} bị loại")
                    prev = None
                    continue
                if p.x >= STOP_X:           # đã qua cờ dừng → chạy tiếp
                    p.x += CONV_SPEED * dt
                    prev = None
                    continue
                # phôi phía sau dừng cách phôi trước BELT_GAP (không chồng)
                lim = STOP_X if prev is None else prev.x - BELT_GAP
                newx = min(lim, p.x + CONV_SPEED * dt)
                if newx > p.x:
                    p.x = newx
                prev = p

        # 6) nam châm robot (OT#1) do robot.step gọi mỗi tick (xem robot_magnet_maybe)

        # 7) phôi cầm: bám theo TCP robot — robot.py cập nhật trực tiếp
        #    (cell không biết TCP; robot.py đặt tcp mỗi tick)

        # 8) nam châm MC MAG2 trên gantry — mặt nam châm từ C_TOUCH đi LÊN
        #    theo quãng nâng c_mm (0 = chạm phôi trên bàn xoay, 60 = cao nhất);
        #    nam châm không thể đâm xuyên đĩa xoay (tọa dương luôn ≥ mặt bàn)
        mag2 = bool(io.mc_do[5])
        x_m = B_X_AT_0 + self.b_mm
        z_m = C_Z_AT_0 + self.c_mm
        for p in list(self.parts):
            if not p.held and mag2 and p.loc == "tt":
                if self._under_mc_gripper(p, x_m, z_m):
                    p.held, p.held_by = True, "mc"
                    if log:
                        log.event(t_now, "Gantry (MAG2) nhặt", f"phôi #{p.pid}")
            elif p.held and p.held_by == "mc" and not mag2:
                self._release_mc(p, log, t_now)
        # phôi do MAG2 cầm: bám theo mỏ nam châm gantry
        for p in self.parts:
            if p.held and p.held_by == "mc":
                p.x, p.y = x_m, TT_C[1]
                p.z = z_m - 5.0
                p.loc = "tool"

    # ------------------------------------------------------------ helpers hình học
    def robot_tcp_get(self):
        """TCP robot ở hệ CELL (gốc sàn, như mọi thiết bị): robot đẩy qua
        attr tcp_cell = tọa hệ CHÂN ROBOT (FK) — cộng chiều cao đế
        ROBOT_BASE[2] để ra tọa cell khớp hình vẽ 3D."""
        tx, ty, tz = getattr(self, "tcp_cell", (0, 0, 0))
        return (tx, ty, tz + ROBOT_BASE[2])

    def _under_robot_gripper(self, p: Part) -> bool:
        tx, ty, tz = self.robot_tcp_get()
        dxy = math.hypot(p.x - tx, p.y - ty)
        return dxy < PART_R + 8 and tz <= p.z + PART_H / 2 + 6 and tz >= p.z - 6

    def robot_magnet_maybe(self, io, log=None, t_now=0.0, tcp=None):
        """Nam châm robot: gọi MỖI tick từ robot.step — nhặt ngay khi
        nam châm đang bật và có phôi ngay dưới TCP; thả khi nam châm tắt."""
        log = log or None
        mag = bool(io.rb_out[0])
        if mag:
            for p in self.parts:
                if not p.held and p.loc in ("belt", "tt", "palette"):
                    if self._under_robot_gripper(p):
                        p.held, p.held_by = True, "robot"
                        if log:
                            log.event(t_now, "Robot nam châm nhặt", f"phôi #{p.pid}")
                        return
        else:
            for p in self.parts:
                if p.held and p.held_by == "robot":
                    self._release(p, "robot", log, t_now)
                    return

    def _under_mc_gripper(self, p, x_m, z_m) -> bool:
        """Nam châm gantry (đứng tại y=TT_C[1]) nhặt khi phôi đã xoay về
        đúng vị trí dưới mỏ nam châm (ô gantry của đĩa)."""
        dxy = math.hypot(p.x - x_m, p.y - TT_C[1])
        return dxy < PART_R + 8 \
            and z_m <= p.z + PART_H / 2.0 + 6 and z_m >= p.z - 6

    def _snap_to_grip_point(self, p: Part, by="robot"):
        tx, ty, tz = self.robot_tcp_get()
        p.x, p.y = tx, ty
        p.z = tz - PART_H / 2.0        # tâm phôi: mặt trên chạm nam châm
        p.loc = "tool"

    def _release(self, p: Part, by, log, t_now):
        p.held, p.held_by = False, None
        tx, ty, tz = self.robot_tcp_get()
        # hỏi các bề mặt bên dưới: bàn xoay / khay / bin / băng / chồng
        surf = self._surface_below(tx, ty, p)
        if surf is None:
            # rơi tự do — vô hiệu hoá phần (hết phôi)
            self.parts.remove(p)
            if log:
                log.event(t_now, "Phôi rơi hụt", f"#{p.pid} bị loại bỏ!")
            return
        loc, (x, y, z), bind = surf
        # ĐĨA ĐẦY — ô dưới điểm thả đã bận và CẢ 3 ô đều có phôi: phôi
        # trượt khỏi mép đĩa khi đĩa quay → bị loại (như thật: không còn
        # chỗ dù robot vẫn thả theo kịch bản)
        if loc == "tt" and isinstance(bind, int):
            occupied = {q.tt_cell for q in self.parts
                        if q is not p and q.loc == "tt" and not q.held}
            if bind in occupied and occupied >= set(TT_CELLS):
                self.parts.remove(p)
                if log:
                    log.event(t_now, "Đĩa đầy",
                              f"phôi #{p.pid} rơi khỏi bàn xoay — bị loại!")
                return
        p.x, p.y, p.z = x, y, z
        p.loc = loc
        p.tt_cell = bind if loc == "tt" else None
        if log:
            label = {"tt": "Robot đặt lên bàn xoay", "palette": "Robot đặt vào khay",
                     "belt": "Robot đặt lên băng tải", "bin": "Phôi vào thùng"}
            log.event(t_now, label.get(loc, f"{by} thả phôi"), f"phôi #{p.pid}")

    def _release_mc(self, p, log, t_now):
        p.held, p.held_by = False, None
        x_m = B_X_AT_0 + self.b_mm
        # phần đang cầm trên gantry: thả tương ứng vị trí x hiện tại
        ym = TT_C[1]
        # bin phía phảiencoded x ≥ 300
        if x_m > 295:
            self.bins.append(p.pid)
            self.parts.remove(p)
            if log:
                log.event(t_now, "Phôi vào thùng (gantry)", f"phôi #{p.pid}")
            return
        surf = self._surface_below(x_m, ym, p)
        if surf is None:
            self.parts.remove(p)
            if log:
                log.event(t_now, "Gantry thả hụt", f"phôi #{p.pid} mất")
            return
        loc, (x, y, z), bind = surf
        p.x, p.y, p.z = x, y, z
        p.loc = loc
        p.tt_cell = bind if loc == "tt" else None
        if log:
            log.event(t_now, "Gantry thả phôi", f"phôi #{p.pid} → {loc}")

    def _surface_below(self, x: float, y: float, p):
        """Bề mặt dưới điểm (x, y). Trả về (loc, (x,y,z), gắn_góc_ô)
        — gắn_góc_ô chỉ khác None khi loc=='tt'."""
        # thùng bin: x∈[300..420], y∈[170..240] và z kết thúc dưới miệng bin
        if 300 <= x <= 420 and 170 <= y <= 240:
            return ("bin", (min(max(x, 310), 400), y, 85.0 + PART_H / 2), None)
        # bàn xoay: có ô – "slot" gần trục
        if math.hypot(x - TT_C[0], y - TT_C[1]) < TT_R - 6:
            # ô nào gần nhất (theo góc đĩa hiện tại)
            best = None
            for ang0, pos in TT_CELLS.items():
                pang = math.radians(ang0 + self.a_angle)
                slot = self._tt_slot_world(pang)
                d = math.hypot(x - slot[0], y - slot[1])
                if best is None or d < best[0]:
                    best = (d, slot, ang0)
            if best and best[0] < 22:
                slot = best[1]
                # ô đã có phôi? → xếp chồng lên (mô phỏng thật: chồng 2 tầng)
                n_stack = sum(
                    1 for q in self.parts
                    if q is not p and q.loc == "tt" and not q.held
                    and q.tt_cell == best[2])
                if n_stack:
                    return ("tt", (slot[0], slot[1],
                                   TT_TOP + PART_H / 2.0
                                   + PART_H * n_stack + 0.4 * n_stack),
                            best[2])
                return ("tt", (slot[0], slot[1], TT_TOP + PART_H / 2.0),
                        best[2])
            # thả giữa đĩa: ghi (r, pha gốc) để quay cùng đĩa
            r = math.hypot(x - TT_C[0], y - TT_C[1])
            th0 = math.degrees(math.atan2(y - TT_C[1], x - TT_C[0])) - self.a_angle
            return ("tt", (x, y, TT_TOP + PART_H / 2.0), ("P", r, th0))
        # khay
        for i, (px, py) in enumerate(PALETTE_CELLS):
            if abs(x - px) < 20 and abs(y - py) < 20:
                # xếp chồng tại chỗ (yêu cầu 1.2b: A1,A2,A3 chồng lên B)
                n_stack = sum(
                    1 for q in self.parts
                    if q is not p and q.loc == "palette" and not q.held
                    and abs(q.x - px) < 2 and abs(q.y - py) < 2)
                z = PALETTE_TOP + PART_H / 2.0 \
                    + (PART_H + 0.4) * n_stack
                return ("palette", (px, py, z), None)
        # băng tải
        if BELT_X0 <= x <= BELT_X1 and abs(y - BELT_Y) < 44:
            return ("belt", (x, y, BELT_TOP + PART_H / 2.0), None)
        return None

    def _co_rotate_tt(self):
        """Phôi loc=='tt' (chưa cầm) đặt lại vị trí theo góc đĩa hiện thời."""
        for p in self.parts:
            if p.loc != "tt" or p.held:
                continue
            tc = p.tt_cell
            if tc is None:
                continue                       # chưa gán ô/pha
            if isinstance(tc, tuple):          # ("P", r, th0) — vùng giữa đĩa
                _, r, th0 = tc
                pang = math.radians(th0 + self.a_angle)
                p.x = TT_C[0] + r * math.cos(pang)
                p.y = TT_C[1] + r * math.sin(pang)
            else:                              # nhãn ô gốc (deg)
                slot = self._tt_slot_world(math.radians(tc + self.a_angle))
                p.x, p.y = slot
            p.z = TT_TOP + PART_H / 2.0

    # ------------------------------------------------------------ gantry mesh
    def tt_slot_pos(self, ang0: float):
        """Vị trí thế giới của ô r=40 theo góc ban đầu ang0 + góc bàn."""
        return self._tt_slot_world(math.radians(ang0 + self.a_angle))

    def _tt_slot_world(self, pang: float):
        return (TT_C[0] + 40.0 * math.cos(pang),
                TT_C[1] + 40.0 * math.sin(pang))

    def _tt_cell_slot(self, p: Part):
        for ang0, pos in TT_CELLS.items():
            pang = math.radians(ang0 + self.a_angle)
            slot = self._tt_slot_world(pang)
            if math.hypot(p.x - slot[0], p.y - slot[1]) < 20:
                return (ang0, slot)
        return None

    # ------------------------------------------------------------ tiện cho UI
    def magnet_mc_tip(self):
        x = B_X_AT_0 + self.b_mm
        z = C_Z_AT_0 + self.c_mm
        return (x, TT_C[1], z)

    def robot_magnet_attached_part(self):
        for p in self.parts:
            if p.held and p.held_by == "robot":
                return p
        return None

    def set_spin(self, deg_per_s: float):
        self._tt_spin_speed = deg_per_s
