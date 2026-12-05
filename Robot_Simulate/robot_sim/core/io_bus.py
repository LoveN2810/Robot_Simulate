# -*- coding: utf-8 -*-
"""
Bộ I/O chung giữa Machine Controller (MP3300), robot (YRC1000micro),
tủ điều khiển và hộp I/O — theo Bảng 1 tài liệu Bài 2/Bài 3.

  MC DI_0  START          | MC DO_0 = chạy biến tần conveyor (S1)
  MC DI_1  STOP           | MC DO_1..4 ──→ robot IN#1..4   (lệnh robot)
  MC DI_2  SERVO_ON       | MC DO_5  MAG2 (nam châm cổ tay B/C)
  MC DI_3  ROBOT_ON       | MC DO_16..23 = đèn Q0..Q7 trên tủ điều khiển
  MC DI_4  NOT_C (C-axis) | MC DO_24..31 = Q0..Q7 hộp I/O
  MC DI_5  HOME_C         |
  MC DI_6  POT_C          |
  MC DI_7  NOT_B (B-axis) |
  MC DI_8  HOME_B         |
  MC DI_9  POT_B          |
  MC DI_10 HOME_A (A-axis)|
  MC DI_11 conveyor cảm biến còn phần (tai điểm nhặt)
  MC DI_12 robot OT#3 hoàn tất công việc
  Công tắc tủ:  MC DI_16..23 = I0..I7
  Robot IN#5..8 dùng chung I4..I7 tủ; robot OT#5..8 → đèn Q4..Q7 tủ
  Robot OT#1 = nam châm robot (trên đầu công cụ)

Toàn bộ "I/O" là list các int 0/1; không dùng thread — được cập nhật
trong bước (`step`) của vòng mô phỏng.
"""
from __future__ import annotations

# --------------------------------------------------------------- tên cổng
MC_DI = [
    "START", "STOP", "SERVO_ON", "ROBOT_ON",
    "NOT_C", "HOME_C", "POT_C",
    "NOT_B", "HOME_B", "POT_B",
    "HOME_A", "CONV_SENSE", "ROBOT_WORK_DONE",
]                   # DI_0..12
MC_DO = [
    "CONV_RUN", "RB1", "RB2", "RB3", "RB4", "MAG2",
]                   # DO_0..5
MC_PANEL_IN = ["I%d" % i for i in range(8)]   # DI_16..23 (công tắc tủ)
MC_PANEL_OUT = ["Q%d" % i for i in range(8)]  # DO_16..23 (đèn tủ)
MC_IOBOX_OUT = ["QB%d" % i for i in range(8)] # DO_24..31 (hộp I/O)

RB_IN = ["IN#%d" % (i + 1) for i in range(8)]     # robot IN#1..8
RB_OUT = ["OT#%d" % (i + 1) for i in range(8)]    # robot OT#1..8

# nối dây: DO của MC → IN của robot (DO_1..4 → IN#1..4)
MC_TO_RB = {1: 0, 2: 1, 3: 2, 4: 3}           # (chỉ số MC_DO -> index RB_IN)
RB_TO_MC = {2: 12}                            # robot OT#3 → MC DI_12 (hoàn tất)
RBPANEL = {4: 4, 5: 5, 6: 6, 7: 7}            # robot IN#5..8 ↔ công tắc I4..I7
RBOTPANEL = {4: 4, 5: 5, 6: 6, 7: 7}          # robot OT#5..8 → đèn Q4..Q7 tủ


class IOBus:
    """Bộ lưu trạng thái I/O dùng chung. Chỉ số hợp lệ: xem bảng trên."""

    def __init__(self):
        self.mc_di = [0] * 24       # DI_0..15 (hộp MC) + DI_16..23 (công tắc tủ I0..I7)
        self.mc_do = [0] * 32       # DO_0..31
        self.rb_in = [0] * 8        # robot IN#1..8
        self.rb_out = [0] * 8       # robot OT#1..8

    # ------------------------------------------------------------------ đọc
    def mc_di_read(self, idx: int) -> int:
        return self.mc_di[idx] if 0 <= idx < len(self.mc_di) else 0

    def rb_in_read(self, idx: int) -> int:
        return self.rb_in[idx] if 0 <= idx < len(self.rb_in) else 0

    # ---------------------------------------------------------------- ghi
    def mc_di_write(self, idx: int, v: int):
        if 0 <= idx < len(self.mc_di):
            self.mc_di[idx] = 1 if v else 0

    def mc_do_write(self, idx: int, v: int):
        if 0 <= idx < len(self.mc_do):
            self.mc_do[idx] = 1 if v else 0

    def rb_out_write(self, idx: int, v: int):
        if 0 <= idx < len(self.rb_out):
            self.rb_out[idx] = 1 if v else 0

    # --------------------------------------------------------------- update dây cứng
    def wire(self):
        """Cập nhật tất cả kết nối phần cứng cố định mỗi tick."""
        # MC DO_1..4 → robot IN#1..4 (DO_5 riêng = nam châm MC)
        for m, r in MC_TO_RB.items():
            self.rb_in[r] = self.mc_do[m]
        # robot OT#3 → MC DI_12
        for r, m in RB_TO_MC.items():
            self.mc_di[m] = self.rb_out[r]
        # công tắc I4..I7 tủ → robot IN#5..8
        for p, rb in RBPANEL.items():
            self.rb_in[rb] = self.mc_di[16 + p]
        # robot OT#5..8 → đèn Q4..Q7 tủ
        for rb, p in RBOTPANEL.items():
            self.mc_do[16 + p] = self.rb_out[rb]
