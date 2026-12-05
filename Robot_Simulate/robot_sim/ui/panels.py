# -*- coding: utf-8 -*-
"""
Các tab / panel UI của bốn bài thí nghiệm + bảng giám sát.

Mỗi panel giữ tham chiếu MainWindow (mw) để đọc/trạng thái chung:
  mw.cell, mw.io, mw.log, mw.mc, mw.robot, mw.yerc, mw.yerc_handler.
Panel KHÔNG chạy QTimer riêng — MainWindow gọi panel.tick() định kỳ.
"""
from __future__ import annotations

import struct

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor, QFont
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
                               QFrame, QGridLayout, QGroupBox, QHBoxLayout,
                               QInputDialog, QLabel, QLineEdit, QListWidget,
                               QListWidgetItem, QMessageBox, QPlainTextEdit,
                               QPushButton, QSlider, QSpinBox, QSplitter,
                               QTableWidget, QTableWidgetItem,
                               QVBoxLayout, QWidget)

from ..core import kinematics as K
from ..core.kinematics import SHOWCASE_JOINTS
from ..core.net_yerc import (CMNDS, CMD_READ_STATUS, CMD_READ_POSITION,
                             CMD_READ_JOINTS, CMD_SERVO, CMD_MODE,
                             CMD_RUN_JOB, CMD_STOP, CMD_WRITE_OUT, CMD_READ_IN,
                             CMD_MOVE, CMD_HOME, CMD_READ_FK,
                             SERVICE_GET, SERVICE_SET, frame, hexdump, parse,
                             status_body)
from .charts import TimePlot, BitPlot, lab_colors

MONO = "Consolas"


# ------------------------------------------------------------------ tiện ích
def _led(txt: str, on: bool) -> str:
    c = "#17a05c" if on else "#9aa5b3"
    return f'<span style="color:{c}">●</span> {txt}'


class HoldButton(QPushButton):
    """Nút phát tín hiệu hold(True/False) khi nhấn/nhả — jog liên tục."""
    hold = Signal(bool)

    def mousePressEvent(self, e):
        self.hold.emit(True)
        super().mousePressEvent(e)

    def mouseReleaseEvent(self, e):
        self.hold.emit(False)
        super().mouseReleaseEvent(e)


def _box(title: str, inner: QWidget) -> QGroupBox:
    g = QGroupBox(title)
    v = QVBoxLayout(g)
    v.setContentsMargins(4, 2, 4, 4)
    v.addWidget(inner)
    return g


def _hs() -> QFrame:
    f = QFrame()
    f.setFrameShape(QFrame.Shape.HLine)
    f.setFrameShadow(QFrame.Shadow.Sunken)
    return f


def _label(html: str) -> QLabel:
    l = QLabel(html)
    l.setWordWrap(True)
    l.setTextFormat(Qt.TextFormat.RichText)
    l.setStyleSheet("color:#42506b; font-size:11px;")
    return l


def _btn(text: str, tip: str = "") -> QPushButton:
    b = QPushButton(text)
    b.setToolTip(tip)
    b.setCursor(Qt.CursorShape.PointingHandCursor)
    return b


def _tbl(rows: int, cols: int, widths, stretch_last=True) -> QTableWidget:
    t = QTableWidget(rows, cols)
    t.verticalHeader().setVisible(False)
    t.horizontalHeader().setStretchLastSection(stretch_last)
    for c, wd in enumerate(widths):
        t.setColumnWidth(c, wd)
    return t


# ================================================================== BÀI 1
class PendantPanel(QWidget):
    """Bàn cầm (pendant) YRC1000micro: servo, chế độ, jog, dạy điểm.

    context="bai1": pendant đầy đủ của Bài 1 (có palette phôi).
    context="bai2": pendant dùng trong tab Bài 2 — không có palette Bài 1,
    cho phép dạy KHÔNG GIỚI HẠN số điểm P0…P999 và jog như robot thật."""

    def __init__(self, mw, context="bai1"):
        super().__init__()
        self.mw = mw
        self.context = context
        self._points_obj = None      # dict điểm lần vẽ bảng gần nhất
        L = QVBoxLayout(self)
        L.setSpacing(6)

        # ---- servo + chế độ
        h = QHBoxLayout()
        self.cb_mode = QComboBox()
        self.cb_mode.addItems(["TEACH", "PLAY", "REMOTE"])
        h.addWidget(QLabel("Chế độ:"))
        h.addWidget(self.cb_mode)
        self.b_servo = _btn("SERVO ON")
        self.b_servo_off = _btn("SERVO OFF")
        h.addWidget(self.b_servo)
        h.addWidget(self.b_servo_off)
        self.lb_status = QLabel("—")
        self.lb_status.setStyleSheet("color:#1b2430; font-weight:600;")
        h.addWidget(self.lb_status, 1)
        L.addLayout(h)
        self.b_servo.clicked.connect(lambda: self.mw.robot.set_servo(True))
        self.b_servo_off.clicked.connect(self._servo_off)
        self.cb_mode.currentTextChanged.connect(self._mode_changed)

        # ---- tốc độ đè + hệ jog + tốc độ jog
        h2 = QHBoxLayout()
        self.sp_ov = QSpinBox()
        self.sp_ov.setRange(10, 200)
        self.sp_ov.setValue(100)
        self.sp_ov.setSuffix(" %")
        h2.addWidget(QLabel("Tốc độ đè:"))
        h2.addWidget(self.sp_ov)
        self.cb_frame = QComboBox()
        self.cb_frame.addItems(["Khớp", "Tọa đế", "Công cụ"])
        h2.addWidget(QLabel("Hệ jog:"))
        h2.addWidget(self.cb_frame)
        h2.addWidget(QLabel("Tốc độ jog:"))
        self.sl_speed = QSlider(Qt.Orientation.Horizontal)
        self.sl_speed.setRange(5, 100)
        self.sl_speed.setValue(40)
        h2.addWidget(self.sl_speed, 2)
        L.addLayout(h2)
        self.sp_ov.valueChanged.connect(self._ov_changed)
        self.sl_speed.valueChanged.connect(
            lambda v: setattr(self.mw.robot, "speed_pct", float(v)))

        # ---- jog 6 trục: nút giữ liên tục
        g = QGridLayout()
        g.setSpacing(3)
        names = K.J_NAMES
        self._jog_btns = []
        for i, nm in enumerate(names):
            b1 = HoldButton(f"+ {nm}")
            b0 = HoldButton(f"− {nm}")
            for b in (b0, b1):
                b.setMinimumHeight(33)
            # NHẢ NÚT = dừng (on=False → d=0); nhấn giữ → chạy
            b1.hold.connect(lambda on, ax=i, d=+1:
                            mw.robot_jog_hold(ax, d if on else 0))
            b0.hold.connect(lambda on, ax=i, d=-1:
                            mw.robot_jog_hold(ax, d if on else 0))
            g.addWidget(b1, 0, i)
            g.addWidget(b0, 1, i)
            self._jog_btns.append((b1, b0))
        L.addLayout(g)
        self.cb_frame.currentIndexChanged.connect(self._frame_changed)
        self._frame_changed(0)

        # ---- dạy/xóa điểm
        h3 = QHBoxLayout()
        self.sp_pid = QSpinBox()
        self.sp_pid.setRange(0, 999)
        self.sp_pid.setValue(1)
        h3.addWidget(QLabel("Điểm P"))
        h3.addWidget(self.sp_pid)
        self.b_teach = _btn("Dạy điểm", "Dạy vị trí hiện tại vào P# đang chọn")
        self.b_del = _btn("Xóa P#", "Xóa điểm P# đang chọn")
        self.b_go = _btn("Đi tới", "MOVJ 60% tới P# đang chọn")
        self.b_home = _btn("Về Home", "MOVJ về pose home")
        h3.addWidget(self.b_teach)
        h3.addWidget(self.b_del)
        h3.addWidget(self.b_go)
        h3.addWidget(self.b_home)
        L.addLayout(h3)
        self.b_teach.clicked.connect(self._teach)
        self.b_del.clicked.connect(self._del_point)
        self.b_go.clicked.connect(self._go_point)
        self.b_home.clicked.connect(self._go_home)

        # ---- bảng điểm
        self.tbl = _tbl(0, 8, [36, 44, 44, 44, 44, 44, 44, 128])
        self.tbl.setHorizontalHeaderLabels(
            ["P", "S", "L", "U", "R", "B", "T", "TCP (x,y,z) mm"])
        self.tbl.verticalHeader().setDefaultSectionSize(24)
        L.addWidget(self.tbl, 1)

        if context == "bai1":
            # ---- palette Bài 1 (Hình 12): A1 A2 A3 / B / C
            h4 = QHBoxLayout()
            h4.addWidget(QLabel("Palette:"))
            self.b_pal2 = _btn("2 vật A1+A2")
            self.b_pal3 = _btn("3 vật A1+A2+A3")
            self.b_pal_clr = _btn("Dọn")
            for b in (self.b_pal2, self.b_pal3, self.b_pal_clr):
                h4.addWidget(b)
            L.addLayout(h4)
            self.b_pal2.clicked.connect(lambda: self._palette(("A1", "A2")))
            self.b_pal3.clicked.connect(
                lambda: self._palette(("A1", "A2", "A3")))
            self.b_pal_clr.clicked.connect(self._palette_clear)

            L.addWidget(_label(
                "<b>Bài 1:</b> SERVO ON → TEACH → giữ nút <b>±</b> để jog "
                "(hệ Khớp/Tọa đế/Công cụ, chỉnh Tốc độ jog) → tới vị trí cần "
                "dạy: <b>Dạy điểm hiện tại</b> và P# · <b>Xóa điểm P#</b> nếu sai."
                "<br><b>Palette:</b> A1·A2·A3 (hàng trước), B·C (hàng sau); "
                "B rộng để <b>xếp chồng</b> như yêu cầu 1.2b."))
        else:
            # Bài 2: không lặp lại hướng dẫn (đã có ở đầu tab + khung job);
            # nhường chỗ cho bảng điểm hiển thị được nhiều P# cùng lúc.
            self.sp_pid.setToolTip("P0…P999 — dạy bao nhiêu điểm cũng được")
            self.tbl.setMinimumHeight(120)

    def showEvent(self, ev):
        """Hiện tab con (Dạy điểm & Job robot) là cập nhật ngay — tránh
        bảng điểm/mode còn giá trị cũ của lần ẩn trước."""
        super().showEvent(ev)
        self._refresh()

    # ------------------------------------------------------------- actions
    def _frame_changed(self, i):
        """Nhãn nút jog đổi theo hệ tọa độ đang chọn (Joint / Base / Tool)."""
        labels = K.J_NAMES if i == 0 else ["X", "Y", "Z", "Rx", "Ry", "Rz"]
        for (bp, bm), nm in zip(self._jog_btns, labels):
            bp.setText(f"+ {nm}")
            bm.setText(f"− {nm}")

    def _palette(self, names):
        c = self.mw.cell
        c.clear_palette()
        c.spawn_palette(names)
        self.mw.info("Palette: đặt phôi tại " + ", ".join(names))

    def _palette_clear(self):
        self.mw.cell.clear_palette()
        self.mw.info("Palette: đã dọn phôi trên khay")

    def _servo_off(self):
        self.mw.stop_all()
        self.mw.robot.set_servo(False)

    def _mode_changed(self, m):
        self.mw.robot.set_mode(m)

    def _ov_changed(self, v):
        self.mw.robot.play_speed_override = float(v)

    def _teach(self):
        if self.context == "bai2" and self.mw.robot.mode != "TEACH":
            self.mw.warn("Bài 2: bấm ✎ TỰ DẠY (hoặc chọn TEACH) trước khi "
                         "dạy điểm")
            return
        pt = self.mw.robot.teach_point(self.sp_pid.value())
        self._refresh()
        if hasattr(self.mw, "_b2_refresh_state"):
            self.mw._b2_refresh_state()     # cập nhật số điểm trên đầu tab Bài 2

    def _del_point(self):
        # như điểm danh trên thật: chọn P# → Del (chỉ xóa khi đã dạy)
        pid = self.sp_pid.value()
        if self.mw.robot.points.get(pid) is None:
            self.mw.warn(f"P{pid:03d} chưa được dạy — không có gì để xóa")
            return
        self.mw.robot.delete_point(pid)
        self._refresh()
        if hasattr(self.mw, "_b2_refresh_state"):
            self.mw._b2_refresh_state()

    def _go_point(self):
        pt = self.mw.robot.points.get(self.sp_pid.value())
        if pt is None:
            self.mw.warn(f"P{self.sp_pid.value():03d} chưa được dạy")
            return
        self.mw.robot.move_joints(pt.joints, kind="MOVJ", v_pct=60)

    def _go_home(self):
        if self.mw.robot.segs:
            self.mw.warn("Chờ chuyển động hiện tại xong")
            return
        self.mw.robot.move_joints(list(SHOWCASE_JOINTS), kind="MOVJ", v_pct=40)

    # --------------------------------------------------------- tick cập nhật
    def tick(self):
        self._refresh(light=True)

    def _refresh(self, light=False):
        r = self.mw.robot
        bits = ("SERVO <b style='color:#128a4c'>ON</b>" if r.servo
                else "SERVO OFF")
        self.lb_status.setText(
            f"{_led('', r.servo)}{bits} · {r.mode}"
            + (" · ⏸ TẠM DỪNG" if r.paused else ""))
        # ô chọn chế độ phải phản ánh mode THẬT (tab Bài 2 tự đặt REMOTE/
        # TEACH khi vào tab/chạy MC) — tránh hiển thị TEACH trong khi REMOTE
        if self.cb_mode.currentText() != r.mode:
            self.cb_mode.blockSignals(True)
            self.cb_mode.setCurrentText(r.mode)
            self.cb_mode.blockSignals(False)
        # bảng điểm: chỉ dựng lại khi đổi số điểm hoặc đổi CẢ TẬP điểm
        # (chuyển tab thay dict → cùng số điểm nhưng giá trị khác)
        if (light and self.tbl.rowCount() == len(r.points)
                and r.points is self._points_obj):
            return
        self._points_obj = r.points
        self.tbl.setRowCount(len(r.points))
        for row, (pid, pt) in enumerate(sorted(r.points.items())):
            vals = [pt.name] + [f"{pt.joints[j]:.2f}" for j in range(6)] \
                + [f"({pt.pos[0]:.0f},{pt.pos[1]:.0f},{pt.pos[2]:.0f})"]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                it.setFlags(Qt.ItemFlag.ItemIsEnabled
                            | Qt.ItemFlag.ItemIsSelectable)
                self.tbl.setItem(row, c, it)


# ------------------------------------------------------------------ job
BAI2_JOB = """NOP
*HOME
MOVJ P001 V=50
MOVL P002 V=30
*WAIT
WAIT IN#5=ON T=10
MOVL P002 V=30
DOUT OT#1 ON
TIMER T=0.3
MOVL P003 V=30
DOUT OT#1 OFF
MOVL P004 V=40
JUMP *WAIDI12
END
"""

JOBS_TPL = {
    "— chọn mẫu —": None,
    "Bài 1 — trình demo (MOVJ/MOVL + TIMER)": """NOP
*HOME
MOVJ P001 V=40
MOVL P002 V=25
TIMER T=0.5
MOVL P001 V=25
END
""",
    "Bài 1 — trình nhặt từ băng tải + đặt bàn xoay": """NOP
MOVL P002 V=50
MOVL P003 V=25
DOUT OT#1 ON
TIMER T=0.5
MOVL P002 V=25
MOVL P004 V=40
DOUT OT#1 OFF
MOVL P002 V=40
END
""",
}

JOBS_TPL_BAI2 = {
    "— chọn mẫu —": None,
    "Bài 2 — khung MAIN tự do (P# tùy chọn)": """NOP
// Sửa/thêm P# theo điểm đã dạy — dạy bao nhiêu điểm cũng được
MOVJ P001 V=40
MOVL P002 V=25
DOUT OT#1 ON
TIMER T=0.3
MOVJ P003 V=50
MOVL P004 V=25
DOUT OT#1 OFF
MOVJ P003 V=50
DOUT OT#3 ON
TIMER T=0.4
DOUT OT#3 OFF
END
""",
    "Bài 2 — MAIN tối giản báo OT#3": """NOP
MOVJ P001 V=30
TIMER T=0.3
DOUT OT#3 ON
TIMER T=0.3
DOUT OT#3 OFF
END
""",
}


class JobPanel(QWidget):
    """Soạn + chạy trình INFORM (PLAY).

    Trình soạn thảo hoàn toàn tự do: mọi job (MAIN/SUB…), mọi điểm P#,
    đủ cú pháp INFORM mà bộ mô phỏng hỗ trợ. on_load(name, text) được gọi
    sau khi biên dịch thành công để MainWindow lưu bản tự viết của Bài 2."""

    def __init__(self, mw, context="bai1"):
        super().__init__()
        self.mw = mw
        self.context = context
        self.on_load = None
        L = QVBoxLayout(self)
        L.setSpacing(6)

        h = QHBoxLayout()
        self.btnAdd = _btn("Job mới…")
        self.btn_load = _btn("Mở tệp trình…")
        self.btn_save = _btn("Lưu trình…")
        for w in (self.btnAdd, self.btn_load, self.btn_save):
            h.addWidget(w)
        L.addLayout(h)
        h2 = QHBoxLayout()
        self.cb_tpl = QComboBox()
        self._templates = JOBS_TPL_BAI2 if context == "bai2" else JOBS_TPL
        self.cb_tpl.addItems(list(self._templates.keys()))
        h2.addWidget(QLabel("Mẫu:"))
        h2.addWidget(self.cb_tpl, 3)
        self.ed_name = QLineEdit("MAIN")
        h2.addWidget(QLabel("Tên job:"))
        h2.addWidget(self.ed_name, 2)
        L.addLayout(h2)

        self.ed = QPlainTextEdit()
        self.ed.setFont(QFont(MONO, 10))
        self.ed.setPlaceholderText("NOP\nMOVJ P001 V=40\n…\nEND")
        if context == "bai2":
            self.ed.setMinimumHeight(120)
            self.ed.setLineWrapMode(QPlainTextEdit.LineWrapMode.WidgetWidth)
        L.addWidget(self.ed, 1)

        h3 = QHBoxLayout()
        self.btn_parse = _btn("Nạp job (biên dịch)")
        self.btn_run = _btn("▶ Chạy (F5)")
        self.btn_step = _btn("⏭ Bước 1 lệnh")
        self.btn_stop = _btn("■ Dừng")
        for w in (self.btn_parse, self.btn_run, self.btn_step, self.btn_stop):
            h3.addWidget(w)
        L.addLayout(h3)

        if context == "bai1":
            L.addWidget(_label(
                "<b>Cú pháp INFORM này hỗ trợ:</b> NOP · *nhãn · MOVJ/MOVL P### V=n · "
                "DOUT OT#n ON/OFF · PULSE OT#n T=t · TIMER T=t · WAIT IN#n/OT#n=ON/OFF · "
                "IF IN#n=ON THEN *nhãn · JUMP *nhãn · CALL JOB · END"))
        else:
            L.addWidget(_label(
                "<b>Job tự do:</b> MOVJ/MOVL P# V=… · DOUT/PULSE OT#n · "
                "WAIT IN#n/OT#n · TIMER · IF/JUMP/CALL · END. Job do MC gọi "
                "khi IN#1 là <b>MAIN</b>."))

        self.btnAdd.clicked.connect(self._add_job)
        self.btn_load.clicked.connect(self._load_file)
        self.btn_save.clicked.connect(self._save_file)
        self.cb_tpl.currentIndexChanged.connect(self._fill_tpl)
        self.btn_parse.clicked.connect(self._parse_job)
        # giữ-để-chạy như tay gượng thật: pressed → chạy, released → dừng
        self.btn_run.pressed.connect(self.mw._run_pressed)
        self.btn_run.released.connect(self.mw._run_released)
        self.btn_step.clicked.connect(lambda: self.mw.step_program())
        self.btn_stop.clicked.connect(self.mw.stop_program)

    # ------------------------------------------------------------ actions
    def _add_job(self):
        name, ok = QInputDialog.getText(self, "Job mới",
                                        "Tên job (MAIN, SUB1…):")
        if ok and name.strip():
            self.ed_name.setText(name.strip().upper())

    def _load_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Mở trình INFORM", "", "Trình (*.jbi *.txt *.praw)")
        if path:
            with open(path, encoding="utf-8", errors="ignore") as f:
                self.ed.setPlainText(f.read())

    def _save_file(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Lưu trình", "job_main.txt", "Trình (*.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.ed.toPlainText())

    def _fill_tpl(self):
        t = self._templates.get(self.cb_tpl.currentText())
        if t is None:
            return
        self.ed.setPlainText(t)

    def _parse_job(self):
        name = (self.ed_name.text() or "MAIN").strip().upper()
        text = self.ed.toPlainText()
        ok = self.mw.robot.load_job(text, name)
        if ok:
            self.mw.job_name = name
            if self.on_load is not None:
                self.on_load(name, text)
        self.refresh_jobs()

    def refresh_jobs(self):
        self.btn_parse.setText(
            f"Nạp job (biên dịch) — {len(self.mw.robot.user_jobs)} job")

    def load_text(self, text, name="MAIN"):
        self.ed.setPlainText(text)
        self.ed_name.setText(name)

    def tick(self):
        pass


# ================================================================== BÀI 2
BAI2_LADDER_LOOP = """// Bài 2 — MP3300 điều robot + XOAY BÀN XOAY (thay Ethernet khi mô phỏng)
// PHIÊN BẢN VÒNG LẶP: nhặt–đặt, xoay đĩa, lặp LIÊN TỤC. Đĩa có 3 ô —
// đầy 3 phôi thì phôi nhặt tiếp theo thả vào ô đã bận → trượt khỏi
// đĩa (BỊ LOẠI). Muốn dừng: nút ■ Dừng kịch bản.
*CHU1
   SET  DO0=1            // chạy biến tần băng tải
   WAIT DI11=1 T=60      // phôi tới điểm dừng (chờ cả khi phải xếp hàng)
   SET  DO0=0
   SET  DO1=1            // cạnh lên DO_1 → IN#1: START trình REMOTE
   WAIT DI12=1 T=30      // OT#3 báo hoàn tất (robot đã rút về hover)
   SET  DO1=0            // thả nhịp: cạnh xuống IN#1 → STOP trình REMOTE
   TIMER T=0.3
   MOVE A=-90 V=45       // xoay đĩa: ô 0° tới đúng điểm thả P004
   WAIT A
*CHU2
   SET  DO0=1            // nhịp 2 — phôi vào ô 0°
   WAIT DI11=1 T=60
   SET  DO0=0
   SET  DO1=1
   WAIT DI12=1 T=30
   SET  DO1=0
   TIMER T=0.3
   MOVE A=-180 V=45      // xoay tiếp: ô +90° tới điểm thả
   WAIT A
*CHU3
   SET  DO0=1            // nhịp 3 — phôi vào ô +90°: ĐĨA ĐẦY
   WAIT DI11=1 T=60
   SET  DO0=0
   SET  DO1=1
   WAIT DI12=1 T=30
   SET  DO1=0
   TIMER T=0.3
   MOVE A=0 V=45         // đĩa về gốc — sẵn sàng gắp tiếp
   WAIT A
   JUMP *CHU1            // lặp vô hạn: thả thêm phôi bằng nút bên dưới
END
"""

BAI2_LADDER_BATCH = """\
// Bài 2 — MP3300 điều robot + XOAY BÀN XOAY (thay Ethernet khi mô phỏng)
// PHIÊN BẢN 1 LÔ: 3 nhịp — thả phôi vào ô −90°, 0°, +90° rồi END.
// Hết lô kịch bản tự dừng; bấm ▶ Chạy kịch bản lần nữa là lô mới
// (tủ tự reset, đĩa quay về gốc A=0 trước khi chạy).
*CHU1
   SET  DO0=1            // chạy biến tần băng tải
   WAIT DI11=1 T=60      // phôi tới điểm dừng (chờ cả khi phải xếp hàng)
   SET  DO0=0
   SET  DO1=1            // cạnh lên DO_1 → IN#1: START trình REMOTE
   WAIT DI12=1 T=30      // OT#3 báo hoàn tất (robot đã rút về hover)
   SET  DO1=0            // thả nhịp: cạnh xuống IN#1 → STOP trình REMOTE
   TIMER T=0.3
   MOVE A=-90 V=45       // xoay đĩa: ô 0° tới đúng điểm thả P004
   WAIT A
*CHU2
   SET  DO0=1            // nhịp 2 — phôi vào ô 0°
   WAIT DI11=1 T=60
   SET  DO0=0
   SET  DO1=1
   WAIT DI12=1 T=30
   SET  DO1=0
   TIMER T=0.3
   MOVE A=-180 V=45      // xoay tiếp: ô +90° tới điểm thả
   WAIT A
*CHU3
   SET  DO0=1            // nhịp 3 — phôi vào ô +90°: ĐĨA ĐẦY
   WAIT DI11=1 T=60
   SET  DO0=0
   SET  DO1=1
   WAIT DI12=1 T=30
   SET  DO1=0
   TIMER T=0.3
   MOVE A=0 V=45         // đĩa về gốc
   WAIT A
   END                   // hết 1 lô 3 nhịp — dừng kịch bản
"""

# giữ tên cũ cho code ngoài — mặc định của panel = phiên bản vòng lặp
BAI2_LADDER_DEFAULT = BAI2_LADDER_LOOP
BAI2_LADDER_VERSIONS = [
    ("Vòng lặp — gắp tiếp liên tục (đĩa đầy → phôi bị loại)",
     BAI2_LADDER_LOOP),
    ("1 lô 3 nhịp — END sau ô thứ ba", BAI2_LADDER_BATCH),
]


BAI2_NOTE = """\
<b>Bài 2 — Robot trong hệ thống (MC điều khiển, bảng I/O Bài 2):</b><br>
1) Robot SERVO ON + chế độ <b>REMOTE</b> → nút <b>Chuẩn bị Bài 2</b>
(dạy sẵn điểm P001–P004 và nạp trình MAIN).<br>
2) <b>Phiên bản kịch bản</b> — chọn trong ô thõng, bấm <b>Nạp mẫu</b>:<br>
• <b>Vòng lặp</b> (mặc định): nhặt–đặt–xoay đĩa <b>lặp vô hạn</b>, gắp tiếp;
đĩa đủ 3 phôi thì phôi nhặt tiếp rơi khỏi đĩa — <b>bị loại</b>.<br>
• <b>1 lô 3 nhịp</b> (bản trước): thả đủ 3 ô rồi <b>END</b>, sau đó bấm ▶
lần nữa là lô mới.<br>
3) <b>▶ Chạy</b> — MC bật băng tải, phôi tới <b>DI_11</b>, phát nhịp
<b>DO_1→IN#1</b> … robot chạy MAIN nhặt–đặt; <b>OT#3 → DI_12</b> báo hoàn tất.
Mỗi nhịp MC <b>xoay bàn xoay</b> (trục A −90°) nên <b>3 phôi xếp vào
3 ô riêng</b> của đĩa.<br>
4) <b>＋ Nhả thêm phôi vào băng</b> — bấm để tiếp mồi cho robot; đĩa đầy
(3 ô có phôi) thì phôi thả tiếp theo <b>rơi khỏi đĩa — bị loại</b>.
Dòng trạng thái hiện <code>Ladder LỖI · WAIT … quá hạn</code> nếu băng
kém phôi quá lâu (T=60 s nhịp chờ).<br>
5) Tab con <b>Dạy điểm &amp; Job robot</b> — tự jog/dạy <b>bao nhiêu điểm
cũng được</b> (P0…P999) và soạn <b>MAIN tự do</b> bằng INFORM; MC luôn gọi
job <b>MAIN</b> khi IN#1 lên. Bấm <b>✎ TỰ DẠY</b> để giữ điểm/job khi
chuyển tab, <b>↺ Bộ mẫu</b> để quay lại P001–P004 + MAIN mẫu.<br>
6) Xem <b>Giám sát</b>: đồ thị khớp/TCP, dải bit DO/DI, nhật ký."""


class McLadderPanel(QWidget):
    """Bài 2: mini-ladder MP3300 điều robot + băng tải."""

    def __init__(self, mw):
        super().__init__()
        self.mw = mw
        L = QVBoxLayout(self)
        L.setSpacing(6)

        h = QHBoxLayout()
        self.btn_setup = _btn("Chuẩn bị Bài 2 (điểm + trình MAIN)")
        self.btn_sservo = _btn("Robot SERVO ON + REMOTE")
        for w in (self.btn_setup, self.btn_sservo):
            h.addWidget(w)
        L.addLayout(h)
        self.btn_setup.clicked.connect(self._setup)
        self.btn_sservo.clicked.connect(self._servo_remote)

        L.addWidget(_label(BAI2_NOTE))

        h2 = QHBoxLayout()
        self.cb_ver = QComboBox()
        for nm, _t in BAI2_LADDER_VERSIONS:
            self.cb_ver.addItem(nm)
        h2.addWidget(QLabel("Phiên bản:"))
        h2.addWidget(self.cb_ver, 2)
        self.btn_load_sample = _btn("Nạp mẫu",
                                    "Nạp lại kịch bản mẫu đang chọn")
        self.btn_run = _btn("▶ Chạy", "Chạy kịch bản MC")
        self.btn_stop = _btn("■ Dừng", "Dừng kịch bản MC")
        for w in (self.btn_load_sample, self.btn_run, self.btn_stop):
            h2.addWidget(w)
        L.addLayout(h2)
        self.btn_load_sample.clicked.connect(self._load_ver)
        self.btn_run.clicked.connect(self._run)
        self.btn_stop.clicked.connect(lambda: self.mw.mc.ladder.stop())

        self.ed = QPlainTextEdit()
        self.ed.setFont(QFont(MONO, 9))
        L.addWidget(self.ed, 1)
        self._load_ver()                       # nạp bản đang chọn trong ô thõng
        self.cb_ver.currentIndexChanged.connect(self._load_ver)

        h3 = QHBoxLayout()
        self.lb_ld = QLabel("Ladder —")
        h3.addWidget(self.lb_ld, 1)
        self.btn_spawn = _btn("＋ Nhả thêm phôi vào băng")
        self.btn_spawn.setToolTip(
            "Thêm 1 phôi tại đầu băng tải — bấm bất lúc nào; MC sẽ chạy băng "
            "đưa phôi tới điểm dừng để robot gắp tiếp, kể cả khi đĩa đầy "
            "(phôi thừa sẽ bị loại khỏi đĩa)")
        self.btn_spawn.clicked.connect(lambda: self.mw.cell.spawn_part())
        h3.addWidget(self.btn_spawn)
        L.addLayout(h3)

    # ------------------------------------------------------------ actions
    def _load_ver(self):
        """Nạp nội dung ladder theo phiên bản đang chọn trong ô thõng
        (đè nội dung đang soạn — như nút "Nạp kịch bản mẫu" trước đây)."""
        _nm, t = BAI2_LADDER_VERSIONS[max(0, min(1, self.cb_ver.currentIndex()))]
        self.ed.setPlainText(t)

    def _setup(self):
        # Nạp lại đúng bộ mẫu (P001–P004 + MAIN mẫu) và thoát chế độ tự dạy;
        # nếu đang tự dạy thì thao tác này là "quay về bộ mẫu" có chủ ý.
        self.mw.bai2_use_sample(confirm=False)

    def _servo_remote(self):
        r = self.mw.robot
        r.set_servo(True)
        r.set_mode("REMOTE")
        QMessageBox.information(
            self, "Bài 2", "Robot SERVO ON, chế độ REMOTE —\n"
            "MC điều khiển robot qua DO_1..4 → IN#1..4 như Bảng I/O.")

    def _run(self):
        mc = self.mw.mc
        io = mc.io
        r = self.mw.robot
        # RESET tủ trước khi chạy: tắt mọi DO đã kích từ lần trước (đặc biệt
        # DO_1/START cặn mức 1 làm cạnh lên mất → bấm ▶ lần nữa "không chạy"),
        # dừng trình robot dở dang, robot coi IN#1 = 0 làm mốc cạnh mới, và
        # bàn xoay về gốc A=0 (lô mới luôn thả từ ô −90°).
        mc.ladder.stop()
        for i in range(len(io.mc_do)):
            io.mc_do[i] = 0
        for ax in mc.axes.values():
            ax.jog = 0.0
            ax.homing = False
            ax.pos = ax.target = ax.home
        r.stop_program()
        # Nhả phôi đang bám nam châm (nếu ■ Dừng giữa chừng) rồi đưa robot
        # về home + đĩa về A=0: lần ▶ kế tiếp luôn bắt đầu từ pose an toàn
        # như lần đầu, không quét tay qua dầm/gantry khi đang ở P004.
        for p in list(self.mw.cell.parts):
            if p.held and p.held_by == "robot":
                self.mw.cell._release(p, "robot", None, 0.0)
        io.rb_out_write(0, 0)
        r.joints = list(r.home_joints)
        r._apply_posture()
        self.mw.cell.a_angle = 0.0
        r.set_servo(True)
        r.set_mode("REMOTE")
        r._prev_in1 = 0
        r._start_req = False
        mc.servo = True
        mc.ladder.load(self.ed.toPlainText())
        mc.ladder.start()
        self.mw.info("Bài 2: kịch bản MC đang chạy")

    # --------------------------------------------------------- tick
    def tick(self):
        mc = self.mw.mc
        io = mc.io
        lad = mc.ladder
        if lad.running:
            state = "ĐANG CHẠY"
        elif lad.fault:
            state = "LỖI · " + lad.fault   # WAIT quá hạn → chu trình dừng
        else:
            state = "xong" if lad.done else "DỪNG"
        self.lb_ld.setText(
            f"{_led('Ladder ' + state, lad.running and not lad.fault)}  ·  "
            f"PC={lad.pc}/{len(lad.prog)}  ·  "
            f"DO0={io.mc_do[0]} DO1={io.mc_do[1]} "
            f"DI11={io.mc_di[11]} DI12={io.mc_di[12]} "
            f"IN#1={io.rb_in[0]}")


# ================================================================== BÀI 3
BAI3_LADDER_DEFAULT = """// Bài 3 — quy trình gantry MP3300 (trục servo A/B/C trực tiếp)
   SET  DO5=0                    // MAG2 tắt (an toàn)
   MOVE C=60 V=40                // C héo LÊN (đủ quãng nâng tối đa)
   WAIT C
   MOVE B=0   V=80               // B về tâm bàn xoay (x=85mm)
   WAIT B
   MOVE A=90  V=90               // xoay bàn xoay: ô phôi tới dưới nam châm
   WAIT A
   MOVE C=0   V=25               // C héo XUỐNG chạm phôi (C=0 = tiếp xúc)
   WAIT C
   SET  DO5=1                    // MAG2 nhặt phôi
   TIMER T=0.4
   MOVE C=60 V=40                // nâng phôi lên (phôi bám theo mỏ nam châm)
   WAIT C
   MOVE B=230 V=80               // B chạy tới đầu bin (phôi đã được nâng, khỏi chạm bàn)
   WAIT B
   SET  DO5=0                    // thả phôi vào thùng
   END
"""

BAI3_NOTE = """\
<b>Bài 3 — MP3300 điều khiển servo trực tiếp A/B/C:</b><br>
1) <b>MC SERVO ON</b> → <b>HOME 3 trục</b> (chạm công tắc HOME).<br>
2) Jog ± hay nhập <b>đích + tốc độ → MOVE</b>; đèn <b>HOME/NOT/POT</b> =
công tắc home và biên hành trình.<br>
3) Cho robot thả phôi lên bàn xoay (tab Bài 1/2), rồi chạy <b>kịch bản
gantry</b>: MAG2 nhặt ở ô (85,205), B ra bin (x=315) và thả."""


class AxesPanel(QWidget):
    """Bài 3: điều khiển trực tiếp 3 trục servo của MC."""

    def __init__(self, mw):
        super().__init__()
        self.mw = mw
        L = QVBoxLayout(self)
        L.setSpacing(6)

        h = QHBoxLayout()
        self.b_servo = _btn("MC SERVO ON/OFF")
        self.b_home = _btn("HOME 3 trục")
        for w in (self.b_servo, self.b_home):
            h.addWidget(w)
        L.addLayout(h)
        self.b_servo.clicked.connect(self._servo_toggle)
        self.b_home.clicked.connect(self._home_all)

        L.addWidget(_label(BAI3_NOTE))

        # bảng A/B/C
        self.tbl = _tbl(3, 7, [44, 88, 78, 56, 56, 46, 46])
        self.tbl.setHorizontalHeaderLabels(
            ["Trục", "Vị trí", "Đích", "home ✓", "HOME", "NOT", "POT"])
        for r, ax in enumerate(("A", "B", "C")):
            self.tbl.setItem(r, 0, QTableWidgetItem(ax))
        L.addWidget(self.tbl, 0)

        # điều khiển từng trục
        self.ctl = {}
        for ax in ("A", "B", "C"):
            a = mw.mc.axes[ax]
            rl = QHBoxLayout()
            rl.addWidget(QLabel(f"{ax}:"))
            b0 = HoldButton("−")
            b1 = HoldButton("+")
            for b in (b0, b1):
                b.setMinimumHeight(24)
            b1.hold.connect(lambda on, a2=ax, d=+1:
                            mw.mc_jog_hold(a2, d if on else 0))
            b0.hold.connect(lambda on, a2=ax, d=-1:
                            mw.mc_jog_hold(a2, d if on else 0))
            rl.addWidget(b0)
            rl.addWidget(b1)
            sp = QDoubleSpinBox()
            sp.setSuffix(" " + a.unit)
            sp.setDecimals(1)
            sp.setRange(-1000.0, 1000.0)
            rl.addWidget(QLabel("đích"))
            rl.addWidget(sp)
            spv = QDoubleSpinBox()
            spv.setSuffix(f" {a.unit}/s")
            spv.setRange(1.0, 300.0)
            spv.setValue(40.0)
            rl.addWidget(QLabel("tốc"))
            rl.addWidget(spv)
            mb = _btn("MOVE")
            rl.addWidget(mb)
            self.ctl[ax] = (sp, spv)
            mb.clicked.connect(self._mk_move(ax))
            L.addLayout(rl)

        # kịch bản gantry
        self.ed = QPlainTextEdit()
        self.ed.setFont(QFont(MONO, 9))
        self.ed.setPlainText(BAI3_LADDER_DEFAULT)
        L.addWidget(self.ed, 1)
        h2 = QHBoxLayout()
        self.btn_ldrun = _btn("▶ Chạy kịch bản gantry")
        self.btn_ldstop = _btn("■ Dừng")
        self.btn_mag = _btn("MAG2 ON/OFF")
        self.btn_conveyor = _btn("Băng tải ON/OFF")
        for w in (self.btn_ldrun, self.btn_ldstop, self.btn_mag,
                  self.btn_conveyor):
            h2.addWidget(w)
        L.addLayout(h2)
        self.btn_ldrun.clicked.connect(self._run_lad)
        self.btn_ldstop.clicked.connect(lambda: self.mw.mc.ladder.stop())
        self.btn_mag.clicked.connect(lambda: self.mw.mc.mag2(
            not self.mw.io.mc_do[5]))
        self.btn_conveyor.clicked.connect(lambda: self.mw.mc.conveyor(
            not self.mw.io.mc_do[0]))

    # ------------------------------------------------------------ actions
    def _servo_toggle(self):
        mc = self.mw.mc
        mc.servo = not mc.servo
        if not mc.servo:
            for a in mc.axes.values():
                a.jog = 0.0

    def _home_all(self):
        mc = self.mw.mc
        mc.servo = True
        mc.home_all()
        self.mw.warn("MC đang tìm home A/B/C…")

    def _mk_move(self, ax):
        def go():
            sp, v = self.ctl[ax]
            ok = self.mw.mc.set_axis_target(ax, sp.value(), v.value())
            if not ok:
                self.mw.warn("MC servo chưa ON")
        return go

    def _run_lad(self):
        mc = self.mw.mc
        io = mc.io
        # RESET tủ như nút ▶ Bài 2: tắt DO cặn (MAG2/băng tải giữ 1 từ lần
        # trước), trục servo về HOME tức thì — kịch bản luôn chạy từ đầu sạch
        mc.ladder.stop()
        for i in range(len(io.mc_do)):
            io.mc_do[i] = 0
        for ax in mc.axes.values():
            ax.jog = 0.0
            ax.homing = False
            ax.pos = ax.target = ax.home
        mc.servo = True
        mc.ladder.load(self.ed.toPlainText())
        mc.ladder.start()

    # --------------------------------------------------------- tick
    def tick(self):
        mc = self.mw.mc
        for row, ax in enumerate(("A", "B", "C")):
            a = mc.axes[ax]
            vals = [f"{a.pos:.1f} {a.unit}", f"{a.target:.1f}",
                    "●" if a.homed else "○",
                    "●" if a.at_home() else "",
                    "●" if a.sen_not() else "",
                    "●" if a.sen_pot() else ""]
            for c, v in enumerate(vals, start=1):
                it = self.tbl.item(row, c)
                if it is None:
                    it = QTableWidgetItem(v)
                    it.setFlags(Qt.ItemFlag.ItemIsEnabled)
                    self.tbl.setItem(row, c, it)
                else:
                    it.setText(v)
            self.tbl.item(row, 3).setForeground(QColor(
                "#128a4c" if a.homed else "#9aa5b3"))


# ================================================================== BÀI 4
BAI4_NOTE = """\
<b>Bài 4 — điều khiển robot qua Ethernet ảo (HSES 32 byte, UDP 10040):</b><br>
1) Bấm <b>🖥 Mở cửa sổ PC Client</b> — cửa sổ riêng dựng theo §4.1: Connection,
Basic control, Current Position, Set Position, Incremental Position,
Get Joint / Calculate FK. Cửa sổ gửi khung HSES thật qua UDP 127.0.0.1:10040
tới máy chủ mô phỏng; robot phản hồi vị trí/xung/trạng thái.<br>
2) Hoặc dùng ô cmd/body bên dưới để gửi từng khung HSES và xem log byte.<br>
Khung: <code>"YERC" | 0x20 0x00 | data size | 0x03 | division | ACK | req ID |
block(4) | "99999999" | cmd(2) | instance(2) | attr | service | pad(2) | data</code>.
Service 0x01 GET / 0x02 SET; phản hồi Service|0x80, data mở đầu
<code>Status(1) | Added size(2) | Added status(2)</code>.<br>
Lệnh: 0x81 trạng thái · 0x82 vị trí · 0x83 servo · 0x84 chế độ ·
0x85 xung khớp · 0x86 chạy job · 0x87 dừng · 0x88 ghi OUT · 0x89 đọc IN ·
0x8A di chuyển · 0x8B home · 0x8C tính FK."""

SAMPLE_PY = '''# -*- coding: utf-8 -*-
# Bai 4 — gui khung HSES that qua UDP toi mo phong MotoMINI
import socket, struct

HOST, PORT = "127.0.0.1", 10040
HDR = b"YERC"


def frame(cmd, data=b"", service=1, req_id=0):
    head = struct.pack("<4sHHBBBB I 8s HHBB 2x",
                       HDR, 0x20, len(data), 0x03, 0x01, 0, req_id,
                       0, b"99999999", cmd, 0, 0, service)
    return head + data


def main():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    s.sendto(frame(0x81), (HOST, PORT))              # doc trang thai
    s.sendto(frame(0x82), (HOST, PORT))              # doc vi tri
    s.sendto(frame(0x83, b"\\x01", 2), (HOST, PORT))  # servo ON
    s.sendto(frame(0x8A, struct.pack("<6fBBf",
             200, 0, 200, 180, 0, 0, 0, 0, 50), 2),
             (HOST, PORT))                           # MOVJ tuyet doi
    try:
        while True:
            data, _ = s.recvfrom(4096)
            if data[:4] != HDR:
                continue
            (n,) = struct.unpack_from("<H", data, 6)
            (cmd,) = struct.unpack_from("<H", data, 24)
            body = data[32:32 + n]
            print(f"cmd=0x{cmd:04X} status={body[0]} data={body[4:].hex()}")
    except socket.timeout:
        pass


if __name__ == "__main__":
    main()
'''


class YercPanel(QWidget):
    """Bài 4: soạn + gửi khung HSES, máy chủ UDP 10040, log byte, PC Client."""

    def __init__(self, mw):
        super().__init__()
        self.mw = mw
        L = QVBoxLayout(self)
        L.setSpacing(6)
        L.addWidget(_label(BAI4_NOTE))

        self.btn_pc = _btn("🖥 Mở cửa sổ PC Client (§4.1)")
        self.btn_pc.setMinimumHeight(32)
        self.btn_pc.clicked.connect(self._open_pc)
        L.addWidget(self.btn_pc)

        h = QHBoxLayout()
        self.cb_cmd = QComboBox()
        for c, (nm, _svc, _desc) in CMNDS.items():
            self.cb_cmd.addItem(f"0x{c:02X} — {nm}", c)
        h.addWidget(QLabel("cmd:"))
        h.addWidget(self.cb_cmd, 2)
        h.addWidget(QLabel("body:"))
        self.ed_body = QLineEdit("MAIN")
        h.addWidget(self.ed_body, 2)
        L.addLayout(h)

        h1 = QHBoxLayout()
        self.btn_send = _btn("Gửi khung tới robot")
        self.btn_hex = _btn("Xem mã hex")
        self.btn_save = _btn("Lưu mã mẫu Python")
        for w in (self.btn_send, self.btn_hex, self.btn_save):
            h1.addWidget(w)
        L.addLayout(h1)
        self.btn_send.clicked.connect(self._send)
        self.btn_hex.clicked.connect(self._hexout)
        self.btn_save.clicked.connect(self._save_sample)

        h2 = QHBoxLayout()
        self.chk_srv = QCheckBox("Mở máy chủ UDP 127.0.0.1:10040 (nhận khung ngoài)")
        self.chk_srv.toggled.connect(self._srv_toggle)
        h2.addWidget(self.chk_srv)
        h2.addStretch(1)
        self.lb_status = QLabel("Máy chủ: TẮT")
        h2.addWidget(self.lb_status)
        L.addLayout(h2)

        self.ed_log = QPlainTextEdit()
        self.ed_log.setReadOnly(True)
        self.ed_log.setFont(QFont(MONO, 9))
        L.addWidget(self.ed_log, 1)

        # body theo cmd
        self.cb_cmd.currentIndexChanged.connect(self._cmd_changed)
        self._cmd_changed()

    # ------------------------------------------------------------
    def _cmd_changed(self):
        c = self.cb_cmd.currentData()
        examples = {
            CMD_SERVO: "1",
            CMD_MODE: "2",
            CMD_RUN_JOB: "MAIN",
            CMD_WRITE_OUT: "3, 1",
            CMD_MOVE: "200 0 200 180 0 0 50",
            CMD_READ_FK: "0 0 0 0 0 0",
        }
        self.ed_body.setText(examples.get(c, ""))
        self.ed_body.setPlaceholderText(CMNDS[c][2])

    def _mk_body(self, c):
        raw = self.ed_body.text().strip()
        if c == CMD_SERVO:
            return b"\x01" if raw.upper() in ("1", "ON") else b"\x00"
        if c == CMD_MODE:
            try:
                return bytes([max(0, min(2, int(raw[0])))])
            except (ValueError, IndexError):
                return b"\x01"
        if c == CMD_RUN_JOB:
            return raw.encode("ascii", "ignore")[:8] or b"MAIN"
        if c == CMD_WRITE_OUT:
            parts = [x.strip() for x in raw.replace(",", " ").split()]
            if len(parts) == 2 and all(x.isdigit() for x in parts):
                return bytes([max(1, min(8, int(parts[0]))),
                              1 if int(parts[1]) else 0])
            raise ValueError("body dạng: số_bit,giá_trị (ví dụ 3,1)")
        if c == CMD_MOVE:
            parts = raw.replace(",", " ").split()
            if len(parts) < 7:
                raise ValueError("body MOVE: X Y Z Roll Pitch Yaw tốc độ [mode]")
            try:
                vals = [float(x) for x in parts[:6]]
                speed = float(parts[6])
                mode = int(parts[7]) if len(parts) > 7 else 0
            except ValueError as e:
                raise ValueError(f"body MOVE không hợp lệ: {e}") from e
            return struct.pack("<6fBBf", *vals, 1 if mode else 0, 0, speed)
        if c == CMD_READ_FK:
            parts = raw.replace(",", " ").split()
            if len(parts) < 6:
                raise ValueError("body FK: J1 J2 J3 J4 J5 J6 (deg)")
            try:
                return struct.pack("<6f", *[float(x) for x in parts[:6]])
            except ValueError as e:
                raise ValueError(f"body FK không hợp lệ: {e}") from e
        return b""

    def _send(self):
        c = self.cb_cmd.currentData()
        try:
            body = self._mk_body(c)
        except ValueError as e:
            QMessageBox.warning(self, "Bài 4", str(e))
            return
        pkt = frame(c, body, service=CMNDS[c][1])
        self._log_pkt("TX", pkt)
        req, err = parse(pkt)
        if req is None:
            QMessageBox.warning(self, "Bài 4", err)
            return
        resp = self.mw.yerc_handler.handle(req)
        if resp:
            self._log_pkt("RX", resp)
            self._decode(resp)

    def _hexout(self):
        c = self.cb_cmd.currentData()
        try:
            pkt = frame(c, self._mk_body(c), service=CMNDS[c][1])
        except ValueError:
            pkt = frame(c, self.ed_body.text().encode("ascii", "ignore"),
                        service=CMNDS[c][1])
        self.ed_log.appendPlainText("— mã hex khung —\n" + hexdump(pkt) + "\n")

    def _save_sample(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Lưu mã mẫu", "yerc_client.py", "Python (*.py)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(SAMPLE_PY)
            QMessageBox.information(self, "Bài 4", "Đã lưu " + path)

    def _open_pc(self):
        srv = self.mw.yerc
        if not srv.running:
            self.chk_srv.setChecked(True)      # trigger _srv_toggle
            if not srv.running:
                QMessageBox.warning(self, "Bài 4",
                                    "Không mở được máy chủ UDP 10040 "
                                    "(cổng bị chiếm?).")
                return
        from .pc_client import PcClientWindow
        if getattr(self.mw, "pc_client", None) is None:
            self.mw.pc_client = PcClientWindow(self.mw)
        w = self.mw.pc_client
        w.show()
        w.raise_()
        w.activateWindow()

    def _srv_toggle(self, on):
        srv = self.mw.yerc
        if on:
            ok = srv.start()
            self.lb_status.setText(
                f"Máy chủ: {'ĐANG NGHE 127.0.0.1:' + str(srv.port) if ok else 'BỊ CHIẾM CỔNG'}")
        else:
            srv.stop()
            self.lb_status.setText("Máy chủ: TẮT")

    def _decode(self, resp: bytes):
        if not resp:
            return
        pkt, err = parse(resp)
        if pkt is None:
            self.ed_log.appendPlainText(f"RX lỗi: {err}")
            return
        body = pkt.body
        if len(body) < 4:
            self.ed_log.appendPlainText("RX thiếu status")
            return
        code = body[0]
        data = body[4:]
        if code != 0:
            self.ed_log.appendPlainText(
                f"LỖI 0x{code:02X}: {data.decode('utf-8', 'ignore')}")
            return
        if pkt.cmd == CMD_READ_STATUS and len(data) >= 5:
            servo, mode, alarm, jidx, ot = data[:5]
            md = ("TEACH", "PLAY", "REMOTE", "?")[min(3, mode)]
            jb = [n for n, _ in self.mw.robot.user_jobs.items()]
            job = jb[jidx] if 0 <= jidx < len(jb) else "?"
            self.ed_log.appendPlainText(
                f"TRẠNG THÁI: servo={'ON' if servo else 'OFF'} · mode={md} · "
                f"alarm={alarm} · job={job} · OT={ot:08b}")
        elif pkt.cmd == CMD_READ_POSITION and len(data) >= 24:
            vals = struct.unpack_from("<6f", data, 0)
            self.ed_log.appendPlainText(
                "VỊ TRÍ: X=%.2f Y=%.2f Z=%.2f · Roll=%.2f Pitch=%.2f Yaw=%.2f"
                % vals)
        elif pkt.cmd == CMD_READ_JOINTS and len(data) >= 24:
            pulses = struct.unpack_from("<6i", data, 0)
            deg = [pulses[i] / K.PULSE_PER_DEG[i] for i in range(6)]
            self.ed_log.appendPlainText(
                "KHỚP: S=%.2f L=%.2f U=%.2f R=%.2f B=%.2f T=%.2f deg"
                % tuple(deg))
        elif pkt.cmd == CMD_READ_IN and len(data) >= 8:
            self.ed_log.appendPlainText(
                "IN: " + " ".join(f"IN#{i+1}={data[i]}" for i in range(8)))
        elif pkt.cmd == CMD_READ_FK and len(data) >= 24:
            vals = struct.unpack_from("<6f", data, 0)
            self.ed_log.appendPlainText(
                "FK: X=%.2f Y=%.2f Z=%.2f · Roll=%.2f Pitch=%.2f Yaw=%.2f"
                % vals)
        else:
            self.ed_log.appendPlainText("OK")

    def _log_pkt(self, tag: str, pkt: bytes):
        p, _err = parse(pkt)
        if p is not None:
            self.ed_log.appendPlainText(
                f"{tag} ({len(pkt)}B) cmd=0x{p.cmd:04X} svc=0x{p.service:02X} "
                f"req={p.req_id}  {pkt.hex()}")
        else:
            self.ed_log.appendPlainText(f"{tag} ({len(pkt)}B)  {pkt.hex()}")

    def _handle_net_frames(self):
        """Khung từ máy chủ UDP — MainWindow gọi mỗi tick."""
        for addr, pkt, err in self.mw.yerc.pop_inbox():
            if pkt is None:
                self.ed_log.appendPlainText(
                    f"↙ UDP từ {addr[0]}:{addr[1]}  KHUNG SAI: {err}")
                self.mw.yerc.answer(
                    addr, frame(0, status_body(1, str(err).encode("utf-8")),
                                service=SERVICE_GET | 0x80))
                continue
            self.ed_log.appendPlainText(
                f"↙ UDP từ {addr[0]}:{addr[1]}  cmd=0x{pkt.cmd:04X}  "
                f"svc=0x{pkt.service:02X}  body={pkt.body.hex()}")
            resp = self.mw.yerc_handler.handle(pkt)
            if resp:
                self.mw.yerc.answer(addr, resp)
                self._log_pkt("TX", resp)
                self._decode(resp)

    def tick(self):
        self._handle_net_frames()


# ================================================================== GIÁM SÁT
class MonitorPanel(QWidget):
    """Đồ thị thời gian thực + nhật ký sự kiện + xuất CSV."""

    def __init__(self, mw):
        super().__init__()
        self.mw = mw
        L = QVBoxLayout(self)
        L.setSpacing(4)

        h = QHBoxLayout()
        self.btn_csv = _btn("CSV dữ liệu…")
        self.btn_csv.clicked.connect(self._export_csv)
        self.btn_csv2 = _btn("CSV sự kiện…")
        self.btn_csv2.clicked.connect(self._export_events)
        self.btn_clear = _btn("Xoá đồ thị")
        self.btn_clear.clicked.connect(self._clear)
        for w in (self.btn_csv, self.btn_csv2, self.btn_clear):
            h.addWidget(w)
        h.addStretch(1)
        self.lb_t = QLabel("t = 0.0 s")
        h.addWidget(self.lb_t)
        L.addLayout(h)

        # ---- biểu đồ
        cols = lab_colors(6)
        self.pl_j = TimePlot(window_s=25, ylab="góc khớp (deg)")
        self.s_j = [self.pl_j.add_series(nm, c)
                    for nm, c in zip(K.J_NAMES, cols)]
        self.pl_tcp = TimePlot(window_s=25, ylab="TCP (mm)")
        self.s_tcp = [self.pl_tcp.add_series(nm, c)
                      for nm, c in zip(("X", "Y", "Z"), lab_colors(3))]
        self.c_ax = TimePlot(window_s=25, ylab="A deg / B,C mm")
        self.s_ax = [self.c_ax.add_series(nm, cc)
                     for nm, cc in zip(("A", "B", "C"), lab_colors(3))]
        self.pl_bits = BitPlot(
            ["OT#1 nam châm", "OT#3 hoàn tất", "IN#1 (MC→START)",
             "DO_0 băng tải", "DO_5 MAG2"],
            lab_colors(5))
        for w in (self.pl_j, self.pl_tcp, self.pl_bits, self.c_ax):
            L.addWidget(w, 2 if isinstance(w, TimePlot) else 1)

        # ---- nhật ký
        self.lst_ev = QListWidget()
        self.lst_ev.setFont(QFont(MONO, 8))
        self.lst_ev.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        L.addWidget(self.lst_ev, 2)
        self._ev_seen = 0

    # ------------------------------------------------------------ tick
    def tick(self, t: float):
        r = self.mw.robot
        mc = self.mw.mc
        io = self.mw.io
        self.lb_t.setText(f"t = {t:.1f} s")
        self.pl_j.push(t, list(r.joints))
        self.pl_tcp.push(t, list(r.tcp_world))   # TCP hệ CELL — khớp hình 3D
        self.c_ax.push(t, [mc.axes["A"].pos, mc.axes["B"].pos,
                           mc.axes["C"].pos])
        self.pl_bits.push(t, [io.rb_out[0], io.rb_out[2], io.rb_in[0],
                              io.mc_do[0], io.mc_do[5]])
        # sự kiện mới
        evs = self.mw.log.events()
        if len(evs) > self._ev_seen:
            for e in evs[self._ev_seen:]:
                self.lst_ev.addItem(
                    f"{e[0]:07.2f}s │ {e[1]:<14} │ {e[2]}")
            self._ev_seen = len(evs)
            self.lst_ev.scrollToBottom()
            while self.lst_ev.count() > 500:
                self.lst_ev.takeItem(0)

    def _clear(self):
        for pl in (self.pl_j, self.pl_tcp, self.c_ax, self.pl_bits):
            pl.clear_all()

    def _export_csv(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Xuất dữ liệu", "du_lieu_robot.csv", "CSV (*.csv)")
        if path:
            self.mw.log.export_csv(path)
            QMessageBox.information(self, "Xuất CSV", "Đã ghi " + path)

    def _export_events(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Xuất sự kiện", "su_kien.csv", "CSV (*.csv)")
        if path:
            self.mw.log.export_events_csv(path)
            QMessageBox.information(self, "Xuất CSV", "Đã ghi " + path)
