# -*- coding: utf-8 -*-
"""
Cửa sổ chính mô phỏng robot MotoMINI — bốn bài thí nghiệm + giám sát.
Bố cục: [dock trái: 4 tab bài] [trung tâm: sàn 3D] [dock phải: giám sát]
Vòng mô phỏng QTimer ~30 Hz: mc.step → cell.step → robot.step → vẽ + đồ thị.
"""
from __future__ import annotations

import time

import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QAction, QKeySequence
from PySide6.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                               QMainWindow, QMessageBox, QPushButton,
                               QSplitter, QTabWidget, QVBoxLayout, QWidget,
                               QFrame, QSizePolicy)

from ..core import kinematics as K
from ..core.kinematics import SHOWCASE_JOINTS
from ..core.cell import (ROBOT_BASE, STOP_X, BELT_TOP, BELT_Y, PART_H,
                         START_X, TT_CELLS, TT_TOP)
from ..core.io_bus import IOBus
from ..core.logger import DataLogger
from ..core.mc import MCController
from ..core.net_yerc import YercServer, YercHandler
from ..core.robot import RobotController
from .gl3d import Scene3D
from .panels import (MonitorPanel, PendantPanel, JobPanel, McLadderPanel,
                     AxesPanel, YercPanel, _btn, _label)

SIM_DT = 0.033

BAI2_MAIN = """NOP
// Bài 2 — nhặt phôi tại điểm dừng băng tải, đặt bàn xoay
MOVJ P001 V=50
MOVL P002 V=25
DOUT OT#1 ON
TIMER T=0.3
MOVJ P003 V=60
MOVL P004 V=25
DOUT OT#1 OFF
TIMER T=0.2
MOVL P003 V=40
MOVJ P001 V=50
DOUT OT#3 ON
TIMER T=0.4
DOUT OT#3 OFF
END
"""

HELP_HTML = """<h3>Hướng dẫn nhanh — mô phỏng MotoMINI + YRC1000micro + MP3300</h3>
<p><b>Bài 1</b> (giá pendant SERVO/TEACH/PLAY): giữ nút ▶ chạy từng đoạn,
nhả tay dừng ngay; mỗi tab là một bài độc lập.</p>"""


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(
            "Mô phỏng MotoMINI + YRC1000micro + MP3300 — Trạm thí nghiệm "
            "HCMUT (4 bài)")
        self.resize(1480, 900)

        # -------------------------------------------------- mô hình mô phỏng
        self.io = IOBus()
        self.log = DataLogger(sample_hz=1.0 / SIM_DT)
        self.cell = None                    # gán ở _read_all + Scene refs
        from ..core.cell import CellModel
        self.cell = CellModel()
        self.robot = RobotController(self.cell, self.io, self.log)
        self.robot.speed_pct = 40.0
        self.mc = MCController(self.io)
        self.mc.attach(self.cell)
        self.yerc = YercServer(10040)
        self.yerc_handler = YercHandler(self.robot)
        self.pc_client = None               # cửa sổ PC Client §4.1 (mở từ Bài 4)

        self.sim_t = 0.0
        self.speed_mul = 1.0
        self.running = True
        self.job_name = "MAIN"
        self._jog = {}                      # trục robot (0..5) → hướng đang giữ
        self._mcjog = {}                    # trục MC A/B/C → hướng đang giữ
        self._hud_i = 0
        # ---- Bài 2: chế độ "tự dạy" giữ điểm/job người dùng qua chuyển tab
        self.bai2_custom = False
        self._bai2_custom_main = None       # MAIN tự biên dịch (text)
        self._bai2_custom_editor = None     # (tên job, text) đang soạn

        # -------------------------------------------------- UI dựng
        self.tabs = QTabWidget()
        self.pend_panel = PendantPanel(self)
        self.job_panel = JobPanel(self)
        self.pend2_panel = PendantPanel(self, context="bai2")
        self.job2_panel = JobPanel(self, context="bai2")
        self.job2_panel.on_load = self._bai2_job_loaded
        self.mc_panel = McLadderPanel(self)
        self.ax_panel = AxesPanel(self)
        self.yerc_panel = YercPanel(self)
        self.tabs.addTab(self.tab_bai1(), "Bài 1 — Pendant & dạy điểm")
        self.tabs.addTab(self.tab_bai2(), "Bài 2 — MC điều robot")
        self.tabs.addTab(self.tab_bai3(), "Bài 3 — MP3300 trục servo")
        self.tabs.addTab(self.tab_bai4(), "Bài 4 — Ethernet ảo (PC Client)")
        self.tabs.setFixedWidth(452)
        # ---- tách bài: mỗi tab có ngữ cảnh riêng, rời tab = đóng băng tiến trình
        self._cur_tab = 0
        self._bai2_main_backup = None   # MAIN gốc tạm nhường cho Bài 2
        self._points_tab = {}           # tập điểm đã dạy RIÊNG từng bài
        self.tabs.currentChanged.connect(self._tab_changed)

        self.scene = Scene3D()
        self.scene.set_refs(self.cell, self.robot, self.mc, self.io)
        self.scene.setMinimumSize(560, 420)
        self.scene.setSizePolicy(QSizePolicy.Policy.Expanding,
                                 QSizePolicy.Policy.Expanding)

        self.monitor = MonitorPanel(self)
        dock_r = self.monitor
        dock_r.setMinimumWidth(360)

        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self.tabs)
        split.addWidget(self.scene)
        split.addWidget(dock_r)
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 3)
        split.setStretchFactor(2, 1)
        split.setSizes([450, 700, 380])

        central = QWidget()
        v = QVBoxLayout(central)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._build_hud())
        v.addWidget(split)
        cf = QFrame()
        cf.setLayout(v)
        self.setCentralWidget(cf)

        self._menus()
        self.statusBar().showMessage("")

        # hooks robot → UI
        self.robot.on_event = lambda s: self._on_robot_event(s)
        self.robot.on_line = lambda s: None
        self.robot.on_job_done = lambda nm: None

        # -------------------------------------------------- vòng mô phỏng
        self.timer = QTimer(self)
        self.timer.setInterval(int(SIM_DT * 1000))
        self.timer.timeout.connect(self._tick)
        self.timer.start()

        # khởi tạo: dạy P000 = home, nạp trình demo?
        self.robot.teach_point(0)
        # DỰNG THẾ GIỚI BÀI 1 NGAY LÚC MỞ — tabs.currentChanged không phát
        # cho tab đang đứng nên phải gọi _prep_for_tab thủ công (không, tab
        # khác chưa từng chạy: không cần đóng băng gì)
        self._prep_for_tab(0)
        self._keep_alive_status = None
        self.statusBar().showMessage(
            "Sẵn sàng — SERVO OFF, chế độ TEACH. Bật tab Bài 1 để SERVO ON.")

    # ---------------------------------------------------------------- UI khối
    def tab_bai1(self) -> QWidget:
        w = QWidget()
        s = QSplitter(Qt.Orientation.Vertical)
        s.addWidget(self.pend_panel)
        s.addWidget(self.job_panel)
        s.setStretchFactor(0, 2)
        s.setStretchFactor(1, 3)
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.addWidget(s)
        return w

    def tab_bai2(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        sub = QTabWidget()
        # tab Bài 2 chỉ có 2 tab con — tắt nút cuộn để không che mất
        # "Kịch bản MC" khi cửa sổ hẹp
        sub.tabBar().setUsesScrollButtons(False)
        sub.addTab(self.mc_panel, "Kịch bản MC")

        teach = QWidget()
        tv = QVBoxLayout(teach)
        tv.setContentsMargins(4, 4, 4, 4)
        self.lb_b2_state = QLabel()
        self.lb_b2_state.setTextFormat(Qt.TextFormat.RichText)
        self.lb_b2_state.setWordWrap(True)
        tv.addWidget(self.lb_b2_state)

        bar = QHBoxLayout()
        self.btn_b2_custom = _btn(
            "✎ TỰ DẠY điểm & job",
            "Giữ nguyên điểm đã dạy và MAIN tự soạn khi chuyển tab; "
            "robot chuyển sang TEACH để jog/dạy điểm.")
        self.btn_b2_sample = _btn(
            "↺ Bộ mẫu",
            "Xóa điểm tự dạy, dạy lại P001–P004 và nạp MAIN mẫu của Bài 2.")
        self.btn_b2_custom.clicked.connect(self.bai2_use_custom)
        self.btn_b2_sample.clicked.connect(self.bai2_use_sample)
        bar.addWidget(self.btn_b2_custom)
        bar.addWidget(self.btn_b2_sample)
        bar.addStretch(1)
        tv.addLayout(bar)

        s = QSplitter(Qt.Orientation.Vertical)
        s.addWidget(self.pend2_panel)
        s.addWidget(self.job2_panel)
        s.setStretchFactor(0, 3)
        s.setStretchFactor(1, 2)
        s.setSizes([430, 330])
        tv.addWidget(s, 1)
        sub.addTab(teach, "Dạy điểm & Job robot")
        v.addWidget(sub)
        self._b2_refresh_state()
        return w

    def tab_bai3(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.addWidget(self.ax_panel)
        return w

    def tab_bai4(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.addWidget(self.yerc_panel)
        return w

    def _build_hud(self) -> QWidget:
        f = QFrame()
        f.setStyleSheet(
            "QFrame{background:#f2f5f9; border-bottom:1px solid #d4dbe4;}")
        h = QHBoxLayout(f)
        h.setContentsMargins(8, 3, 8, 3)
        self.lb_mode = QLabel("TEACH")
        self.lb_mode.setStyleSheet("color:#1b57b0; font-weight:700;")
        self.lb_servo = QLabel("SERVO OFF")
        self.lb_servo.setStyleSheet("color:#8b93a0;")
        self.lb_job = QLabel("job —")
        self.lb_job.setStyleSheet("color:#1b2430;")
        self.lb_pc = QLabel("pc —")
        self.lb_pc.setStyleSheet("color:#42506b;")
        self.lb_alarm = QLabel("—")
        self.lb_alarm.setStyleSheet("color:#c81e28; font-weight:700;")
        self.lb_tcp = QLabel("TCP —")
        self.lb_tcp.setStyleSheet("color:#42506b;")
        self.btn_run = _btn("▶ Chạy")
        self.btn_step = _btn("⏭ Bước")
        self.btn_stop = _btn("■ Dừng")
        # giữ-để-chạy: pressed → khởi trình, released → dừng ngay (PLAY)
        self.btn_run.pressed.connect(self._run_pressed)
        self.btn_run.released.connect(self._run_released)
        self.btn_step.clicked.connect(self.step_program)
        self.btn_stop.clicked.connect(self.stop_program)
        self.cb_speed = QComboBox()
        self.cb_speed.addItems(["0.25×", "0.5×", "1×", "2×"])
        self.cb_speed.setCurrentIndex(2)
        self.cb_speed.currentIndexChanged.connect(self._speed_changed)
        self.btn_pause = QPushButton("⏸")
        self.btn_pause.setFixedWidth(28)
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._pause_toggled)
        btn_reset = QPushButton("↺ Hồi camera")
        btn_reset.clicked.connect(self.scene.reset_view)
        # ---- banner VA CHẠM (nhấp nháy đỏ) + nút RESET về pose ban đầu
        self.lb_collide = QLabel("")
        self.lb_collide.setStyleSheet("padding:0;")
        self.btn_rc = _btn("⛔ RESET")
        self.btn_rc.setToolTip("Thoát va chạm rồi đưa robot về pose khởi động")
        self.btn_rc.clicked.connect(self.reset_collision)
        self.btn_rc.hide()
        for w in (self.btn_pause, self.cb_speed, btn_reset,
                  QLabel("│"), self.lb_mode, self.lb_servo, self.lb_job,
                  self.lb_pc, self.lb_alarm, self.lb_tcp,
                  self.lb_collide,
                  QLabel("│"), self.btn_run, self.btn_step, self.btn_stop,
                  self.btn_rc):
            h.addWidget(w)
        h.addStretch(1)
        return f

    # ---------------------------------------------------------------- menus
    def _menus(self):
        m_tep = self.menuBar().addMenu("Tệp")
        a1 = QAction("Xuất dữ liệu CSV…", self)
        a1.triggered.connect(self.monitor._export_csv)
        a2 = QAction("Xuất sự kiện CSV…", self)
        a2.triggered.connect(self.monitor._export_events)
        a3 = QAction("Xuất trình đang chọn…", self)
        a3.triggered.connect(self._export_job)
        for a in (a1, a2, a3):
            m_tep.addAction(a)
        m_tep.addSeparator()
        a_thoat = QAction("Thoát", self)
        a_thoat.triggered.connect(self.close)
        m_tep.addAction(a_thoat)

        m_run = self.menuBar().addMenu("Chạy")
        self._act(m_run, "SERVO ON (F8)", "F8", lambda: self.robot.set_servo(True))
        self._act(m_run, "Chạy trình (F5)", "F5", self.start_current_program)
        self._act(m_run, "Bước 1 lệnh (F6)", "F6", self.step_program)
        self._act(m_run, "Dừng (F7)", "F7", self.stop_program)
        self._act(m_run, "Về Home", "",
                  lambda: self.robot.move_joints(list(SHOWCASE_JOINTS),
                                                 kind="MOVJ", v_pct=40))
        self._act(m_run, "Nhả phôi đầu băng tải", "",
                  lambda: self.cell.spawn_part())
        self._act(m_run, "HOME 3 trục MC (Bài 3)", "", lambda: (
            setattr(self.mc, "servo", True), self.mc.home_all()))

        m_hlp = self.menuBar().addMenu("Trợ giúp")
        self._act(m_hlp, "Hướng dẫn 4 bài thí nghiệm", "",
                  lambda: QMessageBox.information(self, "Hướng dẫn", HELP_HTML))
        self._act(m_hlp, "Về chương trình", "", self._about)

    def _act(self, menu, text, key, fn):
        a = QAction(text, self)
        if key:
            a.setShortcut(QKeySequence(key))
        a.triggered.connect(fn)
        menu.addAction(a)
        return a

    def _about(self):
        QMessageBox.about(
            self, "Về chương trình",
            "Mô phỏng trạm robot MotoMINI + YRC1000micro + MP3300 MC\n"
            "Bộ môn Kỹ thuật Robot — HCMUT. 4 bài thí nghiệm + giám sát.\n"
            "Giao diện Phase 1 — mô phỏng chuyển động 6 khớp, I/O, "
            "chạy trình INFORM, ladder MC, Ethernet ảo HSES/PC Client "
            "UDP 10040.")

    # ---------------------------------------------------------------- helpers
    def info(self, s):
        self.statusBar().showMessage(s, 6000)

    def warn(self, s):
        self.statusBar().showMessage("⚠ " + s, 6000)
        self.log.event(time.time(), "CẢNH BÁO", s)

    def _on_robot_event(self, s):
        if s.startswith("⚠"):
            self.lb_alarm.setText(s.strip("⚠ "))
            self.log.event(time.time(), "CẢNH BÁO", s.split("⚠")[-1].strip())
        else:
            self.statusBar().showMessage(s, 4000)

    def robot_jog_hold(self, ax: int, direction: int):
        if direction:
            self._jog[ax] = direction
        else:
            self._jog.pop(ax, None)
            # NHẢ NÚT = xoá lệnh core NGAY — ramp giảm tốc bắt đầu tick kế
            self.robot.jog_cmd(ax, 0)

    def mc_jog_hold(self, ax: str, direction: int):
        if direction:
            self._mcjog[ax] = direction
            self.mc.axis_jog(ax, direction, 40.0)
        else:
            self._mcjog.pop(ax, None)
            self.mc.axis_jog_release(ax)

    def reset_collision(self):
        """⛔ RESET: tự vi-bước thoát khỏi va chạm (mở ≥25mm an toàn),
        NÂNG THẲNG đầu công cụ lên cao (waypoint khử cọ — như thợ nhấc tay
        khỏi đồ gá trước khi quay về) rồi MOVJ về pose ban đầu; nếu dính
        lại vật thì thoát lần nữa (tối đa 3 vòng)."""
        r = self.robot
        if not r.collide:
            self.info("Không có va chạm — robot tự do")
            return
        self.info("RESET: đang tự thoát khỏi va chạm…")
        for _try in range(3):
            if r.collide:
                if not r.escape_collision():
                    self.warn("Không tự thoát được — hãy jog tay hệ Khớp "
                              "hướng ra khỏi vật rồi RESET lại")
                    return
                self.info(f"Đã thoát va chạm (lần {_try + 1}) — nhấc công cụ "
                          "lên cao rồi về pose ban đầu…")
            # chặn hẳn jog cho an toàn lúc đi về home
            self._jog.clear()
            for ax in range(6):
                r.jog_cmd(ax, 0)
            r._jog_vel[:] = 0.0
            # ---- waypoint LIFT: giữ xy công cụ, đỉnh lên cell z≈270 (FK 190)
            lift_ok = False
            tx, ty, tz = r.tcp_cell            # hệ chân robot (FK)
            if tz < 190.0 - 40.0:
                lift, ok = K.KIN.ik_pointing(
                    np.array([tx, ty, 190.0]), np.array([0, 0, -1]),
                    list(r.joints))
                if ok:
                    lift_ok = r.move_joints(list(lift), kind="MOVJ",
                                            v_pct=25)
            if lift_ok:
                for _ in range(3000):
                    r.step(0.033)
                    if not r.segs or r.collide:
                        break
            if r.collide:
                continue            # alarm tái phát ngay lúc nâng → thoát lại
            if not r.move_joints(list(r.home_joints), kind="MOVJ", v_pct=40):
                self.warn("Không lệnh về home được — kiểm tra SERVO")
                return
            # chạy vòng cho tới xong hoặc alarm tái phát
            for _ in range(3000):
                r.step(0.033)
                if not r.segs:
                    break
                if r.collide:
                    break
            if not r.collide:
                self.info("✅ RESET xong — robot đã về pose ban đầu")
                return
        self.warn("RESET bị cản nhiều lần — jog tay hệ Khớp hướng ra khỏi "
                  "vật rồi RESET lại")

    def start_current_program(self):
        r = self.robot
        if self.job_name not in r.user_jobs:
            self.warn("Chưa nạp job nào — biên dịch trình ở tab Bài 1")
            return
        if r.mode == "REMOTE":
            self.info("Chế độ REMOTE: trình MAIN chạy theo lệnh MC (IN#1)")
            return
        r.run_program(self.job_name)

    # ---------------------------------------------- giữ để chạy (PLAY chế độ)
    def _run_pressed(self):
        r = self.robot
        if r.mode == "REMOTE":
            self.info("REMOTE: trình MAIN do MC điều khiển (không cần giữ)")
            return
        if r.pc >= 0 or r.segs:
            return                      # đang chạy — không dựng lại
        self.start_current_program()
        self._run_held = True

    def _run_released(self):
        if getattr(self, "_run_held", False):
            self._run_held = False
            self.stop_program()

    def step_program(self):
        r = self.robot
        if self.job_name not in r.user_jobs:
            self.warn("Chưa nạp job")
            return
        if r.pc < 0:
            # rảnh (mới vào / trình cũ đã END / vừa nạp job mới) — nhấn ⏭
            # khởi động ĐÚNG job đang chọn từ dòng 0 (không bấm vào trình
            # cũ còn ná trong bộ nhớ) rồi bước 1 lệnh ngay trong bấm này
            r.run_program(self.job_name)
        r.step_one(SIM_DT, time.time())
        self.info(f"Dòng hiện hành: {r.pc}")

    def stop_program(self):
        r = self.robot
        if r.mode == "REMOTE":
            self.mc.robot_remote(False)
        r.stop_program()
        r.segs.clear()
        r.paused = False

    def stop_all(self):
        self.mc.ladder.stop()
        self.mc.robot_remote(False)
        self.io.mc_do_write(0, 0)
        self.io.mc_do_write(5, 0)
        r = self.robot
        if r.mode == "PLAY":
            r.stop_program()
        r.segs.clear()
        r.paused = False

    def _speed_changed(self, i):
        self.speed_mul = (0.25, 0.5, 1.0, 2.0)[i]

    # --------------------------------------------------------- tách bài/tab
    def _tab_changed(self, cur: int):
        """MỖI BÀI = MỘT THẾ GIỚI RIÊNG. Rời tab: đóng băng hoàn toàn tiến trình
        của bài cũ (trình, jog, ladder, alarm, I/O, trục MP3300, banner ⛔);
        vào tab: dựng lại cảnh chuẩn của bài (robot về home, phôi riêng).
        Không trạng thái nào của bài trước còn sót lại gây xung đột."""
        if cur == self._cur_tab:
            return
        prv, self._cur_tab = self._cur_tab, cur
        # 1) đóng băng thế giới cũ
        self._freeze_world(prv)
        # 2) rời Bài 2 / Bài 4 → trả MAIN gốc người dùng (hai bài này nạp
        #    MAIN tạm của mình khi vào tab; nếu trước đó CHƯA có MAIN thì
        #    gỡ hẳn — không dựng "None" làm trình rác)
        if prv in (1, 3):
            # Bài 2 tự dạy: cất MAIN + nội dung editor trước khi trả MAIN gốc
            if prv == 1 and self.bai2_custom:
                self._bai2_save_custom()
            if self._bai2_main_backup is not None:
                self.robot.user_jobs["MAIN"] = self._bai2_main_backup
            else:
                self.robot.user_jobs.pop("MAIN", None)
            self.robot.job_name = self.job_name
            self._bai2_main_backup = None
        # 3) dựng thế giới cho bài mới
        self._prep_for_tab(cur)

    def _freeze_world(self, prv: int):
        """KHOÁ hoàn toàn bài cũ: alarm, jog, trình, ladder, I/O, trục MC —
        đảm bảo hai bài thí nghiệm KHÔNG ảnh hưởng lẫn nhau."""
        r, mc, io = self.robot, self.mc, self.io
        # nhịp jog đang giữ + jog robot/MC dừng ngay
        self._jog.clear()
        self._mcjog.clear()
        for ax in "ABC":
            mc.axis_jog_release(ax)
        for ax in range(6):
            r.jog_cmd(ax, 0)
        r.jog_tick(0.0)
        # trình đang chạy + kế hoạch chuyển động + chế độ Bước
        r.stop_program()
        r.segs.clear()
        r.paused = False
        r._prev_in1 = 0                   # mốc cạnh REMOTE về 0 (tủ đã OFF)
        r._start_req = False
        r._started_remote = False
        # alarm va chạm + banner ⛔ mất trong tick kế
        r.collide = False
        r.alarm = ""
        # ladder MP3300 dừng + toàn bộ I/O về tắt (như máy đã OFF)
        mc.ladder.stop()
        mc.servo = False
        for i in range(len(io.mc_do)):
            io.mc_do[i] = 0
        for i in range(len(io.mc_di)):
            io.mc_di[i] = 0
        for i in range(len(io.rb_out)):
            io.rb_out[i] = 0
        for i in range(len(io.rb_in)):
            io.rb_in[i] = 0
        # trục MP3300 về HOME tức thì (không chạy lại hành trình cũ)
        for ax in mc.axes.values():
            ax.pos = ax.home
            ax.target = ax.home
            ax.jog = 0.0
            ax.homing = False
        # bài cũ dừng — phôi đang cầm (nếu có) sẽ bị làm mới trong
        # _prep_for_tab (cell.parts.clear())
        # lưu tập điểm đã dạy RIÊNG của bài này để quay về giữ nguyên
        self._points_tab[prv] = dict(r.points)

    def _prep_for_tab(self, cur: int):
        """VÀO bài mới: dựng cảnh chuẩn — robot về pose home, phôi theo bài,
        mode/servo đúng ngữ cảnh. Không nợ gì bài trước."""
        c, r, mc = self.cell, self.robot, self.mc
        # bàn xoay về gốc + không quay; phôi về trạng thái khởi đầu bài
        c._tt_spin_speed = 0.0
        c.parts.clear()
        c.bins = []
        c.belt_run = False

        def belt(dx: float):
            """Phôi trên băng tại x = STOP_X − dx (dx=0 → đúng điểm dừng)."""
            p = c.spawn_part()
            p.x = max(START_X, STOP_X - dx)
            p.y, p.z = BELT_Y, BELT_TOP + PART_H * 0.5
            return p

        # phục hồi tập điểm riêng của bài này. Bài 2 mặc định dạy lại bộ mẫu;
        # ở chế độ TỰ DẠY thì trả lại đúng các điểm người dùng đã dạy.
        if cur == 1:
            r.points = (dict(self._points_tab.get(1, {}))
                        if self.bai2_custom else {})
        else:
            r.points = dict(self._points_tab.get(cur, {}))
        # robot về tư thế home — thế giới sạch, không nợ tư thế bài trước
        r.joints = list(r.home_joints)
        r._apply_posture()
        if cur == 0:                    # Bài 1 — pendant dạy điểm: 1 phôi tại điểm dừng
            belt(0.0)
            r.set_mode("TEACH")             # servo ON bằng nút như pendant thật
            self.info("Bài 1: thế giới pendat đã reset — robot về home")
        elif cur == 1:                  # Bài 2 — kịch bản MC điều robot
            belt(45.0)
            belt(81.0)
            belt(117.0)                 # 3 phôi xếp hàng chạy DO_0 reaches nhanh
            r.set_servo(True)
            if self.bai2_custom:
                # ---- chế độ TỰ DẠY: không ghi đè điểm/MAIN người dùng
                r.set_mode("TEACH")
                self._bai2_main_backup = r.user_jobs.get("MAIN")
                r.user_jobs.pop("MAIN", None)
                ok = False
                if self._bai2_custom_main:
                    ok = r.load_job(self._bai2_custom_main, "MAIN")
                if self._bai2_custom_editor is not None:
                    nm, txt = self._bai2_custom_editor
                    self.job2_panel.load_text(txt, nm)
                elif self._bai2_custom_main:
                    self.job2_panel.load_text(self._bai2_custom_main, "MAIN")
                else:
                    self.job2_panel.load_text("", "MAIN")
                r.job_name = "MAIN"
                self.job_name = "MAIN"
                self.info("Bài 2 TỰ DẠY: giữ nguyên điểm/job — robot TEACH, "
                          "soạn MAIN ở tab 'Dạy điểm & Job robot'")
            else:
                # ---- bộ mẫu mặc định (giữ nguyên hành vi cũ)
                r.set_mode("REMOTE")
                self._bai2_main_backup = r.user_jobs.get("MAIN")
                self.teach_bai2_points()
                ok = r.load_job(BAI2_MAIN, "MAIN")
                self.job2_panel.load_text(BAI2_MAIN, "MAIN")
                r.job_name = "MAIN"
                self.job_name = "MAIN"
                self.info("Bài 2: SERVO ON + REMOTE — MAIN tạm + 3 phôi trên băng"
                          if ok else "Bài 2: nạp trình điều khiển thất bại")
            self._b2_refresh_state()
        elif cur == 2:                  # Bài 3 — gantry MP3300: 1 phôi ở ô −90
            p = c.spawn_part()
            p.loc = "tt"
            p.tt_cell = -90             # _co_rotate_tt đặt theo góc đĩa
            r.set_servo(True)
            r.set_mode("TEACH")
            mc.servo = True             # MP3300 sẵn sàng
            self.info("Bài 3: robot + MP3300 SERVO ON — phôi ở ô −90 bàn xoay")
        elif cur == 3:                  # Bài 4 — Ethernet ảo (HSES/UDP)
            # 1 phôi ĐỨNG ĐÚNG điểm dừng (như bài 1) — băng tải do MC/ ladder
            # bật (Bài 2), OSS trong Bài 4 KHÔNG điều băng; mỗi khung 0x86
            # CHẠY JOB sẽ nhặt phôi tại dừng rồi thả vào ô −90° bàn xoay.
            # 1 phôi nữa xếp hàng sau cho nhìn thế giới sống động.
            belt(0.0)
            belt(45.0)
            r.set_servo(True)
            r.set_mode("REMOTE")
            # Lệnh CHẠY JOB qua HSES phải có việc làm ngay: dạy tập điểm
            # P001–P004 + nạp MAIN (nhặt băng → đặt bàn xoay) như trình
            # Bài 2 — khác mỗi bài là một thế giới, đè MAIN tạm như Bài 2
            self._bai2_main_backup = r.user_jobs.get("MAIN")
            self.teach_bai2_points()
            ok = r.load_job(BAI2_MAIN, "MAIN")
            r.job_name = "MAIN"
            self.info("Bài 4: REMOTE + MAIN sẵn sàng — mở PC Client (§4.1) "
                      "để kết nối Ethernet ảo HSES 127.0.0.1:10040" if ok
                      else "Bài 4: nạp trình thất bại")
    def _pause_toggled(self, on):
        self.running = not on
        self.info("Mô phỏng ▶ CHẠY" if self.running else "Mô phỏng ⏸ DỪNG")

    def _export_job(self):
        from PySide6.QtWidgets import QFileDialog
        path, _ = QFileDialog.getSaveFileName(self, "Xuất trình",
                                              "job_inform.txt", "Trình (*.txt)")
        if not path:
            return
        prog = self.robot.user_jobs.get(self.job_name)
        with open(path, "w", encoding="utf-8") as f:
            if prog:
                f.write("\n".join(i.line for i in prog))
            else:
                f.write("")

    # ------------------------------------------------------------- BÀI 2/"setup"
    def teach_bai2_points(self):
        """Dạy sẵn P001 hover băng tải, P002 nhặt, P003 hover bàn xoay,
        P004 điểm thả — dùng ik_pointing; trả về danh sách tên mặc định."""
        r = self.robot
        r.set_servo(True)
        seed = [0.0] * 6

        def fk_t(p):
            # tọa CELL (hình 3D: gốc sàn) → tọa đích IK ở hệ CHÂN ROBOT:
            # trừ chiều cao đế (0,0,80) để đầu công cụ vẽ ra ĐÚNG CHỖ phôi
            return np.array([p[0], p[1], p[2] - ROBOT_BASE[2]])

        # nơi chờ phôi băng tải: x=STOP_X, z CAO (đỉnh băng 150) — cung MOVJ
        # từ home/bàn xoay bay TRÊN tầm băng, không quét thân băng tải;
        # hạ xuống nhặt bằng MOVL thẳng đứng tại cột điểm dừng
        pts = []
        hover_belt = (STOP_X, -235.0, BELT_TOP + 90.0)
        grip_belt = (STOP_X, -235.0, BELT_TOP + PART_H + 1)
        hover_tt = (TT_CELLS[-90][0], TT_CELLS[-90][1], 240.0)
        # thả TRÊN ô −90°: phôi rơi tự do từ mặt nam châm xuống đĩa. Cụm nam
        # châm gantry đậu tại ô 0° (B=0, C=60) là giới hạn thực khi hạ sâu;
        # thả cách mặt đĩa ~60 mm (50 mm trên mặt phôi), đã kiểm bằng capsule.
        drop_tt = (TT_CELLS[-90][0], TT_CELLS[-90][1], TT_TOP + 60.0)
        th, ok = K.KIN.ik_pointing(fk_t(hover_belt), np.array([0, 0, -1]),
                                   seed)
        if ok:
            r.add_point(1, th)
            pts.append("P001.hover")
            seed = th
        th, ok = K.KIN.ik_pointing(fk_t(grip_belt), np.array([0, 0, -1]),
                                   seed)
        if ok:
            r.add_point(2, th)
            pts.append("P002.pick")
        th, ok = K.KIN.ik_pointing(fk_t(hover_tt),
                                   np.array([0, 0, -1]), seed)
        if ok:
            r.add_point(3, th)
            pts.append("P003.hoverTT")
            seed = th
        th, ok = K.KIN.ik_pointing(fk_t(drop_tt),
                                   np.array([0, 0, -1]), seed)
        if ok:
            r.add_point(4, th)
            pts.append("P004.drop")
        if not pts:
            self.warn("IK chưa dạy được điểm Bài 2 — kiểm tra servo/điểm học")
        return pts

    def load_main_bai2(self):
        """Nạp MAIN mẫu cho riêng thế giới Bài 2 (không đụng editor Bài 1)."""
        ok = self.robot.load_job(BAI2_MAIN, "MAIN")
        self.job_name = "MAIN" if ok else self.job_name
        self.job2_panel.load_text(BAI2_MAIN, "MAIN")

    # ------------------------------------------------ Bài 2: tự dạy / tự viết
    def _bai2_job_loaded(self, name, text):
        """JobPanel Bài 2 vừa biên dịch xong — lưu để không mất khi đổi tab."""
        if not self.bai2_custom:
            return
        self._bai2_custom_editor = (name, text)
        if name == "MAIN":
            self._bai2_custom_main = text

    def _bai2_save_custom(self):
        """Rời tab Bài 2 ở chế độ tự dạy: cất nội dung editor hiện tại.
        Điểm đã được _freeze_world lưu vào _points_tab[1]."""
        if not self.bai2_custom:
            return
        name = (self.job2_panel.ed_name.text() or "MAIN").strip().upper()
        self._bai2_custom_editor = (name, self.job2_panel.ed.toPlainText())

    def _b2_refresh_state(self):
        if not hasattr(self, "lb_b2_state"):
            return
        if self.bai2_custom:
            self.lb_b2_state.setText(
                "<b style='color:#c25a00'>● TỰ DẠY</b> — giữ "
                f"<b>{len(self.robot.points)}</b> điểm + job khi chuyển tab. "
                "Robot TEACH để jog/dạy; bấm ▶ ở tab <b>Kịch bản MC</b> "
                "để chạy MC.")
        else:
            self.lb_b2_state.setText(
                "<b style='color:#1b57b0'>○ BỘ MẪU</b> — mỗi lần vào lại "
                "Bài 2 sẽ dạy P001–P004 và nạp MAIN mẫu. Muốn giữ điểm/job "
                "tự làm, bấm <b>✎ TỰ DẠY</b>.")

    def bai2_use_custom(self):
        """Bật chế độ tự dạy: giữ điểm/job hiện có và không ghi đè khi vào tab."""
        if self._cur_tab != 1:
            return
        self.bai2_custom = True
        self.stop_all()
        r = self.robot
        r.stop_program()
        r._prev_in1 = 0
        r._start_req = False
        r._started_remote = False
        r.set_servo(True)
        r.set_mode("TEACH")
        name = (self.job2_panel.ed_name.text() or "MAIN").strip().upper()
        text = self.job2_panel.ed.toPlainText()
        self._bai2_custom_editor = (name, text)
        if name == "MAIN" and text.strip() and r.load_job(text, "MAIN"):
            self._bai2_custom_main = text
            r.job_name = "MAIN"
            self.job_name = "MAIN"
        self._b2_refresh_state()
        self.info("Bài 2 TỰ DẠY: jog/dạy bao nhiêu điểm cũng được, soạn MAIN "
                  "tự do; điểm/job sẽ được giữ khi chuyển tab")

    def bai2_use_sample(self, confirm=True):
        """Quay về bộ mẫu P001–P004 + MAIN mẫu (bỏ điểm/job tự dạy)."""
        if self._cur_tab != 1:
            return
        if confirm:
            ans = QMessageBox.question(
                self, "Bài 2 — quay về bộ mẫu",
                "Xóa các điểm tự dạy và MAIN tự soạn, dạy lại P001–P004 "
                "và nạp MAIN mẫu?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if ans != QMessageBox.StandardButton.Yes:
                return
        self.bai2_custom = False
        self._bai2_custom_main = None
        self._bai2_custom_editor = None
        self.stop_all()
        r = self.robot
        r.stop_program()
        r.points = {}
        self.teach_bai2_points()
        self.load_main_bai2()
        r.set_servo(True)
        r.set_mode("REMOTE")
        r._prev_in1 = 0
        r._start_req = False
        r._started_remote = False
        self.job_name = "MAIN"
        r.job_name = "MAIN"
        self._b2_refresh_state()
        self.info("Bài 2: đã quay về bộ mẫu — P001–P004 + MAIN mẫu, REMOTE")

    # ---------------------------------------------------------------- vòng
    def _tick(self):
        if not self.running:
            return
        dt = SIM_DT * self.speed_mul
        t_now = time.time()
        # 1) cập nhật DI băng tải (cảm biến còn phôi)
        self.io.mc_di_write(11, 1 if self.cell.belt_sensor() else 0)
        # 2) MC: trục servo + ladder
        self.mc.step(dt, self.cell, self.log, t_now)
        # 3) cell: băng tải, bàn xoay, nam châm MC
        self.cell.step(dt, self.io, self.log, t_now)
        # 4) robot: trình, chuyển động, nam châm
        self.robot.step(dt, t_now)
        # 5) jog giữ tay — RAMP CƠ KHÍ: tăng/giảm tốc trong ~0.25 s
        if self._jog:
            # tab Bài 2 có pendant riêng — lấy đúng hệ jog đang chọn
            jog_panel = (self.pend2_panel if self._cur_tab == 1
                         else self.pend_panel)
            frame = ("joint", "base", "tool")[
                jog_panel.cb_frame.currentIndex()]
            for ax in range(6):
                self.robot.jog_cmd(ax, self._jog.get(ax, 0))
            self.robot.jog_tick(dt, frame)
        else:
            # không có nút nào giữ → zero lệnh (chống lệnh cũ sót lại)
            # rồi cho vel dư giảm tốc về 0 (ramp dừng cơ khí)
            for ax in range(6):
                self.robot.jog_cmd(ax, 0)
            self.robot.jog_tick(dt)
        # 6) vẽ + giám sát
        self.sim_t += dt
        self.monitor.tick(self.sim_t)
        self.scene.update()
        # 7) banner VA CHẠM nhấp nháy đỏ (~2 Hz) + hiện nút ⛔ RESET
        r_ = self.robot
        if r_.collide:
            txt = (f"⛔ VA CHẠM: {r_.alarm} — jog hướng RA hoặc ⛔ RESET")
            self.lb_collide.setText(txt)
            if int(self.sim_t / 0.25) % 2:
                self.lb_collide.setStyleSheet(
                    "background:#c81e28;color:#fff;font-weight:700;"
                    "padding:2px 10px;border-radius:3px;")
            else:
                self.lb_collide.setStyleSheet(
                    "background:#7a1015;color:#ffd9d9;font-weight:700;"
                    "padding:2px 10px;border-radius:3px;")
            self.btn_rc.show()
        elif self.lb_collide.text():
            self.lb_collide.setText("")
            self.lb_collide.setStyleSheet("padding:0;")
            self.btn_rc.hide()
        self._hud_i += 1
        if self._hud_i % 4 == 0:
            self.pend_panel.tick()
            self.pend2_panel.tick()
            self.mc_panel.tick()
            self.ax_panel.tick()
            self.yerc_panel.tick()
            self._hud_real()

    def _hud_real(self):
        r = self.robot
        self.lb_mode.setText(r.mode)
        self.lb_mode.setStyleSheet(
            "color:#1b57b0; font-weight:700;" if r.mode != "REMOTE"
            else "color:#c25a00; font-weight:700;")
        self.lb_servo.setText("SERVO ON" if r.servo else "SERVO OFF")
        self.lb_servo.setStyleSheet(
            "color:#128a4c; font-weight:700;" if r.servo else "color:#98a2b0;")
        self.lb_job.setText(f"job {self.job_name}"
                            if self.robot.user_jobs else "job —")
        self.lb_pc.setText(f"dòng {r.pc}" if 0 <= r.pc
                           < len(self.robot.program)
                           else ("pc —" if r.pc < 0 else f"pc {r.pc}"))
        tcp = self.robot.tcp_cell
        self.lb_tcp.setText(f"TCP ({tcp[0]:.0f},{tcp[1]:.0f},{tcp[2]:.0f})")

    def closeEvent(self, e):
        if self.pc_client is not None:
            self.pc_client.close()
            self.pc_client = None
        self.yerc.stop()
        self.timer.stop()
        super().closeEvent(e)


# ---------------------------------------------------------- mẫu văn bản giúp
HELP_HTML = """<h2>Mô phỏng trạm MotoMINI — 4 bài thí nghiệm</h2>
<p><b>Bài 1 — Pendant & dạy điểm:</b> SERVO ON → TEACH → giữ nút ± S..T jog
(hệ Khớp/Tọa đế/Công cụ) → Dạy điểm P# → PLAY → biên dịch job →
<b>giữ nút ▶ Chạy</b> (nhả tay = dừng ngay, như tay gượng thật).</p>
<p><b>Bài 2 — MC điều robot (REMOTE):</b> tab Bài 2: nút Chuẩn bị → ▶ Chạy
kịch bản: MC bật băng tải; phôi tới DI_11 → DO_1 nhịp chạy trình Bài 2 qua
REMOTE (MAIN gốc của Bài 1 được giữ nguyên); OT#3 → DI_12 hoàn tất; lặp.
Tab con <b>Dạy điểm &amp; Job robot</b>: tự dạy <b>P0…P999</b> và viết
<b>MAIN tự do</b>; bấm <b>✎ TỰ DẠY</b> để giữ điểm/job khi chuyển tab.</p>
<p><b>Tách bài:</b> chuyển tab sẽ đóng băng tiến trình của bài cũ (trình,
ladder, jog MC) nên tác vụ bài này không ảnh hưởng bài khác.</p>
<p><b>Bài 3 — MP3300 trục servo:</b> MC SERVO ON → HOME A/B/C → jog/MOVE;
chạy kịch bản gantry: MAG2 nhặt phôi ở ô (85,205), B=230 thả vào bin (x=315).</p>
<p><b>Bài 4 — Ethernet HSES/PC Client:</b> bấm mở cửa sổ PC Client (§4.1)
để Connect, xem vị trí, Set/Incremental Position, Get Joints, Calculate FK;
hoặc gửi từng khung HSES 32 byte qua UDP 127.0.0.1:10040 (lưu mã mẫu).</p>
<p><b>Va chạm:</b> robot/khớp đâm thiết bị → DỪNG NGAY + banner đỏ nhấp nháy +
đèn tủ chớp: chỉ jog được hướng <b>RA</b> khỏi va chạm; nút <b>⛔ RESET</b>
tự thoát rồi về pose ban đầu.</p>
<p><b>Giám sát:</b> đồ thị 6 khớp, TCP, 3 trục; dải bit OT/IN/DO; nhật ký
sự kiện; xuất CSV.</p>
<p><b>Điều khiển sàn 3D:</b> kéo trái xoay, kéo phải pan, con lăn zoom,
nút ↺ hồi mặc định.</p>"""
