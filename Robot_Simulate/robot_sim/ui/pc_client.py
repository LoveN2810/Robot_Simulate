# -*- coding: utf-8 -*-
"""
Bài 4 — cửa sổ PC Client (Ethernet ảo), dựng theo giao diện §4.1 của tài liệu
thí nghiệm: Connection, Basic control, Current Position, Set Position,
Incremental Position, Get Joint / Calculate Forward kinematic.

Cửa sổ này là một tiến trình "PC" riêng trong cùng ứng dụng: nó gửi khung
HSES thật qua UDP 127.0.0.1:10040 tới YercServer của mô phỏng, rồi hiển thị
phản hồi. Không gọi thẳng RobotController — đúng tinh thần "kết nối ảo".
"""
from __future__ import annotations

import socket
import struct
import time

import numpy as np

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (QButtonGroup, QGridLayout, QGroupBox,
                               QHBoxLayout, QLabel, QLineEdit, QMessageBox,
                               QPushButton, QRadioButton, QSlider,
                               QVBoxLayout, QWidget)

from ..core import kinematics as K
from ..core.net_yerc import (CMD_HOME, CMD_MODE, CMD_MOVE, CMD_READ_JOINTS,
                             CMD_READ_POSITION, CMD_READ_STATUS, CMD_SERVO,
                             CMD_WRITE_OUT, SERVICE_GET, SERVICE_SET,
                             frame, parse)

MONO = "Consolas"
UNIT = {"X": "mm", "Y": "mm", "Z": "mm",
        "Roll": "deg", "Pitch": "deg", "Yaw": "deg"}
AXES = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def _le(text="", read_only=False, width=110):
    e = QLineEdit(text)
    e.setReadOnly(read_only)
    e.setMaximumWidth(width)
    e.setAlignment(Qt.AlignRight)
    e.setFont(QFont(MONO, 9))
    return e


def _lbl(text):
    w = QLabel(text)
    w.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
    return w


class PcClientWindow(QWidget):
    """Cửa sổ PC client §4.1 — giao tiếp với robot qua UDP/HSES."""

    def __init__(self, mw):
        super().__init__(None, Qt.Window)
        self.mw = mw
        self.setWindowTitle("Bài 4 — PC Client (Ethernet ảo) — MotoMINI")
        self.setMinimumSize(920, 600)

        self._sock = None
        self._connected = False
        self._req_id = 0
        self._pending = {}          # req_id -> (deadline, cmd, callback)
        self._last_pos = None       # (x,y,z,roll,pitch,yaw)
        self._tool_on = False
        self._servo_on = False
        self._connect_deadline = 0.0

        self._build_ui()

        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._poll)
        self._poll_timer.start(80)

        self._status_timer = QTimer(self)
        self._status_timer.timeout.connect(self._poll_status)
        self._status_timer.start(700)

    def showEvent(self, e):
        # cửa sổ bị đóng (X) sẽ dừng 2 timer ở closeEvent; mở lại phải chạy
        # tiếp, nếu không Connect gửi khung nhưng không bao giờ nhận phản hồi.
        if not self._poll_timer.isActive():
            self._poll_timer.start(80)
        if not self._status_timer.isActive():
            self._status_timer.start(700)
        super().showEvent(e)

    # ================================================================== UI
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(8)

        top = QHBoxLayout()
        left = QVBoxLayout()
        left.addWidget(self._build_connection())
        left.addWidget(self._build_basic())
        left.addStretch(1)
        top.addLayout(left, 0)
        top.addWidget(self._build_current(), 1)
        top.addWidget(self._build_set(), 1)
        root.addLayout(top)

        bottom = QHBoxLayout()
        bottom.addWidget(self._build_incremental(), 1)
        bottom.addWidget(self._build_joint_fk(), 1)
        root.addLayout(bottom)

        self.lb_msg = QLabel("Chưa kết nối — bấm Connect để kiểm tra máy chủ UDP.")
        self.lb_msg.setStyleSheet("color:#5a6472; padding:2px;")
        root.addWidget(self.lb_msg)

    # ------------------------------------------------------------------
    def _build_connection(self):
        g = QGroupBox("Connection")
        v = QVBoxLayout(g)
        grid = QGridLayout()
        grid.addWidget(QLabel("IP address"), 0, 0)
        self.ed_ip = QLineEdit("127.0.0.1")
        self.ed_ip.setMaximumWidth(150)
        grid.addWidget(self.ed_ip, 0, 1)
        grid.addWidget(QLabel("Port"), 1, 0)
        self.ed_port = QLineEdit("10040")
        self.ed_port.setMaximumWidth(150)
        grid.addWidget(self.ed_port, 1, 1)
        grid.addWidget(QLabel("File Port"), 2, 0)
        self.ed_file_port = QLineEdit("10041")
        self.ed_file_port.setMaximumWidth(150)
        self.ed_file_port.setEnabled(False)
        self.ed_file_port.setToolTip("Không dùng trong mô phỏng (chỉ để giống §4.1)")
        grid.addWidget(self.ed_file_port, 2, 1)
        v.addLayout(grid)
        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self._connect)
        v.addWidget(self.btn_connect)
        return g

    def _build_basic(self):
        g = QGroupBox("Basic control")
        h = QHBoxLayout(g)
        self.btn_home = QPushButton("Go Home")
        self.btn_tool = QPushButton("Tool On")
        self.btn_servo = QPushButton("Servo On")
        self.btn_home.clicked.connect(self._go_home)
        self.btn_tool.clicked.connect(self._tool_toggle)
        self.btn_servo.clicked.connect(self._servo_toggle)
        for b in (self.btn_home, self.btn_tool, self.btn_servo):
            b.setMinimumHeight(46)
            h.addWidget(b)
        return g

    # ------------------------------------------------------------------
    def _build_current(self):
        g = QGroupBox("Current Position")
        v = QVBoxLayout(g)
        grid = QGridLayout()
        self.cur = {}
        for i, ax in enumerate(AXES):
            grid.addWidget(_lbl(ax), i, 0)
            e = _le(read_only=True)
            self.cur[ax] = e
            grid.addWidget(e, i, 1)
            grid.addWidget(QLabel(UNIT[ax]), i, 2)
        v.addLayout(grid)
        self.btn_get_pos = QPushButton("Get Position")
        self.btn_get_pos.clicked.connect(self._get_position)
        v.addWidget(self.btn_get_pos)
        h = QHBoxLayout()
        h.addWidget(QLabel("Robot Status :"))
        self.lb_robot_status = QLabel("Stop")
        self.lb_robot_status.setStyleSheet("font-weight:700;")
        h.addWidget(self.lb_robot_status)
        h.addStretch(1)
        v.addLayout(h)
        return g

    def _build_set(self):
        g = QGroupBox("Set Position")
        v = QVBoxLayout(g)
        grid = QGridLayout()
        self.setp = {}
        for i, ax in enumerate(AXES):
            grid.addWidget(_lbl(ax), i, 0)
            e = _le("0")
            self.setp[ax] = e
            grid.addWidget(e, i, 1)
            grid.addWidget(QLabel(UNIT[ax]), i, 2)
        grid.addWidget(_lbl("Speed"), 6, 0)
        self.ed_speed = _le("50")
        grid.addWidget(self.ed_speed, 6, 1)
        grid.addWidget(QLabel("mm/s - deg/s"), 6, 2)
        v.addLayout(grid)

        h = QHBoxLayout()
        self.rb_xyz = QRadioButton("XYZ")
        self.rb_rpy = QRadioButton("RPY")
        self.rb_xyz.setChecked(True)
        h.addWidget(self.rb_xyz)
        h.addWidget(self.rb_rpy)
        h.addStretch(1)
        self.btn_set = QPushButton("Set Position")
        self.btn_set.clicked.connect(self._set_position)
        h.addWidget(self.btn_set)
        v.addLayout(h)

        self._link_group = QButtonGroup(self)
        self.rb_link_abs = QRadioButton("Link Abs")
        self.rb_line_abs = QRadioButton("Line Abs")
        self.rb_line_inc = QRadioButton("Line Inc")
        self.rb_link_abs.setChecked(True)
        hl = QHBoxLayout()
        for b in (self.rb_link_abs, self.rb_line_abs, self.rb_line_inc):
            self._link_group.addButton(b)
            hl.addWidget(b)
        hl.addStretch(1)
        v.addLayout(hl)
        return g

    # ------------------------------------------------------------------
    def _build_incremental(self):
        g = QGroupBox("Incremental Position")
        h = QHBoxLayout(g)

        grid = QGridLayout()
        self.inc_btns = {}
        for i, ax in enumerate(AXES):
            grid.addWidget(_lbl(ax), i, 0)
            bm = QPushButton("−")
            bp = QPushButton("+")
            bm.setFixedWidth(34)
            bp.setFixedWidth(34)
            bm.clicked.connect(lambda _c=False, a=ax: self._step(a, -1))
            bp.clicked.connect(lambda _c=False, a=ax: self._step(a, +1))
            self.inc_btns[ax] = (bm, bp)
            grid.addWidget(bm, i, 1)
            grid.addWidget(bp, i, 2)
        h.addLayout(grid, 0)

        right = QVBoxLayout()
        right.addWidget(QLabel("DISTANCE"))
        self.sl_dist = QSlider(Qt.Horizontal)
        self.sl_dist.setRange(1, 100)
        self.sl_dist.setValue(10)
        right.addWidget(self.sl_dist)
        self.lb_dist = QLabel("10 mm / 10 deg")
        self.lb_dist.setAlignment(Qt.AlignRight)
        right.addWidget(self.lb_dist)
        right.addSpacing(8)
        right.addWidget(QLabel("SPEED"))
        self.sl_speed = QSlider(Qt.Horizontal)
        self.sl_speed.setRange(1, 100)
        self.sl_speed.setValue(50)
        right.addWidget(self.sl_speed)
        self.lb_speed = QLabel("50 mm/s / 50 deg/s")
        self.lb_speed.setAlignment(Qt.AlignRight)
        right.addWidget(self.lb_speed)
        self.sl_dist.valueChanged.connect(self._dist_changed)
        self.sl_speed.valueChanged.connect(self._speed_changed)
        h.addLayout(right, 1)
        return g

    def _build_joint_fk(self):
        g = QGroupBox("Get Joint, Calculate Forward kinematic")
        v = QVBoxLayout(g)
        grid = QGridLayout()
        self.joint_ed = {}
        self.fk_ed = {}
        for i, jn in enumerate(JOINTS):
            grid.addWidget(_lbl(jn), i, 0)
            e = _le(read_only=False, width=95)
            self.joint_ed[jn] = e
            grid.addWidget(e, i, 1)
            grid.addWidget(QLabel("deg"), i, 2)
            ax = AXES[i]
            grid.addWidget(_lbl(ax), i, 3)
            f = _le(read_only=True, width=95)
            self.fk_ed[ax] = f
            grid.addWidget(f, i, 4)
            grid.addWidget(QLabel(UNIT[ax]), i, 5)
        v.addLayout(grid)
        h = QHBoxLayout()
        self.btn_get_joints = QPushButton("Get Joints")
        self.btn_get_joints.clicked.connect(self._get_joints)
        h.addWidget(self.btn_get_joints)
        self.btn_fk = QPushButton("Calculate FK")
        self.btn_fk.clicked.connect(self._calc_fk)
        h.addWidget(self.btn_fk)
        v.addLayout(h)
        return g

    # ================================================================== kết nối
    def _connect(self):
        if self._connected:
            self._disconnect()
            return
        try:
            port = int(self.ed_port.text().strip())
        except ValueError:
            QMessageBox.warning(self, "PC Client", "Port không hợp lệ")
            return
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.bind(("", 0))
            self._sock.setblocking(False)
        except OSError as e:
            QMessageBox.warning(self, "PC Client", f"Không mở được socket: {e}")
            self._sock = None
            return
        self._pending.clear()
        self._connect_deadline = time.monotonic() + 2.0
        self.lb_msg.setText("Đang kết nối tới máy chủ UDP…")
        self._send(CMD_READ_STATUS, b"", SERVICE_GET, self._on_connected)

    def _disconnect(self):
        self._connected = False
        self.btn_connect.setText("Connect")
        self.lb_robot_status.setText("Stop")
        self.lb_msg.setText("Đã ngắt kết nối.")
        self.ed_ip.setEnabled(True)
        self.ed_port.setEnabled(True)
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None
        self._pending.clear()

    def _on_connected(self, pkt):
        self._connected = True
        self.btn_connect.setText("Disconnect")
        self.ed_ip.setEnabled(False)
        self.ed_port.setEnabled(False)
        self.lb_msg.setText(
            f"Đã kết nối Ethernet ảo {self.ed_ip.text().strip()}:"
            f"{self.ed_port.text().strip()} — HSES 32 byte.")
        self._handle_status(pkt.body[4:])

    # ================================================================== gửi/nhận
    def _send(self, cmd, body, service, callback=None):
        if self._sock is None:
            return False
        rid = self._req_id
        self._req_id = (self._req_id + 1) & 0xFF
        pkt = frame(cmd, body, service=service, req_id=rid)
        try:
            self._sock.sendto(pkt, (self.ed_ip.text().strip(),
                                    int(self.ed_port.text().strip())))
        except (OSError, ValueError) as e:
            self.lb_msg.setText(f"Lỗi gửi UDP: {e}")
            return False
        self._pending[rid] = (time.monotonic() + 2.0, cmd, callback)
        return True

    def _poll(self):
        if self._sock is None:
            return
        while True:
            try:
                data, _addr = self._sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break
            pkt, err = parse(data)
            if pkt is None:
                self.lb_msg.setText(f"Phản hồi sai: {err}")
                continue
            item = self._pending.pop(pkt.req_id, None)
            if item is None:
                continue
            _deadline, _cmd, cb = item
            body = pkt.body
            if len(body) < 4:
                self.lb_msg.setText("Phản hồi thiếu status")
                continue
            code = body[0]
            payload = body[4:]
            if code != 0:
                msg = payload.decode("utf-8", "ignore") or "lỗi không rõ"
                self.lb_msg.setText(f"Robot báo lỗi: {msg}")
                if pkt.cmd == CMD_READ_STATUS:
                    self.lb_robot_status.setText("Alarm")
                continue
            if cb is not None:
                cb(pkt)
        # timeout
        now = time.monotonic()
        for rid, (deadline, cmd, _cb) in list(self._pending.items()):
            if now > deadline:
                self._pending.pop(rid, None)
                if not self._connected:
                    self.lb_msg.setText(
                        "Không kết nối được — kiểm tra máy chủ UDP đã bật chưa "
                        "(tab Bài 4 → Mở cửa sổ PC Client).")
                else:
                    self.lb_msg.setText("Hết thời gian chờ phản hồi robot.")

    def _poll_status(self):
        if self._connected and self._sock is not None and not self._pending:
            self._send(CMD_READ_STATUS, b"", SERVICE_GET, self._on_status)

    # ================================================================== callbacks
    def _on_status(self, pkt):
        self._handle_status(pkt.body[4:])

    def _handle_status(self, data):
        if len(data) < 5:
            return
        servo, mode, alarm, _jidx, ot = data[0], data[1], data[2], data[3], data[4]
        moving = data[5] if len(data) > 5 else 0
        self._servo_on = bool(servo & 1)
        self._tool_on = bool(ot & 1)
        self.btn_servo.setText("Servo Off" if self._servo_on else "Servo On")
        self.btn_tool.setText("Tool Off" if self._tool_on else "Tool On")
        if alarm:
            self.lb_robot_status.setText("Alarm")
            self.lb_robot_status.setStyleSheet("font-weight:700;color:#c81e28;")
        elif not self._servo_on:
            self.lb_robot_status.setText("Servo OFF")
            self.lb_robot_status.setStyleSheet("font-weight:700;color:#8a939f;")
        elif moving:
            self.lb_robot_status.setText("Running")
            self.lb_robot_status.setStyleSheet("font-weight:700;color:#1b57b0;")
        else:
            md = ("TEACH", "PLAY", "REMOTE", "?")[min(3, mode)]
            self.lb_robot_status.setText(f"Stop · {md}")
            self.lb_robot_status.setStyleSheet("font-weight:700;color:#128a4c;")

    def _on_position(self, pkt):
        data = pkt.body[4:]
        if len(data) < 24:
            return
        vals = struct.unpack_from("<6f", data, 0)
        self._last_pos = vals
        for ax, v in zip(AXES, vals):
            self.cur[ax].setText(f"{v:.2f}")

    def _on_joints(self, pkt):
        data = pkt.body[4:]
        if len(data) < 24:
            return
        pulses = struct.unpack_from("<6i", data, 0)
        for i, jn in enumerate(JOINTS):
            deg = pulses[i] / K.PULSE_PER_DEG[i]
            self.joint_ed[jn].setText(f"{deg:.2f}")

    def _after_move(self, pkt):
        self.lb_msg.setText("Lệnh đã được robot nhận — đang chuyển động.")
        QTimer.singleShot(350, self._get_position)
        QTimer.singleShot(350, lambda: self._send(
            CMD_READ_STATUS, b"", SERVICE_GET, self._on_status))

    # ================================================================== nút
    def _get_position(self):
        if not self._require_conn():
            return
        self._send(CMD_READ_POSITION, b"", SERVICE_GET, self._on_position)

    def _get_joints(self):
        if not self._require_conn():
            return
        self._send(CMD_READ_JOINTS, b"", SERVICE_GET, self._on_joints)

    def _go_home(self):
        if not self._require_conn():
            return
        self._send(CMD_HOME, b"", SERVICE_SET, self._after_move)

    def _tool_toggle(self):
        if not self._require_conn():
            return
        want = 0 if self._tool_on else 1
        self._send(CMD_WRITE_OUT, bytes([1, want]), SERVICE_SET,
                   lambda p: self._after_io(want))

    def _after_io(self, want):
        self._tool_on = bool(want)
        self.btn_tool.setText("Tool Off" if self._tool_on else "Tool On")
        self.lb_msg.setText("Đã bật nam châm công cụ (OT#1)."
                            if want else "Đã tắt nam châm công cụ (OT#1).")

    def _servo_toggle(self):
        if not self._require_conn():
            return
        want = 0 if self._servo_on else 1
        self._send(CMD_SERVO, bytes([want]), SERVICE_SET,
                   lambda p: self._after_servo(want))

    def _after_servo(self, want):
        self._servo_on = bool(want)
        self.btn_servo.setText("Servo Off" if self._servo_on else "Servo On")
        if want:
            # Servo OFF trong mô phỏng đưa về TEACH; PC client cần REMOTE để
            # nhận lệnh chuyển động qua Ethernet — bật lại REMOTE ngay.
            self._send(CMD_MODE, b"\x02", SERVICE_SET,
                       lambda p: self.lb_msg.setText("SERVO ON · REMOTE."))
        else:
            self.lb_msg.setText("SERVO OFF.")

    def _set_position(self):
        if not self._require_conn():
            return
        try:
            vals = [float(self.setp[ax].text()) for ax in AXES]
            speed = float(self.ed_speed.text())
        except ValueError:
            QMessageBox.warning(self, "PC Client",
                                "Các ô vị trí/tốc độ phải là số.")
            return
        if self._last_pos is None:
            QMessageBox.information(
                self, "PC Client",
                "Hãy bấm Get Position trước để lấy vị trí hiện tại.")
            return
        cur = list(self._last_pos)
        if self.rb_xyz.isChecked():
            target = [vals[0], vals[1], vals[2], cur[3], cur[4], cur[5]]
        else:
            target = [cur[0], cur[1], cur[2], vals[3], vals[4], vals[5]]
        if self.rb_link_abs.isChecked():
            flags, speed = 0, (speed if speed > 0 else 50.0)
        elif self.rb_line_abs.isChecked():
            flags, speed = 1, (speed if speed > 0 else 100.0)
        else:
            flags, speed = 3, (speed if speed > 0 else 100.0)
            # Line Inc: chỉ gửi delta của nhóm đang chọn
            if self.rb_xyz.isChecked():
                target[3:] = [0.0, 0.0, 0.0]
            else:
                target[:3] = [0.0, 0.0, 0.0]
        body = struct.pack("<6fBBf", *target, flags & 1,
                           (flags >> 1) & 1, speed)
        self._send(CMD_MOVE, body, SERVICE_SET, self._after_move)

    # ------------------------------------------------------------------
    def _step(self, ax, sign):
        d = float(self.sl_dist.value())
        e = self.setp[ax]
        try:
            v = float(e.text()) + sign * d
        except ValueError:
            v = sign * d
        e.setText(f"{v:.1f}")
        self.lb_msg.setText(
            f"Đã {'tăng' if sign > 0 else 'giảm'} {ax} {d:g} "
            f"{'mm' if ax in ('X', 'Y', 'Z') else 'deg'} — bấm Set Position.")

    def _dist_changed(self, v):
        self.lb_dist.setText(f"{v} mm / {v} deg")

    def _speed_changed(self, v):
        self.lb_speed.setText(f"{v} mm/s / {v} deg/s")
        self.ed_speed.setText(str(v))

    def _calc_fk(self):
        try:
            th = [float(self.joint_ed[j].text()) for j in JOINTS]
        except ValueError:
            QMessageBox.warning(self, "PC Client", "J1..J6 phải là số (deg).")
            return
        p, rpy, _R = K.KIN.pose_for(th)
        for ax, v in zip(AXES, list(p) + list(rpy)):
            self.fk_ed[ax].setText(f"{v:.2f}")
        self.lb_msg.setText("Đã tính FK cục bộ từ J1..J6.")

    # ------------------------------------------------------------------
    def _require_conn(self):
        if not self._connected or self._sock is None:
            QMessageBox.information(self, "PC Client",
                                    "Chưa kết nối — bấm Connect trước.")
            return False
        return True

    def closeEvent(self, e):
        self._disconnect()
        self._poll_timer.stop()
        self._status_timer.stop()
        super().closeEvent(e)
