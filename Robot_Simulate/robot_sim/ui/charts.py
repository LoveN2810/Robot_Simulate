# -*- coding: utf-8 -*-
"""
Đồ thị thời gian thực — tự vẽ bằng QPainter (nhẹ, không phụ thuộc QtCharts):
- TimePlot: nhiều dãy dữ liệu (t, giá trị) trượt theo cửa sổ thời gian,
  khung lưới, chú giải màu, nhãn trục, vùng trượt dọc theo con trỏ.
- BitPlot: dải bit digital IO (ON/OFF) xếp chồng theo tín hiệu.
"""
from __future__ import annotations

import collections
import time

from PySide6.QtCore import Qt, QRectF
from PySide6.QtGui import QPainter, QColor, QPen, QFont, QPainterPath
from PySide6.QtWidgets import QWidget

BG = QColor(255, 255, 255)
GRID = QColor(222, 228, 236)
TXT = QColor(70, 84, 108)


class Series:
    __slots__ = ("name", "color", "t", "y")

    def __init__(self, name, color):
        self.name = name
        self.color = color
        self.t = collections.deque(maxlen=6000)
        self.y = collections.deque(maxlen=6000)

    def append(self, t, v):
        self.t.append(t)
        self.y.append(v)

    def clear(self):
        self.t.clear()
        self.y.clear()


class TimePlot(QWidget):
    """Dòng thời gian trượt — appetite mọi Everything kiểu số (khớp, TCP, trục…)."""

    def __init__(self, window_s=25.0, ylab="", parent=None):
        super().__init__(parent)
        self.series = []
        self.window_s = window_s
        self.ylab = ylab
        self.fy = None            # (lo, hi) cố định hoặc None = tự scale
        self.last_t = 0.0
        self.setMinimumHeight(120)
        f = QFont("Segoe UI", 7)
        f.setBold(False)
        self.font_s = f
        self.font_ylabel = QFont("Segoe UI", 7)

    def add_series(self, name, color) -> Series:
        s = Series(name, color)
        self.series.append(s)
        return s

    def set_range(self, lo, hi):
        self.fy = (lo, hi)

    def clear_all(self):
        for s in self.series:
            s.clear()
        self.update()

    # ------------------------------------------------------------ feed data
    def push(self, t, values):
        """values: list theo thứ tự các series đã khai báo."""
        for s, v in zip(self.series, values):
            s.append(t, v)
        self.last_t = t
        self.update()

    # ------------------------------------------------------------ vẽ
    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), BG)
        W, H = self.width(), self.height()
        ml, mr, mt, mb = 40, 8, 6, 14
        plot = QRectF(ml, mt, W - ml - mr, H - mt - mb)
        if plot.width() < 12 or plot.height() < 12:
            return
        t1 = self.last_t
        t0 = t1 - self.window_s
        # độ cao y
        lo_ = hi_ = None
        if self.fy:
            lo_, hi_ = self.fy
        else:
            vals = [y for s in self.series for y in s.y] or [0]
            lo_, hi_ = min(vals), max(vals)
            if hi_ - lo_ < 1e-6:
                hi_ = lo_ + 1.0
            pad = (hi_ - lo_) * 0.12
            lo_, hi_ = lo_ - pad, hi_ + pad
        # đường lưới theo thời gian
        p.setPen(QPen(GRID, 1))
        for i in range(6):
            yy = mt + plot.height() * i / 5
            p.drawLine(int(ml), int(yy), int(W - mr), int(yy))
        span = max(0.5, t1 - t0)
        for i in range(6):
            xx = ml + plot.width() * i / 5
            p.drawLine(int(xx), int(mt), int(xx), int(mt + plot.height()))
        # nhãn y
        p.setPen(TXT)
        p.setFont(self.font_ylabel)
        for i in range(5):
            v = hi_ - (hi_ - lo_) * i / 4
            yy = mt + plot.height() * i / 4
            p.drawText(0, int(yy + 4), ml - 3, 12,
                       Qt.AlignmentFlag.AlignRight,
                       f"{v:.0f}" if abs(v) >= 10 else f"{v:.1f}")
        # các dãy
        step_y = plot.height() / max(1e-9, (hi_ - lo_))
        for s in self.series:
            if not s.t:
                continue
            path = QPainterPath()
            started = False
            for tt, yy in zip(s.t, s.y):
                if tt < t0:
                    continue
                xx = ml + (tt - t0) / span * plot.width()
                yv = mt + (hi_ - yy) * step_y
                if not started:
                    path.moveTo(xx, yv)
                    started = True
                else:
                    path.lineTo(xx, yv)
            p.setPen(QPen(s.color, 1.4))
            p.drawPath(path)
        # chú giải
        p.setFont(self.font_s)
        x = ml + 2
        for s in self.series:
            p.setPen(s.color)
            w = p.fontMetrics().horizontalAdvance(s.name) + 10
            p.drawText(int(x), int(mt + 2), w, 11, 0, s.name)
            x += w
        if self.ylab:
            p.setPen(TXT)
            p.drawText(int(W - mr - 64), int(mt + 2), 62, 11,
                       Qt.AlignmentFlag.AlignRight, self.ylab)
        # dòng thời gian tương đối
        p.drawText(int(ml + 2), int(H - 12), W - ml - mr - 4, 11, 0,
                   f"t = −{span:.0f}s … 0s (cuối)")


class BitPlot(QWidget):
    """Dải bit digital: mỗi tín hiệu một hàng, ON = băng đầy màu."""

    def __init__(self, labels, colors, parent=None, window_s=25.0):
        super().__init__(parent)
        self.labels = labels
        self.colors = [c if isinstance(c, QColor) else QColor(*c)
                       for c in colors]
        self.bits = [collections.deque(maxlen=4000) for _ in labels]
        self.times = [collections.deque(maxlen=4000) for _ in labels]
        self.window_s = window_s
        self.last_t = 0.0
        self.setMinimumHeight(
            min(190, 18 * len(labels) + 24))

    def push(self, t, values):
        for q, tq, v in zip(self.bits, self.times, values):
            v = 1 if v else 0
            if not q or q[-1] != v:
                q.append(v)
                tq.append(t)
        self.last_t = t
        self.update()

    def clear_all(self):
        for q in self.bits + self.times:
            q.clear()
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), BG)
        W, H = self.width(), self.height()
        ml, mr, mt, mb = 108, 6, 4, 12
        plot = QRectF(ml, mt, W - ml - mr, H - mt - mb)
        t1 = self.last_t
        t0 = t1 - self.window_s
        span = max(0.5, t1 - t0)
        p.setFont(QFont("Segoe UI", 7))
        fm = p.fontMetrics()
        rowh = plot.height() / len(self.labels)
        for i, lab in enumerate(self.labels):
            yy = mt + rowh * i
            p.setPen(TXT)
            if fm.horizontalAdvance(lab) > ml - 8:
                lab = fm.elidedText(lab, Qt.TextElideMode.ElideMiddle,
                                    ml - 8)
            p.drawText(QRectF(0, yy, ml - 4, rowh),
                       Qt.AlignmentFlag.AlignVCenter
                       | Qt.AlignmentFlag.AlignRight, lab)
            p.setPen(QPen(GRID, 1))
            p.drawLine(int(ml), int(yy + rowh), int(W - mr), int(yy + rowh))
            # trạng thái tại thời điểm t0 và các chuyển đổi trong cửa sổ
            q, tq = self.bits[i], self.times[i]
            state = 0
            j0 = len(tq)
            for j in range(len(tq)):
                if tq[j] <= t0:
                    state = q[j]
                    j0 = j + 1
                else:
                    break
            color = self.colors[i]
            x_prev = ml
            for j in range(j0, len(tq)):
                xx = ml + (tq[j] - t0) / span * plot.width()
                if q[j] != state:
                    if state:
                        p.fillRect(QRectF(x_prev, yy + 2, xx - x_prev, rowh - 4),
                                   color)
                    x_prev, state = xx, q[j]
            if state:
                p.fillRect(QRectF(x_prev, yy + 2, ml + plot.width() - x_prev,
                                  rowh - 4), color)
        # lưới t
        p.setPen(QPen(GRID, 1))
        for i in range(6):
            xx = ml + plot.width() * i / 5
            p.drawLine(int(xx), int(mt), int(xx), int(mt + plot.height()))


def lab_colors(n):
    pal = [(0.36, 0.66, 0.99), (0.98, 0.61, 0.13), (0.38, 0.80, 0.35),
           (0.92, 0.29, 0.33), (0.68, 0.42, 0.94), (0.22, 0.80, 0.80),
           (0.98, 0.85, 0.25), (0.60, 0.70, 0.80)]
    out = []
    for i in range(n):
        c = pal[i % len(pal)]
        a = 0.92 - 0.16 * (i // len(pal))
        out.append(QColor(int(c[0] * 255), int(c[1] * 255), int(c[2] * 255),
                          int(a * 255)))
    return out
