# -*- coding: utf-8 -*-
"""
Nhật ký số liệu (ring buffer + CSV) cho mọi hoạt động của robot/cell:
góc khớp (6), vị trí TCP (x,y,z), trạng thái I/O, sự kiện.
Biểu đồ UI đọc trực tiếp qua `series_*`.
"""
from __future__ import annotations

import csv

MAX_POINTS = 4000          # ~2 phút ở 30 Hz


class DataLogger:
    def __init__(self, sample_hz: float = 30.0):
        self.hz = sample_hz
        self.samples = 0
        self.t0 = None
        self._buf = {
            "t": deque0(),            # giây
            "joints": deque0(),       # deg, tuple 6
            "tcp": deque0(),          # (x, y, z) mm
            "servo": deque0(),
            "magnet": deque0(),
            "events": deque0(),       # (t, tên, chi tiết)
        }

    # --------------------------------------------------------------- tick
    def tick(self, t: float, joints, tcp, servo: bool, magnet: bool):
        if self.t0 is None:
            self.t0 = t
        b = self._buf
        b["t"].append(t - self.t0)
        b["joints"].append(tuple(float(x) for x in joints))
        b["tcp"].append(tuple(float(x) for x in tcp))
        b["servo"].append(1 if servo else 0)
        b["magnet"].append(1 if magnet else 0)
        self.samples += 1

    def event(self, t: float, name: str, detail: str = ""):
        if self.t0 is None:
            self.t0 = t
        self._buf["events"].append((t - self.t0, name, detail))

    # --------------------------------------------------------------- đọc
    def series_time(self):
        return list(self._buf["t"])

    def series_joints(self, ax: int):
        return [j[ax] for j in self._buf["joints"]]

    def series_tcp(self, ax: int):
        return [p[ax] for p in self._buf["tcp"]]

    def series_speed(self, ax: int):
        """Vận tốc khớp (deg/s) — đạo hàm rời rạc cho biểu đồ."""
        t = list(self._buf["t"])
        j = [x[ax] for x in self._buf["joints"]]
        if len(t) < 2:
            return []
        return [(j[i + 1] - j[i]) / (t[i + 1] - t[i])
                if t[i + 1] - t[i] > 1e-9 else 0.0
                for i in range(len(t) - 1)]

    def events(self):
        return list(self._buf["events"])

    def clear(self):
        self.t0 = None
        self.samples = 0
        for d in self._buf.values():
            d.clear()

    # --------------------------------------------------------------- CSV
    def export_csv(self, path: str):
        t = list(self._buf["t"])
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            hdr = ["t_s"] + ["S", "L", "U", "R", "B", "T"] + ["x", "y", "z"] \
                  + ["servo", "magnet"]
            w.writerow(hdr)
            for i in range(len(t)):
                w.writerow([f"{t[i]:.3f}"]
                           + [f"{v:.3f}" for v in self._buf["joints"][i]]
                           + [f"{v:.2f}" for v in self._buf["tcp"][i]]
                           + [self._buf["servo"][i], self._buf["magnet"][i]])

    def export_events_csv(self, path: str):
        with open(path, "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "su_kien", "chi_tiet"])
            for row in self._buf["events"]:
                w.writerow([f"{row[0]:.3f}", row[1], row[2]])


class deque0(list):
    """List xoay vòng tối đa MAX_POINTS (gọn, không cần deque maxlen)"""
    def append(self, x):
        super().append(x)
        if len(self) > MAX_POINTS:
            del self[0:len(self) - MAX_POINTS]
