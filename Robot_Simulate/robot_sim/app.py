# -*- coding: utf-8 -*-
"""
Điểm khởi động: python Robot_Simulate.py [--selftest] [--selftest-gl]

--selftest    : chạy headless (offscreen), mô phỏng nhanh, chụp ảnh các tab
                vào %TEMP%\\opencode\\ui_shots — kiểm thử tự động.
--selftest-gl : như trên nhưng dùng GL thật (cửa sổ lóe lên vài giây) để
                xác nhận đường 3D OpenGL hoạt động trên máy thật.
"""
from __future__ import annotations

import os
import sys


LIGHT_QSS = """
QWidget { background:#ffffff; color:#1b2430; font-size:12px; }
QGroupBox { border:1px solid #d4dbe4; border-radius:6px; margin-top:8px;
            padding:6px 4px 4px 4px; font-weight:600; color:#42506b; }
QGroupBox::title { subcontrol-origin: margin; left:8px; padding:0 3px; }
QLineEdit, QPlainTextEdit, QSpinBox, QDoubleSpinBox, QComboBox, QTableWidget {
    background:#ffffff; border:1px solid #d4dbe4; border-radius:4px;
    selection-background-color:#2b5c8a; }
QPushButton { background:#f2f5f9; border:1px solid #cfd8e3; border-radius:5px;
              padding:4px 10px; }
QPushButton:hover { background:#e3ebf5; }
QPushButton:pressed { background:#d2e1f3; }
QTabWidget::pane { border:1px solid #d4dbe4; }
QTabBar::tab { background:#eef2f7; padding:6px 10px; border:1px solid #d4dbe4;
               border-bottom:none; border-top-left-radius:5px;
               border-top-right-radius:5px; }
QTabBar::tab:selected { background:#ffffff; color:#1b57b0; font-weight:700; }
QListWidget { background:#ffffff; border:1px solid #d4dbe4; }
QHeaderView::section { background:#eef2f7; color:#42506b;
                       border:1px solid #d4dbe4; padding:2px; }
QSlider::groove:horizontal { height:5px; background:#d4dbe4; border-radius:2px; }
QSlider::handle:horizontal { width:14px; background:#1b57b0; border-radius:7px; }
QStatusBar { background:#f2f5f9; color:#42506b; }
QMenuBar { background:#ffffff; }
QMenuBar::item:selected { background:#dfe8f4; }
QMenu { background:#ffffff; border:1px solid #d4dbe4; }
QMenu::item:selected { background:#dfe8f4; }
QSplitter::handle { background:#d4dbe4; width:2px; }
QCheckBox::indicator, QComboBox::drop-down { width:14px; }
QScrollBar:vertical { background:#f2f5f9; width:10px; }
QScrollBar::handle:vertical { background:#c3ccd8; border-radius:5px; }
"""


def _apply_theme(app):
    from PySide6.QtGui import QFont
    app.setStyle("Fusion")
    app.setFont(QFont("Segoe UI", 9))
    app.setStyleSheet(LIGHT_QSS)


def _run_selftest(use_offscreen: bool) -> int:
    if use_offscreen:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        os.environ.setdefault("QT_ENABLE_HIGHDPI_SCALING", "0")
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication, QTabWidget
    from robot_sim.ui.main_window import MainWindow

    app = QApplication(sys.argv)
    _apply_theme(app)
    w = MainWindow()
    w.show()
    outdir = os.path.join(os.environ.get("TEMP", "."), "opencode", "ui_shots")
    os.makedirs(outdir, exist_ok=True)
    results = []

    def shot(tag):
        path = os.path.join(outdir, tag + ".png")
        w.grab().save(path)
        results.append(path)

    def fast_forward():
        for _ in range(150):
            w._tick()

    steps = [0]

    def do():
        i = steps[0]
        try:
            if i == 0:
                fast_forward()
                shot("1_bai1_pendant")
            elif i == 1:
                w.tabs.setCurrentIndex(1)
                shot("2_bai2_mc")
            elif i == 2:
                sub = w.tabs.widget(1).findChild(QTabWidget)
                if sub is not None:
                    sub.setCurrentIndex(1)
                w._tick()
                shot("2b_bai2_teach")
            elif i == 3:
                w.tabs.setCurrentIndex(2)
                shot("3_bai3_axes")
            elif i == 4:
                w.tabs.setCurrentIndex(3)
                shot("4_bai4_yerc")
            elif i == 5:
                w.tabs.setCurrentIndex(0)
                shot("5_monitor")
            elif i == 6:
                app.quit()
        except Exception:
            import traceback
            traceback.print_exc()
        finally:
            steps[0] = i + 1

    t = QTimer()
    t.setInterval(150)
    t.timeout.connect(do)
    t.start()
    app.exec()
    print("[selftest] ảnh:", "; ".join(results))
    return 0 if results else 3


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    if "--selftest" in sys.argv:
        return _run_selftest(use_offscreen=True)
    if "--selftest-gl" in sys.argv:
        return _run_selftest(use_offscreen=False)
    from PySide6.QtWidgets import QApplication
    from robot_sim.ui.main_window import MainWindow

    app = QApplication(sys.argv)
    _apply_theme(app)
    app.setApplicationName("Mô phỏng trạm robot MotoMINI — HCMUT")
    w = MainWindow()
    w.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
