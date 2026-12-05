# -*- coding: utf-8 -*-
"""Điểm khởi động mô phỏng trạm robot MotoMINI — HCMUT (Phase 1).

Chạy:  python Robot_Simulate.py            (giao diện đầy đủ)
       python Robot_Simulate.py --selftest (kiểm thử headless + chụp ảnh)
"""
import sys

from robot_sim.app import main

if __name__ == "__main__":
    sys.exit(main())
