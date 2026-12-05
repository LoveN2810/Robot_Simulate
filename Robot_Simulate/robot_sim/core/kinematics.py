# -*- coding: utf-8 -*-
"""
Động học robot MotoMINI (Yaskawa) — 6 khớp xoay, bán kính làm việc 350 mm.
Tham chiếu: [1] MotoMINI Instructions 2018; tài liệu thí nghiệm Kỹ thuật Robot HCMUT (2021).

Quy ước:
- Hàm nội bộ dùng RADIANS; API công khai nhận/trả DEGREES.
- Trục S (đế) xoay quanh Z_world (Z hướng lên), S+ = ngược chiều kim đồng hồ nhìn từ trên.
- L, U, B: pitch quanh trục Y_hàng khớp.
- R, T: roll quanh trục Z_hàng khớp.
- Pose zero CONTROLLER (S=L=U=R=B=T=0) — đúng Hình 5-3 HW1484782:
  cánh tay dưới thẳng đứng, cánh tay trên nằm ngang (U=0 vuông góc),
  trục công cụ chúc thẳng xuống (B=0).
Đơn vị khoảng cách: mm.
"""
from __future__ import annotations

import math
import numpy as np

try:
    from scipy.optimize import least_squares as _LSQ
    _HAVE_SCIPY = True
except Exception:  # pragma: no cover
    _HAVE_SCIPY = False

# ------------------------------------------------------------------ thông số
# Tầm chuyển động khớp (deg) — ĐÚNG datasheet MotoMINI (Yaskawa, HW1484782):
# S ±170, L −85..+90, U −50..+90, R ±140, B −30..+210, T ±360.
# Đây là giá trị hiển thị trên YRC1000micro (góc "controller").
J_LIMITS = [
    (-170.0, 170.0),   # S
    (-85.0, 90.0),     # L
    (-50.0, 90.0),     # U
    (-140.0, 140.0),   # R
    (-30.0, 210.0),    # B
    (-360.0, 360.0),   # T
]
J_LO = np.radians([l for l, _ in J_LIMITS])
J_HI = np.radians([h for _, h in J_LIMITS])
J_NAMES = ["S", "L", "U", "R", "B", "T"]

# Góc bù trục U: ở controller U=0, cánh tay trên VUÔNG GÓC với cánh tay dưới
# (Fig. 5-3(3) — upper arm nằm ngang khi U=0). Mô hình FK dùng góc gập φ
# (0° = hai cánh tay thẳng hàng) nên:  φ = 90° − U_ctrl.
U_OFFSET_DEG = 90.0
FOLD_LO = np.radians(U_OFFSET_DEG - J_LIMITS[2][1])   # 0°  (U_ctrl = +90)
FOLD_HI = np.radians(U_OFFSET_DEG - J_LIMITS[2][0])   # 140° (U_ctrl = −50)

# Góc bù trục B: ở controller B=0, trục công cụ hướng THẲNG XUỐNG
# (Fig. 5-3(5): 0° ↓, +210° quay ngược chiều kim đồng hồ: ↓→+X→↑→−X,
# −30° quay theo chiều kim đồng hồ). Mô hình FK coi B=0 là công cụ nằm dọc
# cánh tay trên nên:  β = 90° − B_ctrl  (β là pitch thêm của cổ tay).
B_OFFSET_DEG = 90.0

# Vận tốc tối đa khớp (deg/s) — datasheet MotoMINI
J_MAX_SPEED = [315.0, 315.0, 420.0, 600.0, 600.0, 600.0]

# Tư thế showcase/khởi động — giữ NGUYÊN dáng vật lý cũ (φ_U = 80°, β_B = 60°):
# U_ctrl = 90 − 80 = 10°;  B_ctrl = 90 − 60 = 30°. TCP như cũ.
SHOWCASE_JOINTS = (-45.0, 40.0, 10.0, -30.0, 30.0, 0.0)

# Tỷ lệ xung/độ (Bài 4, mục 3.3): S 34816/30, L 102400/90, U 51200/90, R,B,T 10204/30
PULSE_PER_DEG = [
    34816.0 / 30.0,   # S
    102400.0 / 90.0,  # L
    51200.0 / 90.0,   # U
    10204.0 / 30.0,   # R
    10204.0 / 30.0,   # B
    10204.0 / 30.0,   # T
]

# Cấu trúc hình học (mm) — ĐÚNG URDF công bố của Yaskawa/ROS-Industrial
# (motoman_motomini_support, noetic-devel) + bản vẽ HW1484782:
#   base → S: 103; S → L: 20 tới trước; L-arm: 165; U-arm: 165;
#   R/B/T ĐỒNG TÂM tại cổ tay; mặt bích cách tâm cổ tay 40 mm.
#   Tầm với P-point: 20 + 165 + 165 = 350 mm  ✔ datasheet
#   Vật liệu: 7 kg, IP30, sàn/trần/tường/nghiêng, YRC1000micro, 0.5 kVA.
D_BASE_Z = 103.0            # mặt gắn → trục S/L (cao 103)
D_SHOULDER_OFFSET = 20.0    # dịch trục L khỏi trục S (về phía trước)
D_L_ARM = 165.0             # trục L → trục U (cánh tay dưới)
D_U_ARM = 165.0             # trục U → tâm cổ tay R/B/T (cánh tay trên)
D_WRIST_R = 0.0             # R, B, T đồng tâm tại cổ tay
D_WRIST_B = 0.0             # (không còn đoạn B→T rời)
D_TOOL = 65.0               # tâm cổ tay → mặt nam châm = 40 flange + 25 tool
D_FLANGE = 40.0             # tâm cổ tay → mặt bích (URDF tool0)
D_WRIST_TO_TOOL = D_TOOL    # 65 mm (tâm cổ tay → TCP theo trục công cụ)
REACH = 350.0

AXES_COLORS = [
    (0.10, 0.55, 0.95), (0.95, 0.55, 0.10), (0.20, 0.75, 0.35),
    (0.90, 0.20, 0.25), (0.65, 0.35, 0.90), (0.15, 0.80, 0.80),
]


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def mat_to_rpy(R: np.ndarray):
    """Ma trận quay → (Rx, Ry, Rz) deg, thứ tự áp dụng Z→Y→X (yaw-pitch-roll)."""
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    if sy < 1e-6:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    else:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    return (math.degrees(rx), math.degrees(ry), math.degrees(rz))


def rpy_to_mat(rx: float, ry: float, rz: float) -> np.ndarray:
    """(Rx, Ry, Rz) deg — R = Rz·Ry·Rx."""
    A = math.radians(rx); B = math.radians(ry); C = math.radians(rz)
    return rot_z(C) @ rot_y(B) @ rot_x(A)


class MotoMINIKinematics:
    """FK/IK/Jacobian cho MotoMINI. NỘI BỘ radians — API nhận DEGREES."""

    def __init__(self, tool_len: float = D_TOOL):
        self.tool_len = tool_len

    # ------------------------------------------------------------ FK (rad)
    def fk_rad(self, theta_rad, want_frames: bool = True):
        """FK. Trả về (p_tcp, R_tcp, frames). frames: [(origin, axis, zdir)] x6.

        theta_rad là góc CONTROLLER (radian); U và B được đổi sang góc nội bộ
        (φ = 90°−U, β = B−90°) trước khi tính chuỗi động học.
        """
        s, l, u_c, r, b_c, t = theta_rad
        u = math.radians(U_OFFSET_DEG) - u_c
        b = math.radians(B_OFFSET_DEG) - b_c
        ez = np.array([0.0, 0.0, 1.0]); ey = np.array([0.0, 1.0, 0.0])
        frames = []

        origins = np.array([0.0, 0.0, 0.0])
        frames.append((origins.copy(), ez.copy(), ez.copy()))
        Rs = rot_z(s)

        pL = Rs @ np.array([D_SHOULDER_OFFSET, 0.0, D_BASE_Z])
        aL = Rs @ ey
        Rl = Rs @ rot_y(l)
        zl = Rl @ ez
        frames.append((pL.copy(), aL, zl))

        pU = pL + zl * D_L_ARM
        aU = Rl @ ey
        Ru = Rl @ rot_y(u)
        zu = Ru @ ez
        frames.append((pU.copy(), aU, zu))

        pR = pU + zu * D_U_ARM
        aR = zu
        Rr = Ru @ rot_z(r)
        zR = Rr @ ez
        frames.append((pR.copy(), aR, zR))

        pB = pR + zR * D_WRIST_R
        aB = Rr @ ey
        Rb = Rr @ rot_y(b)
        zB = Rb @ ez
        frames.append((pB.copy(), aB, zB))

        pT = pB + zB * D_WRIST_B
        aT = zB
        Rt = Rb @ rot_z(t)
        zT = Rt @ ez
        frames.append((pT.copy(), aT, zT))

        p_tcp = pT + zT * self.tool_len
        return p_tcp, Rt, frames

    # ------------------------------------------------------------ API deg
    def fk(self, theta_deg, want_frames: bool = True):
        """FK. want_frames=False → chỉ trả về (p_tcp, R)."""
        th = np.radians(np.asarray(theta_deg, dtype=float))
        result = self.fk_rad(th, True)
        return (result[0], result[1]) if not want_frames else result

    def pose_for(self, theta_deg):
        p, R = self.fk(theta_deg, False)
        return p, mat_to_rpy(R), R

    def jacobian_rad(self, theta_rad) -> np.ndarray:
        """Jacobian theo góc CONTROLLER (radian). Cột U đổi dấu vì φ=90°−U."""
        p_tcp, _R, fr = self.fk_rad(theta_rad, True)
        J = np.zeros((6, 6))
        for i, (oi, ai, _z) in enumerate(fr):
            J[:3, i] = np.cross(ai, p_tcp - oi)
            J[3:, i] = ai
        J[:, 2] *= -1.0
        return J

    # --------------------------------------------------------------------------
    #                    IK  — analytic-planar seed + numeric refinement
    # --------------------------------------------------------------------------
    L1 = D_L_ARM
    L2 = D_U_ARM + D_WRIST_R          # "đoạn 2" tới trục B
    L3 = D_WRIST_B + D_TOOL           # "đoạn 3" — B → TCP theo trục công cụ

    def ik_full(self, target_pos, target_R, theta_seed_deg):
        """IK 6-DOF: vị trí + hướng đầy đủ. Trả về (theta_deg, ok)."""
        seeds = self._analytic_seeds(target_pos, target_R, theta_seed_deg)

        def residual(th):
            p, R = self.fk_rad(th, False)[0:2]
            return np.concatenate([(target_pos - p) * 0.03,
                                   self._rvec(target_R @ R.T) * 6.0])

        def jac(th):
            J = self.jacobian_rad(th)
            return np.vstack([-J[:3, :] * 0.03, -J[3:, :] * 6.0])

        def solve(st, max_nfev=160):
            if not _HAVE_SCIPY:
                return self._dls_cost(residual, st)
            try:
                rx = _LSQ(residual, st, jac=jac, bounds=(J_LO, J_HI), method="trf",
                          xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=max_nfev)
                return rx.cost, np.clip(np.array(rx.x, float), J_LO, J_HI)
            except Exception:
                return None

        def ok_enough(th):
            p, R = self.fk_rad(th, False)[0:2]
            return (np.linalg.norm(target_pos - p) < 0.35
                    and np.degrees(np.linalg.norm(self._rvec(target_R @ R.T))) < 0.7)

        cands = []
        for x0 in seeds:
            r = solve(x0)
            if r is None:
                continue
            c, cand = r
            cands.append((c, np.array(cand, float)))
            if ok_enough(cands[-1][1]):
                break

        # chọn ứng viên tốt nhất; tinh riêng cổ tay nếu chưa đạt
        cands.sort(key=lambda t: t[0])
        best, best_cost, good = None, 1e18, False
        for c, cand in cands[:5]:
            if c < best_cost:
                best = np.array(cand, float)
                best_cost = c
            if ok_enough(best):
                good = True
                break
        if not good and cands and _HAVE_SCIPY and cands[0][0] > 2e-3:
            # ---- giai đoạn 2: (S,L,U) đã chính xác — dcc riêng cổ tay (R,B,T) ----
            c0, x0 = cands[0]
            st = np.array(x0, float)
            for r0 in (0.0, 1.4708, -1.4708, 2.79, -2.79):
                st[3] = min(max(r0, J_LO[3] + 1e-6), J_HI[3] - 1e-6)

                def res_w(zs, _st=st.copy()):
                    thw = _st.copy(); thw[3:6] = zs
                    return residual(thw)[3:]

                def jac_w(zs, _st=st.copy()):
                    jw = self.jacobian_rad(np.concatenate([_st[:3], zs]))
                    return -jw[3:, 3:6]

                try:
                    rxw = _LSQ(res_w, st[3:6], jac=jac_w,
                               bounds=(J_LO[3:6], J_HI[3:6]), method="trf",
                               xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=90)
                except Exception:
                    continue
                st2 = st.copy()
                st2[3:6] = np.clip(np.array(rxw.x, float), J_LO[3:6], J_HI[3:6])
                c2, cand2 = solve(st2)
                if c2 is not None and c2 < best_cost:
                    best = np.array(cand2, float)
                    best_cost = c2
                if best is not None and ok_enough(best):
                    break
        th = np.array(best if best is not None else seeds[0], float)
        p, R = self.fk_rad(th, False)[0:2]
        ok = (np.linalg.norm(target_pos - p) < 1.0
              and np.degrees(np.linalg.norm(self._rvec(target_R @ R.T))) < 2.0)
        return np.degrees(th), ok

    def ik_pointing(self, target_pos, z_dir_world, theta_seed_deg):
        """IK 5-DOF: đặt TCP + hướng trục Z công cụ (bỏ qua roll công cụ).
        Phù hợp gắp/thả bằng nam châm. Trả về (theta_deg, ok)."""
        target_pos = np.asarray(target_pos, dtype=float)
        zd = np.asarray(z_dir_world, dtype=float)
        n = float(np.linalg.norm(zd))
        if n < 1e-9:
            return np.array(theta_seed_deg, float), False
        zd = zd / n
        RD = np.stack([np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), zd], axis=1)

        seeds = self._analytic_seeds(target_pos, RD, theta_seed_deg, pointing_only=True)

        def residual(th):
            p, R = self.fk_rad(th, False)[0:2]
            z_axis = R[2, :]
            return np.concatenate([(target_pos - p) * 0.03,
                                   np.cross(z_axis, zd) * 8.0])

        def jac(th):
            J = self.jacobian_rad(th)
            z_axis = self.fk_rad(th, False)[1][2, :]
            dcr = np.stack([np.cross(np.cross(J[3:, i], z_axis), zd) for i in range(6)],
                           axis=1)
            return np.vstack([-J[:3, :] * 0.03, dcr * 8.0])

        best = None; best_cost = 1e18
        for x0 in seeds:
            if _HAVE_SCIPY:
                try:
                    res_x = _LSQ(residual, x0, jac=jac, bounds=(J_LO, J_HI), method="trf",
                                 xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=160)
                    c = res_x.cost
                except Exception:
                    continue
            else:
                continue
            if c < best_cost:
                best = np.clip(np.array(res_x.x, float), J_LO - 1e-12, J_HI + 1e-12)
                best_cost = c
            if best_cost < 1e-4:
                break
        if best is None:
            best = seeds[0]
        p, R = self.fk_rad(best, False)[0:2]
        ok = (np.linalg.norm(target_pos - p) < 1.0
              and np.degrees(np.linalg.norm(np.cross(R[2, :], zd))) < 2.0)
        return np.degrees(best), ok

    # ---------------------------------------------------------- seeds
    def _analytic_seeds(self, target_pos, target_R, theta_seed_deg,
                        pointing_only: bool = False):
        """Seed PHÂN TÍCH CHÍNH XÁC theo nấc:
        - C = TCP − 85·zd  (tâm khớp B — chính xác theo zd mục tiêu).
        - S chính xác có hiệu chỉnh offset vai 25 mm: S = ψ ± acos(25/ρ).
        - Giải 2-link (172/153) chính xác cho (L, U), 2 dấu khuỷu.
        - B = pitch(zd) − (L+U) (các bọc ±360°); R = T = 0 → numeric tinh chỉnh.
        """
        tp = np.asarray(target_pos, float)
        R_m = np.asarray(target_R, float)
        zd = np.array(R_m[:, 2], float)          # trục z KHUÔN CÔNG CỤ trong tọa độ thế giới (cột)
        nz = float(np.linalg.norm(zd))
        zd = zd / nz if nz > 1e-9 else np.array([0.0, 0.0, 1.0])
        C = tp - D_WRIST_TO_TOOL * zd            # tâm khớp B

        us = np.clip(np.radians(np.asarray(theta_seed_deg, float)),
                     J_LO + 1e-6, J_HI - 1e-6)
        rho = math.hypot(float(C[0]), float(C[1]))
        if rho < D_SHOULDER_OFFSET + 0.5:
            # cổ tay gần trùng trục S — chỉ dùng seed người dùng
            return [us]
        psi = math.atan2(float(C[1]), float(C[0]))

        out = []
        seen = set()
        for S in (psi, psi + math.pi):        # nhánh "thẳng" và nhánh gập ra sau
            S = (S + math.pi) % (2 * math.pi) - math.pi
            if abs(S) > math.radians(170) + 1e-6:
                continue
            u_vec = np.array([math.cos(S), math.sin(S), 0.0])   # x̂ vai (radial)
            # C nằm trong mặt phẳng vai → C·x̂_L trừ phần gắn tại pL (25 mm)
            qv = float(np.dot(C, u_vec)) - D_SHOULDER_OFFSET
            qz = float(C[2]) - D_BASE_Z
            r = math.hypot(qv, qz)
            if r > (self.L1 + self.L2) * 0.9995 or r < abs(self.L1 - self.L2) * 1.0005:
                continue
            cc = (r * r - self.L1 * self.L1 - self.L2 * self.L2) \
                / (2.0 * self.L1 * self.L2)
            cc = max(-1.0, min(1.0, cc))
            m_pitch = math.atan2(float(np.dot(zd, u_vec)), float(zd[2]))
            for es in (1.0, -1.0):
                ub = es * math.acos(cc)
                l = (math.atan2(qv, qz)
                     - math.atan2(self.L2 * math.sin(ub),
                                  self.L1 + self.L2 * math.cos(ub)))
                b_raw = m_pitch - l - ub
                for k in (0.0, 2 * math.pi, -2 * math.pi):
                    b = b_raw + k                      # β nội bộ
                    # đổi sang góc controller: U = 90°−φ, B = 90°−β
                    u_ctrl = math.radians(U_OFFSET_DEG) - ub
                    b_ctrl = math.radians(B_OFFSET_DEG) - b
                    if (b_ctrl < J_LO[4] + 1e-6
                            or b_ctrl > J_HI[4] - 1e-6):
                        continue
                    th = np.array([S, l, u_ctrl, 0.0, b_ctrl, 0.0])
                    th = np.clip(th, J_LO + 1e-6, J_HI - 1e-6)
                    key = tuple(round(float(x), 2) for x in np.degrees(th))
                    if key not in seen:
                        seen.add(key)
                        out.append(th)
        out.append(us)
        return out

    @staticmethod
    def _dls_cost(residual, x0, iters=200):
        """DLS dự phòng khi không có scipy (chất lượng chấp nhận được)."""
        th = np.array(x0, float)
        h = 1e-6
        e_last = None
        for _ in range(iters):
            f = residual(th)
            if e_last is not None and np.linalg.norm(f) > 1e9:
                break
            J = np.zeros((6, 6))
            for i in range(6):
                tp = th.copy(); tp[i] += h
                tm = th.copy(); tm[i] -= h
                J[:, i] = (residual(tp) - residual(tm)) / (2 * h)
            dq = J.T @ np.linalg.solve(J @ J.T + 0.02 * np.eye(6), f)
            th = np.clip(th + np.clip(dq, -0.05, 0.05), J_LO, J_HI)
            e_last = f
            if np.linalg.norm(f) < 1e-6:
                break
        return float(np.dot(f, f)), th

    # -------------------------------------------------------------- log
    @staticmethod
    def _rvec(Re: np.ndarray) -> np.ndarray:
        """log map của ma trận quay (rad)."""
        c = (np.trace(Re) - 1.0) / 2.0
        c = max(-1.0, min(1.0, c))
        ang = math.acos(c)
        if ang < 1e-9:
            return np.zeros(3)
        if abs(math.pi - ang) < 1e-3:
            A = (Re + np.eye(3)) * 0.5
            axis = np.sqrt(np.maximum(np.diag(A), 0.0))
            k = int(np.argmax(axis))
            axis = np.eye(3)[k] if axis[k] < 1e-6 else axis / axis[k]
            return axis * ang
        s = 2.0 * math.sin(ang)
        return np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]]) / s * ang

    # -------------------------------------------------------- tiện ích
    def pulse(self, theta_deg):
        return [int(round(float(t) * r)) for t, r in zip(theta_deg, PULSE_PER_DEG)]

    def deg_from_pulse(self, pulses):
        return [p / r for p, r in zip(pulses, PULSE_PER_DEG)]

    @staticmethod
    def clip_deg(theta):
        th = [float(t) for t in theta]
        for i, (lo, hi) in enumerate(J_LIMITS):
            th[i] = min(hi, max(lo, th[i]))
        return th


KIN = MotoMINIKinematics()


def clamp_joints(theta_deg):
    return MotoMINIKinematics.clip_deg(theta_deg)


def rot_interp(R0: np.ndarray, R1: np.ndarray, s: float) -> np.ndarray:
    """Nội suy quay: s ∈ [0..1] giữa R0 và R1 (geodesic)."""
    if s <= 1e-9:
        return R0
    if s >= 1 - 1e-9:
        return R1
    Re = R1 @ R0.T
    w = MotoMINIKinematics._rvec(Re)
    ang = float(np.linalg.norm(w))
    if ang < 1e-9:
        return R0
    ax = w / ang
    Kx = np.array([[0.0, -ax[2], ax[1]], [ax[2], 0.0, -ax[0]], [-ax[1], ax[0], 0.0]])
    # Rodrigues
    Rk = np.eye(3) + math.sin(ang * s) * Kx + (1.0 - math.cos(ang * s)) * (Kx @ Kx)
    return Rk @ R0
