# -*- coding: utf-8 -*-
"""
Sàn 3D của phòng thí nghiệm (QOpenGLWidget):
- vẽ toàn bộ cell: bàn, băng tải, bàn xoay, gantry B/C, khay, thùng, phôi;
- vẽ robot MotoMINI theo FK từng khớp (màu trục S,L,U,R,B,T);
- camera orbit: kéo trái = xoay, giữ giữa/phải = pan, bánh xe = zoom.

Dùng QOpenGLShaderProgram + QOpenGLBuffer, không phụ thuộc PyOpenGL
(các hằng số GL khai báo tay). Lỗi GL tự rớt về chữ cảnh báo — an toàn
khi chạy offscreen chụp ảnh kiểm thử.
"""
from __future__ import annotations

import math

import numpy as np

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QPainter, QColor, QFont
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtOpenGL import QOpenGLShader, QOpenGLShaderProgram, QOpenGLBuffer

from ..core import kinematics as K
from ..core.cell import (ROBOT_BASE, STOP_X, BELT_Y, BELT_X0, BELT_X1, BELT_TOP,
                         TT_C, TT_R, TT_TOP, PART_R, PART_H,
                         PALETTE_CELLS, PALETTE_NAMES, PALETTE_TOP, BIN_C,
                         GBEAM_Z, B_X_AT_0, C_Z_AT_0, GANTRY_Y)
from . import meshes as M

# ----- hằng số GL (thay vì cần PyOpenGL)
GL_FLOAT = 0x1406
GL_TRIANGLES = 0x0004
GL_LINES = 0x0001
GL_DEPTH_TEST = 0x0B71
GL_CULL_FACE = 0x0B44
GL_BACK = 0x0405
GL_CCW = 0x0901
GL_LEQUAL = 0x0203
GL_TRUE = 1
GL_COLOR_BUFFER_BIT = 0x00004000
GL_DEPTH_BUFFER_BIT = 0x00000100
GL_LINE_SMOOTH = 0x0B20

AXCOL = K.AXES_COLORS

# màu dáng robot MotoMINI (khớp ảnh sản phẩm Yaskawa chính thức):
# THÂN MỘT MÀU XANH (cánh tay + trống khớp cùng xanh), đế bạc sáng,
# cổ tay đen, dải chữ trắng "YASKAWA" trên cánh tay trên.
C_ARM = (0.085, 0.325, 0.685)     # xanh Yaskawa chính (gần #1668B4?)
C_ARM_D = C_ARM                   # trống khớp CÙNG xanh như ảnh
C_BLUE = C_ARM
C_SILVER = (0.845, 0.865, 0.885)  # đế bạc sáng như ảnh
C_SCREW = (0.35, 0.36, 0.40)      # chân vít đế
C_STEEL = (0.44, 0.475, 0.53)     # rãnh vít / vòng trục trung tính
C_WHITE = (0.96, 0.97, 0.98)      # dải chữ "YASKAWA"
C_BLACK = (0.12, 0.125, 0.145)    # đen cổ tay + đầu công cụ
C_MAG_D = (0.30, 0.30, 0.34)      # nam châm tắt
C_MAG_ON = (0.85, 0.14, 0.10)     # nam châm bật


# ------------------------------------------------------------------ ma trận
def trs(t, s=None):
    """Dịch chuyển + thu phóng (scale) — s: (sx,sy,sz)."""
    A = np.eye(4)
    A[:3, 3] = t
    if s is not None:
        S = np.eye(4)
        S[0, 0], S[1, 1], S[2, 2] = s
        A = A @ S
    return A.astype(np.float32)


def rotz(a_deg):
    """Ma trận quay quanh trục Z (độ) — dùng cho 4 khe chữ thập bàn xoay."""
    a = math.radians(a_deg)
    R = np.eye(4)
    R[0, 0] = R[1, 1] = math.cos(a)
    R[1, 0] = math.sin(a)
    R[0, 1] = -math.sin(a)
    return R.astype(np.float32)


def place(p, d, r=1.0, L=1.0):
    """Model của mesh đơn vị (trụ/hộp trục Z 0→1): đáy tại p, hướng d,
    bán kính r, chiều dài L."""
    d = np.asarray(d, float)
    n = np.linalg.norm(d)
    d = d / n if n > 1e-12 else np.array([0.0, 0.0, 1.0])
    up = np.array([0.0, 0.0, 1.0]) if abs(float(d[2])) < 0.92 \
        else np.array([0.0, 1.0, 0.0])
    x = np.cross(up, d)
    nx = np.linalg.norm(x)
    x = x / nx if nx > 1e-9 else np.array([1.0, 0.0, 0.0])
    y = np.cross(d, x)
    A = np.eye(4)
    A[:3, 0] = x * r
    A[:3, 1] = y * r
    A[:3, 2] = d * L
    A[:3, 3] = p
    return A.astype(np.float32)


def mat_persp(fov_deg, aspect, zn, zf):
    f = 1.0 / math.tan(math.radians(fov_deg) / 2)
    A = np.zeros((4, 4), np.float32)
    A[0, 0] = f / aspect
    A[1, 1] = f
    A[2, 2] = (zf + zn) / (zn - zf)
    A[2, 3] = 2 * zf * zn / (zn - zf)
    A[3, 2] = -1.0
    return A


def mat_lookat(eye, target, up=(0, 0, 1)):
    eye = np.asarray(eye, float)
    target = np.asarray(target, float)
    f = target - eye
    f = f / (np.linalg.norm(f) + 1e-12)
    up = np.asarray(up, float)
    s = np.cross(f, up)
    s = s / (np.linalg.norm(s) + 1e-12)
    u = np.cross(s, f)
    A = np.eye(4)
    A[0, :3] = s
    A[1, :3] = u
    A[2, :3] = -f
    A[0, 3] = -s @ eye
    A[1, 3] = -u @ eye
    A[2, 3] = f @ eye
    return A.astype(np.float32)


# ------------------------------------------------------------------ mesh
class MeshBuf:
    __slots__ = ("vbo", "count", "mode")

    def __init__(self, positions, normals, mode=GL_TRIANGLES):
        self.count = len(positions)
        self.mode = mode
        self.vbo = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
        data = np.ascontiguousarray(np.hstack([positions, normals]),
                                    dtype=np.float32).tobytes()
        self.vbo.create()
        self.vbo.bind()
        self.vbo.allocate(data, len(data))
        self.vbo.release()

    def bind_draw(self, prog, loc_pos=0, loc_nor=1):
        self.vbo.bind()
        prog.enableAttributeArray(loc_pos)
        prog.setAttributeBuffer(loc_pos, GL_FLOAT, 0, 3, 24)
        prog.enableAttributeArray(loc_nor)
        prog.setAttributeBuffer(loc_nor, GL_FLOAT, 12, 3, 24)


class Draw:
    __slots__ = ("mesh", "model", "color")

    def __init__(self, mesh, model, color):
        self.mesh = mesh
        self.model = model
        self.color = color


MODE_LINES = GL_LINES


class DynLines:
    """Buffer GL_LINES cập nhật mỗi khung (vài chục điểm — rẻ)."""
    __slots__ = ("vbo", "count", "mode")

    def __init__(self):
        self.count = 0
        self.mode = GL_LINES
        self.vbo = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
        self.vbo.setUsagePattern(QOpenGLBuffer.UsagePattern.DynamicDraw)
        self.vbo.create()

    def update(self, pts):
        arr = np.asarray(pts, np.float32)
        if arr.ndim != 2:
            arr = arr.reshape(-1, 3)
        data = np.ascontiguousarray(
            np.hstack([arr, np.zeros_like(arr)])).tobytes()
        self.vbo.bind()
        self.vbo.allocate(data, len(data))
        self.vbo.release()
        self.count = arr.shape[0]

    def bind_draw(self, prog, loc_pos=0, loc_nor=1):
        MeshBuf.bind_draw(self, prog, loc_pos, loc_nor)


# ------------------------------------------------------------------ scene
class Scene3D(QOpenGLWidget):
    VS = """
    attribute vec3 aPos; attribute vec3 aNor;
    uniform mat4 uMVP, uModel;
    varying vec3 vN, vW;
    void main(){
        gl_Position = uMVP * vec4(aPos, 1.0);
        mat3 R = mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz);
        vN = normalize(R * aNor);
        vW = (uModel * vec4(aPos, 1.0)).xyz;
    } """
    FS = """
    uniform vec3 uColor, uLight, uEye;
    varying vec3 vN, vW;
    void main(){
        vec3 n = normalize(vN);
        float dif = max(dot(n, uLight), 0.0);
        vec3 h = normalize(uLight + normalize(uEye - vW));
        float spec = pow(max(dot(n, h), 0.0), 26.0) * 0.30;
        vec3 c = uColor * (0.42 + 0.62 * dif) + vec3(spec);
        gl_FragColor = vec4(clamp(c, 0.0, 1.0), 1.0);
    } """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.cell = None
        self.robot = None
        self.mc = None
        self.io = None
        self.prog = None
        self.gl = None
        self._fail = False
        self._fail_msg = ""
        # camera orbit — nhìn từ trên-trước về tâm cell
        self.tgt = np.array([30.0, -30.0, 110.0])
        self.dist = 1250.0
        self.yaw = math.radians(-55.0)
        self.pitch = math.radians(28.0)
        self.proj = mat_persp(42.0, 1.5, 40.0, 4200.0)
        # meshes dựng 1 lần
        self.m_box = None
        self.m_box_u = None          # hộp đơn vị (0..1)
        self.m_cyl_u = None          # trụ đơn vị (r=1,h=1, z0=0)
        self.m_grid = None
        self.m_triad_xyz = None
        self.statics = []
        self._dyn = None
        self._mouse_prev = None

    # --------------------------------------------------------- mount model
    def set_refs(self, cell=None, robot=None, mc=None, io=None):
        self.cell = cell
        self.robot = robot
        self.mc = mc
        self.io = io

    # ------------------------------------------------------------ GL setup
    def initializeGL(self):
        try:
            ctx = self.context()
            if ctx is None or not ctx.isValid():
                raise RuntimeError("không tạo được ngữ cảnh OpenGL")
            self.gl = ctx.functions()
            self.prog = QOpenGLShaderProgram(self)
            self.prog.bindAttributeLocation("aPos", 0)
            self.prog.bindAttributeLocation("aNor", 1)
            if not self.prog.addShaderFromSourceCode(
                    QOpenGLShader.ShaderTypeBit.Vertex, self.VS):
                raise RuntimeError(self.prog.log())
            if not self.prog.addShaderFromSourceCode(
                    QOpenGLShader.ShaderTypeBit.Fragment, self.FS):
                raise RuntimeError(self.prog.log())
            if not self.prog.link():
                raise RuntimeError(self.prog.log())
            g = self.gl
            g.glEnable(GL_DEPTH_TEST)
            g.glLineWidth(1.5)
            # ---- mesh cơ bản
            p, n = M.box(1, 1, 1)
            self.m_box_u = MeshBuf(p, n)
            p, n = M.cyl(1.0, 1.0, 28)
            self.m_cyl_u = MeshBuf(p, n)
            p, n = M.line_grid(-430, 430, -390, 330, 40)
            self.m_grid = MeshBuf(p, n, GL_LINES)
            # bộ ba trục dạy: X đỏ / Y lục / Z lam (3 đoạn riêng để tô màu)
            self.m_triad_xyz = [
                MeshBuf(*M.line_segment((0, 0, 0), (46, 0, 0)), GL_LINES),
                MeshBuf(*M.line_segment((0, 0, 0), (0, 46, 0)), GL_LINES),
                MeshBuf(*M.line_segment((0, 0, 0), (0, 0, 34)), GL_LINES),
            ]
            self._build_robot_meshes()
            self._dyn = DynLines()
            self._build_statics()
        except Exception as e:                     # noqa: BLE001
            import traceback
            self._fail = True
            self._fail_msg = f"{e}\n{traceback.format_exc(limit=4)}"
            print("[Scene3D] GL lỗi khởi tạo:", self._fail_msg)

    def _build_robot_meshes(self):
        """Lưới dáng robot MotoMINI (Yaskawa) — đúng URDF/datasheet:
        đế 191×124×44 + trống S Ø101; vai/khuỷu Ø75;
        cổ tay đen Ø54 + flange Ø15.5 (4×M3, 20 bolt circle).
        Chiều dài khớp FK: vai→khuỷu 165, khuỷu→cổ tay 165 (URDF)."""
        # trống S Ø101 × 63 (đế hộp 44 + trống tới trục L cao 103)
        self.m_s_drum = MeshBuf(*M.lathe(                   # trống S
            [(0.001, 0.0), (41.0, 0.0), (50.5, 10.0), (50.5, 43.0),
             (48.0, 51.0), (42.0, 57.0), (0.001, 63.0)], 26,
            bottom_cap=False))
        self.m_ring_s = MeshBuf(*M.lathe([(45.0, 0.0), (51.5, 0.0),
                                          (51.5, 5.0), (45.0, 5.0)], 26))
        # cổ nối S→vai DÀY như ảnh: thân liền khối r38→34
        # p_neck0 local z=62 → pL (20,0,103): dài hypot(20,41) ≈ 45,6
        self.m_neck = MeshBuf(
            *M.sweep_tube(45.6, 38.0, 34.0,
                          sag=0.0, seg_r=18, seg_l=10))
        # trống khớp CAO và ĐỐI XỨNG tâm khớp: che cả chóp tay vào/ra
        self.m_l_drum = MeshBuf(*M.lathe(M.arc_profile(37.5, 34.0), 24))
        self.m_u_drum = MeshBuf(*M.lathe(M.arc_profile(36.0, 28.0), 24))
        self.m_r_drum = MeshBuf(*M.lathe(M.arc_profile(30.0, 15.0), 22))
        self.m_b_body = MeshBuf(*M.lathe(M.arc_profile(27.0, 30.0), 22))
        self.m_t_drum = MeshBuf(*M.lathe(M.arc_profile(17.0, 7.0), 20))
        self.m_flange = MeshBuf(*M.disc(7.75, 2.5, 24))
        # vòng mảnh TRUNG TÍNH (rãnh vít) — ảnh mẫu KHÔNG có vòng màu
        self.m_ring = [MeshBuf(*M.lathe([(0.45 * r, 0.0), (r, 0.0),
                                         (r, 4.0), (0.45 * r, 4.0)], 20))
                       for r in (38.5, 37.5, 30.5, 29.0, 10.0)]
        # tay DÀY LIỀN KHỐI như ảnh: gần bằng bán kính trống khớp
        self.m_arm_low = MeshBuf(
            *M.sweep_tube(165.0, 36.0, 31.0, sag=-5.0, seg_r=20, seg_l=12))
        self.m_arm_up = MeshBuf(
            *M.sweep_tube(165.0, 35.0, 30.0, sag=2.0, seg_r=18, seg_l=10))
        self.m_band = MeshBuf(*M.lathe([(0.001, 0.0), (6.3, 0.0),
                                        (6.3, 6.0), (0.001, 6.0)], 20))
        # dải chữ trắng "YASKAWA" trên cả 2 mặt bên cánh tay trên (7 ô/viền)
        self.m_badge = MeshBuf(*M.box(1.0, 1.0, 1.0))
        self.m_band = MeshBuf(*M.lathe([(0.001, 0.0), (6.3, 0.0),
                                        (6.3, 6.0), (0.001, 6.0)], 20))

    def _build_statics(self):
        S = []
        u, cy = self.m_box_u, self.m_cyl_u
        # sàn grid + hệ trục robot (nền trắng → lưới xám nhạt)
        S.append(Draw(self.m_grid, np.eye(4, dtype=np.float32),
                      (0.80, 0.82, 0.86)))
        # bàn robot (mặt z=80) — mặt bàn nhôm T-slot xám như ảnh thật ++
        # sâu 400 (y −80..320) để 2 chân cột gantry phía sau (y=290) có chỗ đứng
        S.append(Draw(u, trs((2.5, 120, 0), (430, 400, 80)),
                      (0.66, 0.69, 0.73)))
        # rãnh T-slot trên mặt bàn (khe tối dài theo Y — như bàn nhôm thật)
        for gx in (-160.0, -60.0, 40.0, 140.0):
            S.append(Draw(u, trs((float(gx), 120, 80.8), (7, 376, 1.2)),
                          (0.44, 0.46, 0.50)))
        # đế hộp bạc của robot (datasheet 191×124×44) + 4 lỗ vít Ø3 + trống S
        S.append(Draw(u, trs((0, 0, 80), (191, 124, 44)), C_SILVER))
        for sx, sy in ((-72, -46), (-72, 46), (70, -46), (70, 46)):
            S.append(Draw(cy, trs((sx, sy, 124.0), (3.2, 3.2, 1.6)), C_SCREW))
        S.append(Draw(self.m_s_drum, trs((0, 0, 120)), C_ARM_D))
        S.append(Draw(self.m_ring_s, trs((0, 0, 172)), C_STEEL))
        # bộ ba trục dạy (X đỏ / Y lục / Z lam) ngoài đế, tránh cắt vào thân
        S.append(Draw(self.m_triad_xyz[0], trs((52, -52, 80.4)),
                      (0.85, 0.20, 0.20)))
        S.append(Draw(self.m_triad_xyz[1], trs((52, -52, 80.4)),
                      (0.15, 0.72, 0.30)))
        S.append(Draw(self.m_triad_xyz[2], trs((52, -52, 80.4)),
                      (0.15, 0.42, 0.95)))
        # ---- băng tải (x −350..185, y −235, mặt 150): 2 ray ngoài +
        # 2 dải mặt chừa khe giữa lộ con lăn
        cx = (BELT_X0 + BELT_X1) / 2
        w = BELT_X1 - BELT_X0
        S.append(Draw(u, trs((cx, -262, 128), (w, 8, 22)),
                      (0.80, 0.83, 0.88)))
        S.append(Draw(u, trs((cx, -208, 128), (w, 8, 22)),
                      (0.80, 0.83, 0.88)))
        S.append(Draw(u, trs((cx, -257, 147), (w, 6, 6)),
                      (0.30, 0.33, 0.38)))
        S.append(Draw(u, trs((cx, -213, 147), (w, 6, 6)),
                      (0.30, 0.33, 0.38)))
        # mặt băng LIỀN (băng tải dây thật) phủ kín khe giữa, đè lên con lăn;
        # con lăn chỉ ló 2 bên hông ray như băng tải thật — BĂNG MÀU XANH LÁ
        S.append(Draw(u, trs((cx, -235, 148.5), (w, 44, 3)),
                      (0.16, 0.46, 0.24)))
        for lgx in (BELT_X0 + 60, BELT_X1 - 80):
            S.append(Draw(u, trs((float(lgx), -235, 0), (12, 46, 128)),
                          (0.84, 0.86, 0.89)))
        # con lăn dưới băng, trục Y dài hơn ray ló ra 2 bên (như con lăn thật)
        for x in np.arange(BELT_X0 + 24.0, BELT_X1 - 8.0, 40.0):
            S.append(Draw(cy, place((float(x), -236.0, 141.0),
                                    (0.0, 1.0, 0.0), 5.5, 66.0),
                          (0.77, 0.80, 0.84)))
        # cờ dừng tại STOP_X — vạch trắng mỏng trên mặt băng (đánh dấu điểm
        # dừng cho cảm biến DI_11; chạm mặt băng, không cản phôi)
        S.append(Draw(u, trs((STOP_X, -235, 149.3), (2.5, 44, 1.6)),
                      (0.88, 0.89, 0.90)))
        # ---- bàn xoay A (45,205) đĩa top 130 — trống xám tối, đĩa TRẮNG
        S.append(Draw(cy, trs((TT_C[0], TT_C[1], 0), (44, 44, 118)),
                      (0.48, 0.50, 0.55)))                      # trống truyền đai
        S.append(Draw(cy, trs((TT_C[0], TT_C[1], 118), (TT_R, TT_R, 12)),
                      (0.94, 0.95, 0.96)))                      # đĩa trắng
        # 4 khe chữ thập vẽ ĐỘNG trong _cell_draws (xoay theo đĩa)
        # gantry: 2 cột + thanh nối + dầm ngang (z 222..238) — xám sáng.
        # Cột đặt SAU bàn xoay/thùng rác (y=GANTRY_Y=290), thanh nối đưa
        # dầm chính ra trước y=205; cột trái trên mặt bàn, cột phải trên sàn.
        S.append(Draw(u, trs((B_X_AT_0, GANTRY_Y, 86), (34, 36, 136)),
                      (0.79, 0.83, 0.88)))
        S.append(Draw(u, trs((315.0, GANTRY_Y, 6), (34, 36, 216)),
                      (0.79, 0.83, 0.88)))
        for gx in (B_X_AT_0, 315.0):
            S.append(Draw(u, trs((float(gx), (229 + GANTRY_Y) / 2, 222),
                                 (34, GANTRY_Y - 229, 16)),
                          (0.80, 0.84, 0.89)))          # thanh nối ra trước
        S.append(Draw(u, trs((200, 208.5, 222), (260, 41, 16)),
                      (0.82, 0.86, 0.90)))              # dầm chính (y 188..229)
        # ---- khay palette Bài 1: A1 A2 A3 (hàng trước) + B C (hàng sau)
        S.append(Draw(u, trs((0, -287.5, 0), (170, 92, 90)),
                      (0.55, 0.50, 0.36)))
        for i, (px, py) in enumerate(PALETTE_CELLS):
            nm = PALETTE_NAMES[i]
            if nm == "B":                       # B rộng — chỗ xếp chồng
                S.append(Draw(u, trs((px, py, 87), (34, 24, 4)),
                              (0.35, 0.30, 0.20)))
            elif nm == "C":                     # C xoay 45° như Hình 12
                S.append(Draw(u, trs((px, py, 87), (20, 20, 4))
                              @ rotz(45.0),
                              (0.35, 0.30, 0.20)))
            else:
                S.append(Draw(cy, trs((px, py, 87), (17, 17, 4)),
                              (0.35, 0.30, 0.20)))
        # ---- thùng (bin) tại (340,205)
        S.append(Draw(u, trs((BIN_C[0], BIN_C[1], 0), (92, 92, 4)),
                      (0.45, 0.40, 0.30)))
        S.append(Draw(u, trs((BIN_C[0], BIN_C[1] - 42, 4), (92, 8, 86)),
                      (0.48, 0.42, 0.32)))
        S.append(Draw(u, trs((BIN_C[0], BIN_C[1] + 42, 4), (92, 8, 86)),
                      (0.48, 0.42, 0.32)))
        S.append(Draw(u, trs((BIN_C[0] - 42, BIN_C[1], 4), (8, 76, 86)),
                      (0.48, 0.42, 0.32)))
        S.append(Draw(u, trs((BIN_C[0] + 42, BIN_C[1], 4), (8, 76, 86)),
                      (0.48, 0.42, 0.32)))
        # ---- chi tiết thực tế thêm (khớp phòng thí nghiệm thật)
        # băng tải: 2 đầu rời (bạc), motor + hộp số ở đầu cuối, pad chân,
        # giá cảm biến tại STOP_X
        for ex in (BELT_X0 - 7.0, BELT_X1 + 7.0):
            S.append(Draw(u, trs((float(ex), -235, 134), (16, 62, 34)),
                          (0.82, 0.84, 0.88)))
        S.append(Draw(u, trs((BELT_X1 - 9, -252, 83), (20, 24, 30)),
                      (0.22, 0.22, 0.25)))                      # hộp số
        # mô-tơ OMRON 2IK6GN-A ĐEN (nhãn trắng) nằm dọc dưới đầu phải băng
        S.append(Draw(cy, place((BELT_X1 - 4, -252, 97), (1, 0, 0),
                                10.5, 50.0), (0.15, 0.15, 0.17)))
        S.append(Draw(u, trs((BELT_X1 + 20, -263.4, 94), (28, 2.2, 12)),
                      (0.92, 0.93, 0.94)))                      # nhãn trắng
        S.append(Draw(cy, place((BELT_X1 + 46, -252, 97), (1, 0, 0),
                                4.5, 10.0), (0.18, 0.18, 0.20)))  # nắp + cáp
        for lgx in (BELT_X0 + 60, BELT_X1 - 80):
            S.append(Draw(u, trs((float(lgx), -235, 0), (18, 62, 4)),
                          (0.72, 0.75, 0.79)))                  # pad chân
        S.append(Draw(u, trs((STOP_X, -273, 140), (7, 14, 24)),
                      (0.42, 0.45, 0.50)))                      # giá cảm biến
        # bàn xoay: đế neo + vòng ổ trước + cụm motor + ốc cố định
        S.append(Draw(cy, trs((TT_C[0], TT_C[1], 0), (70, 70, 8)),
                      (0.72, 0.75, 0.79)))
        S.append(Draw(cy, trs((TT_C[0], TT_C[1], 114),
                              (TT_R + 3.0, TT_R + 3.0, 5)),
                      (0.40, 0.43, 0.48)))
        S.append(Draw(u, trs((TT_C[0] - 26, TT_C[1], 4), (24, 36, 26)),
                      (0.28, 0.29, 0.32)))                      # motor + hộp số
        S.append(Draw(cy, place((TT_C[0] - 12, TT_C[1], 18), (1, 0, 0),
                                4.0, 10.0), (0.55, 0.57, 0.61)))  # khớp nối
        for sx, sy in ((-30, -30), (30, -30), (-30, 30), (30, 30)):
            S.append(Draw(cy, trs((TT_C[0] + float(sx), TT_C[1] + float(sy),
                                   8.0), (3.0, 3.0, 2.0)), C_SCREW))
        # gantry: tấm đế chân + nắp đỉnh cột + ray dẫn + đai truyền
        # + tấm trượt (gắn động trong _cell_draws) + công tắc biên
        for gx, gz in ((B_X_AT_0, 80.0), (315.0, 0.0)):
            S.append(Draw(u, trs((float(gx), GANTRY_Y, gz), (48, 44, 6)),
                          (0.70, 0.73, 0.78)))                  # tấm đế chân
            S.append(Draw(u, trs((float(gx), GANTRY_Y, 238), (40, 42, 6)),
                          (0.76, 0.79, 0.83)))                  # nắp đỉnh cột
        S.append(Draw(u, trs((200, 186.5, 227), (252, 3, 6)),
                      (0.38, 0.40, 0.45)))                      # ray dẫn
        S.append(Draw(u, trs((200, 186.5, 214), (252, 2, 12)),
                      (0.30, 0.32, 0.36)))                      # đai truyền
        S.append(Draw(u, trs((B_X_AT_0 + 9, 205, 228), (10, 36, 10)),
                      (0.60, 0.62, 0.66)))
        S.append(Draw(u, trs((306.0, 205, 228), (10, 36, 10)),
                      (0.60, 0.62, 0.66)))
        # khay: vách ngăn thép chia 5 ô A1 A2 A3 (hàng trước) + B C (hàng sau)
        S.append(Draw(u, trs((0, -287.5, 87), (168, 5, 9)),
                      (0.42, 0.46, 0.50)))
        for dxx in (-27.5, 27.5):
            S.append(Draw(u, trs((float(dxx), -265.0, 87), (5, 40, 9)),
                          (0.42, 0.46, 0.50)))
        S.append(Draw(u, trs((0.0, -310.0, 87), (5, 40, 9)),
                      (0.42, 0.46, 0.50)))
        # thùng: lòng tối bên trong
        S.append(Draw(u, trs((BIN_C[0], BIN_C[1], 3), (80, 80, 4)),
                      (0.36, 0.32, 0.24)))
        # ---- tủ điều khiển MC (đặt trên sàn) + cột đèn 3 màu
        CWD, CDD, CHT = 110.0, 84.0, 252.0
        S.append(Draw(u, trs((-340, 20, 0), (CWD, CDD, CHT)),
                      (0.78, 0.81, 0.85)))
        S.append(Draw(u, trs((-283, 20, 143.5), (4, 8, 138)),
                      (0.30, 0.32, 0.36)))                      # dải đèn Q0..Q7
        S.append(Draw(cy, place((-283, 8, 216), (1, 0, 0), 6.0, 6.0),
                      (0.16, 0.75, 0.35)))                      # nút START
        S.append(Draw(cy, place((-283, 8, 198), (1, 0, 0), 6.0, 6.0),
                      (0.72, 0.16, 0.14)))                      # nút STOP
        for vz in (236.0, 228.0, 220.0):
            S.append(Draw(u, trs((-282, 20, vz), (6, 78, 4)),
                          (0.52, 0.55, 0.60)))                  # khe thông gió
        S.append(Draw(u, trs((-283, 48, 60), (6, 52, 44)),
                      (0.55, 0.58, 0.62)))                      # khóa biến tần
        # (cần đèn 3 màu trên nóc vẽ động trong _cell_draws — đỏ nhấp nháy)
        # hộp I/O trên bàn (LED Q0..Q7 sáng theo mc_do[24..31])
        S.append(Draw(u, trs((185, 265, 80), (96, 64, 52)),
                      (0.72, 0.75, 0.79)))
        S.append(Draw(u, trs((185, 232.5, 112), (88, 3, 10)),
                      (0.27, 0.29, 0.33)))                      # nhãn dải LED
        for swx in range(8):
            S.append(Draw(cy, trs((185.0 + (swx - 3.5) * 11.0, 286, 132),
                                  (2.6, 2.6, 7.0)), (0.82, 0.84, 0.87)))
        # pendant cầm tay để cạnh robot + cáp nối về đế robot
        S.append(Draw(u, trs((-150, -30, 80), (56, 96, 22)),
                      (0.28, 0.30, 0.34)))
        S.append(Draw(u, trs((-150, -24, 102), (44, 70, 3)),
                      (0.10, 0.13, 0.16)))                      # màn hình
        S.append(Draw(cy, place((-150, -78, 84), (0, 1, 0), 2.6, 26.0),
                      (0.24, 0.26, 0.30)))                      # cáp
        self.statics = S

    # --------------------------------------------------------- per-frame 3D
    def _robot_draws(self):
        D = []
        if self.robot is None:
            return D, None
        io = self.io
        magnet_on = bool(io.rb_out[0]) if io is not None else False
        p_tcp, _R, frames = K.KIN.fk(self.robot.joints, True)
        base = np.array(ROBOT_BASE, float)
        tcp = np.asarray(p_tcp, float) + base

        def A(f):
            v = np.asarray(f[1], float)
            n = np.linalg.norm(v)
            return v / n if n > 1e-12 else np.array([0.0, 0.0, 1.0])

        pL = np.asarray(frames[1][0], float) + base
        pU = np.asarray(frames[2][0], float) + base
        pR = np.asarray(frames[3][0], float) + base
        aL, aU = A(frames[1]), A(frames[2])
        zR = A(frames[3])
        zB = np.asarray(frames[5][2], float)

        # cổ nối S→vai (dốc 20mm về trước, dựng theo FK, quay theo trục S)
        p_neck0 = base + np.array([0.0, 0.0, 62.0])
        d_neck = pL - p_neck0
        d_neck = d_neck / float(np.linalg.norm(d_neck))
        D.append(Draw(self.m_neck, place(p_neck0, d_neck, 1.0, 1.0), C_ARM_D))
        # cánh tay dưới: trống vai (pL) → trống U (pU) — dài đúng FK 165
        d_low = pU - pL
        d_low = d_low / float(np.linalg.norm(d_low))
        D.append(Draw(self.m_arm_low, place(pL, d_low, 1.0, 1.0), C_ARM))
        # cánh tay trên: trống U → cổ tay R/B/T (165 đúng FK)
        d_up = pR - pU
        d_up = d_up / float(np.linalg.norm(d_up))
        D.append(Draw(self.m_arm_up, place(pU, d_up, 1.0, 1.0), C_ARM))
        # ---- dải chữ trắng "YASKAWA" trên 2 mặt bên cánh tay trên
        exv = np.cross(d_up, np.array([0.0, 0.0, 1.0]))
        if np.linalg.norm(exv) < 1e-3:
            exv = np.array([1.0, 0.0, 0.0])
        exv = exv / float(np.linalg.norm(exv))
        eyv = np.cross(exv, d_up)
        eyv = eyv / float(np.linalg.norm(eyv))
        rtube = 32.0                       # bán kính thân tay tại giữa
        for sgn in (-1.0, 1.0):            # cả 2 mặt bên cánh tay
            n_dir = exv * sgn
            for i in range(7):
                off = (i - 3) * 6.9
                ci = (pU + d_up * (82.5 + off)
                      + n_dir * (rtube - 1.2))
                A = np.eye(4, dtype=np.float32)
                A[:3, 0] = d_up * 6.2      # dọc theo tay (rộng chữ)
                A[:3, 1] = eyv * 9.0       # cao chữ
                A[:3, 2] = n_dir * 2.4     # dày nửa chìm vào thân
                A[:3, 3] = ci
                D.append(Draw(self.m_badge, A, C_WHITE))
        # trống khớp L/U/R — tâm ĐÚNG tại khớp FK (cân ±, tay mọc giữa)
        D.append(Draw(self.m_l_drum, place(pL - aL * 17.0, aL, 1.0, 1.0),
                      C_ARM_D))
        D.append(Draw(self.m_u_drum, place(pU - aU * 14.0, aU, 1.0, 1.0),
                      C_ARM_D))
        D.append(Draw(self.m_r_drum, place(pR - zR * 7.5, zR, 1.0, 1.0),
                      C_ARM_D))
        # cổ tay đen COMPACT đúng URDF: R/B/T ĐỒNG TÂM tại pR.
        # Thân cổ tay chạy theo trục công cụ zB từ tâm ra mặt bích 40 mm,
        # nam châm (tool mô phỏng) nối tiếp 40→65 mm.
        D.append(Draw(self.m_b_body, place(pR + zB * 1.0, zB, 1.0, 1.0),
                      C_BLACK))
        D.append(Draw(self.m_t_drum, place(pR + zB * 30.0, zB, 1.0, 1.0),
                      C_BLACK))
        D.append(Draw(self.m_flange, place(pR + zB * 37.5, zB, 1.0, 1.0),
                      C_SILVER))
        # thân công cụ + vòng đồng + nam châm ở TCP (mặt bích 40 + tool 25)
        D.append(Draw(self.m_cyl_u, place(pR + zB * 40.0, zB, 5.8, 20.0),
                      C_BLACK))
        D.append(Draw(self.m_band, place(pR + zB * 46.0, zB, 1.0, 1.0),
                      C_SILVER))
        D.append(Draw(self.m_cyl_u, place(pR + zB * 60.0, zB, 9.8, 5.0),
                      C_MAG_ON if magnet_on else C_MAG_D))
        # vòng mảnh màu trục (dạy trục L,U,R,B,T; trục S vẽ tĩnh)
        D.append(Draw(self.m_ring[0], place(pL + aL * 4.0, aL, 1.0, 1.0),
                      C_STEEL))
        D.append(Draw(self.m_ring[1], place(pU + aU * 3.0, aU, 1.0, 1.0),
                      C_STEEL))
        D.append(Draw(self.m_ring[2], place(pR - zR * 7.0, zR, 1.0, 1.0),
                      C_STEEL))
        D.append(Draw(self.m_ring[4], place(pR + zB * 42.0, zB, 1.0, 1.0),
                      C_STEEL))
        # LED hoàn tất OT#3 (vòng xanh trên thân công cụ)
        if io is not None and io.rb_out[2]:
            D.append(Draw(self.m_band, place(tcp - zB * 11.5, zB, 1.0, 1.0),
                          (0.25, 0.9, 0.3)))
        return D, tcp

    def _cell_draws(self):
        D = []
        cell = self.cell
        if cell is None:
            return D
        # phôi (+0.25 nổi mặt băng/bàn — tránh z-fight nhấp nháy);
        # phôi ĐỎ như trạm thật (đĩa đỏ nhét trên băng tải)
        for p in cell.parts:
            col = (0.78, 0.13, 0.11)
            if p.held:
                col = (0.95, 0.80, 0.15) if p.held_by == "robot" \
                    else (0.95, 0.45, 0.10)
            D.append(Draw(self.m_cyl_u,
                          trs((p.x, p.y, p.z - PART_H / 2 + 0.25),
                              (PART_R, PART_R, PART_H)),
                          col))
        # 4 khe chữ thập tối trên đĩa trắng (khớp ảnh thật) — XOAY theo đĩa;
        # 3 ô logic dùng TT_CELLS (−90/0/90), ô 180° chỉ trang trí
        for adeg in (-90.0, 0.0, 90.0, 180.0):
            th = adeg + cell.a_angle
            for (bx, by) in ((34.0, 10.0), (10.0, 34.0)):
                Mslot = trs((TT_C[0], TT_C[1], 0)) @ rotz(th) \
                    @ trs((40.0, 0.0, 129.0), (bx, by, 2.8))
                D.append(Draw(self.m_box_u, Mslot, (0.16, 0.17, 0.19)))
        # marker góc bàn xoay quay với đĩa (vẽ kiểu GL_LINES động)
        a = math.radians(cell.a_angle)
        c0 = TT_C
        if self._dyn is not None:
            self._dyn.update([(c0[0], c0[1], 131),
                              (c0[0] + 52 * math.cos(a),
                               c0[1] + 52 * math.sin(a), 131)])
            D.append(Draw(self._dyn, np.eye(4, dtype=np.float32),
                          (0.95, 0.88, 0.25)))
        # gantry C: đội xe + cần + nam châm MAG2 (mặt chạm z=141 + quãng nâng)
        x_m, y_m, z_m = (85.0 + cell.b_mm, TT_C[1], C_Z_AT_0 + cell.c_mm)
        mag_on = False
        io = self.io
        if io is not None:
            mag_on = bool(io.mc_do[5])
        D.append(Draw(self.m_box_u, trs((x_m, y_m, 210), (32, 46, 28)),
                      (0.65, 0.68, 0.72)))
        D.append(Draw(self.m_cyl_u, place((x_m, y_m, z_m + 12), (0, 0, 1),
                                          4.0, 213.0 - (z_m + 12)),
                      (0.70, 0.72, 0.76)))
        D.append(Draw(self.m_cyl_u, place((x_m, y_m, z_m), (0, 0, 1), 15.0, 10.0),
                      (0.9, 0.25, 0.15) if mag_on else (0.30, 0.30, 0.34)))
        # (2 tấm trượt cũ nằm lọt trong thân xe/dầm nên bỏ — thân xe đã
        #  phủ kín ray; giữ 1 mm hở sau xe với thanh nối để không xuyên)
        # cần đèn 3 màu trên tủ: ĐỎ NHẤP NHÁY khi robot va chạm (battery alarm)
        rob = self.robot
        if rob is not None and rob.collide:
            self._blink_f = getattr(self, "_blink_f", 0) + 1
            red = (1.0, 0.30, 0.18) if (self._blink_f // 4) % 2 \
                else (0.42, 0.07, 0.07)
        else:
            red = (0.80, 0.20, 0.16)
        D.append(Draw(self.m_cyl_u, place((-340, 20, 252), (0, 0, 1),
                                          7.0, 13.0), red))
        D.append(Draw(self.m_cyl_u, place((-340, 20, 265), (0, 0, 1),
                                          7.0, 11.0), (0.85, 0.68, 0.16)))
        D.append(Draw(self.m_cyl_u, place((-340, 20, 276), (0, 0, 1),
                                          7.0, 11.0), (0.20, 0.80, 0.32)))
        D.append(Draw(self.m_cyl_u, place((-340, 20, 287), (0, 0, 1),
                                          5.0, 6.0), (0.50, 0.52, 0.55)))
        # ---- đèn động theo I/O thật
        if io is not None:
            # tủ MC: 8 đèn Q0..Q7 (mc_do[16..23]) + nhấn cảm biến phôi DI_11
            for i in range(8):
                on = bool(io.mc_do[16 + i])
                D.append(Draw(self.m_cyl_u,
                              place((-283.0, 20, 204.0 - 17.0 * i),
                                    (1, 0, 0), 3.6, 4.0),
                              (0.18, 0.82, 0.36) if on
                              else (0.55, 0.58, 0.61)))
            d11 = bool(io.mc_di[11])
            D.append(Draw(self.m_cyl_u,
                          place((float(STOP_X), -281.0, 146.0), (0, -1, 0),
                                3.2, 5.0),
                          (0.95, 0.72, 0.15) if d11 else (0.45, 0.44, 0.42)))
            # hộp I/O trên bàn: 8 đèn theo mc_do[24..31]
            for i in range(8):
                on2 = bool(io.mc_do[24 + i])
                ix = 185.0 + (i - 3.5) * 11.0
                D.append(Draw(self.m_cyl_u,
                              place((float(ix), 232.5, 104.0), (0, -1, 0),
                                    3.0, 5.0),
                              (0.22, 0.74, 0.95) if on2
                              else (0.55, 0.58, 0.61)))
        return D

    # ------------------------------------------------------------- vẽ
    def paintGL(self):
        if self._fail:                     # đã cảnh báo qua paintEvent
            return
        g = self.gl
        if self.prog is None or g is None:
            return
        # QPainter phủ nhãn 2D (A1/A2/A3/B/C) lên cảnh GL — theo đúng
        # khuyến nghị của Qt: beginNativePainting() cho lệnh GL thô.
        painter = QPainter(self)
        painter.beginNativePainting()
        # QPainter đặt lại trạng thái GL trước khi vẽ native — phải bật lại
        # depth test mỗi khung, nếu không mọi thứ vẽ sau đè lên mọi thứ vẽ
        # trước (băng tải bị con lăn đè, đĩa xoay bị vòng ổ đè, ...).
        g.glEnable(GL_DEPTH_TEST)
        g.glDepthFunc(GL_LEQUAL)
        g.glDepthMask(GL_TRUE)
        # mọi mesh đã được audit CCW theo pháp tuyến ra ngoài (meshes.py);
        # bật cull lưng để không còn mặt sau vẽ đè mặt trước.
        g.glEnable(GL_CULL_FACE)
        g.glCullFace(GL_BACK)
        g.glFrontFace(GL_CCW)
        g.glClearColor(1.0, 1.0, 1.0, 1.0)
        g.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        eye = self.eye_pos()
        view = mat_lookat(eye, self.tgt)
        self.prog.bind()
        self.prog.setUniformValue("uLight", 0.42, -0.52, 0.74)
        self.prog.setUniformValue("uEye", float(eye[0]), float(eye[1]),
                                  float(eye[2]))
        self._draw_all(view)
        self.prog.release()
        painter.endNativePainting()
        self._draw_palette_labels(painter, self.proj @ view)
        painter.end()

    def _draw_palette_labels(self, painter, VP):
        """Nhãn A1 A2 A3 B C nằm trên mặt khay, chiếu theo camera hiện tại."""
        w, h = self.width(), self.height()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        f = QFont("Segoe UI", 8)
        f.setBold(True)
        painter.setFont(f)
        for i, nm in enumerate(PALETTE_NAMES):
            x, y = PALETTE_CELLS[i]
            ly = y - 17.0
            clip = VP @ np.array([x, ly, PALETTE_TOP + 1.5, 1.0])
            if clip[3] <= 1e-6:
                continue
            sx = (clip[0] / clip[3] * 0.5 + 0.5) * w
            sy = (1.0 - (clip[1] / clip[3] * 0.5 + 0.5)) * h
            if not (-50 <= sx <= w + 50 and -30 <= sy <= h + 30):
                continue
            r = painter.fontMetrics().boundingRect(nm)
            rect = r.translated(int(sx - r.width() / 2),
                                int(sy + r.height() / 2))
            painter.setPen(QColor(255, 255, 255))
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                painter.drawText(rect.translated(dx, dy), nm)
            painter.setPen(QColor(48, 38, 22))
            painter.drawText(rect, nm)

    def _draw_all(self, view):
        P = self.proj
        VP = P @ view
        prog = self.prog
        for d in self.statics:
            self._draw_one(d, VP)
        dyn, tcp = self._robot_draws()
        for d in dyn:
            self._draw_one(d, VP)
        for d in self._cell_draws():
            self._draw_one(d, VP)

    def _draw_one(self, d, VP):
        g = self.gl
        prog = self.prog
        MVP = VP @ np.asarray(d.model, np.float32)
        prog.bind()
        prog.setUniformValue("uMVP", _qmat(MVP))
        prog.setUniformValue("uModel", _qmat(np.asarray(d.model, np.float32)))
        prog.setUniformValue("uColor", float(d.color[0]), float(d.color[1]),
                             float(d.color[2]))
        d.mesh.bind_draw(prog)
        g.glDrawArrays(d.mesh.mode, 0, d.mesh.count)
        d.mesh.vbo.release()

    # --------------------------------------------------------- camera tools
    def eye_pos(self):
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        d = np.array([cp * cy, cp * sy, sp])
        return self.tgt + self.dist * d

    def reset_view(self):
        self.tgt = np.array([30.0, -30.0, 110.0])
        self.dist = 1250.0
        self.yaw = math.radians(-55.0)
        self.pitch = math.radians(28.0)
        self.update()

    def resizeGL(self, w, h):
        self.proj = mat_persp(42.0, max(0.2, w / max(1.0, float(h))),
                              40.0, 4200.0)
        self.update()

    # ------------------------------------------------------------- events
    def mousePressEvent(self, e):
        self._mouse_prev = e.position()

    def mouseReleaseEvent(self, e):
        self._mouse_prev = None

    def mouseMoveEvent(self, e):
        if self._mouse_prev is None:
            return
        d = e.position() - self._mouse_prev
        self._mouse_prev = e.position()
        if e.buttons() & Qt.MouseButton.LeftButton:
            self.yaw -= d.x() * 0.006
            self.pitch += d.y() * 0.005
            self.pitch = min(1.45, max(-1.45, self.pitch))
        elif e.buttons() & (Qt.MouseButton.RightButton
                            | Qt.MouseButton.MiddleButton):
            # pan CAM: dịch target ngang ảnh
            s = math.radians(0.32)
            right = np.array([-math.sin(self.yaw), math.cos(self.yaw), 0])
            up = np.array([math.sin(self.pitch) * -math.cos(self.yaw),
                           math.sin(self.pitch) * -math.sin(self.yaw),
                           math.cos(self.pitch)])
            self.tgt = self.tgt - right * d.x() * self.dist * 0.0009 \
                - up * d.y() * self.dist * 0.0009
        self.update()

    def wheelEvent(self, e):
        dy = e.angleDelta().y()
        self.dist *= 0.92 if dy > 0 else 1.09
        self.dist = min(2600.0, max(260.0, self.dist))
        self.update()

    # bản cảnh báo khi GL lỗi (offscreen...)
    def paintEvent(self, e):
        if not self._fail:
            super().paintEvent(e)
            return
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(250, 250, 250))
        p.setPen(QColor(220, 90, 90))
        p.setFont(QFont("Segoe UI", 11))
        p.drawText(self.rect(), Qt.TextFlag.TextWordWrap,
                   "OpenGL không dùng được trong phiên này: "
                   + self._fail_msg)


def _qmat(A: np.ndarray):
    from PySide6.QtGui import QMatrix4x4
    return QMatrix4x4(*[float(x) for x in A.reshape(-1)])
