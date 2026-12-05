# -*- coding: utf-8 -*-
"""
Lưới hình khối dựng bằng numpy — không dùng tệp mô hình ngoài.

Mỗi mesh là (positions (n,3), normals (n,3)) kiểu float32.
Hộp: kích thước (dx, dy, dz), đặt tâm XY tại gốc, đáy z=0.
Trụ: trục Z từ 0→h. Chuẩn bị cho gl3d đủ hình khối của sàn thí nghiệm.
"""
from __future__ import annotations

import math

import numpy as np


def _face_tris(p0, p1, p2, p3, n):
    """Một mặt phẳng tứ giác → 2 tam giác CCW nhìn từ phía pháp tuyến n."""
    v = np.array([p0, p3, p2, p0, p2, p1], np.float32)
    nn = np.array([n] * 6, np.float32)
    return v, nn


def box(dx: float, dy: float, dz: float):
    """Hộp: tâm XY tại (0,0), z từ 0 lên dz. Trả positions, normals."""
    x0, x1 = -dx / 2, dx / 2
    y0, y1 = -dy / 2, dy / 2
    z0, z1 = 0.0, dz
    P = dict(tlf=(x0, y1, z1), trf=(x1, y1, z1), brf=(x1, y0, z1), blf=(x0, y0, z1),
             tlb=(x0, y1, z0), trb=(x1, y1, z0), brb=(x1, y0, z0), blb=(x0, y0, z0))
    faces = [
        ("top", "tlf", "trf", "brf", "blf", (0, 0, 1)),
        ("front", "blf", "brf", "brb", "blb", (0, -1, 0)),
        ("back", "trb", "trf", "tlf", "tlb", (0, 1, 0)),
        ("right", "trf", "trb", "brb", "brf", (1, 0, 0)),
        ("left", "tlb", "tlf", "blf", "blb", (-1, 0, 0)),
        ("bottom", "blb", "brb", "trb", "tlb", (0, 0, -1)),
    ]
    vs, ns = [], []
    nm = {k: np.array(v, np.float32) for k, v in P.items()}
    for _f, a, b, c, d, n in faces:
        v, nn = _face_tris(nm[a], nm[b], nm[c], nm[d], np.array(n, np.float32))
        vs.append(v)
        ns.append(nn)
    return np.vstack(vs), np.vstack(ns)


def cyl(r: float, h: float, seg: int = 24, caps=True, z0=0.0):
    """Trụ tròn trục Z: từ z0 → z0+h, đáy tâm 0; radius r."""
    ang = np.linspace(0, 2 * np.pi, seg + 1)
    vs, ns = [], []
    zb, zt = z0, z0 + h
    for i in range(seg):
        a0, a1 = ang[i], ang[i + 1]
        p00 = (r * np.cos(a0), r * np.sin(a0), zb)
        p01 = (r * np.cos(a1), r * np.sin(a1), zb)
        p10 = (r * np.cos(a0), r * np.sin(a0), zt)
        p11 = (r * np.cos(a1), r * np.sin(a1), zt)
        n0 = (np.cos(a0), np.sin(a0), 0.0)
        n1 = (np.cos(a1), np.sin(a1), 0.0)
        v = np.array([p00, p01, p11, p00, p11, p10], np.float32)
        nn = np.array([n0, n1, n1, n0, n1, n0], np.float32)  # đủ gần đúng
        vs.append(v)
        ns.append(nn)
    if caps:
        # nắp trên/nửa dưới (tam giác quạt)
        for zz, up in ((zt, True), (zb, False)):
            n = np.array([0.0, 0.0, 1 if up else -1], np.float32)
            for i in range(seg):
                a0, a1 = ang[i], ang[i + 1]
                c = (0.0, 0.0, zz)
                p0 = (r * np.cos(a0), r * np.sin(a0), zz)
                p1 = (r * np.cos(a1), r * np.sin(a1), zz)
                if up:
                    tri = [c, p0, p1]
                else:
                    tri = [c, p1, p0]
                vs.append(np.array(tri, np.float32))
                ns.append(np.array([n] * 3, np.float32))
    return np.vstack(vs), np.vstack(ns)


def line_grid(x0, x1, y0, y1, step):
    """Lưới sàn dạng các đoạn thẳng (dùng GL_LINES)."""
    pts = []
    x = x0
    while x <= x1 + 1e-6:
        pts += [(x, y0, 0), (x, y1, 0)]
        x += step
    y = y0
    while y <= y1 + 1e-6:
        pts += [(x0, y, 0), (x1, y, 0)]
        y += step
    v = np.array(pts, np.float32)
    return v, np.zeros_like(v)


def line_segment(p0, p1):
    v = np.array([p0, p1], np.float32)
    return v, np.zeros_like(v)


def polyline(pts):
    v = np.array(pts, np.float32)
    return v, np.zeros_like(v)


def ring(r: float, seg: int = 48, z=0.0):
    a = np.linspace(0, 2 * np.pi, seg + 1)
    pts = [(r * np.cos(a[i]), r * np.sin(a[i]), z) for i in range(seg)]
    pts.append(pts[0])
    return polyline(pts)


def triad(length=40.0):
    """Trục X (đỏ), Y (lục), Z (xanh) — vẽ bằng GL_LINES, màu ở callers."""
    v = np.zeros((6, 3), np.float32)
    v[1] = (length, 0, 0)
    v[3] = (0, length, 0)
    v[5] = (0, 0, length)
    return v, np.zeros_like(v)


def funnel_spiral(r0, r1, h, turns=1.5, seg=64):
    """Dòng xoắn ốc (trang trí đường chạy băng tải, dùng GL_LINES)."""
    a = np.linspace(0, turns * 2 * np.pi, seg)
    t = np.linspace(0, 1, seg)
    pts = [(r0 + (r1 - r0) * tt * np.cos(ai), (r0 + (r1 - r0) * tt) * np.sin(ai),
            h * tt) for ai, tt in zip(a, t)]
    return polyline(pts)


# ==================================================================esticđ warped
def lathe(profile, seg=28, bottom_cap=True, top_cap=True):
    """Quay biên dạng quanh trục Z (mẫu tiện/lathe). profile: [(r, z), ...]
    từ z thấp lên cao (r ≥ 0), pháp tuyến theo từng đoạn biên dạng —
    đủ mượt cho 4-8 điểm mỗi cung. Nắp đỉnh/đáy có thể tắt (dùng cho
    thân ẩn trong vật khác — tránh z-fight nan hoa)."""
    P = [(float(r), float(z)) for r, z in profile]
    n = len(P)
    ang = np.linspace(0.0, 2.0 * np.pi, seg + 1)
    ca, sa = np.cos(ang), np.sin(ang)
    vs, ns = [], []

    def emit(a0i, a1i, p0, p1, n2d):
        """2 tam giác của chấu góc (a0→a1) giữa hai tầng biên dạng.
        Winding tự chọn hướng ra ngoài (so với pháp tuyến hình học)."""
        A = (P[p0][0] * ca[a0i], P[p0][0] * sa[a0i], P[p0][1])
        B = (P[p0][0] * ca[a1i], P[p0][0] * sa[a1i], P[p0][1])
        C = (P[p1][0] * ca[a1i], P[p1][0] * sa[a1i], P[p1][1])
        D = (P[p1][0] * ca[a0i], P[p1][0] * sa[a0i], P[p1][1])
        nr, nz = float(n2d[0]), float(n2d[1])
        nn = (nr * ca, nr * sa, np.full(seg + 1, nz, np.float32))

        def put(tri, nrm):
            vs.append(np.array(tri, np.float32))
            ns.append(np.array(nrm, np.float32))
        # chuẩn hóa: chấu A→B (a0i<a1i, CCW nhìn từ +z). Outward =
        # cross(B-A, C-A) · hướng ra (tại góc giữa a0,a1)
        st = 0.5 * (ang[a0i] + ang[a1i])
        rad = max(P[p0][0], P[p1][0], 1e-9)
        out_dir = np.array([np.cos(st), np.sin(st), 0.0])
        e1 = np.array(B, float) - np.array(A, float)
        e2 = np.array(C, float) - np.array(A, float)
        f = np.cross(e1, e2)
        n1 = (nn[0][a0i], nn[1][a0i], nn[2][a0i])
        n2 = (nn[0][a1i], nn[1][a1i], nn[2][a1i])
        if float(f @ out_dir) >= 0.0:
            put([A, B, C], [n1, n2, n2])
            put([A, C, D], [n1, n2, n1])
        else:
            put([A, C, B], [n1, n2, n2])
            put([A, D, C], [n1, n2, n1])

    for i in range(n - 1):
        r0, z0 = P[i]
        r1, z1 = P[i + 1]
        if abs(r0) < 1e-9 and abs(r1) < 1e-9:
            continue
        dr, dz = r1 - r0, z1 - z0
        if abs(dr) < 1e-9 and abs(dz) < 1e-9:
            continue                        # đoạn suy biến (điểm trùng)
        # biên dạng CCW (đi từ đáy lên theo mặt ngoài): pháp tuyến ngoài
        # trong mặt (r,z) là (dz, −dr) — đúng cả thân đứng lẫn vành phẳng.
        v = np.array([dz, -dr], float)
        nn = np.linalg.norm(v)
        nv = v / nn if nn > 1e-12 else np.array([1.0, 0.0])
        if abs(r0) < 1e-9:                     # đỉnh 1 điểm → pháp tuyến qui về trục nhọn
            nv = np.array([dz, -2.0 * dr], float)
            nv = nv / (np.linalg.norm(nv) + 1e-12)
        for k in range(seg):
            emit(k, k + 1, i, i + 1, nv)
    if bottom_cap and P[0][0] > 1e-6:           # nắp đáy (pháp tuyến −z)
        c = (0.0, 0.0, P[0][1])
        nb = np.array([0.0, 0.0, -1.0], np.float32)
        for k in range(seg):
            pa = (P[0][0] * ca[k], P[0][0] * sa[k], P[0][1])
            pb = (P[0][0] * ca[k + 1], P[0][0] * sa[k + 1], P[0][1])
            vs.append(np.array([c, pb, pa], np.float32))
            ns.append(np.array([nb] * 3, np.float32))
    if top_cap and P[-1][0] > 1e-6:             # nắp đỉnh (+z)
        c = (0.0, 0.0, P[-1][1])
        nt = np.array([0.0, 0.0, 1.0], np.float32)
        for k in range(seg):
            pa = (P[-1][0] * ca[k], P[-1][0] * sa[k], P[-1][1])
            pb = (P[-1][0] * ca[k + 1], P[-1][0] * sa[k + 1], P[-1][1])
            vs.append(np.array([c, pa, pb], np.float32))
            ns.append(np.array([nt] * 3, np.float32))
    return np.vstack(vs), np.vstack(ns)


def arc_profile(r, h, n_arc=4):
    """Biên dạng trống 'puck' bo mép trên + dưới (dùng cho lathe)."""
    lb = r * 0.18
    ll = h * 0.18
    pts = [(0.001, 0.0), (r - lb, 0.0)]
    for i in range(1, n_arc + 1):                # arc đáy: góc −90°→0°
        a = math.radians(-90.0 + 90.0 * i / n_arc)
        pts.append((r - lb + lb * math.cos(a), lb + lb * math.sin(a)))
    pts.append((r, h - ll))                      # cạnh bên thẳng
    for i in range(1, n_arc + 1):                # arc đỉnh: 0°→90°
        a = math.radians(90.0 * i / n_arc)
        pts.append((r - lb + lb * math.cos(a),
                    h - ll + ll * math.sin(a)))
    pts.append((0.001, h))
    return pts


def sweep_tube(L, r0, r1, sag=0.0, seg_r=18, seg_l=10):
    """Ống cong: đi từ (0,0,0) → (0, sag, L) theo parabol phồng về +y,
    bán kính nội suy r0→r1. Gắn vào khớp bằng place(p+đầu, d, 1, 1) —
    giữ đúng hình dáng khi khớp quay."""
    vs, ns = [], []

    def cen(s):
        return np.array([0.0, sag * 4.0 * s * (1.0 - s), L * s])

    def frame(s):
        t = cen(min(1.0, s + 1e-4)) - cen(max(0.0, s - 1e-4))
        t = t / (np.linalg.norm(t) + 1e-12)
        u = np.array([1.0, 0.0, 0.0])            # binormal cố định mặt cong
        v = np.cross(t, u)
        v = v / (np.linalg.norm(v) + 1e-12)
        return t, u, v

    ang = np.linspace(0.0, 2.0 * np.pi, seg_r + 1)
    for i in range(seg_l):
        s0, s1 = i / seg_l, (i + 1) / seg_l
        c0, c1 = cen(s0), cen(s1)
        t0, u0, v0 = frame(s0)
        t1, u1, v1 = frame(s1)
        R0 = r0 + (r1 - r0) * s0
        R1 = r0 + (r1 - r0) * s1
        for k in range(seg_r):
            a0, a1 = ang[k], ang[k + 1]
            p000 = c0 + u0 * R0 * math.cos(a0) + v0 * R0 * math.sin(a0)
            p010 = c0 + u0 * R0 * math.cos(a1) + v0 * R0 * math.sin(a1)
            p100 = c1 + u1 * R1 * math.cos(a0) + v1 * R1 * math.sin(a0)
            p110 = c1 + u1 * R1 * math.cos(a1) + v1 * R1 * math.sin(a1)
            n00 = u0 * math.cos(a0) + v0 * math.sin(a0)
            n01 = u0 * math.cos(a1) + v0 * math.sin(a1)
            n10 = u1 * math.cos(a0) + v1 * math.sin(a0)
            n11 = u1 * math.cos(a1) + v1 * math.sin(a1)
            vs.append(np.array([p000, p010, p110], np.float32))
            vs.append(np.array([p000, p110, p100], np.float32))
            ns.append(np.array([n00, n01, n11], np.float32))
            ns.append(np.array([n00, n11, n10], np.float32))
    # hai nắp tròn (± pháp tuyến tiếp tuyến đầu/cuối)
    for cap_s, cap_dir in ((0.0, -1), (1.0, +1)):
        c = cen(cap_s)
        t, u, v = frame(cap_s)
        R = r0 if cap_s == 0.0 else r1
        ncap = t * cap_dir
        for k in range(seg_r):
            pa = c + u * R * math.cos(ang[k]) + v * R * math.sin(ang[k])
            pb = c + u * R * math.cos(ang[k + 1]) + v * R * math.sin(ang[k + 1])
            vs.append(np.array([c, pb, pa] if cap_dir < 0 else [c, pa, pb],
                               np.float32))
            ns.append(np.array([ncap] * 3, np.float32))
    return np.vstack(vs), np.vstack(ns)


def disc(r, thick, seg=28):
    """Đĩa phẳng tròn (flange) — lathe ngắn."""
    return lathe([(0.001, 0.0), (r, 0.0), (r, thick), (0.001, thick)], seg)

