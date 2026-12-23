"""Generate watertight binary STL meshes for the updated single-servo internal latch components
sized to drop seamlessly onto B03 Ø580 funnel (Y = -40 mm) & B04 clevis (Y = +79 mm) with zero B08 collision!
"""

from __future__ import annotations

import math
import pathlib
import struct
import numpy as np

WEB_MODELS = pathlib.Path(r"f:\Desktop Folder\无人机钩爪\web\models")


def _box_tris(x0, y0, z0, x1, y1, z1) -> list[tuple]:
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    faces = [
        (0, 3, 2), (0, 2, 1),  # -Z
        (4, 5, 6), (4, 6, 7),  # +Z
        (0, 1, 5), (0, 5, 4),  # -Y
        (2, 3, 7), (2, 7, 6),  # +Y
        (0, 4, 7), (0, 7, 3),  # -X
        (1, 2, 6), (1, 6, 5),  # +X
    ]
    return [(v[a], v[b], v[c]) for a, b, c in faces]


def _cyl_tris(cx, cy, cz, r, h, axis="y", segs=32) -> list[tuple]:
    """Axis-aligned solid cylinder centered at (cx,cy,cz) with total length h."""
    tris = []
    half = 0.5 * h
    angles = [2.0 * math.pi * i / segs for i in range(segs)]
    def pt(a, s):
        ca, sa = r * math.cos(a), r * math.sin(a)
        if axis == "y":
            return (cx + ca, cy + s, cz + sa)
        if axis == "z":
            return (cx + ca, cy + sa, cz + s)
        return (cx + s, cy + ca, cz + sa)
    p_bot_c = (cx, cy - half, cz) if axis == "y" else ((cx, cy, cz - half) if axis == "z" else (cx - half, cy, cz))
    p_top_c = (cx, cy + half, cz) if axis == "y" else ((cx, cy, cz + half) if axis == "z" else (cx + half, cy, cz))
    for i in range(segs):
        a0, a1 = angles[i], angles[(i + 1) % segs]
        b0, b1 = pt(a0, -half), pt(a1, -half)
        t0, t1 = pt(a0, +half), pt(a1, +half)
        if axis == "y":
            tris += [(p_bot_c, b0, b1), (p_top_c, t1, t0), (b0, t0, t1), (b0, t1, b1)]
        else:
            tris += [(p_bot_c, b1, b0), (p_top_c, t0, t1), (b0, b1, t1), (b0, t1, t0)]
    return tris


def _ring_tris(cx, cy, cz, r_in, r_out, h, segs=40) -> list[tuple]:
    """Y-axis hollow cylindrical flange/ring centered at (cx,cy,cz)."""
    tris = []
    half = 0.5 * h
    angles = [2.0 * math.pi * i / segs for i in range(segs)]
    for i in range(segs):
        a0, a1 = angles[i], angles[(i + 1) % segs]
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        ob0 = (cx + r_out * c0, cy - half, cz + r_out * s0)
        ob1 = (cx + r_out * c1, cy - half, cz + r_out * s1)
        ot0 = (cx + r_out * c0, cy + half, cz + r_out * s0)
        ot1 = (cx + r_out * c1, cy + half, cz + r_out * s1)
        ib0 = (cx + r_in * c0, cy - half, cz + r_in * s0)
        ib1 = (cx + r_in * c1, cy - half, cz + r_in * s1)
        it0 = (cx + r_in * c0, cy + half, cz + r_in * s0)
        it1 = (cx + r_in * c1, cy + half, cz + r_in * s1)
        tris += [
            (ob0, ot0, ot1), (ob0, ot1, ob1),
            (ib0, ib1, it1), (ib0, it1, it0),
            (ot0, it0, it1), (ot0, it1, ot1),
            (ob0, ob1, ib1), (ob0, ib1, ib0),
        ]
    return tris


def _extrude_poly_z(pts_xy: list[tuple[float, float]], z0: float, z1: float) -> list[tuple]:
    """Extrude a simple CCW 2D polygon in XY along Z from z0 to z1 (ear-clip fan from centroid for star-shaped/convex)."""
    # Ensure CCW
    area = sum(pts_xy[i][0] * pts_xy[(i + 1) % len(pts_xy)][1] - pts_xy[(i + 1) % len(pts_xy)][0] * pts_xy[i][1] for i in range(len(pts_xy)))
    pts = list(pts_xy) if area >= 0 else list(reversed(pts_xy))
    # Ear clipping triangulation for arbitrary simple polygons
    idx = list(range(len(pts)))
    def cross2(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    def in_tri(p, a, b, c):
        return cross2(a, b, p) >= -1e-9 and cross2(b, c, p) >= -1e-9 and cross2(c, a, p) >= -1e-9
    cap_tris_idx = []
    guard = 0
    while len(idx) > 3 and guard < 2000:
        guard += 1
        found = False
        for k in range(len(idx)):
            i0, i1, i2 = idx[(k - 1) % len(idx)], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if cross2(a, b, c) <= 1e-9:
                continue
            if any(j not in (i0, i1, i2) and in_tri(pts[j], a, b, c) for j in idx):
                continue
            cap_tris_idx.append((i0, i1, i2))
            idx.pop(k)
            found = True
            break
        if not found:
            break
    if len(idx) == 3:
        cap_tris_idx.append((idx[0], idx[1], idx[2]))

    tris = []
    for a, b, c in cap_tris_idx:
        pa0, pb0, pc0 = (pts[a][0], pts[a][1], z0), (pts[b][0], pts[b][1], z0), (pts[c][0], pts[c][1], z0)
        pa1, pb1, pc1 = (pts[a][0], pts[a][1], z1), (pts[b][0], pts[b][1], z1), (pts[c][0], pts[c][1], z1)
        tris.append((pa0, pc0, pb0))
        tris.append((pa1, pb1, pc1))
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        p00, p10 = (x0, y0, z0), (x1, y1, z0)
        p01, p11 = (x0, y0, z1), (x1, y1, z1)
        tris.append((p00, p10, p11))
        tris.append((p00, p11, p01))
    return tris


def _write_binary_stl(path: pathlib.Path, tris: list[tuple]) -> None:
    buf = bytearray(84 + len(tris) * 50)
    buf[:80] = b"Route B Updated Internal Latch STL".ljust(80, b" ")
    struct.pack_into("<I", buf, 80, len(tris))
    off = 84
    for a, b, c in tris:
        va = np.array(a, dtype=np.float64)
        vb = np.array(b, dtype=np.float64)
        vc = np.array(c, dtype=np.float64)
        n = np.cross(vb - va, vc - va)
        nl = np.linalg.norm(n)
        if nl > 1e-12:
            n /= nl
        struct.pack_into("<12fH", buf, off, n[0], n[1], n[2], a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 0)
        off += 50
    path.write_bytes(bytes(buf))
    print(f"Wrote {path.name}: {len(tris)} tris, {path.stat().st_size // 1024} KB")


def main() -> None:
    # 1. B01_Latch_Housing_v2.STL (Exact B01 envelope Y=-40..+90 mm, front +Z cutaway window showing internals!)
    t_b01 = []
    t_b01 += _ring_tris(0, -35, 0, 18.0, 53.0, 10.0, segs=44)       # Bottom Ø106 mounting flange onto B03 funnel (Y=-40..-30)
    t_b01 += _box_tris(-46, -30, -24, 46, 70, -16)                 # Rear solid structural wall
    t_b01 += _box_tris(-46, -30, -24, -39, 70, 22)                 # Left solid side wall
    t_b01 += _box_tris(39, -30, -24, 46, 70, 22)                   # Right solid side wall
    t_b01 += _box_tris(-47, 63, -24, 47, 72, 22)                   # Top structural cap
    # Top twin clevis ears matching B04_Upper_Swivel_Clevis at Y=+79 mm
    t_b01 += _box_tris(-22, 72, -16, -12, 90, 16)
    t_b01 += _box_tris(12, 72, -16, 22, 90, 16)
    t_b01 += _cyl_tris(0, 80, 0, 6.5, 48.0, axis="x", segs=24)     # Top Ø13 cross-pin to B04
    # Lower Ø10 hardened jaw hinge pins at X=±20, Y=-10 mm
    t_b01 += _cyl_tris(-20, -10, -2, 4.5, 42.0, axis="z", segs=20)
    t_b01 += _cyl_tris(20, -10, -2, 4.5, 42.0, axis="z", segs=20)
    _write_binary_stl(WEB_MODELS / "B01_Latch_Housing_v2.STL", t_b01)

    # 2. B02_Load_Latch_Jaw_v2.STL (1-piece forged 42CrMo ┓ jaw, local origin at hinge (-20, -10, 0)!)
    jaw_l = [
        (-5.5, -5.5), (5.5, -5.5), (6.0, 7.0), (13.0, 17.0), (13.0, 22.5),
        (1.0, 21.0), (1.0, 26.5), (-3.5, 29.5), (-3.5, 51.0), (12.5, 51.0),
        (12.5, 55.5), (-8.5, 55.5), (-8.5, 22.5), (-5.5, 16.5),
    ]
    t_b02 = _extrude_poly_z(jaw_l, -8.5, 8.5)
    t_b02 += _cyl_tris(13.5, 51.5, 0, 3.0, 21.0, axis="z", segs=20)  # Top stainless roller pin
    _write_binary_stl(WEB_MODELS / "B02_Load_Latch_Jaw_v2.STL", t_b02)

    # 3. B11_DeadCenter_Collar.STL (Blue-green U-frame dead-center collar + front-right +Z U-fork + spring guide, origin at Y=48)
    t_b11 = []
    t_b11 += _box_tris(-36, -1, -10, 36, 5.5, 10)                  # Top bridge (Y=47..53.5)
    t_b11 += _box_tris(-36, -14, -10, -30, 2, 10)                  # Left outer dead-center locking prong
    t_b11 += _box_tris(30, -14, -10, 36, 2, 10)                    # Right outer dead-center locking prong
    # Front-left mechanical emergency manual pull-ring (below B08 battery pod, zero interference!)
    t_b11 += _box_tris(-36, -13, 8, -29, -8, 25)                   # Forward-left pull stem out of cutaway window
    t_b11 += _ring_tris(-32.5, -10.5, 34, 6.5, 11.0, 4.5, segs=24) # Ø22 mm emergency manual pull-ring
    t_b11 += _cyl_tris(0, 11, 0, 2.2, 15.0, axis="y", segs=16)     # Center spring guide rod
    # Coiled visual spring rings around guide rod
    for sy in (7.5, 10.5, 13.5, 16.5):
        t_b11 += _ring_tris(0, sy, 0, 4.2, 6.2, 1.5, segs=24)
    # Front-right (+Z) horizontal U-shaped slotted drive fork (clears ±X B08 battery pods completely!)
    t_b11 += _box_tris(12, -2, 8, 22, 6, 24)
    t_b11 += _box_tris(12, 4.5, 22, 22, 7.8, 38)                   # Upper fork rail
    t_b11 += _box_tris(12, -4.5, 22, 22, -1.2, 38)                 # Lower fork rail
    _write_binary_stl(WEB_MODELS / "B11_DeadCenter_Collar.STL", t_b11)

    # 4. B12_Arrowhead_Wedge.STL (Central solid orange ▲ spreader wedge + pull rod, origin at Y=48)
    wedge_xy = [
        (0.0, -9.5), (-20.5, -19.0), (-20.5, -26.5), (-16.8, -26.5),
        (-16.8, -20.5), (16.8, -20.5), (16.8, -26.5), (20.5, -26.5), (20.5, -19.0),
    ]
    t_b12 = _extrude_poly_z(wedge_xy, -7.5, 7.5)
    t_b12 += _cyl_tris(0, -5.0, 0, 2.2, 11.0, axis="y", segs=16)
    _write_binary_stl(WEB_MODELS / "B12_Arrowhead_Wedge.STL", t_b12)

    # 5. B13_Release_Servo_Horn.STL (Compact 1.6 N·m micro-servo mounted on +Z face clear of B08 pods, horn engaging B11 U-fork!)
    t_b13 = []
    t_b13 += _box_tris(24, 34, 24, 46, 68, 48)                     # Micro-servo body on +Z front-right
    t_b13 += _box_tris(18, 63, 18, 30, 69, 34)                     # Upper mounting bracket to B01
    t_b13 += _box_tris(18, 32, 18, 30, 38, 34)                     # Lower mounting bracket to B01
    t_b13 += _cyl_tris(24, 52, 36, 5.2, 7.0, axis="x", segs=20)    # Output shaft hub on -X face of servo
    # Crank horn extending in -Z/-Y to roller pin inside B11 fork at (X=17, Y=49, Z=30)
    t_b13 += _box_tris(18.5, 47, 28, 22.5, 53, 38)
    t_b13 += _cyl_tris(17, 49.5, 30, 3.0, 12.0, axis="x", segs=20) # Steel roller pin inside U-fork!
    _write_binary_stl(WEB_MODELS / "B13_Release_Servo_Horn.STL", t_b13)

    # 6. B14_Load_Interlock_Switch.STL (Top hardware load-interlock micro-switch pod right beside B04 clevis ears!)
    t_b14 = []
    t_b14 += _box_tris(22, 72, -10, 44, 86, 10)                    # Switch pod bolted atop B01 cap
    t_b14 += _cyl_tris(16, 79, 0, 2.6, 12.0, axis="x", segs=16)    # Plunger engaging B04 load clevis
    _write_binary_stl(WEB_MODELS / "B14_Load_Interlock_Switch.STL", t_b14)


if __name__ == "__main__":
    main()
