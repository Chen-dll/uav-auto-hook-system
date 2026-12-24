"""Build watertight binary STL for B06_Side_Ground_Pyramid_v7.STL (Standalone Side Foldable Orange Pyramid Target Stand).

Coordinate convention (SolidWorks Y-up, mm, matching web/app.js ASSEMBLY_B):
- Origin at top socket plane Y = 0 (so in ASSEMBLY_B at pos [0, -240, 0], top collar sits right under B10 at Y=-232
  and feet rest on the ground at Y_local = -420 -> Y_world = -660 mm).
- Actually let's check B05_Target_Mushroom_Stem_v2.STL local Y span:
  B05 at [0, 0, 0] has head at Y=+14..+60, shank down to Y=-240..-300.
  In ASSEMBLY_B: B10 is at [0, -232, 0], B06 is at [0, -240, 0].
  So in B06 local coords:
  - Top quick-release slotted collar: Y = -18 .. +8 mm (outer R = 58 mm, inner R = 25 mm, with a 28 mm side exit slot on +Z for the slack lifting sling!)
  - 3 vented orange triangular pyramid wings at 0°, 120°, 240° (rotated 30° so the +Z slot sits cleanly between two wings!):
    Top edge at R = 56 mm, Y = 0 mm; bottom outer tip at R = 260 mm, Y = -420 mm.
    Each wing is a structural A-frame (2 outer struts + bottom cross-bar + middle stiffener + large triangular wind-vent window!)
    so FC200 downwash & 6-level mountain gusts pass straight through!
  - 3 wide ground foot pads with stake holes at R = 260 mm, Y = -420..-412 mm + 3 L-shaped ground stakes visual cues!
"""
from __future__ import annotations

import math
import pathlib
import struct
import numpy as np

ROOT = pathlib.Path(r"f:\Desktop Folder\无人机钩爪")
OUT_STL = ROOT / "web" / "models" / "B06_Side_Ground_Pyramid_v7.STL"


def _add_quad(tris: list, p0, p1, p2, p3):
    tris.append((p0, p1, p2))
    tris.append((p0, p2, p3))


def _box_tris(x0, y0, z0, x1, y1, z1) -> list:
    a, b = min(x0, x1), max(x0, x1)
    c, d = min(y0, y1), max(y0, y1)
    e, f = min(z0, z1), max(z0, z1)
    v = [
        (a, c, e), (b, c, e), (b, d, e), (a, d, e),
        (a, c, f), (b, c, f), (b, d, f), (a, d, f),
    ]
    t = []
    _add_quad(t, v[0], v[3], v[2], v[1])
    _add_quad(t, v[4], v[5], v[6], v[7])
    _add_quad(t, v[0], v[1], v[5], v[4])
    _add_quad(t, v[2], v[3], v[7], v[6])
    _add_quad(t, v[1], v[2], v[6], v[5])
    _add_quad(t, v[3], v[0], v[4], v[7])
    return t


def _beam_between(p0, p1, w: float, h: float) -> list:
    """Rectangular structural beam connecting 3D points p0 and p1 with cross-section w x h."""
    a = np.array(p0, dtype=np.float64)
    b = np.array(p1, dtype=np.float64)
    d = b - a
    L = np.linalg.norm(d)
    if L < 1e-6:
        return []
    u = d / L
    ref = np.array([0.0, 1.0, 0.0]) if abs(u[1]) < 0.92 else np.array([1.0, 0.0, 0.0])
    v = np.cross(u, ref)
    v /= np.linalg.norm(v)
    n = np.cross(u, v)

    hw, hh = 0.5 * w, 0.5 * h
    c0 = [
        tuple(a - hw * v - hh * n),
        tuple(a + hw * v - hh * n),
        tuple(a + hw * v + hh * n),
        tuple(a - hw * v + hh * n),
    ]
    c1 = [
        tuple(b - hw * v - hh * n),
        tuple(b + hw * v - hh * n),
        tuple(b + hw * v + hh * n),
        tuple(b - hw * v + hh * n),
    ]
    t = []
    # End caps
    _add_quad(t, c0[0], c0[3], c0[2], c0[1])
    _add_quad(t, c1[0], c1[1], c1[2], c1[3])
    # 4 sides
    for i in range(4):
        j = (i + 1) % 4
        _add_quad(t, c0[i], c0[j], c1[j], c1[i])
    return t


def _slotted_ring_tris(cy, r_in, r_out, h, slot_angle_deg=90.0, slot_half_deg=18.0, segs=48) -> list:
    """Hollow Y-axis ring with a clean side pass-through slot around slot_angle_deg (for slack lifting sling exit!)."""
    tris = []
    half = 0.5 * h
    a_start = math.radians(slot_angle_deg + slot_half_deg)
    a_end = math.radians(slot_angle_deg + 360.0 - slot_half_deg)
    angles = [a_start + (a_end - a_start) * i / segs for i in range(segs + 1)]
    for i in range(segs):
        a0, a1 = angles[i], angles[i + 1]
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        ob0, ob1 = (r_out * c0, cy - half, r_out * s0), (r_out * c1, cy - half, r_out * s1)
        ot0, ot1 = (r_out * c0, cy + half, r_out * s0), (r_out * c1, cy + half, r_out * s1)
        ib0, ib1 = (r_in * c0, cy - half, r_in * s0), (r_in * c1, cy - half, r_in * s1)
        it0, it1 = (r_in * c0, cy + half, r_in * s0), (r_in * c1, cy + half, r_in * s1)
        tris += [
            (ob0, ot0, ot1), (ob0, ot1, ob1),
            (ib0, ib1, it1), (ib0, it1, it0),
            (ot0, it0, it1), (ot0, it1, ot1),
            (ob0, ob1, ib1), (ob0, ib1, ib0),
        ]
    # Close the two slot end faces
    for a, flip in [(angles[0], False), (angles[-1], True)]:
        c, s = math.cos(a), math.sin(a)
        ob, ot = (r_out * c, cy - half, r_out * s), (r_out * c, cy + half, r_out * s)
        ib, it = (r_in * c, cy - half, r_in * s), (r_in * c, cy + half, r_in * s)
        if not flip:
            _add_quad(tris, ob, ib, it, ot)
        else:
            _add_quad(tris, ob, ot, it, ib)
    return tris


def _cyl_y_tris(cx, cy, cz, r, h, segs=24) -> list:
    tris = []
    half = 0.5 * h
    angles = [2.0 * math.pi * i / segs for i in range(segs)]
    bot_c, top_c = (cx, cy - half, cz), (cx, cy + half, cz)
    for i in range(segs):
        a0, a1 = angles[i], angles[(i + 1) % segs]
        b0 = (cx + r * math.cos(a0), cy - half, cz + r * math.sin(a0))
        b1 = (cx + r * math.cos(a1), cy - half, cz + r * math.sin(a1))
        t0 = (cx + r * math.cos(a0), cy + half, cz + r * math.sin(a0))
        t1 = (cx + r * math.cos(a1), cy + half, cz + r * math.sin(a1))
        tris += [(b0, t0, t1), (b0, t1, b1), (top_c, t0, t1), (bot_c, b1, b0)]
    return tris


def _write_binary_stl(path: pathlib.Path, tris: list) -> None:
    buf = bytearray(84 + len(tris) * 50)
    buf[:80] = b"B06 Standalone Side Foldable Orange Pyramid Target Stand v7".ljust(80, b" ")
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
    tris = []

    # 1. Top Quick-Release Slotted Nylon Socket & Collar (Y = -20..+6 mm, +Z 36-deg exit slot for slack 3T sling!)
    tris += _slotted_ring_tris(cy=-7.0, r_in=23.0, r_out=60.0, h=26.0, slot_angle_deg=90.0, slot_half_deg=20.0, segs=48)
    # Upper lip ring holding B10 optical target ring cleanly
    tris += _slotted_ring_tris(cy=4.0, r_in=25.0, r_out=70.0, h=6.0, slot_angle_deg=90.0, slot_half_deg=18.0, segs=48)

    # 2. 3 Foldable Vented Orange Pyramid Wings (centered at 210°, 330°, 90°? Put wings at -30°, 90°? Wait: +Z is 90°!
    #    Keep +Z (90°) OPEN for the sling pass-through slot! So place the 3 wings at 210°, 330°, and 270°?
    #    Better: 3 symmetric wings at 150°, 270°, 30° (120° apart -> gap right at 90° (+Z) for sling exit!)
    wing_angles_deg = [30.0, 150.0, 270.0]
    y_top = -14.0
    y_mid = -215.0
    y_bot = -416.0
    r_top = 56.0
    r_bot = 255.0

    # Each wing is a wide 64°-arc flared A-frame triangular panel with a large central wind-vent window!
    for deg in wing_angles_deg:
        a_c = math.radians(deg)
        a_l = math.radians(deg - 24.0)
        a_r = math.radians(deg + 24.0)
        a_tl = math.radians(deg - 16.0)
        a_tr = math.radians(deg + 16.0)

        p_tl = (r_top * math.cos(a_tl), y_top, r_top * math.sin(a_tl))
        p_tr = (r_top * math.cos(a_tr), y_top, r_top * math.sin(a_tr))
        p_bl = (r_bot * math.cos(a_l), y_bot, r_bot * math.sin(a_l))
        p_br = (r_bot * math.cos(a_r), y_bot, r_bot * math.sin(a_r))
        p_bc = ((r_bot + 12.0) * math.cos(a_c), y_bot, (r_bot + 12.0) * math.sin(a_c))

        # Outer left & right sloped wing rails (heavy 18x12 mm folded-plate/rib section)
        tris += _beam_between(p_tl, p_bl, 22.0, 10.0)
        tris += _beam_between(p_tr, p_br, 22.0, 10.0)
        # Bottom wide foot bar + middle cross-tie (leaving a huge triangular wind-vent cutout in the center!)
        tris += _beam_between(p_bl, p_br, 18.0, 12.0)
        p_ml = (0.5 * (p_tl[0] + p_bl[0]), y_mid, 0.5 * (p_tl[2] + p_bl[2]))
        p_mr = (0.5 * (p_tr[0] + p_br[0]), y_mid, 0.5 * (p_tr[2] + p_br[2]))
        tris += _beam_between(p_ml, p_mr, 14.0, 10.0)
        # Upper solid gusset triangle near top collar (for high stiffness when funnel slides over)
        p_ul = (p_tl[0] * 0.72 + p_bl[0] * 0.28, y_top * 0.72 + y_bot * 0.28, p_tl[2] * 0.72 + p_bl[2] * 0.28)
        p_ur = (p_tr[0] * 0.72 + p_br[0] * 0.28, y_top * 0.72 + y_bot * 0.28, p_tr[2] * 0.72 + p_br[2] * 0.28)
        tris += _beam_between(p_ul, p_ur, 20.0, 10.0)
        tris += _beam_between(p_tl, p_ur, 14.0, 8.0)
        tris += _beam_between(p_tr, p_ul, 14.0, 8.0)

        # Ground anti-wind foot pad + stake collar at outer center of each wing
        fx, fz = (r_bot + 18.0) * math.cos(a_c), (r_bot + 18.0) * math.sin(a_c)
        tris += _cyl_y_tris(fx, y_bot - 2.0, fz, 34.0, 8.0, segs=24)
        # Ground stake pin boss (L-shaped stake head protruding above pad)
        tris += _cyl_y_tris(fx, y_bot + 14.0, fz, 6.0, 26.0, segs=14)
        tris += _beam_between((fx, y_bot + 26.0, fz), (fx + 18.0 * math.cos(a_c), y_bot + 26.0, fz + 18.0 * math.sin(a_c)), 9.0, 9.0)

    # 3. 2 Lower Perimeter Folding Brace Struts (connecting 150°-270° and 270°-30°, leaving 30°-150° (+Z) WIDE OPEN for sling exit!)
    for d0, d1 in [(150.0, 270.0), (270.0, 30.0)]:
        a0, a1 = math.radians(d0), math.radians(d1)
        q0 = (r_bot * 0.78 * math.cos(a0), y_bot + 72.0, r_bot * 0.78 * math.sin(a0))
        q1 = (r_bot * 0.78 * math.cos(a1), y_bot + 72.0, r_bot * 0.78 * math.sin(a1))
        tris += _beam_between(q0, q1, 11.0, 11.0)

    _write_binary_stl(OUT_STL, tris)


if __name__ == "__main__":
    main()
