"""Render upgraded annotated slow-motion cutaway video of the real contact-physics latch testbed.

- Stage 1 (Insertion & auto-lock): 0.30x slow-motion so cone entry, jaw swing (21.3 deg), snap-close, and wedge drop are crystal clear!
- Stage 2 (200 kg power-off hold + +/-800 N vibration + 0g drop): 1.0x real-time!
- Stage 3 (200 kg loaded false-trigger + auto-reset): 0.70x!
- Stage 4 (Touchdown offload & safe release): 0.30x slow-motion so collar lift, jaw opening, and stem drop are crystal clear!
- Crisp Chinese top HUD bar + bottom color legend composited onto every frame.
"""

from __future__ import annotations

import math
import pathlib
import struct
import subprocess
import zlib
import numpy as np
import mujoco

from latch_mechanism_test import OUT_DIR, WEB_MEDIA, build_latch_testbed_xml


BANNER_SPECS = [
    ("s1_enter",  "阶段 1 / 4 · 断电被动挂钩（蘑菇头顶开双钩舌）", "0.3× 慢放拆解", "#ef4444", "载重：0 N（对接冲入）", "电源：全断电 · 球头顺 32° 斜面推开双红钩舌"),
    ("s1_lock",   "阶段 1 / 4 · 过肩回弹 + 死点锁套自动落位",       "0.3× 慢放拆解", "#22c55e", "载重：0 N（机械自锁）", "电源：全断电 · 钩舌回弹抱死，绿锁套弹下箍紧外侧"),
    ("s2_hold",   "阶段 2 / 4 · 200 kg 全断电悬吊测试",             "1.0× 常速",     "#22c55e", "载重：1,962 N（200 kg）", "电源：全断电 · 纯机械下铰链自咬紧 + 6° 倒扣承重"),
    ("s2_vib",    "阶段 2 / 4 · 200 kg 断电 + 剧烈震动冲击",        "1.0× 常速",     "#22c55e", "载重：1,962 ± 800 N（14 Hz）", "电源：全断电 · 峰值冲击 2,762 N，最大滑移 1.36 mm"),
    ("s2_zerog",  "阶段 2 / 4 · 突发 0g 失重跌落防抖测试",          "0.6× 慢放",     "#22c55e", "载重：0 N（瞬间失重）", "电源：全断电 · 绿死点锁套从外侧物理箍死，震不开"),
    ("s3_pre",    "阶段 3 / 4 · 200 kg 带载误触脱钩测试（准备）",   "0.7× 慢放",     "#f59e0b", "载重：1,962 N（200 kg）", "即将满额误触发 35 N 脱钩舵机，检验空中防误开"),
    ("s3_fire",   "阶段 3 / 4 · 200 kg 带载满额误触舵机（锁死！）", "0.7× 慢放",     "#f59e0b", "载重：1,962 N（200 kg）", "误触 35 N 提起绿套 → 15.7 N·m 自咬紧锁死，拉不开！"),
    ("s3_reset",  "阶段 3 / 4 · 误触结束，死点锁套自动弹回锁死",    "0.7× 慢放",     "#f59e0b", "载重：1,962 N（200 kg）", "误触信号撤销 · 绿锁套靠弹簧自动弹回恢复双保险"),
    ("s4_off",    "阶段 4 / 4 · 货物触地卸力，解除自咬紧",          "0.25× 慢放",    "#38bdf8", "载重：0 N（已落地卸力）", "向下拉力归零，15.7 N·m 自咬紧力矩随之消失"),
    ("s4_rel",    "阶段 4 / 4 · 右上舵机提绿套 → 开双爪 → 顺畅脱出", "0.08× 超慢放拆解", "#38bdf8", "载重：0 N（安全脱钩）", "右上橙色微舵机旋臂拉起绿套并推开红钩舌，顶杆滑出"),
]


def _read_png_rgb(path: pathlib.Path) -> np.ndarray:
    """Minimal pure-Python PNG reader (8-bit RGB/RGBA, non-interlaced) using zlib + numpy."""
    b = path.read_bytes()
    assert b[:8] == b"\x89PNG\r\n\x1a\n"
    pos = 8
    idat = bytearray()
    w = h = ct = 0
    while pos < len(b):
        length = struct.unpack_from("!I", b, pos)[0]
        ctype = b[pos + 4 : pos + 8]
        data = b[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if ctype == b"IHDR":
            w, h, bitd, ct = struct.unpack_from("!IIBB", data, 0)
            assert bitd == 8 and ct in (2, 6)
        elif ctype == b"IDAT":
            idat.extend(data)
        elif ctype == b"IEND":
            break
    bpp = 3 if ct == 2 else 4
    raw = zlib.decompress(bytes(idat))
    stride = w * bpp
    out = np.zeros((h, stride), dtype=np.uint8)
    for y in range(h):
        f = raw[y * (stride + 1)]
        row = np.frombuffer(raw, dtype=np.uint8, count=stride, offset=y * (stride + 1) + 1).astype(np.int32)
        prev = out[y - 1].astype(np.int32) if y > 0 else np.zeros(stride, dtype=np.int32)
        if f == 0:
            recon = row
        elif f == 1:
            recon = row.copy()
            for x in range(bpp, stride):
                recon[x] = (recon[x] + recon[x - bpp]) & 0xFF
        elif f == 2:
            recon = (row + prev) & 0xFF
        elif f == 3:
            recon = row.copy()
            for x in range(stride):
                a = recon[x - bpp] if x >= bpp else 0
                recon[x] = (recon[x] + ((a + prev[x]) >> 1)) & 0xFF
        elif f == 4:
            recon = row.copy()
            for x in range(stride):
                a = int(recon[x - bpp]) if x >= bpp else 0
                bv = int(prev[x])
                c = int(prev[x - bpp]) if x >= bpp else 0
                p = a + bv - c
                pa, pb, pc = abs(p - a), abs(p - bv), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (bv if pb <= pc else c)
                recon[x] = (recon[x] + pr) & 0xFF
        else:
            raise ValueError(f"Unsupported PNG filter {f}")
        out[y] = recon.astype(np.uint8)
    img = out.reshape(h, w, bpp)
    return img[:, :, :3].copy()


def _render_hud_banners() -> tuple[dict[str, np.ndarray], np.ndarray]:
    """Render all 10 top banners (800x84) + 1 bottom legend (800x36) in a single Edge headless screenshot!"""
    W = 800
    H_HDR = 84
    H_FTR = 36
    total_h = len(BANNER_SPECS) * H_HDR + H_FTR

    blocks = []
    for key, title, speed, color, load_txt, detail in BANNER_SPECS:
        blocks.append(f"""
        <div class="bar" style="height:{H_HDR}px;">
          <div class="row1">
            <div class="left"><span class="dot" style="background:{color};"></span><span class="title">{title}</span></div>
            <span class="badge" style="border-color:{color};color:{color};">{speed}</span>
          </div>
          <div class="row2">
            <span class="load">{load_txt}</span>
            <span class="detail">{detail}</span>
          </div>
        </div>""")

    blocks.append(f"""
    <div class="ftr" style="height:{H_FTR}px;">
      <span><i style="background:#facc15"></i>金：6°倒扣蘑菇头</span>
      <span><i style="background:#ef4444"></i>红：下铰链双钩舌</span>
      <span><i style="background:#10b981"></i>绿：死点防抖锁套</span>
      <span><i style="background:#f97316"></i>橙(右上)：无线脱钩舵机与摇臂</span>
    </div>""")

    html = f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"/><style>
      * {{ box-sizing:border-box; margin:0; padding:0; }}
      body {{ width:{W}px; height:{total_h}px; background:#0b1120; font-family:"Microsoft YaHei","PingFang SC",sans-serif; color:#f8fafc; overflow:hidden; }}
      .bar {{ width:{W}px; padding:10px 18px; background:#0f172a; border-bottom:2px solid #1e293b; display:flex; flex-direction:column; justify-content:center; gap:7px; }}
      .row1 {{ display:flex; justify-content:space-between; align-items:center; }}
      .left {{ display:flex; align-items:center; gap:9px; }}
      .dot {{ width:11px; height:11px; border-radius:50%; display:inline-block; }}
      .title {{ font-size:18px; font-weight:700; color:#f8fafc; }}
      .badge {{ font-size:13px; font-weight:700; padding:2px 10px; border-radius:999px; border:1.5px solid; background:rgba(15,23,42,0.85); }}
      .row2 {{ display:flex; justify-content:space-between; align-items:center; font-size:13.5px; }}
      .load {{ color:#fde68a; font-weight:700; }}
      .detail {{ color:#cbd5e1; }}
      .ftr {{ width:{W}px; background:#0b1120; border-top:1px solid #334155; display:flex; justify-content:space-around; align-items:center; font-size:12.5px; color:#cbd5e1; }}
      .ftr span {{ display:flex; align-items:center; gap:6px; }}
      .ftr i {{ width:10px; height:10px; border-radius:2px; display:inline-block; }}
    </style></head><body>{''.join(blocks)}</body></html>"""

    html_p = OUT_DIR / "_latch_hud_sheet.html"
    png_p = OUT_DIR / "_latch_hud_sheet.png"
    html_p.write_text(html, encoding="utf-8")
    subprocess.run([
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        "--headless=new", "--disable-gpu",
        f"--window-size={W},{total_h}", "--force-device-scale-factor=1",
        f"--screenshot={png_p}", html_p.as_uri(),
    ], check=True)

    sheet = _read_png_rgb(png_p)
    headers = {}
    for idx, spec in enumerate(BANNER_SPECS):
        y0 = idx * H_HDR
        headers[spec[0]] = sheet[y0 : y0 + H_HDR, :W].copy()
    footer = sheet[len(BANNER_SPECS) * H_HDR : len(BANNER_SPECS) * H_HDR + H_FTR, :W].copy()
    return headers, footer


def _phase_banner_and_speed(t: float) -> tuple[str, float]:
    """Return (banner_key, playback_speed_ratio) for exact sim time t."""
    if t < 1.32:
        return "s1_enter", 0.25     # Slow-mo 0.25x on cone entry & jaw opening!
    if t < 2.20:
        return "s1_lock", 0.35      # Slow-mo 0.35x on jaw snap-close & green collar drop!
    if t < 3.10:
        return "s2_hold", 1.00
    if t < 4.20:
        return "s2_vib", 1.00
    if t < 4.65:
        return "s2_zerog", 0.60
    if t < 5.20:
        return "s2_hold", 1.00
    if t < 5.50:
        return "s3_pre", 0.70
    if t < 6.80:
        return "s3_fire", 0.70
    if t < 7.20:
        return "s3_reset", 0.60
    if t < 7.50:
        return "s4_off", 0.25       # Slow-mo 0.25x on touchdown offload!
    if t < 7.95:
        return "s4_rel", 0.08       # ULTRA SLOW-MO 0.08x (~5.6s!) watching servo horn -> collar lift -> jaw open -> stem exit!
    return "s4_rel", 0.35


def main() -> None:
    headers, footer = _render_hud_banners()
    xml = build_latch_testbed_xml()
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)

    q_stem = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_stem_z")]
    v_stem = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_stem_z")]
    q_jl = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_jaw_l")]
    q_jr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_jaw_r")]
    bid_stem = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "b05_stem")
    gid_led = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "led_bar")
    act_w = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_wedge_release")
    act_horn = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_servo_horn")
    act_jl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_jaw_l_open")
    act_jr = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_jaw_r_open")
    q_w = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_wedge_z")]

    data.qpos[q_stem] = 0.0
    data.qpos[q_w] = 0.023
    mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    sim_dur = 8.40  # Ends cleanly right after ultra-slow-mo exit completes!
    n_steps = int(sim_dur / dt)
    fps = 30.0
    rend = mujoco.Renderer(model, height=600, width=800)

    out_mp4 = WEB_MEDIA / "latch_mechanism_test.mp4"
    proc = subprocess.Popen([
        "ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", "800x720", "-pix_fmt", "rgb24", "-r", str(int(fps)), "-i", "-",
        "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_mp4),
    ], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    armed_detent = True
    video_t_acc = 0.0
    next_frame_t = 0.0
    frame_count = 0

    def _save_png(path: pathlib.Path, rgb: np.ndarray) -> None:
        h, w, _ = rgb.shape
        raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))
        def chunk(t: bytes, d: bytes) -> bytes:
            return struct.pack("!I", len(d)) + t + d + struct.pack("!I", zlib.crc32(t + d) & 0xFFFFFFFF)
        png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack("!IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
        path.write_bytes(png)

    saved_checks = set()
    for step in range(n_steps):
        t = step * dt
        data.xfrc_applied[:] = 0.0
        data.ctrl[:] = 0.0

        jaw_deg = 0.5 * math.degrees(data.qpos[q_jl] + data.qpos[q_jr])
        if armed_detent and jaw_deg > 12.0:
            armed_detent = False

        if t < 2.2:
            model.geom_rgba[gid_led] = [0.96, 0.22, 0.18, 1.0] if t < 1.35 else [0.10, 0.92, 0.42, 1.0]
            if armed_detent:
                data.ctrl[act_w] = 28.0
            if t < 1.35:
                z_tgt = min(0.104, 0.104 * (t / 1.05))
                f_ins = 9000.0 * (z_tgt - data.qpos[q_stem]) - 180.0 * data.qvel[v_stem]
                data.xfrc_applied[bid_stem, 2] = float(np.clip(f_ins, -80.0, 260.0))
            else:
                data.xfrc_applied[bid_stem, 2] = -200.0
        elif t < 5.2:
            model.geom_rgba[gid_led] = [0.10, 0.92, 0.42, 1.0]
            if t < 3.1:
                data.xfrc_applied[bid_stem, 2] = -1962.0 * min(1.0, (t - 2.2) / 0.35)
            elif t < 4.2:
                data.xfrc_applied[bid_stem, 2] = -1962.0 + 800.0 * math.sin(2.0 * math.pi * 14.0 * (t - 3.1))
            elif t < 4.6:
                data.xfrc_applied[bid_stem, 2] = +50.0 * math.sin(2.0 * math.pi * 10.0 * (t - 4.2))
            else:
                data.xfrc_applied[bid_stem, 2] = -1962.0
        elif t < 7.2:
            model.geom_rgba[gid_led] = [1.00, 0.72, 0.08, 1.0]
            data.xfrc_applied[bid_stem, 2] = -1962.0
            if 5.5 <= t <= 6.8:
                data.ctrl[act_w] = 35.0
                data.ctrl[act_horn] = 0.78
                data.ctrl[act_jl] = 0.95
                data.ctrl[act_jr] = 0.95
        else:
            model.geom_rgba[gid_led] = [0.22, 0.72, 0.98, 1.0]
            unload = max(0.0, 1.0 - (t - 7.2) / 0.25)
            data.xfrc_applied[bid_stem, 2] = -1962.0 * unload - 15.0 * (1.0 - unload)
            if t >= 7.50:
                data.ctrl[act_w] = 35.0
                data.ctrl[act_horn] = 0.78
            if t >= 7.62:
                data.ctrl[act_jl] = 0.95
                data.ctrl[act_jr] = 0.95

        mujoco.mj_step(model, data)

        bkey, speed = _phase_banner_and_speed(t)
        video_t_acc += dt / speed
        if video_t_acc >= next_frame_t:
            rend.update_scene(data, camera="cam_cutaway")
            rgb = rend.render()
            frame = np.vstack([headers[bkey], rgb, footer])  # 84 + 600 + 36 = 720 px!
            proc.stdin.write(frame.tobytes())
            frame_count += 1
            next_frame_t += 1.0 / fps
            for chk_key, chk_t in [("mid_drop1", 7.68), ("mid_drop2", 7.76), ("mid_drop3", 7.84)]:
                if chk_key not in saved_checks and t >= chk_t:
                    _save_png(OUT_DIR / f"latch_vid_check_{chk_key}.png", frame)
                    saved_checks.add(chk_key)

    proc.stdin.close()
    proc.wait()
    rend.close()
    print(f"Rendered slow-mo annotated MP4: {out_mp4} ({round(out_mp4.stat().st_size / 1e6, 2)} MB, {frame_count} frames = {frame_count/fps:.1f}s)")


if __name__ == "__main__":
    main()
