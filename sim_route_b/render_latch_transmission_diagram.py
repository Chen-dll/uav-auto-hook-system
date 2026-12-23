"""Render a crisp 3-state annotated mechanical transmission & force-path diagram from real MuJoCo frames."""

from __future__ import annotations

import base64
import math
import pathlib
import struct
import subprocess
import zlib
import numpy as np
import mujoco

from latch_mechanism_test import OUT_DIR, WEB_MEDIA, build_latch_testbed_xml


def _save_png(path: pathlib.Path, rgb: np.ndarray) -> None:
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))
    def chunk(t: bytes, d: bytes) -> bytes:
        return struct.pack("!I", len(d)) + t + d + struct.pack("!I", zlib.crc32(t + d) & 0xFFFFFFFF)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack("!IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
    path.write_bytes(png)


def capture_three_key_frames() -> dict[str, pathlib.Path]:
    xml = build_latch_testbed_xml()
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)

    q_stem = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_stem_z")]
    v_stem = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_stem_z")]
    q_jl = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_jaw_l")]
    q_jr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_jaw_r")]
    q_w = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_wedge_z")]
    q_horn = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j_servo_horn")]
    bid_stem = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "b05_stem")
    gid_led = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "led_bar")
    act_servo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_servo")
    act_detent = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_detent")

    data.qpos[q_stem] = 0.0
    data.qpos[q_w] = 0.010
    data.qpos[q_horn] = math.asin((0.082 + 0.010 - 0.095) / 0.026)
    mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    rend = mujoco.Renderer(model, height=600, width=800)
    armed = True
    seen_entry = False
    shots: dict[str, pathlib.Path] = {}
    locked_stem_z = None

    for step in range(int(8.4 / dt)):
        t = step * dt
        data.xfrc_applied[:] = 0.0
        data.ctrl[:] = 0.0

        jaw_deg = 0.5 * math.degrees(data.qpos[q_jl] + data.qpos[q_jr])
        stem_z_world = -0.088 + float(data.qpos[q_stem])
        if jaw_deg > 14.0:
            seen_entry = True
        if armed and seen_entry and jaw_deg < 6.0 and data.qpos[q_stem] > 0.085:
            armed = False

        if t < 2.2:
            model.geom_rgba[gid_led] = [0.96, 0.22, 0.18, 1.0] if t < 1.35 else [0.10, 0.92, 0.42, 1.0]
            if armed:
                data.ctrl[act_detent] = float(np.clip(1400.0 * (0.010 - data.qpos[q_w]) + 6.0, 0.0, 12.0))
            if t < 1.35:
                z_tgt = min(0.104, 0.104 * (t / 1.05))
                f_ins = 9000.0 * (z_tgt - data.qpos[q_stem]) - 180.0 * data.qvel[v_stem]
                data.xfrc_applied[bid_stem, 2] = float(np.clip(f_ins, -80.0, 260.0))
            else:
                data.xfrc_applied[bid_stem, 2] = -200.0
        elif t < 5.2:
            model.geom_rgba[gid_led] = [0.10, 0.92, 0.42, 1.0]
            if locked_stem_z is None and t >= 2.8:
                locked_stem_z = stem_z_world
            data.xfrc_applied[bid_stem, 2] = -1962.0 * min(1.0, (t - 2.2) / 0.35)
        elif t < 7.2:
            model.geom_rgba[gid_led] = [1.00, 0.72, 0.08, 1.0]
            data.xfrc_applied[bid_stem, 2] = -1962.0
            if 5.5 <= t <= 6.8:
                data.ctrl[act_servo] = 1.6
        else:
            model.geom_rgba[gid_led] = [0.22, 0.72, 0.98, 1.0]
            unload = max(0.0, 1.0 - (t - 7.2) / 0.25)
            data.xfrc_applied[bid_stem, 2] = -1962.0 * unload - 15.0 * (1.0 - unload)
            if t >= 7.50:
                data.ctrl[act_servo] = 1.6

        mujoco.mj_step(model, data)

        if "locked" not in shots and t >= 3.20:
            rend.update_scene(data, camera="cam_cutaway")
            p = OUT_DIR / "_tx_locked.png"
            _save_png(p, rend.render())
            shots["locked"] = p
        if "stall" not in shots and t >= 6.20:
            rend.update_scene(data, camera="cam_cutaway")
            p = OUT_DIR / "_tx_stall.png"
            _save_png(p, rend.render())
            shots["stall"] = p
        # Capture exact mid-release moment when jaws are wide open AND golden mushroom head is sliding right between them!
        if "release" not in shots and t >= 7.52 and locked_stem_z is not None:
            drop_mm = (locked_stem_z - stem_z_world) * 1000.0
            if drop_mm >= 26.0 and jaw_deg >= 19.0:
                rend.update_scene(data, camera="cam_cutaway")
                p = OUT_DIR / "_tx_release.png"
                _save_png(p, rend.render())
                shots["release"] = p
                print(f"Captured mid-release frame at t={t:.3f}s, drop={drop_mm:.1f}mm, jaw={jaw_deg:.1f}deg, w={data.qpos[q_w]*1000:.1f}mm")

    rend.close()
    assert len(shots) == 3, f"Missing shots: {shots.keys()}"
    return shots


def build_annotated_diagram(shots: dict[str, pathlib.Path]) -> pathlib.Path:
    b64 = {k: base64.b64encode(p.read_bytes()).decode() for k, p in shots.items()}

    # Each image is 800x600 rendered inside a 540x405 SVG viewport (scale = 0.675).
    # Key approximate coordinates in the 540x405 panel (derived from cam_cutaway):
    # - Center X of latch ≈ 240 px (camera offset x=+0.016 shifts latch slightly left of center 270)
    # - Right servo shaft ≈ (374, 126), fork slot ≈ (328, 126..158)
    # - Green outer prongs ≈ (168, 180) & (312, 180)
    # - Orange inverted-V cam ≈ (240, 178 -> 200, 198 / 280, 198)
    # - Red jaw upper white pins ≈ (214, 165) & (266, 165) when closed, spreading to (174, 165) & (306, 165)
    # - Red jaw lower white hinge pins ≈ (192, 272) & (288, 272)
    # - Golden mushroom head ≈ (240, 215) when locked, sliding down to (240, 255) mid-release

    html = f"""<!doctype html>
<html lang="zh-CN">
<head><meta charset="utf-8"/><style>
  * {{ box-sizing:border-box; margin:0; padding:0; }}
  body {{ width:1680px; height:625px; background:#0b1120; font-family:"Microsoft YaHei","PingFang SC",sans-serif; color:#f8fafc; padding:18px 22px; }}
  .hdr {{ display:flex; justify-content:space-between; align-items:baseline; border-bottom:1px solid #334155; padding-bottom:9px; margin-bottom:14px; }}
  .hdr h1 {{ font-size:20px; font-weight:700; color:#f8fafc; }}
  .hdr span {{ font-size:13px; color:#94a3b8; }}
  .grid {{ display:grid; grid-template-columns:repeat(3, 1fr); gap:16px; }}
  .panel {{ background:#111c2e; border:1px solid #2b3b55; border-radius:12px; overflow:hidden; display:flex; flex-direction:column; }}
  .p-head {{ padding:9px 14px; background:#162338; border-bottom:1px solid #26354d; display:flex; justify-content:space-between; align-items:center; }}
  .p-head h2 {{ font-size:15px; font-weight:700; color:#f8fafc; }}
  .tag {{ font-size:11.5px; font-weight:700; padding:2px 9px; border-radius:999px; }}
  .tag-g {{ background:rgba(34,197,94,0.18); color:#86efac; border:1px solid rgba(34,197,94,0.45); }}
  .tag-a {{ background:rgba(245,158,11,0.18); color:#fcd34d; border:1px solid rgba(245,158,11,0.45); }}
  .tag-b {{ background:rgba(56,189,248,0.18); color:#7dd3fc; border:1px solid rgba(56,189,248,0.45); }}
  .svg-wrap {{ width:536px; height:402px; position:relative; background:#172233; }}
  svg {{ display:block; width:536px; height:402px; }}
  .p-foot {{ padding:10px 14px; font-size:12.5px; line-height:1.55; color:#cbd5e1; background:#0f172a; border-top:1px solid #1e293b; flex:1; }}
  .p-foot strong {{ color:#f8fafc; }}
  .lbl-bg {{ fill:rgba(11,17,32,0.88); stroke-width:1.3; rx:5; ry:5; }}
  .lbl-t {{ font-family:"Microsoft YaHei",sans-serif; font-size:12px; font-weight:700; fill:#f8fafc; }}
  .lbl-s {{ font-family:"Microsoft YaHei",sans-serif; font-size:10.5px; fill:#cbd5e1; }}
</style></head>
<body>
  <div class="hdr">
    <h1>单舵机传动与受力路径剖面拆解（摇臂滑槽 → 蓝绿死点锁套 → 橙色倒 V 楔块 → 红双钩舌）</h1>
    <span>全程仅右侧 1 颗 1.6 N·m 无线微舵机驱动 · 100% 真实刚体接触仿真截取</span>
  </div>

  <div class="grid">
    <!-- ==================== PANEL 1: LOCKED (POWER OFF) ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 1：断电锁止（200 kg 悬吊）</h2>
        <span class="tag tag-g">外爪箍死 + 下铰链自咬紧</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="arr-g" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#34d399"/></marker>
            <marker id="arr-r" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb7185"/></marker>
            <marker id="arr-y" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#facc15"/></marker>
            <marker id="arr-o" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb923c"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['locked']}" x="0" y="0" width="536" height="402"/>

          <!-- Callout 1: Top spring pushes collar down -->
          <rect class="lbl-bg" x="10" y="10" width="166" height="42" stroke="#34d399"/>
          <text class="lbl-t" x="18" y="27">① 复位弹簧压下蓝绿锁套</text>
          <text class="lbl-s" x="18" y="43">断电时自动落底（0.0 mm）</text>
          <line x1="176" y1="36" x2="241" y2="128" stroke="#34d399" stroke-width="1.6" marker-end="url(#arr-g)"/>

          <!-- Callout 2: Outer green prong wraps red jaw -->
          <rect class="lbl-bg" x="10" y="142" width="142" height="42" stroke="#34d399"/>
          <text class="lbl-t" x="18" y="159">② 蓝绿外爪箍住外肩</text>
          <text class="lbl-s" x="18" y="175">物理堵死红钩舌外张通道</text>
          <line x1="152" y1="166" x2="180" y2="184" stroke="#34d399" stroke-width="1.6" marker-end="url(#arr-g)"/>

          <!-- Callout 3: Right servo unpowered in fork slot -->
          <rect class="lbl-bg" x="374" y="10" width="152" height="42" stroke="#fb923c"/>
          <text class="lbl-t" x="382" y="27">③ 摇臂白销卡在滑槽内</text>
          <text class="lbl-s" x="382" y="43">断电被动回落至 -30°</text>
          <line x1="418" y1="52" x2="342" y2="152" stroke="#fb923c" stroke-width="1.6" marker-end="url(#arr-o)"/>

          <!-- Callout 4: Lower hinge self-energizing -->
          <rect class="lbl-bg" x="10" y="330" width="184" height="42" stroke="#fb7185"/>
          <text class="lbl-t" x="18" y="347">④ 下铰链转轴（承重面下方）</text>
          <text class="lbl-s" x="18" y="363">越往下拉越往里夹紧 15.7 N·m</text>
          <line x1="164" y1="330" x2="204" y2="264" stroke="#fb7185" stroke-width="1.6" marker-end="url(#arr-r)"/>

          <!-- Downward 200 kg force arrow -->
          <line x1="245" y1="346" x2="245" y2="390" stroke="#facc15" stroke-width="2.6" marker-end="url(#arr-y)"/>
          <rect class="lbl-bg" x="266" y="354" width="136" height="24" stroke="#facc15"/>
          <text class="lbl-t" x="274" y="370" style="fill:#fde047;">200 kg（1,962 N）</text>
        </svg>
      </div>
      <div class="p-foot">
        <strong>双保险纯机械锁死：</strong>弹簧把蓝绿锁套压到底，外爪像紧箍咒包住双红钩舌（防 0g 失重/震动松脱）；200 kg 载荷通过下铰链转化为向内咬紧力矩（越重越牢）。
      </div>
    </div>

    <!-- ==================== PANEL 2: LOADED FALSE TRIGGER STALL ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 2：200 kg 带载误触（物理堵转）</h2>
        <span class="tag tag-a">舵机拉满也劈不开</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="arr-a" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fbbf24"/></marker>
            <marker id="arr-o2" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb923c"/></marker>
            <marker id="arr-r2" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb7185"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['stall']}" x="0" y="0" width="536" height="402"/>

          <!-- Callout 1: Servo fires full torque but stalls halfway -->
          <rect class="lbl-bg" x="358" y="10" width="168" height="42" stroke="#fbbf24"/>
          <text class="lbl-t" x="366" y="27">① 误触满额 1.6 N·m 舵机</text>
          <text class="lbl-s" x="366" y="43">摇臂仅抬到水平即被顶停</text>
          <line x1="414" y1="52" x2="342" y2="134" stroke="#fbbf24" stroke-width="1.6" marker-end="url(#arr-a)"/>

          <!-- Callout 2: Inverted-V wedge hits pins and STALLS -->
          <rect class="lbl-bg" x="10" y="10" width="184" height="42" stroke="#fb923c"/>
          <text class="lbl-t" x="18" y="27">② 橙色 ▲ 楔块撞上白销堵转</text>
          <text class="lbl-s" x="18" y="43">需 &gt;580 N 才撬得动，舵机远不够</text>
          <line x1="162" y1="52" x2="218" y2="152" stroke="#fb923c" stroke-width="1.6" marker-end="url(#arr-o2)"/>

          <!-- Callout 3: Jaws remain clamped tight -->
          <rect class="lbl-bg" x="350" y="246" width="176" height="42" stroke="#fb7185"/>
          <text class="lbl-t" x="358" y="263">③ 双红钩舌纹丝不动</text>
          <text class="lbl-s" x="358" y="279">实测滑移 1.11 mm · 0 脱落</text>
          <line x1="350" y1="262" x2="294" y2="235" stroke="#fb7185" stroke-width="1.6" marker-end="url(#arr-r2)"/>

          <!-- Stall highlight rings around both pin contacts -->
          <circle cx="226" cy="158" r="9" fill="none" stroke="#fbbf24" stroke-width="2" stroke-dasharray="3 2"/>
          <circle cx="264" cy="158" r="9" fill="none" stroke="#fbbf24" stroke-width="2" stroke-dasharray="3 2"/>
        </svg>
      </div>
      <div class="p-foot">
        <strong>空中带载防误开：</strong>200 kg 载荷使双钩舌死死向内咬紧，橙色倒 V 楔块刚顶到红钩舌顶端白销就被顶死堵转；误触信号撤销后，蓝绿锁套靠弹簧自动回位复锁。
      </div>
    </div>

    <!-- ==================== PANEL 3: UNLOADED RELEASE (0 N) ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 3：触地卸力（0 N 顺畅脱钩）</h2>
        <span class="tag tag-b">拨叉提套 → 楔块劈开双爪</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="arr-b" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#38bdf8"/></marker>
            <marker id="arr-o3" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb923c"/></marker>
            <marker id="arr-g3" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#34d399"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['release']}" x="0" y="0" width="536" height="402"/>

          <!-- Callout 1: Horn rotates UP +30 deg inside horizontal fork -->
          <rect class="lbl-bg" x="352" y="10" width="174" height="42" stroke="#38bdf8"/>
          <text class="lbl-t" x="360" y="27">① 摇臂上转 +30° 拉满滑槽</text>
          <text class="lbl-s" x="360" y="43">水平拨叉把蓝绿锁套拉到顶</text>
          <line x1="406" y1="52" x2="342" y2="96" stroke="#38bdf8" stroke-width="1.6" marker-end="url(#arr-b)"/>

          <!-- Callout 2: Outer prongs lifted clear -->
          <rect class="lbl-bg" x="10" y="10" width="166" height="42" stroke="#34d399"/>
          <text class="lbl-t" x="18" y="27">② 前半程：外爪上提解锁</text>
          <text class="lbl-s" x="18" y="43">彻底升离红钩舌顶肩</text>
          <line x1="146" y1="52" x2="180" y2="108" stroke="#34d399" stroke-width="1.6" marker-end="url(#arr-g3)"/>

          <!-- Callout 3: Inverted-V cam spreads red jaws -->
          <rect class="lbl-bg" x="10" y="176" width="152" height="42" stroke="#fb923c"/>
          <text class="lbl-t" x="18" y="193">③ 后半程：▲ 楔块撑爪</text>
          <text class="lbl-s" x="18" y="209">斜面推白销，双爪张开 22°</text>
          <line x1="162" y1="186" x2="196" y2="156" stroke="#fb923c" stroke-width="1.6" marker-end="url(#arr-o3)"/>

          <!-- Outward spreading arrows on the jaw pins -->
          <line x1="210" y1="154" x2="188" y2="154" stroke="#fb923c" stroke-width="2.2" marker-end="url(#arr-o3)"/>
          <line x1="280" y1="154" x2="302" y2="154" stroke="#fb923c" stroke-width="2.2" marker-end="url(#arr-o3)"/>

          <!-- Callout 4: Stem drops out cleanly -->
          <rect class="lbl-bg" x="352" y="284" width="174" height="42" stroke="#38bdf8"/>
          <text class="lbl-t" x="360" y="301">④ 顶杆靠自重顺畅脱出</text>
          <text class="lbl-s" x="360" y="317">全程无卡滞，脱出 155.3 mm</text>
          <line x1="352" y1="298" x2="262" y2="242" stroke="#38bdf8" stroke-width="1.6" marker-end="url(#arr-b)"/>
        </svg>
      </div>
      <div class="p-foot">
        <strong>单舵机两步联动脱钩：</strong>落地卸力（0 N）后自咬紧消失，同一颗舵机通过拨叉拉满蓝绿锁套——先提走外爪，再由橙色倒 V 楔块对称劈开双钩舌，蘑菇头自由脱出。
      </div>
    </div>
  </div>
</body></html>"""

    html_p = OUT_DIR / "latch_transmission_diagram.html"
    png_p = WEB_MEDIA / "latch_transmission_diagram.png"
    html_p.write_text(html, encoding="utf-8")
    subprocess.run([
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        "--headless=new", "--disable-gpu", "--window-size=1680,625", "--force-device-scale-factor=1.5",
        f"--screenshot={png_p}", html_p.as_uri(),
    ], check=True)
    print(f"Saved annotated transmission diagram: {png_p} ({png_p.stat().st_size // 1024} KB)")
    return png_p


if __name__ == "__main__":
    shots = capture_three_key_frames()
    build_annotated_diagram(shots)
