"""Render CNC-3D 3-State Annotated Latch Transmission & Triple-Safety Diagram from the Three.js 3D cutaway."""

from __future__ import annotations

import base64
import functools
import http.server
import pathlib
import socketserver
import subprocess
import threading

ROOT = pathlib.Path(r"f:\Desktop Folder\无人机钩爪")
OUT_DIR = ROOT / "sim_route_b"
WEB_MEDIA = ROOT / "web" / "media"
EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"


def capture_3d_state_panels() -> dict[str, pathlib.Path]:
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(ROOT))
    httpd = socketserver.TCPServer(("127.0.0.1", 0), handler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    states = [
        ("locked",  "window.__latch3dDebug.setManual('locked', 'iso');"),
        ("stall",   "window.__latch3dDebug.setManual('stall', 'iso');"),
        ("release", "window.__latch3dDebug.setManual('release', 'iso');"),
    ]
    shots: dict[str, pathlib.Path] = {}
    tmp_html = ROOT / "_capture_latch3d_panel.html"
    try:
        for key, js_cmd in states:
            tmp_html.write_text(f"""<!doctype html><html><head><meta charset="utf-8">
<script type="importmap">{{"imports":{{"three":"./web/vendor/three.module.min.js"}}}}</script>
</head><body style="margin:0;padding:0;background:#0d1626;overflow:hidden;">
<div id="latch3dCanvas" style="width:640px;height:480px;"></div>
<script type="module">
import {{ initLatch3DViewer }} from "./web/latch_3d_viewer.js";
initLatch3DViewer();
setTimeout(() => {{ {js_cmd} }}, 40);
setTimeout(() => {{ {js_cmd} }}, 200);
</script></body></html>""", encoding="utf-8")
            out_png = OUT_DIR / f"_cnc3d_{key}.png"
            subprocess.run([
                EDGE, "--headless=new", "--enable-webgl", "--ignore-gpu-blocklist",
                "--enable-unsafe-swiftshader", "--virtual-time-budget=2800",
                "--window-size=640,480", f"--screenshot={out_png}",
                f"http://127.0.0.1:{port}/_capture_latch3d_panel.html",
            ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            shots[key] = out_png
    finally:
        httpd.shutdown()
        tmp_html.unlink(missing_ok=True)
    return shots


def build_cnc3d_diagram(shots: dict[str, pathlib.Path]) -> pathlib.Path:
    b64 = {k: base64.b64encode(p.read_bytes()).decode() for k, p in shots.items()}

    html = f"""<!doctype html>
<html lang="zh-CN">
<head><meta charset="utf-8"/><style>
  * {{ box-sizing:border-box; margin:0; padding:0; }}
  body {{ width:1680px; height:640px; background:#0b1120; font-family:"Microsoft YaHei","PingFang SC",sans-serif; color:#f8fafc; padding:18px 22px; }}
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
  .svg-wrap {{ width:536px; height:402px; position:relative; background:#0d1626; }}
  svg {{ display:block; width:536px; height:402px; }}
  .p-foot {{ padding:10px 14px; font-size:12.5px; line-height:1.55; color:#cbd5e1; background:#0f172a; border-top:1px solid #1e293b; flex:1; }}
  .p-foot strong {{ color:#f8fafc; }}
  .lbl-bg {{ fill:rgba(11,17,32,0.88); stroke-width:1.3; rx:5; ry:5; }}
  .lbl-t {{ font-family:"Microsoft YaHei",sans-serif; font-size:12px; font-weight:700; fill:#f8fafc; }}
  .lbl-s {{ font-family:"Microsoft YaHei",sans-serif; font-size:10.5px; fill:#cbd5e1; }}
</style></head>
<body>
  <div class="hdr">
    <h1>单舵机传动、受力路径与三重防误开 3D 剖面拆解</h1>
    <span>一体式 42CrMo ┓/┏ 双钩舌 · 螺旋弹簧死点外爪 · 载荷微动开关硬件断电互锁 · 实测零穿模</span>
  </div>

  <div class="grid">
    <!-- ==================== PANEL 1: LOCKED ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 1：200 kg 断电锁止</h2>
        <span class="tag tag-g">三重防线全闭合</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="ag" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#34d399"/></marker>
            <marker id="ar" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb7185"/></marker>
            <marker id="ay" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#facc15"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['locked']}" x="0" y="0" width="536" height="402"/>

          <rect class="lbl-bg" x="10" y="10" width="168" height="42" stroke="#34d399"/>
          <text class="lbl-t" x="18" y="27">① 螺旋弹簧压底蓝绿锁套</text>
          <text class="lbl-s" x="18" y="43">断电/0g 失重外爪箍死双爪</text>
          <line x1="178" y1="34" x2="236" y2="108" stroke="#34d399" stroke-width="1.6" marker-end="url(#ag)"/>

          <rect class="lbl-bg" x="348" y="10" width="178" height="42" stroke="#fb7185"/>
          <text class="lbl-t" x="356" y="27">② 载荷微动开关硬件断电</text>
          <text class="lbl-s" x="356" y="43">承重 &gt;5 kg 物理切断舵机电源</text>
          <line x1="348" y1="36" x2="306" y2="54" stroke="#fb7185" stroke-width="1.6" marker-end="url(#ar)"/>

          <rect class="lbl-bg" x="10" y="176" width="144" height="42" stroke="#34d399"/>
          <text class="lbl-t" x="18" y="193">③ 外爪包住 ┓ 顶肩</text>
          <text class="lbl-s" x="18" y="209">物理锁死外张通道</text>
          <line x1="154" y1="190" x2="180" y2="156" stroke="#34d399" stroke-width="1.6" marker-end="url(#ag)"/>

          <rect class="lbl-bg" x="10" y="330" width="184" height="42" stroke="#fb7185"/>
          <text class="lbl-t" x="18" y="347">④ 下铰链自咬紧（15.7 N·m）</text>
          <text class="lbl-s" x="18" y="363">转轴在承重面下，越重夹越紧</text>
          <line x1="172" y1="330" x2="210" y2="270" stroke="#fb7185" stroke-width="1.6" marker-end="url(#ar)"/>

          <rect class="lbl-bg" x="330" y="340" width="194" height="28" stroke="#facc15"/>
          <text class="lbl-t" x="339" y="358" style="fill:#fde047;">200 kg 震动滑移 0.54 mm</text>
        </svg>
      </div>
      <div class="p-foot">
        <strong>三重防线叠加：</strong>载荷微动开关从源头切断舵机供电；螺旋弹簧压底外爪防 0g 失重松脱；下铰链 + 6° 倒扣将 200 kg 重力转化为向内咬紧力矩。
      </div>
    </div>

    <!-- ==================== PANEL 2: LOADED STALL ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 2：200 kg 带载误触堵转</h2>
        <span class="tag tag-a">旁路互锁仍拉不开</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="aa" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fbbf24"/></marker>
            <marker id="ao" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb923c"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['stall']}" x="0" y="0" width="536" height="402"/>

          <rect class="lbl-bg" x="352" y="10" width="174" height="42" stroke="#fbbf24"/>
          <text class="lbl-t" x="360" y="27">① 满额 1.6 N·m 单舵机</text>
          <text class="lbl-s" x="360" y="43">摇臂刚拉到水平即物理堵转</text>
          <line x1="406" y1="52" x2="366" y2="128" stroke="#fbbf24" stroke-width="1.6" marker-end="url(#aa)"/>

          <rect class="lbl-bg" x="10" y="10" width="194" height="42" stroke="#fb923c"/>
          <text class="lbl-t" x="18" y="27">② 橙色 ▲ 楔块精确顶住双滚销</text>
          <text class="lbl-s" x="18" y="43">需 &gt;580 N 才撬得动，远超舵机</text>
          <line x1="168" y1="52" x2="226" y2="164" stroke="#fb923c" stroke-width="1.6" marker-end="url(#ao)"/>

          <circle cx="238" cy="176" r="10" fill="none" stroke="#fbbf24" stroke-width="2" stroke-dasharray="3 2"/>
          <circle cx="274" cy="179" r="10" fill="none" stroke="#fbbf24" stroke-width="2" stroke-dasharray="3 2"/>

          <rect class="lbl-bg" x="336" y="330" width="190" height="42" stroke="#fbbf24"/>
          <text class="lbl-t" x="344" y="347">③ 双红钩舌纹丝不动</text>
          <text class="lbl-s" x="344" y="363">实测滑移 0.25 mm · 0 脱落</text>
        </svg>
      </div>
      <div class="p-foot">
        <strong>纯机械最后底线：</strong>即便假设硬件断电开关失效并满额误触舵机，橙色 ▲ 楔块顶在双滚销上仍被 200 kg 自咬紧死死顶停；撤销信号后弹簧自动复锁。
      </div>
    </div>

    <!-- ==================== PANEL 3: UNLOADED RELEASE ==================== -->
    <div class="panel">
      <div class="p-head">
        <h2>状态 3：0 N 触地卸力脱钩</h2>
        <span class="tag tag-b">拨叉提套 → 楔块撑爪</span>
      </div>
      <div class="svg-wrap">
        <svg viewBox="0 0 536 402">
          <defs>
            <marker id="ab" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#38bdf8"/></marker>
            <marker id="ao3" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,1 L9,5 L0,9 z" fill="#fb923c"/></marker>
          </defs>
          <image href="data:image/png;base64,{b64['release']}" x="0" y="0" width="536" height="402"/>

          <rect class="lbl-bg" x="346" y="10" width="180" height="42" stroke="#38bdf8"/>
          <text class="lbl-t" x="354" y="27">① 0 N 互锁接通 + 摇臂上拉</text>
          <text class="lbl-s" x="354" y="43">U 形滑槽将蓝绿锁套提满 24 mm</text>
          <line x1="404" y1="52" x2="366" y2="112" stroke="#38bdf8" stroke-width="1.6" marker-end="url(#ab)"/>

          <rect class="lbl-bg" x="10" y="10" width="176" height="42" stroke="#fb923c"/>
          <text class="lbl-t" x="18" y="27">② 两侧 11 mm 竖直保位面</text>
          <text class="lbl-s" x="18" y="43">稳稳撑开双滚销至 22.8° 不回弹</text>
          <line x1="146" y1="52" x2="196" y2="160" stroke="#fb923c" stroke-width="1.6" marker-end="url(#ao3)"/>

          <rect class="lbl-bg" x="336" y="318" width="190" height="42" stroke="#38bdf8"/>
          <text class="lbl-t" x="344" y="335">③ 车削蘑菇头顺畅滑出</text>
          <text class="lbl-s" x="344" y="351">全程无卡滞，实测脱出 154.5 mm</text>
          <line x1="336" y1="334" x2="262" y2="288" stroke="#38bdf8" stroke-width="1.6" marker-end="url(#ab)"/>
        </svg>
      </div>
      <div class="p-foot">
        <strong>单舵机两段联动脱钩：</strong>落地卸力（0 N）后微动开关恢复供电，同一舵机拉满 24 mm 行程——外爪先升离解锁，居中 ▲ 楔块撑开双爪，顶杆自由脱出。
      </div>
    </div>
  </div>
</body></html>"""

    html_p = OUT_DIR / "latch_transmission_diagram.html"
    png_p = WEB_MEDIA / "latch_transmission_diagram.png"
    html_p.write_text(html, encoding="utf-8")
    subprocess.run([
        EDGE, "--headless=new", "--disable-gpu",
        "--window-size=1680,640", "--force-device-scale-factor=1.5",
        f"--screenshot={png_p}", html_p.as_uri(),
    ], check=True)
    print(f"Saved CNC-3D annotated transmission diagram: {png_p} ({png_p.stat().st_size // 1024} KB)")
    return png_p


if __name__ == "__main__":
    shots = capture_3d_state_panels()
    build_cnc3d_diagram(shots)
