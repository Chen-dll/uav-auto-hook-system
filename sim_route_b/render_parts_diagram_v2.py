"""Render updated Route B parts diagram with new single-servo internal latch (B01_v2, B02_v2, B11-B14).

Uses local Three.js (web/vendor/) + Edge headless screenshot to render a bright SolidWorks-style
CAD studio image of the updated aerial capture unit from exact web/models/*.STL meshes, computes
exact 2D callout anchor coordinates via camera projection math, updates route_b_parts_diagram_sw.html,
and exports web/media/route_b_parts_diagram.png.
"""
from __future__ import annotations

import base64
import http.server
import json
import math
import re
import socketserver
import subprocess
import threading
from pathlib import Path

import numpy as np

ROOT = Path(r"f:\Desktop Folder\无人机钩爪")
SIM_DIR = ROOT / "sim_route_b"
OUT_HTML = SIM_DIR / "route_b_parts_diagram_sw.html"
OUT_AERIAL_PNG = SIM_DIR / "sw_aerial_v6.png"
OUT_DIAGRAM_PNG = ROOT / "web" / "media" / "route_b_parts_diagram.png"
RENDER_HTML = SIM_DIR / "_render_aerial_v6.html"
EDGE = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

CAM_POS = np.array([505.0, 315.0, 1310.0])
CAM_TARGET = np.array([0.0, -96.0, 0.0])
CAM_FOV = 27.5


def project_svg(pt: tuple[float, float, float]) -> tuple[int, int]:
    """Exact Three.js PerspectiveCamera projection into SVG box [185..615] x [68..498]."""
    eye = CAM_POS
    target = CAM_TARGET
    up = np.array([0.0, 1.0, 0.0])
    z_axis = eye - target
    z_axis /= np.linalg.norm(z_axis)
    x_axis = np.cross(up, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)

    p = np.array(pt, dtype=float) - eye
    xc = np.dot(p, x_axis)
    yc = np.dot(p, y_axis)
    zc = np.dot(p, z_axis)  # negative in front of camera

    f = 1.0 / math.tan(math.radians(CAM_FOV) * 0.5)
    ndc_x = (xc * f) / (-zc)
    ndc_y = (yc * f) / (-zc)

    sx = 185.0 + (ndc_x * 0.5 + 0.5) * 430.0
    sy = 68.0 + (-ndc_y * 0.5 + 0.5) * 430.0
    return int(round(sx)), int(round(sy))


AERIAL_RENDER_HTML = f"""<!doctype html>
<html>
<head>
<meta charset="utf-8"/>
<style>
  html, body {{ margin: 0; padding: 0; background: #eef2f7; overflow: hidden; }}
  canvas {{ display: block; width: 860px; height: 860px; }}
</style>
<script type="importmap">{{"imports":{{"three":"/web/vendor/three.module.min.js"}}}}</script>
</head>
<body>
<script type="module">
import * as THREE from 'three';
import {{ STLLoader }} from '/web/vendor/STLLoader.js';

const W = 860, H = 860;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeef2f7);

const camera = new THREE.PerspectiveCamera({CAM_FOV}, 1, 10, 5000);
camera.position.set({CAM_POS[0]}, {CAM_POS[1]}, {CAM_POS[2]});
camera.lookAt({CAM_TARGET[0]}, {CAM_TARGET[1]}, {CAM_TARGET[2]});

const renderer = new THREE.WebGLRenderer({{ antialias: true, preserveDrawingBuffer: true }});
renderer.setSize(W, H);
renderer.setPixelRatio(2);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;
document.body.appendChild(renderer.domElement);

// Bright SolidWorks-style studio lighting
scene.add(new THREE.HemisphereLight(0xffffff, 0xcbd5e1, 0.95));
const key = new THREE.DirectionalLight(0xffffff, 0.98);
key.position.set(500, 850, 720);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.near = 100;
key.shadow.camera.far = 2200;
const sc = 450;
key.shadow.camera.left = -sc; key.shadow.camera.right = sc;
key.shadow.camera.top = sc; key.shadow.camera.bottom = -sc;
key.shadow.bias = -0.0005;
scene.add(key);

const fill = new THREE.DirectionalLight(0xe2e8f0, 0.58);
fill.position.set(-600, 220, 450);
scene.add(fill);

const rim = new THREE.DirectionalLight(0xffffff, 0.38);
rim.position.set(-200, 400, -700);
scene.add(rim);

const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(1400, 1400),
  new THREE.ShadowMaterial({{ opacity: 0.14 }})
);
floor.rotation.x = -Math.PI / 2;
floor.position.y = -325;
floor.receiveShadow = true;
scene.add(floor);

const group = new THREE.Group();
scene.add(group);

const ITEMS = [
  {{ file: 'B03_Vented_Funnel_Cone.STL',         color: 0x64748b, metal: 0.50, rough: 0.36, pos: [0, -40, 0], edgeOp: 0.24 }},
  {{ file: 'B01_Latch_Housing_v2.STL',           color: 0x2563eb, metal: 0.36, rough: 0.32, pos: [0, 0, 0], edgeOp: 0.32 }},
  {{ file: 'B02_Load_Latch_Jaw_v2.STL',          color: 0xdc2626, metal: 0.42, rough: 0.30, pos: [-20, -10, 0], edgeOp: 0.28 }},
  {{ file: 'B02_Load_Latch_Jaw_v2.STL',          color: 0xdc2626, metal: 0.42, rough: 0.30, pos: [20, -10, 0], rot: [0, Math.PI, 0], edgeOp: 0.28 }},
  {{ file: 'B11_DeadCenter_Collar.STL',          color: 0x10b981, metal: 0.38, rough: 0.32, pos: [0, 48, 0], edgeOp: 0.30 }},
  {{ file: 'B12_Arrowhead_Wedge.STL',            color: 0xf97316, metal: 0.42, rough: 0.28, pos: [0, 48, 0], edgeOp: 0.30 }},
  {{ file: 'B13_Release_Servo_Horn.STL',         color: 0xf59e0b, metal: 0.35, rough: 0.34, pos: [0, 0, 0], edgeOp: 0.34 }},
  {{ file: 'B14_Load_Interlock_Switch.STL',      color: 0xeab308, metal: 0.32, rough: 0.34, pos: [0, 0, 0], edgeOp: 0.36 }},
  {{ file: 'B04_Upper_Swivel_Clevis.STL',        color: 0x94a3b8, metal: 0.68, rough: 0.26, pos: [0, 79, 0], edgeOp: 0.30 }},
  {{ file: 'B07_MidCone_Thruster_Ring_v6.STL',   color: 0x059669, metal: 0.42, rough: 0.36, pos: [0, -150, 0], rot: [0, Math.PI / 4, 0], edgeOp: 0.24 }},
  {{ file: 'B08_Avionics_Battery_LED_v7.STL',    color: 0xd97706, metal: 0.35, rough: 0.38, pos: [0, 0, 0], edgeOp: 0.26 }},
  {{ file: 'B09_Rim_Vision_Pod_v6.STL',          color: 0x0284c7, metal: 0.40, rough: 0.34, pos: [0, -296, 288], rot: [Math.PI / 9, 0, 0], edgeOp: 0.28 }},
  {{ file: 'B09_Rim_Vision_Pod_v6.STL',          color: 0x0284c7, metal: 0.40, rough: 0.34, pos: [0, -296, -288], rot: [Math.PI / 9, Math.PI, 0], edgeOp: 0.28 }},
];

const loader = new STLLoader();
Promise.all(ITEMS.map((item) => new Promise((resolve, reject) => {{
  loader.load('/web/models/' + item.file, (geo) => {{
    geo.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({{
      color: item.color,
      metalness: item.metal,
      roughness: item.rough,
    }});
    const mesh = new THREE.Mesh(geo, mat);
    if (item.pos) mesh.position.set(...item.pos);
    if (item.rot) mesh.rotation.set(...item.rot);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    const eg = new THREE.EdgesGeometry(geo, 26);
    const em = new THREE.LineBasicMaterial({{ color: 0x1e293b, transparent: true, opacity: item.edgeOp }});
    mesh.add(new THREE.LineSegments(eg, em));
    group.add(mesh);
    resolve();
  }}, undefined, reject);
}}))).then(() => {{
  renderer.render(scene, camera);
}});
</script>
</body>
</html>
"""


def edge_screenshot(url: str, out_png: Path, width: int, height: int, budget_ms: int = 3500):
    import shutil, tempfile
    tmp_dir = Path(tempfile.mkdtemp(prefix="edge_shot_"))
    tmp_png = tmp_dir / f"{out_png.stem}.png"
    profile_dir = tmp_dir / "profile"
    cmd = [
        EDGE,
        "--headless=new",
        f"--user-data-dir={profile_dir}",
        "--no-first-run",
        "--enable-webgl",
        "--ignore-gpu-blocklist",
        "--enable-unsafe-swiftshader",
        "--hide-scrollbars",
        f"--window-size={width},{height}",
        f"--virtual-time-budget={budget_ms}",
        f"--screenshot={tmp_png}",
        url,
    ]
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if not tmp_png.exists():
            raise RuntimeError(f"Edge screenshot failed ({res.returncode}): {res.stderr}")
        shutil.copy2(tmp_png, out_png)
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main():
    RENDER_HTML.write_text(AERIAL_RENDER_HTML, encoding="utf-8")

    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(ROOT), **kwargs)

        def log_message(self, format, *args):
            pass

    httpd = socketserver.TCPServer(("127.0.0.1", 0), QuietHandler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    try:
        # 1. Render aerial CAD studio image
        edge_screenshot(f"http://127.0.0.1:{port}/sim_route_b/_render_aerial_v6.html", OUT_AERIAL_PNG, 860, 860, 4000)
        print(f"Rendered {OUT_AERIAL_PNG} ({OUT_AERIAL_PNG.stat().st_size} bytes)")

        # 2. Compute exact SVG anchor points
        a = {
            "swivel":    project_svg((0, 146, 0)),       # ① 上端消扭吊耳 (B04 eye)
            "led":       project_svg((-36, 68, 42)),     # ② 360° 状态指示灯环 (B08 ring, left-front)
            "battery":   project_svg((-76, 48, 0)),      # ③ 独立锂电池仓 (B08 -X)
            "latch":     project_svg((-14, 10, 22)),     # ④ 剖视锁钩与双钩舌 (B01/B02/B11/B12)
            "camera":    project_svg((0, -298, 290)),    # ⑤ 底缘双下视相机 (B09 +Z)
            "interlock": project_svg((22, 92, 10)),      # ⑥ 5 kg 荷载互锁开关 (B14, right of clevis)
            "avionics":  project_svg((78, 48, 0)),       # ⑦ 电控与无线接收仓 (B08 +X)
            "servo":     project_svg((46, 22, 42)),      # ⑧ 1.6 N·m 单脱钩舵机 (B13)
            "thruster":  project_svg((215, -142, -55)),  # ⑨ 4× 水平涵道微桨 (B07 right duct)
            "funnel":    project_svg((165, -230, 145)),  # ⑩ Ø580 穿孔导引漏斗 (B03)
        }
        print("Projected SVG anchors:", json.dumps(a, ensure_ascii=False))

        # 3. Extract existing ground unit base64 image from OUT_HTML
        old_html = OUT_HTML.read_text(encoding="utf-8")
        imgs = re.findall(r'href="(data:image/png;base64,[^"]+)"', old_html)
        if len(imgs) < 2:
            raise RuntimeError("Could not find existing ground unit image in route_b_parts_diagram_sw.html")
        ground_b64 = imgs[1]
        aerial_b64 = "data:image/png;base64," + base64.b64encode(OUT_AERIAL_PNG.read_bytes()).decode("ascii")

        def pt(k: str) -> str:
            return f"{a[k][0]},{a[k][1]}"

        new_html = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    width: 1720px; height: 900px;
    background: #0b1120;
    font-family: "Microsoft YaHei", "PingFang SC", "Segoe UI", sans-serif;
    color: #f8fafc;
    overflow: hidden;
  }}
  .wrap {{ padding: 22px 26px; }}
  .hdr {{
    display: flex; justify-content: space-between; align-items: baseline;
    border-bottom: 1px solid #334155; padding-bottom: 10px; margin-bottom: 16px;
  }}
  .hdr h1 {{ font-size: 23px; font-weight: 700; color: #f8fafc; }}
  .hdr .sub {{ font-size: 13.5px; color: #94a3b8; }}
  .grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }}
  .card {{
    background: #162032; border: 1px solid #2e3d55; border-radius: 14px;
    padding: 14px 16px 10px;
  }}
  .card-title {{
    font-size: 16px; font-weight: 700; color: #38bdf8; margin-bottom: 6px;
    display: flex; justify-content: space-between; align-items: center;
  }}
  .card-title span.tag {{
    font-size: 12px; font-weight: 600; color: #e2e8f0; background: #26354d;
    padding: 3px 10px; border-radius: 999px;
  }}
  svg {{ display: block; width: 100%; height: auto; }}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <h1>无人机 30 m 长绳自动挂/脱钩系统 — 零部件结构示意图</h1>
    <div class="sub">适配大疆 FC100 / FC200 · 50 / 100 / 200 kg 分级 · 单舵机三重防坠 · 免改飞控</div>
  </div>
  <div class="grid">
    <!-- LEFT PANEL -->
    <div class="card">
      <div class="card-title">
        <span>一、空中挂钩捕获总成（含新版单舵机内锁）</span>
        <span class="tag">总重约 3.1 kg · 抗 6 级阵风</span>
      </div>
      <svg viewBox="0 0 800 730" xmlns="http://www.w3.org/2000/svg">
        <defs>
          <clipPath id="clipA"><rect x="185" y="68" width="430" height="430" rx="10"/></clipPath>
          <filter id="sh"><feDropShadow dx="0" dy="2" stdDeviation="2" flood-color="#000" flood-opacity="0.55"/></filter>
        </defs>
        <rect x="185" y="68" width="430" height="430" rx="10" fill="#eef2f7"/>
        <image href="{aerial_b64}" x="185" y="68" width="430" height="430" clip-path="url(#clipA)" preserveAspectRatio="xMidYMid slice"/>
        <rect x="185" y="68" width="430" height="430" rx="10" fill="none" stroke="#475569" stroke-width="1.5"/>

        <!-- LEFT 5 CALLOUTS -->
        <polyline points="{pt('swivel')} 248,44 180,44" fill="none" stroke="#e2e8f0" stroke-width="2"/>
        <circle cx="{a['swivel'][0]}" cy="{a['swivel'][1]}" r="4.5" fill="#e2e8f0" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="18" width="176" height="52" rx="6" fill="#0f172a" stroke="#94a3b8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="39" fill="#f8fafc" font-size="12.5" font-weight="700">① 上端消扭吊耳</text>
        <text x="13" y="57" fill="#cbd5e1" font-size="11">304 不锈钢，直连 30 m 主绳</text>

        <polyline points="{pt('led')} 240,122 180,122" fill="none" stroke="#f87171" stroke-width="2"/>
        <circle cx="{a['led'][0]}" cy="{a['led'][1]}" r="4.5" fill="#f87171" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="94" width="176" height="56" rx="6" fill="#0f172a" stroke="#f87171" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="115" fill="#fca5a5" font-size="12.5" font-weight="700">② 360° 状态指示灯环</text>
        <text x="13" y="133" fill="#cbd5e1" font-size="11">红待锁 → 黄验锁 → 绿起吊</text>

        <polyline points="{pt('battery')} 232,202 180,202" fill="none" stroke="#fbbf24" stroke-width="2"/>
        <circle cx="{a['battery'][0]}" cy="{a['battery'][1]}" r="4.5" fill="#fbbf24" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="174" width="176" height="56" rx="6" fill="#0f172a" stroke="#fbbf24" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="195" fill="#fde68a" font-size="12.5" font-weight="700">③ 独立锂电池仓</text>
        <text x="13" y="213" fill="#cbd5e1" font-size="11">锁死即断电，省去随绳电缆</text>

        <polyline points="{pt('latch')} 226,286 180,286" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="{a['latch'][0]}" cy="{a['latch'][1]}" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="256" width="176" height="60" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="277" fill="#7dd3fc" font-size="12.5" font-weight="700">④ 剖视锁钩与双钩舌</text>
        <text x="13" y="295" fill="#cbd5e1" font-size="11">下置转轴自紧 + 死点压板</text>
        <text x="13" y="309" fill="#94a3b8" font-size="10">内置橙色楔块，纯机械防脱</text>

        <polyline points="{pt('camera')} 230,420 180,420" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="{a['camera'][0]}" cy="{a['camera'][1]}" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="390" width="176" height="60" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="411" fill="#7dd3fc" font-size="12.5" font-weight="700">⑤ 底缘双下视相机</text>
        <text x="13" y="429" fill="#cbd5e1" font-size="11">内倾 20° 安装，无漏斗遮挡</text>
        <text x="13" y="443" fill="#94a3b8" font-size="10">前后双镜头互为冗余</text>

        <!-- RIGHT 5 CALLOUTS -->
        <polyline points="{pt('interlock')} 548,46 620,46" fill="none" stroke="#eab308" stroke-width="2"/>
        <circle cx="{a['interlock'][0]}" cy="{a['interlock'][1]}" r="4.5" fill="#eab308" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="18" width="176" height="56" rx="6" fill="#0f172a" stroke="#eab308" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="39" fill="#fef08a" font-size="12.5" font-weight="700">⑥ 5 kg 荷载互锁开关</text>
        <text x="629" y="57" fill="#cbd5e1" font-size="11">带载硬件断电，防误触发</text>

        <polyline points="{pt('avionics')} 558,124 620,124" fill="none" stroke="#fb923c" stroke-width="2"/>
        <circle cx="{a['avionics'][0]}" cy="{a['avionics'][1]}" r="4.5" fill="#fb923c" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="96" width="176" height="56" rx="6" fill="#0f172a" stroke="#fb923c" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="117" fill="#fdba74" font-size="12.5" font-weight="700">⑦ 电控与无线接收仓</text>
        <text x="629" y="135" fill="#cbd5e1" font-size="11">电调/视觉控制 + 无线脱钩</text>

        <polyline points="{pt('servo')} 560,206 620,206" fill="none" stroke="#f59e0b" stroke-width="2"/>
        <circle cx="{a['servo'][0]}" cy="{a['servo'][1]}" r="4.5" fill="#f59e0b" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="176" width="176" height="60" rx="6" fill="#0f172a" stroke="#f59e0b" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="197" fill="#fcd34d" font-size="12.5" font-weight="700">⑧ 1.6 N·m 单脱钩舵机</text>
        <text x="629" y="215" fill="#cbd5e1" font-size="11">偏心摇臂 + U 形拨叉</text>
        <text x="629" y="229" fill="#94a3b8" font-size="10">带载物理堵转，空载才开</text>

        <polyline points="{pt('thruster')} 582,296 620,296" fill="none" stroke="#34d399" stroke-width="2"/>
        <circle cx="{a['thruster'][0]}" cy="{a['thruster'][1]}" r="4.5" fill="#34d399" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="266" width="176" height="60" rx="6" fill="#0f172a" stroke="#34d399" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="287" fill="#6ee7b7" font-size="12.5" font-weight="700">⑨ 4× 水平涵道微桨</text>
        <text x="629" y="305" fill="#cbd5e1" font-size="11">中腰对齐风压，抗 6 级阵风</text>
        <text x="629" y="319" fill="#94a3b8" font-size="10">藏于漏斗外廓内防磕碰</text>

        <polyline points="{pt('funnel')} 566,398 620,398" fill="none" stroke="#a78bfa" stroke-width="2"/>
        <circle cx="{a['funnel'][0]}" cy="{a['funnel'][1]}" r="4.5" fill="#a78bfa" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="370" width="176" height="58" rx="6" fill="#0f172a" stroke="#a78bfa" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="391" fill="#ddd6fe" font-size="12.5" font-weight="700">⑩ Ø580 穿孔导引漏斗</text>
        <text x="629" y="409" fill="#cbd5e1" font-size="11">66×Ø16 泄风孔，低风阻防戳</text>

        <rect x="4" y="532" width="792" height="165" rx="8" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>
        <text x="18" y="560" fill="#38bdf8" font-size="13.5" font-weight="700">空中端核心优势：</text>
        <text x="18" y="588" fill="#e2e8f0" font-size="12">• 免改原厂飞控：直接挂在 FC100 / FC200 30 m 主绳下，无人机常规悬停即可自动挂钩；</text>
        <text x="18" y="614" fill="#e2e8f0" font-size="12">• 抗强风高精度：底缘视觉 + 中腰 4 涵道约 5 s 内顶着 6 级阵风拉正对中，锁止后即断电；</text>
        <text x="18" y="640" fill="#e2e8f0" font-size="12">• 三重硬件防坠：下置转轴承重自紧（15.7 N·m）+ 弹簧压板死点防脱 + 5 kg 顶部荷载互锁断电；</text>
        <text x="18" y="666" fill="#e2e8f0" font-size="12">• 防撞防戳设计：涵道缩在 Ø580 漏斗轮廓内，66 孔孔径小于球头直径，不会扎出卡死。</text>
      </svg>
    </div>

    <!-- RIGHT PANEL -->
    <div class="card">
      <div class="card-title">
        <span>二、地面货物靶标总成</span>
        <span class="tag">无电纯机械 · 适配木箱/铁桶</span>
      </div>
      <svg viewBox="0 0 800 730" xmlns="http://www.w3.org/2000/svg">
        <defs>
          <clipPath id="clipG"><rect x="185" y="76" width="430" height="380" rx="10"/></clipPath>
        </defs>
        <rect x="185" y="76" width="430" height="380" rx="10" fill="#eef2f7"/>
        <image href="{ground_b64}" x="185" y="76" width="430" height="380" clip-path="url(#clipG)" preserveAspectRatio="xMidYMid slice"/>
        <rect x="185" y="76" width="430" height="380" rx="10" fill="none" stroke="#475569" stroke-width="1.5"/>

        <polyline points="400,140 545,92 620,92" fill="none" stroke="#facc15" stroke-width="2"/>
        <circle cx="400" cy="140" r="4.5" fill="#facc15" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="62" width="176" height="58" rx="6" fill="#0f172a" stroke="#facc15" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="83" fill="#fef08a" font-size="12.5" font-weight="700">A. 蘑菇头承重对接杆</text>
        <text x="629" y="101" fill="#cbd5e1" font-size="11">42CrMo 合金钢，4×静载校核</text>

        <polyline points="424,203 548,196 620,196" fill="none" stroke="#f8fafc" stroke-width="2"/>
        <circle cx="424" cy="203" r="4.5" fill="#f8fafc" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="166" width="176" height="58" rx="6" fill="#0f172a" stroke="#e2e8f0" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="187" fill="#f8fafc" font-size="12.5" font-weight="700">B. Ø136 同心视觉靶环</text>
        <text x="629" y="205" fill="#cbd5e1" font-size="11">置于架顶，不挑货箱形状</text>

        <polyline points="371,255 232,214 180,214" fill="none" stroke="#fb923c" stroke-width="2"/>
        <circle cx="371" cy="255" r="4.5" fill="#fb923c" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="184" width="176" height="58" rx="6" fill="#0f172a" stroke="#fb923c" stroke-width="1.5" filter="url(#sh)"/>
        <text x="14" y="205" fill="#fdba74" font-size="12.5" font-weight="700">C. 闭合上桁架罩环</text>
        <text x="14" y="223" fill="#cbd5e1" font-size="11">增强四腿侧向抗撞刚度</text>

        <polyline points="498,344 558,344 620,344" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="498" cy="344" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="314" width="176" height="58" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="335" fill="#7dd3fc" font-size="12.5" font-weight="700">D. 四根独立高刚度腿</text>
        <text x="629" y="353" fill="#cbd5e1" font-size="11">底部留空 345 mm，适配圆桶</text>

        <polyline points="233,415 204,415 180,415" fill="none" stroke="#94a3b8" stroke-width="2"/>
        <circle cx="233" cy="415" r="4.5" fill="#94a3b8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="386" width="176" height="58" rx="6" fill="#0f172a" stroke="#94a3b8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="14" y="407" fill="#e2e8f0" font-size="12.5" font-weight="700">E. 4× Ø76 防滑脚垫</text>
        <text x="14" y="425" fill="#cbd5e1" font-size="11">大面积防滑，碰撞不翘脚</text>

        <rect x="4" y="532" width="792" height="165" rx="8" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>
        <text x="18" y="560" fill="#38bdf8" font-size="13.5" font-weight="700">地面端核心优势（结构支撑与重载承载解耦）：</text>
        <text x="18" y="588" fill="#e2e8f0" font-size="12">• 零供电、轻便易携：无需地面电源、机械臂或无人车，可折叠装袋随团队转场；</text>
        <text x="18" y="614" fill="#e2e8f0" font-size="12">• 预紧压稳防倒：4 根主吊带对接前略微预紧，向下拉住杆底将四只脚垫稳稳压在货顶；</text>
        <text x="18" y="640" fill="#e2e8f0" font-size="12">• 重载不拉支架：起吊时 200 kg 重力全走兜底吊带 → 钢 D 环 → 中心合金钢杆，三脚架零承拉；</text>
        <text x="18" y="666" fill="#e2e8f0" font-size="12">• 强通用性：底部开放净空 345 mm + 顶部视觉靶环，木箱、敞口砂石铁桶与电力器材均适用。</text>
      </svg>
    </div>
  </div>
</div>
</body>
</html>
"""
        OUT_HTML.write_text(new_html, encoding="utf-8")

        # 4. Screenshot the full diagram at 1720x900
        edge_screenshot(f"http://127.0.0.1:{port}/sim_route_b/route_b_parts_diagram_sw.html", OUT_DIAGRAM_PNG, 1720, 900, 1500)
        print(f"Saved {OUT_DIAGRAM_PNG} ({OUT_DIAGRAM_PNG.stat().st_size} bytes)")
    finally:
        httpd.shutdown()


if __name__ == "__main__":
    main()
