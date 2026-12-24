"""Render updated Route B parts diagram with:
- Left panel: updated single-servo internal latch aerial capture unit (B01_v2, B02_v2, B11-B14, B03, B04, B07, B08, B09)
- Right panel: redesigned standalone side foldable orange pyramid ground target stand (B06_v7 + B05_v2 + B10 + slack 3T sling exiting +Z slot!)
"""
from __future__ import annotations

import base64
import http.server
import json
import math
import shutil
import socketserver
import subprocess
import tempfile
import threading
from pathlib import Path

import numpy as np

ROOT = Path(r"f:\Desktop Folder\无人机钩爪")
SIM_DIR = ROOT / "sim_route_b"
OUT_HTML = SIM_DIR / "route_b_parts_diagram_sw.html"
OUT_AERIAL_PNG = SIM_DIR / "sw_aerial_v6.png"
OUT_GROUND_PNG = SIM_DIR / "sw_ground_v7.png"
OUT_DIAGRAM_PNG = ROOT / "web" / "media" / "route_b_parts_diagram.png"
OUT_DIAGRAM_SW_PNG = ROOT / "web" / "media" / "route_b_parts_diagram_sw.png"
RENDER_AERIAL_HTML = SIM_DIR / "_render_aerial_v6.html"
RENDER_GROUND_HTML = SIM_DIR / "_render_ground_v7.html"
CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

CAM_A_POS = np.array([505.0, 315.0, 1310.0])
CAM_A_TARGET = np.array([0.0, -96.0, 0.0])
CAM_A_FOV = 27.5

# Ground stand spans Y = -422 (foot pads) to +255 (mushroom tip in B06-local coords when B05 at Y=+195)
# Wait: in ASSEMBLY_B, B06 is at Y=-240, B10 at Y=-232, B05 at Y=0 -> relative to B06: B10 at +8, B05 at +240!
# Let's place B06 at [0, 0, 0], B10 at [0, 8, 0], B05 at [0, 210, 0] (so mushroom head sits cleanly ~50 mm above B10 collar!)
CAM_G_POS = np.array([480.0, 320.0, 1280.0])
CAM_G_TARGET = np.array([0.0, -145.0, 0.0])
CAM_G_FOV = 29.0


def project_svg(pt: tuple[float, float, float], eye: np.ndarray, target: np.ndarray, fov: float,
                box_x: float, box_y: float, box_w: float, box_h: float) -> tuple[int, int]:
    up = np.array([0.0, 1.0, 0.0])
    z_axis = eye - target
    z_axis /= np.linalg.norm(z_axis)
    x_axis = np.cross(up, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)

    p = np.array(pt, dtype=float) - eye
    xc = np.dot(p, x_axis)
    yc = np.dot(p, y_axis)
    zc = np.dot(p, z_axis)

    f = 1.0 / math.tan(math.radians(fov) * 0.5)
    aspect = box_w / box_h
    ndc_x = (xc * f / aspect) / (-zc)
    ndc_y = (yc * f) / (-zc)

    sx = box_x + (ndc_x * 0.5 + 0.5) * box_w
    sy = box_y + (-ndc_y * 0.5 + 0.5) * box_h
    return int(round(sx)), int(round(sy))


GROUND_RENDER_HTML = f"""<!doctype html>
<html>
<head>
<meta charset="utf-8"/>
<style>
  html, body {{ margin: 0; padding: 0; background: #eef2f7; overflow: hidden; }}
  canvas {{ display: block; width: 860px; height: 760px; }}
</style>
<script type="importmap">{{"imports":{{"three":"/web/vendor/three.module.min.js"}}}}</script>
</head>
<body>
<script type="module">
import * as THREE from 'three';
import {{ STLLoader }} from '/web/vendor/STLLoader.js';

const W = 860, H = 760;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeef2f7);

const camera = new THREE.PerspectiveCamera({CAM_G_FOV}, W / H, 10, 5000);
camera.position.set({CAM_G_POS[0]}, {CAM_G_POS[1]}, {CAM_G_POS[2]});
camera.lookAt({CAM_G_TARGET[0]}, {CAM_G_TARGET[1]}, {CAM_G_TARGET[2]});

const renderer = new THREE.WebGLRenderer({{ antialias: true, preserveDrawingBuffer: true }});
renderer.setSize(W, H);
renderer.setPixelRatio(2);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;
document.body.appendChild(renderer.domElement);

scene.add(new THREE.HemisphereLight(0xffffff, 0xcbd5e1, 0.96));
const key = new THREE.DirectionalLight(0xffffff, 0.98);
key.position.set(480, 850, 700);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.near = 100; key.shadow.camera.far = 2200;
const sc = 480;
key.shadow.camera.left = -sc; key.shadow.camera.right = sc;
key.shadow.camera.top = sc; key.shadow.camera.bottom = -sc;
key.shadow.bias = -0.0005;
scene.add(key);

const fill = new THREE.DirectionalLight(0xe2e8f0, 0.56);
fill.position.set(-600, 220, 450);
scene.add(fill);

const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(1600, 1600),
  new THREE.ShadowMaterial({{ opacity: 0.16 }})
);
floor.rotation.x = -Math.PI / 2;
floor.position.y = -420;
floor.receiveShadow = true;
scene.add(floor);

const group = new THREE.Group();
scene.add(group);

const ITEMS = [
  {{ file: 'B06_Side_Ground_Pyramid_v7.STL',   color: 0xf97316, metal: 0.25, rough: 0.42, pos: [0, 0, 0], edgeOp: 0.28 }},
  {{ file: 'B10_Optical_Target_Ring_v5.STL',   color: 0xf8fafc, metal: 0.15, rough: 0.35, pos: [0, 8, 0], edgeOp: 0.32 }},
  {{ file: 'B05_Target_Mushroom_Stem_v2.STL',  color: 0xeab308, metal: 0.62, rough: 0.26, pos: [0, 175, 0], edgeOp: 0.30 }},
];

// Add black concentric contrast stripe on B10 + visual yellow 3T slack lifting sling exiting the front +Z slot toward nearby cargo!
const blackRing = new THREE.Mesh(
  new THREE.RingGeometry(36, 54, 48),
  new THREE.MeshBasicMaterial({{ color: 0x0f172a, side: THREE.DoubleSide }})
);
blackRing.rotation.x = -Math.PI / 2;
blackRing.position.set(0, 14.5, 0);
group.add(blackRing);

const slingCurve = new THREE.CatmullRomCurve3([
  new THREE.Vector3(0, -110, 0),
  new THREE.Vector3(0, -165, 65),
  new THREE.Vector3(0, -355, 165),
  new THREE.Vector3(10, -408, 280),
  new THREE.Vector3(35, -412, 420),
]);
const slingMesh = new THREE.Mesh(
  new THREE.TubeGeometry(slingCurve, 32, 9.5, 12, false),
  new THREE.MeshStandardMaterial({{ color: 0xfacc15, roughness: 0.55, metalness: 0.1 }})
);
slingMesh.castShadow = true;
group.add(slingMesh);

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


def chrome_screenshot(url: str, out_png: Path, width: int, height: int, budget_ms: int = 3500):
    tmp_dir = Path(tempfile.mkdtemp(prefix="chrome_shot_"))
    tmp_png = tmp_dir / f"{out_png.stem}.png"
    profile_dir = tmp_dir / "profile"
    cmd = [
        CHROME,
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
            raise RuntimeError(f"Chrome screenshot failed ({res.returncode}): {res.stderr}")
        shutil.copy2(tmp_png, out_png)
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main():
    RENDER_GROUND_HTML.write_text(GROUND_RENDER_HTML, encoding="utf-8")

    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(ROOT), **kwargs)

        def log_message(self, format, *args):
            pass

    httpd = socketserver.TCPServer(("127.0.0.1", 0), QuietHandler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    try:
        # Render new standalone side ground pyramid stand (aerial PNG sw_aerial_v6.png is already crisp & verified!)
        chrome_screenshot(f"http://127.0.0.1:{port}/sim_route_b/_render_ground_v7.html", OUT_GROUND_PNG, 860, 760, 4000)
        print(f"Rendered {OUT_GROUND_PNG} ({OUT_GROUND_PNG.stat().st_size} bytes)")

        a = {
            "swivel":    project_svg((0, 146, 0), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "led":       project_svg((-36, 68, 42), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "battery":   project_svg((-76, 48, 0), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "latch":     project_svg((-14, 10, 22), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "camera":    project_svg((0, -298, 290), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "interlock": project_svg((22, 92, 10), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "avionics":  project_svg((78, 48, 0), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "servo":     project_svg((46, 22, 42), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "thruster":  project_svg((215, -142, -55), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
            "funnel":    project_svg((165, -230, 145), CAM_A_POS, CAM_A_TARGET, CAM_A_FOV, 185, 68, 430, 430),
        }
        g = {
            "stem":   project_svg((0, 185, 0), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
            "ring":   project_svg((46, 12, 18), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
            "slot":   project_svg((-42, -8, 36), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
            "wing":   project_svg((155, -230, 65), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
            "stake":  project_svg((-220, -405, 130), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
            "sling":  project_svg((18, -385, 250), CAM_G_POS, CAM_G_TARGET, CAM_G_FOV, 185, 76, 430, 380),
        }
        print("Ground anchors:", json.dumps(g))

        aerial_b64 = "data:image/png;base64," + base64.b64encode(OUT_AERIAL_PNG.read_bytes()).decode("ascii")
        ground_b64 = "data:image/png;base64," + base64.b64encode(OUT_GROUND_PNG.read_bytes()).decode("ascii")

        def pt(d, k):
            return f"{d[k][0]},{d[k][1]}"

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
    <div class="sub">适配大疆 FC100 / FC200 · 50 / 100 / 200 kg 分级 · 单舵机三重防坠 · 旁置抽离靶标架</div>
  </div>
  <div class="grid">
    <!-- LEFT PANEL -->
    <div class="card">
      <div class="card-title">
        <span>一、空中挂钩捕获总成（含新版单舵机内锁）</span>
        <span class="tag">总重约 3.0 kg · 抗 6 级阵风</span>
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
        <polyline points="{pt(a,'swivel')} 248,44 180,44" fill="none" stroke="#e2e8f0" stroke-width="2"/>
        <circle cx="{a['swivel'][0]}" cy="{a['swivel'][1]}" r="4.5" fill="#e2e8f0" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="18" width="176" height="52" rx="6" fill="#0f172a" stroke="#94a3b8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="39" fill="#f8fafc" font-size="12.5" font-weight="700">① 上端消扭吊耳</text>
        <text x="13" y="57" fill="#cbd5e1" font-size="11">M12 轴承旋转环，直连主绳</text>

        <polyline points="{pt(a,'led')} 240,122 180,122" fill="none" stroke="#f87171" stroke-width="2"/>
        <circle cx="{a['led'][0]}" cy="{a['led'][1]}" r="4.5" fill="#f87171" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="94" width="176" height="56" rx="6" fill="#0f172a" stroke="#f87171" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="115" fill="#fca5a5" font-size="12.5" font-weight="700">② 360° 状态指示灯环</text>
        <text x="13" y="133" fill="#cbd5e1" font-size="11">红待锁 → 黄验锁 → 绿起吊</text>

        <polyline points="{pt(a,'battery')} 232,202 180,202" fill="none" stroke="#fbbf24" stroke-width="2"/>
        <circle cx="{a['battery'][0]}" cy="{a['battery'][1]}" r="4.5" fill="#fbbf24" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="174" width="176" height="56" rx="6" fill="#0f172a" stroke="#fbbf24" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="195" fill="#fde68a" font-size="12.5" font-weight="700">③ 6S 抗低温锂电池仓</text>
        <text x="13" y="213" fill="#cbd5e1" font-size="11">锁死即断电，单充 12–15 趟</text>

        <polyline points="{pt(a,'latch')} 226,286 180,286" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="{a['latch'][0]}" cy="{a['latch'][1]}" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="256" width="176" height="60" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="277" fill="#7dd3fc" font-size="12.5" font-weight="700">④ 剖视锁钩与双钩舌</text>
        <text x="13" y="295" fill="#cbd5e1" font-size="11">下置转轴自紧 + 死点压板</text>
        <text x="13" y="309" fill="#94a3b8" font-size="10">左侧带纯机械应急手动拉环</text>

        <polyline points="{pt(a,'camera')} 230,420 180,420" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="{a['camera'][0]}" cy="{a['camera'][1]}" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="390" width="176" height="60" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="13" y="411" fill="#7dd3fc" font-size="12.5" font-weight="700">⑤ 底缘双下视相机</text>
        <text x="13" y="429" fill="#cbd5e1" font-size="11">内倾 20° 安装，无漏斗遮挡</text>
        <text x="13" y="443" fill="#94a3b8" font-size="10">CanMV K230 实时识靶</text>

        <!-- RIGHT 5 CALLOUTS -->
        <polyline points="{pt(a,'interlock')} 548,46 620,46" fill="none" stroke="#eab308" stroke-width="2"/>
        <circle cx="{a['interlock'][0]}" cy="{a['interlock'][1]}" r="4.5" fill="#eab308" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="18" width="176" height="56" rx="6" fill="#0f172a" stroke="#eab308" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="39" fill="#fef08a" font-size="12.5" font-weight="700">⑥ 5 kg 荷载互锁开关</text>
        <text x="629" y="57" fill="#cbd5e1" font-size="11">欧姆龙 IP67 常闭硬件断电</text>

        <polyline points="{pt(a,'avionics')} 558,124 620,124" fill="none" stroke="#fb923c" stroke-width="2"/>
        <circle cx="{a['avionics'][0]}" cy="{a['avionics'][1]}" r="4.5" fill="#fb923c" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="96" width="176" height="56" rx="6" fill="#0f172a" stroke="#fb923c" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="117" fill="#fdba74" font-size="12.5" font-weight="700">⑦ 成品飞塔与 ELRS 仓</text>
        <text x="629" y="135" fill="#cbd5e1" font-size="11">F405+55A 飞塔免画板</text>

        <polyline points="{pt(a,'servo')} 560,206 620,206" fill="none" stroke="#f59e0b" stroke-width="2"/>
        <circle cx="{a['servo'][0]}" cy="{a['servo'][1]}" r="4.5" fill="#f59e0b" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="176" width="176" height="60" rx="6" fill="#0f172a" stroke="#f59e0b" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="197" fill="#fcd34d" font-size="12.5" font-weight="700">⑧ 35 kg 防水脱钩舵机</text>
        <text x="629" y="215" fill="#cbd5e1" font-size="11">偏心摇臂 + U 形拨叉</text>
        <text x="629" y="229" fill="#94a3b8" font-size="10">带载物理堵转，空载才开</text>

        <polyline points="{pt(a,'thruster')} 582,296 620,296" fill="none" stroke="#34d399" stroke-width="2"/>
        <circle cx="{a['thruster'][0]}" cy="{a['thruster'][1]}" r="4.5" fill="#34d399" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="266" width="176" height="60" rx="6" fill="#0f172a" stroke="#34d399" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="287" fill="#6ee7b7" font-size="12.5" font-weight="700">⑨ 4× 50mm 6S 涵道</text>
        <text x="629" y="305" fill="#cbd5e1" font-size="11">纯单向正转外吹，抗 6 级风</text>
        <text x="629" y="319" fill="#94a3b8" font-size="10">正反桨配对，缩在漏斗内</text>

        <polyline points="{pt(a,'funnel')} 566,398 620,398" fill="none" stroke="#a78bfa" stroke-width="2"/>
        <circle cx="{a['funnel'][0]}" cy="{a['funnel'][1]}" r="4.5" fill="#a78bfa" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="370" width="176" height="58" rx="6" fill="#0f172a" stroke="#a78bfa" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="391" fill="#ddd6fe" font-size="12.5" font-weight="700">⑩ Ø580 穿孔导引漏斗</text>
        <text x="629" y="409" fill="#cbd5e1" font-size="11">66×Ø16 泄风孔，低风阻防戳</text>

        <rect x="4" y="532" width="792" height="165" rx="8" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>
        <text x="18" y="560" fill="#38bdf8" font-size="13.5" font-weight="700">空中端核心优势：</text>
        <text x="18" y="588" fill="#e2e8f0" font-size="12">• 免改原厂飞控：直接挂在 FC100 / FC200 30 m 主绳下，无人机常规悬停即可自动挂钩；</text>
        <text x="18" y="614" fill="#e2e8f0" font-size="12">• 6S 单向高效抗风：4 颗 50 mm 6S 涵道纯单向正转外吹，约 5 s 顶 6 级阵风对中，入锁即断电；</text>
        <text x="18" y="640" fill="#e2e8f0" font-size="12">• 三重硬件防坠 + 应急拉环：下置转轴自紧 + 弹簧死点压板 + 5 kg 硬件断电 + 左侧纯机械应急拉环；</text>
        <text x="18" y="666" fill="#e2e8f0" font-size="12">• 成品模块化零画板：F405+55A 飞塔直插、MR30 快换涵道、全车 12.9 级防松螺栓 + 乐泰 243。</text>
      </svg>
    </div>

    <!-- RIGHT PANEL -->
    <div class="card">
      <div class="card-title">
        <span>二、旁置独立折叠地面靶标总成（不放货顶）</span>
        <span class="tag">独立置地 · 起吊自动抽离留原地</span>
      </div>
      <svg viewBox="0 0 800 730" xmlns="http://www.w3.org/2000/svg">
        <defs>
          <clipPath id="clipG"><rect x="185" y="76" width="430" height="380" rx="10"/></clipPath>
        </defs>
        <rect x="185" y="76" width="430" height="380" rx="10" fill="#eef2f7"/>
        <image href="{ground_b64}" x="185" y="76" width="430" height="380" clip-path="url(#clipG)" preserveAspectRatio="xMidYMid slice"/>
        <rect x="185" y="76" width="430" height="380" rx="10" fill="none" stroke="#475569" stroke-width="1.5"/>

        <polyline points="{pt(g,'stem')} 545,92 620,92" fill="none" stroke="#facc15" stroke-width="2"/>
        <circle cx="{g['stem'][0]}" cy="{g['stem'][1]}" r="4.5" fill="#facc15" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="62" width="176" height="58" rx="6" fill="#0f172a" stroke="#facc15" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="83" fill="#fef08a" font-size="12.5" font-weight="700">A. 蘑菇头承重对接杆</text>
        <text x="629" y="101" fill="#cbd5e1" font-size="11">42CrMo 调质，起吊向上抽出</text>

        <polyline points="{pt(g,'ring')} 548,196 620,196" fill="none" stroke="#f8fafc" stroke-width="2"/>
        <circle cx="{g['ring'][0]}" cy="{g['ring'][1]}" r="4.5" fill="#f8fafc" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="166" width="176" height="58" rx="6" fill="#0f172a" stroke="#e2e8f0" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="187" fill="#f8fafc" font-size="12.5" font-weight="700">B. Ø136 同心视觉靶环</text>
        <text x="629" y="205" fill="#cbd5e1" font-size="11">高反差黑白环，置架顶防遮挡</text>

        <polyline points="{pt(g,'slot')} 232,184 180,184" fill="none" stroke="#38bdf8" stroke-width="2"/>
        <circle cx="{g['slot'][0]}" cy="{g['slot'][1]}" r="4.5" fill="#38bdf8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="154" width="176" height="58" rx="6" fill="#0f172a" stroke="#38bdf8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="14" y="175" fill="#7dd3fc" font-size="12.5" font-weight="700">C. 顶口快脱开口卡座</text>
        <text x="14" y="193" fill="#cbd5e1" font-size="11">~15 N 即可向上抽离对接杆</text>

        <polyline points="{pt(g,'wing')} 558,310 620,310" fill="none" stroke="#fb923c" stroke-width="2"/>
        <circle cx="{g['wing'][0]}" cy="{g['wing'][1]}" r="4.5" fill="#fb923c" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="280" width="176" height="58" rx="6" fill="#0f172a" stroke="#fb923c" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="301" fill="#fdba74" font-size="12.5" font-weight="700">D. 3片镂空折叠橙色锥翼</text>
        <text x="629" y="319" fill="#cbd5e1" font-size="11">大泄风窗抗下洗，折叠塞背包</text>

        <polyline points="{pt(g,'sling')} 558,412 620,412" fill="none" stroke="#facc15" stroke-width="2"/>
        <circle cx="{g['sling'][0]}" cy="{g['sling'][1]}" r="4.5" fill="#facc15" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="620" y="382" width="176" height="58" rx="6" fill="#0f172a" stroke="#facc15" stroke-width="1.5" filter="url(#sh)"/>
        <text x="629" y="403" fill="#fef08a" font-size="12.5" font-weight="700">E. 旁连 3T 柔性主吊带</text>
        <text x="629" y="421" fill="#cbd5e1" font-size="11">由前槽穿出，直连旁侧货网</text>

        <polyline points="{pt(g,'stake')} 204,415 180,415" fill="none" stroke="#94a3b8" stroke-width="2"/>
        <circle cx="{g['stake'][0]}" cy="{g['stake'][1]}" r="4.5" fill="#94a3b8" stroke="#0b1120" stroke-width="1.2"/>
        <rect x="4" y="386" width="176" height="58" rx="6" fill="#0f172a" stroke="#94a3b8" stroke-width="1.5" filter="url(#sh)"/>
        <text x="14" y="407" fill="#e2e8f0" font-size="12.5" font-weight="700">F. 3× 地钉防风压脚</text>
        <text x="14" y="425" fill="#cbd5e1" font-size="11">踩地钉/压石块，6 级风不倒</text>

        <rect x="4" y="532" width="792" height="165" rx="8" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>
        <text x="18" y="560" fill="#38bdf8" font-size="13.5" font-weight="700">旁置独立地面锥架核心优势（对齐 95%+ 真实重载工况）：</text>
        <text x="18" y="588" fill="#e2e8f0" font-size="12">• 不架货顶、零形状限制：独立摆在货物旁 1.5~2 m 地面，木箱、砂石桶、电力铁塔角钢与散装兜网全通用；</text>
        <text x="18" y="614" fill="#e2e8f0" font-size="12">• 起吊抽离、架体留原地：锁死蘑菇头后向上拉起仅带走 B05 与柔性吊带，橙色锥架留在草地零空中死重；</text>
        <text x="18" y="640" fill="#e2e8f0" font-size="12">• 零供电、30 秒折叠转场：3 片镂空防风锥翼 + 3 根 L 形地钉，抗 FC200 下洗气流，收拢直接塞背包；</text>
        <text x="18" y="666" fill="#e2e8f0" font-size="12">• 人员彻底远离挂钩区：地面装好货网与对接杆即可撤离安全距离，避免重载挂钩误伤或吊起作业人员。</text>
      </svg>
    </div>
  </div>
</div>
</body>
</html>
"""
        OUT_HTML.write_text(new_html, encoding="utf-8")
        chrome_screenshot(f"http://127.0.0.1:{port}/sim_route_b/route_b_parts_diagram_sw.html", OUT_DIAGRAM_PNG, 1720, 900, 1500)
        shutil.copy2(OUT_DIAGRAM_PNG, OUT_DIAGRAM_SW_PNG)
        print(f"Saved {OUT_DIAGRAM_SW_PNG} ({OUT_DIAGRAM_SW_PNG.stat().st_size} bytes)")
    finally:
        httpd.shutdown()


if __name__ == "__main__":
    main()
