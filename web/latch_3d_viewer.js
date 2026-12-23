/**
 * Interactive 3D Half-Cutaway Viewer & Real MuJoCo Pure-Contact Physics Player
 * for the Single-Servo Self-Energizing Latch Mechanism.
 *
 * Driven directly by real MuJoCo 4.2 rigid-body contact trajectory (web/media/latch_sim_traj.json):
 *  - Stage 1 (0.0 -> 2.2 s, 0.25x slow-mo): Power-OFF passive insertion & spring dead-center lock
 *  - Stage 2 (2.2 -> 5.2 s, 1.0x / 0.6x): 200 kg (1,962 N) power-OFF hold + +/-800 N 14 Hz vibration + 0g drop
 *  - Stage 3 (5.2 -> 7.2 s, 0.7x): 200 kg loaded false-trigger of single 1.6 N·m servo -> physical stall & auto-reset
 *  - Stage 4 (7.2 -> 8.35 s, 0.08x ultra-slow-mo): Touchdown offload (0 N) -> load-interlock switch closes -> clean drop!
 *
 * Also supports manual stroke dragging (0..100%), 3D axial exploded view, translucent front cover, and free 360° orbit!
 */
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const PHASE_META = [
  { title: '阶段 1 / 4 · 断电被动挂钩（蘑菇头顶开双钩舌）', speed: 0.25, speedTxt: '0.25× 慢放', badge: 'badge-red',    detail: '全程断电 · 球头顺 32° 斜面推开双红钩舌（21.3°）' },
  { title: '阶段 1 / 4 · 过肩回弹 + 死点锁套自动落位',       speed: 0.35, speedTxt: '0.35× 慢放', badge: 'badge-green',  detail: '钩舌回弹抱死锁颈，螺旋弹簧把蓝绿锁套压底（0.0 mm）' },
  { title: '阶段 2 / 4 · 200 kg 全断电机械悬吊',             speed: 1.00, speedTxt: '1.0× 常速',  badge: 'badge-green',  detail: '全断电 · 下铰链 15.7 N·m/侧自咬紧 + 载荷微动开关断开舵机供电' },
  { title: '阶段 2 / 4 · 200 kg 断电 + ±800 N 剧烈震动',     speed: 1.00, speedTxt: '1.0× 常速',  badge: 'badge-green',  detail: '峰值冲击 2,762 N，实测最大弹性滑移仅 0.54 mm · 0 脱落' },
  { title: '阶段 2 / 4 · 突发 0g 失重跌落防抖测试',          speed: 0.60, speedTxt: '0.6× 慢放',  badge: 'badge-green',  detail: '瞬间失重下蓝绿外爪从外侧死死箍住红钩舌，绝不松脱' },
  { title: '阶段 3 / 4 · 200 kg 带载误触极限测试（准备）',   speed: 0.70, speedTxt: '0.7× 慢放',  badge: 'badge-amber',  detail: '假设硬件互锁旁路，强行满额误触 1.6 N·m 单舵机检验机械底线' },
  { title: '阶段 3 / 4 · 200 kg 带载满额误触（物理堵转！）', speed: 0.70, speedTxt: '0.7× 慢放',  badge: 'badge-amber',  detail: '橙色 ▲ 楔块顶在白销上遇 15.7 N·m 自咬紧直接堵转 · 滑移 0.25 mm' },
  { title: '阶段 3 / 4 · 误触结束，弹簧压回锁套复锁',        speed: 0.60, speedTxt: '0.6× 慢放',  badge: 'badge-amber',  detail: '误触信号撤销 · 蓝绿锁套与舵机摇臂靠螺旋弹簧自动回位复锁' },
  { title: '阶段 4 / 4 · 货物触地卸力，硬件互锁开关接通',    speed: 0.25, speedTxt: '0.25× 慢放', badge: 'badge-blue',   detail: '拉力归零（0 N），自咬紧消失且载荷微动开关恢复舵机供电' },
  { title: '阶段 4 / 4 · 单舵机拨叉提套 → ▲ 楔块撑爪脱出',   speed: 0.08, speedTxt: '0.08× 超慢放', badge: 'badge-blue', detail: '摇臂上转拉满滑槽，外爪解锁 + ▲ 楔块撑开双爪，顶杆脱出 154.5 mm' },
];

function makeHelixSpringGeometry(radius, height, turns, tubeRadius) {
  const pts = [];
  const segs = turns * 28;
  for (let i = 0; i <= segs; i++) {
    const u = i / segs;
    const ang = u * turns * Math.PI * 2;
    pts.push(new THREE.Vector3(Math.cos(ang) * radius, u * height, Math.sin(ang) * radius));
  }
  const curve = new THREE.CatmullRomCurve3(pts);
  return new THREE.TubeGeometry(curve, segs, tubeRadius, 10, false);
}

function makeOnePieceJawGeometry(side) {
  const s = side;
  const inX = -s;
  const outX = s;
  const pts = [
    [outX * 7.5, -7.5],
    [inX * 7.5, -7.5],
    [inX * 8.0, 9.0],
    [inX * 18.5, 22.5],     // 32-deg lower entry ramp tip
    [inX * 18.5, 29.0],     // inner nose of 6-deg undercut seat
    [inX * 1.0, 27.2],      // 6-deg undercut load-bearing seat shoulder
    [inX * 1.0, 35.0],
    [outX * 4.5, 39.0],
    [outX * 4.5, 76.5],
    [inX * 18.0, 76.5],     // raised underside -> stainless steel roller pin sits proud cleanly
    [inX * 18.0, 82.0],
    [outX * 11.5, 82.0],    // top-outer locking shoulder corner
    [outX * 11.5, 30.0],
    [outX * 7.5, 22.0],
  ];

  let area = 0;
  for (let i = 0; i < pts.length; i++) {
    const [x1, y1] = pts[i];
    const [x2, y2] = pts[(i + 1) % pts.length];
    area += x1 * y2 - x2 * y1;
  }
  const ordered = area >= 0 ? pts : pts.slice().reverse();

  const shape = new THREE.Shape();
  shape.moveTo(ordered[0][0], ordered[0][1]);
  for (let i = 1; i < ordered.length; i++) shape.lineTo(ordered[i][0], ordered[i][1]);
  shape.closePath();

  const hole = new THREE.Path();
  hole.absarc(0, 0, 5.2, 0, Math.PI * 2, true);
  shape.holes.push(hole);

  const extrude = new THREE.ExtrudeGeometry(shape, {
    depth: 18,
    bevelEnabled: true,
    bevelThickness: 0.9,
    bevelSize: 0.8,
    bevelSegments: 2,
  });
  extrude.translate(0, 0, -9);
  return extrude;
}

function makeArrowheadWedgeGeometry() {
  // Solid CNC-milled ▲ prismatic wedge with 11 mm vertical hold-open side flats
  const pts = [
    [0, -17],
    [-30.5, -31],
    [-30.5, -42],
    [-25.5, -42],
    [-25.5, -33],
    [25.5, -33],
    [25.5, -42],
    [30.5, -42],
    [30.5, -31],
  ];
  const shape = new THREE.Shape();
  shape.moveTo(pts[0][0], pts[0][1]);
  for (let i = 1; i < pts.length; i++) shape.lineTo(pts[i][0], pts[i][1]);
  shape.closePath();

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: 16,
    bevelEnabled: true,
    bevelThickness: 0.9,
    bevelSize: 0.8,
    bevelSegments: 2,
  });
  geo.translate(0, 0, -8);
  return geo;
}

function makeMushroomStemGeometry() {
  const profile = [
    new THREE.Vector2(0.01, 21.0),   // bullet tip (strictly below orange ▲ wedge even at peak insertion!)
    new THREE.Vector2(3.5, 19.8),
    new THREE.Vector2(15.2, 6.2),    // 36° entry cone outer rim (Ø30.4 mm)
    new THREE.Vector2(15.2, 3.2),
    new THREE.Vector2(9.2, 2.5),     // 6° UNDERCUT locking shoulder
    new THREE.Vector2(9.0, -76.0),   // Ø18 mm hardened load neck & shank
    new THREE.Vector2(11.5, -79.0),
    new THREE.Vector2(11.5, -86.0),
    new THREE.Vector2(0.01, -86.0),
  ];
  return new THREE.LatheGeometry(profile, 40);
}

export function initLatch3DViewer() {
  const host = document.getElementById('latch3dCanvas');
  if (!host) return;

  const statusBadge = document.getElementById('latch3dStatusBadge');
  const statusDesc = document.getElementById('latch3dStatusDesc');
  const hudTitle = document.getElementById('latch3dHudTitle');
  const hudSpeed = document.getElementById('latch3dHudSpeed');
  const hudLoad = document.getElementById('latch3dHudLoad');
  const hudJaw = document.getElementById('latch3dHudJaw');
  const hudInterlock = document.getElementById('latch3dHudInterlock');
  const playBtn = document.getElementById('latch3dPlayBtn');
  const timeSlider = document.getElementById('latch3dTimeSlider');
  const timeLabel = document.getElementById('latch3dTimeLabel');
  const strokeSlider = document.getElementById('latch3dStrokeSlider');
  const strokeVal = document.getElementById('latch3dStrokeVal');
  const explodeSlider = document.getElementById('latch3dExplodeSlider');
  const explodeVal = document.getElementById('latch3dExplodeVal');
  const coverToggle = document.getElementById('latch3dCoverToggle');
  const stageBtns = Array.from(document.querySelectorAll('[data-latch-stage]'));
  const presetBtns = Array.from(document.querySelectorAll('[data-latch-preset]'));
  const viewBtns = Array.from(document.querySelectorAll('[data-latch-view]'));

  // Scene & Renderer
  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#0d1626');

  const width = host.clientWidth || 720;
  const height = host.clientHeight || 480;
  const camera = new THREE.PerspectiveCamera(34, width / height, 1, 2500);
  camera.position.set(222, 124, 372);

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(width, height);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.12;
  host.innerHTML = '';
  host.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.07;
  controls.target.set(12, 48, 0);
  controls.minDistance = 85;
  controls.maxDistance = 680;
  controls.update();

  // Studio 3-point lighting
  scene.add(new THREE.HemisphereLight('#dce9ff', '#1b273a', 0.95));
  const keyLight = new THREE.DirectionalLight('#fff8eb', 1.48);
  keyLight.position.set(180, 260, 220);
  scene.add(keyLight);
  const rimLight = new THREE.DirectionalLight('#7dd3fc', 0.85);
  rimLight.position.set(-220, 120, -180);
  scene.add(rimLight);
  const fillLight = new THREE.DirectionalLight('#fde68a', 0.45);
  fillLight.position.set(40, -140, 160);
  scene.add(fillLight);

  const grid = new THREE.GridHelper(340, 17, '#263854', '#172337');
  grid.position.y = -114;
  scene.add(grid);

  // Materials
  const matHousing = new THREE.MeshStandardMaterial({ color: '#1e63a8', metalness: 0.55, roughness: 0.34 });
  const matHousingBack = new THREE.MeshStandardMaterial({ color: '#16467a', metalness: 0.50, roughness: 0.40 });
  const matGlassFront = new THREE.MeshPhysicalMaterial({
    color: '#93c5fd', metalness: 0.05, roughness: 0.12, transparent: true, opacity: 0.20, depthWrite: false, side: THREE.DoubleSide,
  });
  const matThroat = new THREE.MeshStandardMaterial({ color: '#334155', metalness: 0.65, roughness: 0.35 });
  const matSteel = new THREE.MeshStandardMaterial({ color: '#e2e8f0', metalness: 0.85, roughness: 0.22 });
  const matJaw = new THREE.MeshStandardMaterial({ color: '#e03e36', metalness: 0.45, roughness: 0.32 });
  const matCollar = new THREE.MeshStandardMaterial({ color: '#12c48b', metalness: 0.42, roughness: 0.30 });
  const matWedge = new THREE.MeshStandardMaterial({ color: '#f97316', metalness: 0.48, roughness: 0.28 });
  const matServoBody = new THREE.MeshStandardMaterial({ color: '#ea580c', metalness: 0.25, roughness: 0.42 });
  const matServoDark = new THREE.MeshStandardMaterial({ color: '#1e293b', metalness: 0.40, roughness: 0.50 });
  const matGoldStem = new THREE.MeshStandardMaterial({ color: '#facc15', metalness: 0.72, roughness: 0.24 });
  const matStemShank = new THREE.MeshStandardMaterial({ color: '#cbd5e1', metalness: 0.82, roughness: 0.22 });
  const matLed = new THREE.MeshStandardMaterial({ color: '#22c55e', emissive: '#22c55e', emissiveIntensity: 0.85, roughness: 0.2 });
  const matSwitchLed = new THREE.MeshStandardMaterial({ color: '#ef4444', emissive: '#ef4444', emissiveIntensity: 0.85, roughness: 0.2 });
  const matWire = new THREE.MeshStandardMaterial({ color: '#f8fafc', metalness: 0.2, roughness: 0.6 });

  const root = new THREE.Group();
  scene.add(root);

  // ==================== 1. B01 MACHINED CUTAWAY HOUSING ====================
  const gHousing = new THREE.Group();
  root.add(gHousing);

  const backPlate = new THREE.Mesh(new THREE.BoxGeometry(168, 174, 8), matHousingBack);
  backPlate.position.set(0, 38, -20);
  gHousing.add(backPlate);

  const wallLBot = new THREE.Mesh(new THREE.BoxGeometry(10, 114, 42), matHousing);
  wallLBot.position.set(-79, 8, -3);
  gHousing.add(wallLBot);

  const wallLTop = new THREE.Mesh(new THREE.BoxGeometry(10, 14, 42), matHousing);
  wallLTop.position.set(-79, 118, -3);
  gHousing.add(wallLTop);

  const wallLBackRib = new THREE.Mesh(new THREE.BoxGeometry(10, 50, 12), matHousingBack);
  wallLBackRib.position.set(-79, 88, -18);
  gHousing.add(wallLBackRib);

  const wallRBot = new THREE.Mesh(new THREE.BoxGeometry(10, 114, 42), matHousing);
  wallRBot.position.set(79, 8, -3);
  gHousing.add(wallRBot);

  const wallRTop = new THREE.Mesh(new THREE.BoxGeometry(10, 14, 42), matHousing);
  wallRTop.position.set(79, 118, -3);
  gHousing.add(wallRTop);

  const wallRBackRib = new THREE.Mesh(new THREE.BoxGeometry(10, 50, 12), matHousingBack);
  wallRBackRib.position.set(79, 88, -18);
  gHousing.add(wallRBackRib);

  const topCap = new THREE.Mesh(new THREE.BoxGeometry(172, 12, 42), matHousing);
  topCap.position.set(0, 122, -3);
  gHousing.add(topCap);

  // Top suspension clevis stub + Hardware Load-Interlock Micro-Switch Pod (载荷硬件断电互锁微动开关!)
  const topStub = new THREE.Mesh(new THREE.CylinderGeometry(12, 12, 26, 28), matSteel);
  topStub.position.set(0, 140, -3);
  gHousing.add(topStub);

  const interlockBox = new THREE.Mesh(new THREE.BoxGeometry(26, 14, 18), matServoDark);
  interlockBox.position.set(34, 134, -2);
  gHousing.add(interlockBox);

  const interlockPlunger = new THREE.Mesh(new THREE.CylinderGeometry(3.2, 3.2, 12, 16), matSteel);
  interlockPlunger.rotation.z = Math.PI / 2;
  interlockPlunger.position.set(17, 134, -2);
  gHousing.add(interlockPlunger);

  // Glowing power-interlock indicator on the micro-switch pod (RED = circuit physically cut under load; CYAN = armed at 0 N!)
  const interlockLed = new THREE.Mesh(new THREE.BoxGeometry(14, 5, 4), matSwitchLed);
  interlockLed.position.set(34, 134, 8);
  gHousing.add(interlockLed);

  // Power harness wire routing from load-interlock switch straight to right-side servo top cap
  const wireCurve = new THREE.CatmullRomCurve3([
    new THREE.Vector3(47, 134, -2),
    new THREE.Vector3(82, 136, -2),
    new THREE.Vector3(106, 132, -2),
    new THREE.Vector3(110, 121, -2),
  ]);
  const wireMesh = new THREE.Mesh(new THREE.TubeGeometry(wireCurve, 24, 1.8, 8, false), matWire);
  gHousing.add(wireMesh);

  // 360° Status LED strip recessed into top bezel
  const ledStrip = new THREE.Mesh(new THREE.BoxGeometry(104, 8, 6), matLed);
  ledStrip.position.set(0, 122, 18);
  gHousing.add(ledStrip);

  // Bottom throat guide bushing (Ø34 mm bore)
  const throatL = new THREE.Mesh(new THREE.BoxGeometry(62, 14, 42), matThroat);
  throatL.position.set(-48, -44, -3);
  gHousing.add(throatL);
  const throatR = new THREE.Mesh(new THREE.BoxGeometry(62, 14, 42), matThroat);
  throatR.position.set(48, -44, -3);
  gHousing.add(throatR);

  const frontGlass = new THREE.Mesh(new THREE.BoxGeometry(168, 174, 4), matGlassFront);
  frontGlass.position.set(0, 38, 20);
  frontGlass.visible = false;
  gHousing.add(frontGlass);

  // ==================== 2. HARDENED Ø10 mm LOWER HINGE PINS ====================
  const gPins = new THREE.Group();
  root.add(gPins);
  const pinGeo = new THREE.CylinderGeometry(5.1, 5.1, 40, 24);
  pinGeo.rotateX(Math.PI / 2);
  const pinL = new THREE.Mesh(pinGeo, matSteel);
  pinL.position.set(-28, -12, -2);
  gPins.add(pinL);
  const pinR = new THREE.Mesh(pinGeo, matSteel);
  pinR.position.set(28, -12, -2);
  gPins.add(pinR);

  // ==================== 3. 1-PIECE FORGED 42CrMo ┓/┏ DUAL JAWS ====================
  const PIN_LOCAL_IN = 19.5;
  const PIN_LOCAL_Y = 76.0;
  const PIN_RADIUS = 4.0;

  const jawLeftPivot = new THREE.Group();
  jawLeftPivot.position.set(-28, -12, 0);
  root.add(jawLeftPivot);
  jawLeftPivot.add(new THREE.Mesh(makeOnePieceJawGeometry(-1), matJaw));
  const rollerGeo = new THREE.CylinderGeometry(PIN_RADIUS, PIN_RADIUS, 22, 24);
  rollerGeo.rotateX(Math.PI / 2);
  const pinCamL = new THREE.Mesh(rollerGeo, matSteel);
  pinCamL.position.set(PIN_LOCAL_IN, PIN_LOCAL_Y, 0);
  jawLeftPivot.add(pinCamL);

  const jawRightPivot = new THREE.Group();
  jawRightPivot.position.set(28, -12, 0);
  root.add(jawRightPivot);
  jawRightPivot.add(new THREE.Mesh(makeOnePieceJawGeometry(+1), matJaw));
  const pinCamR = new THREE.Mesh(rollerGeo, matSteel);
  pinCamR.position.set(-PIN_LOCAL_IN, PIN_LOCAL_Y, 0);
  jawRightPivot.add(pinCamR);

  // ==================== 4. BLUE-GREEN DEAD-CENTER COLLAR + U-FORK + REAL HELICAL SPRING ====================
  const gCollar = new THREE.Group();
  const COLLAR_BASE_Y = 78;
  gCollar.position.set(0, COLLAR_BASE_Y, 0);
  root.add(gCollar);

  const collarBridge = new THREE.Mesh(new THREE.BoxGeometry(110, 9, 22), matCollar);
  collarBridge.position.set(0, 4, 0);
  gCollar.add(collarBridge);

  const prongGeo = new THREE.BoxGeometry(8, 22, 22);
  const prongL = new THREE.Mesh(prongGeo, matCollar);
  prongL.position.set(-49.2, -7, 0);
  gCollar.add(prongL);
  const prongR = new THREE.Mesh(prongGeo, matCollar);
  prongR.position.set(49.2, -7, 0);
  gCollar.add(prongR);

  const forkNeck = new THREE.Mesh(new THREE.BoxGeometry(28, 16, 18), matCollar);
  forkNeck.position.set(68, 4, 7);
  gCollar.add(forkNeck);
  const forkTop = new THREE.Mesh(new THREE.BoxGeometry(24, 4.5, 14), matCollar);
  forkTop.position.set(87, 10.6, 14);
  gCollar.add(forkTop);
  const forkBot = new THREE.Mesh(new THREE.BoxGeometry(24, 4.5, 14), matCollar);
  forkBot.position.set(87, -2.6, 14);
  gCollar.add(forkBot);

  // Left-side Mechanical Emergency Manual Pull-Ring (纯机械应急手动解锁拉环 — direct mechanical override on B11!)
  const matEmergRed = new THREE.MeshStandardMaterial({ color: '#ef4444', metalness: 0.35, roughness: 0.30 });
  const emergStem = new THREE.Mesh(new THREE.CylinderGeometry(3.4, 3.4, 24, 16), matSteel);
  emergStem.rotation.z = Math.PI / 2;
  emergStem.position.set(-80, 4.0, 2);
  gCollar.add(emergStem);
  const emergRing = new THREE.Mesh(new THREE.TorusGeometry(13.5, 3.0, 14, 32), matEmergRed);
  emergRing.position.set(-103, 4.0, 2);
  gCollar.add(emergRing);

  const guideRod = new THREE.Mesh(new THREE.CylinderGeometry(2.6, 2.6, 28, 16), matSteel);
  guideRod.position.set(0, 21, 0);
  gCollar.add(guideRod);

  const SPRING_NOMINAL_H = 28.0;
  const springMesh = new THREE.Mesh(makeHelixSpringGeometry(7.8, SPRING_NOMINAL_H, 5.5, 1.35), matSteel);
  springMesh.position.set(0, 86.5, 0);
  root.add(springMesh);

  // ==================== 5. CENTRAL SOLID ORANGE ▲ ARROWHEAD SPREADER WEDGE ====================
  const gWedge = new THREE.Group();
  gCollar.add(gWedge);

  const pullRod = new THREE.Mesh(new THREE.CylinderGeometry(2.8, 2.8, 22, 16), matWedge);
  pullRod.position.set(0, -10, 0);
  gWedge.add(pullRod);
  gWedge.add(new THREE.Mesh(makeArrowheadWedgeGeometry(), matWedge));

  // ==================== 6. RIGHT-SIDE 1.6 N·m MICRO-SERVO + CONCENTRIC SHAFT + CRANK HORN ====================
  const gServo = new THREE.Group();
  root.add(gServo);

  const servoBox = new THREE.Mesh(new THREE.BoxGeometry(30, 48, 30), matServoBody);
  servoBox.position.set(110, 95, -2);
  gServo.add(servoBox);
  const servoCap = new THREE.Mesh(new THREE.BoxGeometry(31, 9, 31), matServoDark);
  servoCap.position.set(110, 116, -2);
  gServo.add(servoCap);

  const tabTop = new THREE.Mesh(new THREE.BoxGeometry(16, 7, 26), matThroat);
  tabTop.position.set(90, 118, -2);
  gServo.add(tabTop);
  const tabBot = new THREE.Mesh(new THREE.BoxGeometry(16, 7, 26), matThroat);
  tabBot.position.set(90, 62, -2);
  gServo.add(tabBot);

  const SERVO_X = 108;
  const SERVO_Y = 95;
  const HORN_R = 26;
  const shaftHub = new THREE.Mesh(new THREE.CylinderGeometry(6.4, 6.4, 10, 24), matSteel);
  shaftHub.rotation.x = Math.PI / 2;
  shaftHub.position.set(SERVO_X, SERVO_Y, 14);
  gServo.add(shaftHub);

  const hornPivot = new THREE.Group();
  hornPivot.position.set(SERVO_X, SERVO_Y, 15);
  gServo.add(hornPivot);

  const hornArmShape = new THREE.Shape();
  hornArmShape.absarc(0, 0, 5.5, -Math.PI / 2, Math.PI / 2, false);
  hornArmShape.absarc(-HORN_R, 0, 4.2, Math.PI / 2, -Math.PI / 2, false);
  hornArmShape.closePath();
  const hornArmGeo = new THREE.ExtrudeGeometry(hornArmShape, {
    depth: 5.5, bevelEnabled: true, bevelThickness: 0.6, bevelSize: 0.5, bevelSegments: 2,
  });
  hornArmGeo.translate(0, 0, -2.75);
  hornPivot.add(new THREE.Mesh(hornArmGeo, matWedge));

  const hornPinGeo = new THREE.CylinderGeometry(3.9, 3.9, 15, 20);
  hornPinGeo.rotateX(Math.PI / 2);
  const hornPin = new THREE.Mesh(hornPinGeo, matSteel);
  hornPin.position.set(-HORN_R, 0, -1);
  hornPivot.add(hornPin);

  // ==================== 7. B05 LATHE-TURNED 42CrMo 6° UNDERCUT MUSHROOM STEM ====================
  const gStem = new THREE.Group();
  const STEM_LOCKED_Y = 17.5;
  gStem.position.set(0, STEM_LOCKED_Y, 0);
  root.add(gStem);

  gStem.add(new THREE.Mesh(makeMushroomStemGeometry(), matGoldStem));
  const stemNeckSleeve = new THREE.Mesh(new THREE.CylinderGeometry(9.05, 9.05, 72, 28), matStemShank);
  stemNeckSleeve.position.set(0, -37, 0);
  gStem.add(stemNeckSleeve);
  const clevisEye = new THREE.Mesh(new THREE.TorusGeometry(11.5, 4.2, 16, 32), matGoldStem);
  clevisEye.position.set(0, -92, 0);
  gStem.add(clevisEye);

  // ==================== EXACT ZERO-PENETRATION CAM CONTACT SOLVER ====================
  function pointToSegDist(px, py, ax, ay, bx, by) {
    const abx = bx - ax;
    const aby = by - ay;
    const t = THREE.MathUtils.clamp(((px - ax) * abx + (py - ay) * aby) / (abx * abx + aby * aby), 0, 1);
    return Math.hypot(px - (ax + t * abx), py - (ay + t * aby));
  }

  function rightPinWorldPos(jawRad) {
    const c = Math.cos(-jawRad);
    const s = Math.sin(-jawRad);
    return [28 + (-PIN_LOCAL_IN) * c - PIN_LOCAL_Y * s, -12 + (-PIN_LOCAL_IN) * s + PIN_LOCAL_Y * c];
  }

  function pinPenetratesWedge(jawRad, liftMm) {
    const [px, py] = rightPinWorldPos(jawRad);
    const yApex = COLLAR_BASE_Y + liftMm - 17.0;
    const yCorner = COLLAR_BASE_Y + liftMm - 31.0;
    const yBot = COLLAR_BASE_Y + liftMm - 42.0;
    const wMax = 30.5;
    const minDist = PIN_RADIUS + 0.85;
    if (px >= 0 && px <= wMax && py >= yBot && py <= yApex) {
      const yRampAtX = yApex + (yCorner - yApex) * (px / wMax);
      if (py <= yRampAtX) return true;
    }
    return Math.min(
      pointToSegDist(px, py, 0, yApex, wMax, yCorner),
      pointToSegDist(px, py, wMax, yCorner, wMax, yBot)
    ) < minDist;
  }

  const JAW_MIN_RAD = THREE.MathUtils.degToRad(2.2);
  const JAW_MAX_RAD = THREE.MathUtils.degToRad(26.5);

  function solveExactJawRad(liftMm) {
    if (!pinPenetratesWedge(JAW_MIN_RAD, liftMm)) return JAW_MIN_RAD;
    let lo = JAW_MIN_RAD;
    let hi = JAW_MAX_RAD;
    for (let i = 0; i < 18; i++) {
      const mid = 0.5 * (lo + hi);
      if (pinPenetratesWedge(mid, liftMm)) lo = mid;
      else hi = mid;
    }
    return hi;
  }

  let STALL_LIFT_MM = 8.0;
  {
    let lo = 0.0, hi = 24.0;
    for (let i = 0; i < 18; i++) {
      const mid = 0.5 * (lo + hi);
      if (pinPenetratesWedge(JAW_MIN_RAD, mid)) hi = mid;
      else lo = mid;
    }
    STALL_LIFT_MM = lo;
  }

  // ==================== REAL MUJOCO TRAJECTORY STATE + INTERACTIVE MODES ====================
  let traj = null;
  let trajMaxT = 8.35;
  let simTime = 0.0;
  let controlMode = 'sim';   // 'sim' (real MuJoCo 4-stage playback) | 'manual' (slider / explode)
  let isPlaying = true;

  let curStroke = 0.0;
  let tgtStroke = 0.0;
  let curExplode = 0.0;
  let tgtExplode = 0.0;
  let manualPreset = 'locked';
  let stallTime = 0.0;
  let camAnim = null;

  function sampleTrajectory(t) {
    if (!traj || !traj.frames || traj.frames.length === 0) return null;
    const frames = traj.frames;
    if (t <= frames[0][0]) return frames[0];
    if (t >= frames[frames.length - 1][0]) return frames[frames.length - 1];
    // Binary search for frame bracket
    let lo = 0, hi = frames.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (frames[mid][0] <= t) lo = mid;
      else hi = mid;
    }
    const a = frames[lo], b = frames[hi];
    const u = (t - a[0]) / Math.max(1e-6, b[0] - a[0]);
    return [
      t,
      a[1] + (b[1] - a[1]) * u,
      a[2] + (b[2] - a[2]) * u,
      a[3] + (b[3] - a[3]) * u,
      a[4] + (b[4] - a[4]) * u,
      a[5] + (b[5] - a[5]) * u,
      a[6] + (b[6] - a[6]) * u,
      a[7],
    ];
  }

  function applyPoses({ liftMm, jawLRad, jawRRad, stemY, loadN, ledColor, explode, phaseId }) {
    // Crank-in-slot exact horn angle (0.00 mm detachment from green horizontal fork!)
    const forkSlotY = COLLAR_BASE_Y + 4.0 + liftMm;
    const sinA = THREE.MathUtils.clamp((forkSlotY - SERVO_Y) / HORN_R, -0.92, 0.92);
    hornPivot.rotation.z = -Math.asin(sinA);

    jawLeftPivot.rotation.z = jawLRad;
    jawRightPivot.rotation.z = -jawRRad;

    matLed.color.set(ledColor);
    matLed.emissive.set(ledColor);

    // Hardware load-interlock micro-switch: > 50 N (5 kg) physically opens servo power circuit!
    const loadLocked = loadN > 50;
    matSwitchLed.color.set(loadLocked ? '#ef4444' : '#38bdf8');
    matSwitchLed.emissive.set(loadLocked ? '#ef4444' : '#38bdf8');
    interlockPlunger.position.x = loadLocked ? 14.5 : 17.5;

    // Exploded axial offsets
    const ex = explode;
    gHousing.position.set(0, 0, -ex * 38);
    gPins.position.set(0, 0, ex * 44);
    jawLeftPivot.position.set(-28 - ex * 34, -12, ex * 8);
    jawRightPivot.position.set(28 + ex * 34, -12, ex * 8);
    gCollar.position.set(0, COLLAR_BASE_Y + liftMm + ex * 34, ex * 10);
    gWedge.position.set(0, -ex * 16, ex * 26);
    gServo.position.set(ex * 46, 0, ex * 14);
    gStem.position.set(0, stemY - ex * 44, 0);

    // Real 3D helical spring compression
    const springTopY = 116;
    const springBotY = COLLAR_BASE_Y + liftMm + 8.5 + ex * 34;
    const springH = Math.max(7.5, springTopY - springBotY);
    springMesh.position.set(0, springBotY, ex * 10);
    springMesh.scale.set(1, springH / SPRING_NOMINAL_H, 1);

    // Update HUD telemetry
    const avgJawDeg = THREE.MathUtils.radToDeg(0.5 * (jawLRad + jawRRad));
    if (hudLoad) hudLoad.textContent = `载重 ${Math.round(loadN)} N`;
    if (hudJaw) hudJaw.textContent = `双爪张角 ${avgJawDeg.toFixed(1)}°`;
    if (hudInterlock) {
      hudInterlock.textContent = loadLocked ? '载荷互锁：断电保护' : '载荷互锁：卸力接通';
      hudInterlock.className = `latch3d-chip ${loadLocked ? 'chip-red' : 'chip-blue'}`;
    }
    if (phaseId !== null && phaseId !== undefined) {
      const pm = PHASE_META[phaseId] || PHASE_META[0];
      if (hudTitle) hudTitle.textContent = pm.title;
      if (hudSpeed) hudSpeed.textContent = pm.speedTxt;
      if (statusBadge) { statusBadge.textContent = pm.speedTxt; statusBadge.className = `latch3d-badge ${pm.badge}`; }
      if (statusDesc) statusDesc.textContent = pm.detail;
    }
  }

  function updatePlayButtonUI() {
    if (!playBtn) return;
    playBtn.textContent = (controlMode === 'sim' && isPlaying) ? '⏸ 暂停实测' : '▶ 播放 4 阶段实测';
    playBtn.classList.toggle('active', controlMode === 'sim' && isPlaying);
  }

  function highlightStageBtn(t) {
    let idx = '1';
    if (t >= 7.2) idx = '4';
    else if (t >= 5.2) idx = '3';
    else if (t >= 2.2) idx = '2';
    stageBtns.forEach(b => b.classList.toggle('active', controlMode === 'sim' && b.dataset.latchStage === idx));
  }

  function jumpToStage(stageStr) {
    controlMode = 'sim';
    tgtExplode = 0.0;
    if (explodeSlider) explodeSlider.value = '0';
    if (explodeVal) explodeVal.textContent = '0%';
    presetBtns.forEach(b => b.classList.remove('active'));
    if (stageStr === '1') simTime = 0.05;
    else if (stageStr === '2') simTime = 2.40;
    else if (stageStr === '3') simTime = 5.45;
    else if (stageStr === '4') simTime = 7.35;
    isPlaying = true;
    updatePlayButtonUI();
    highlightStageBtn(simTime);
  }

  function setManualPreset(name) {
    controlMode = 'manual';
    isPlaying = false;
    manualPreset = name;
    updatePlayButtonUI();
    stageBtns.forEach(b => b.classList.remove('active'));
    presetBtns.forEach(b => b.classList.toggle('active', b.dataset.latchPreset === name));
    if (name === 'locked') {
      tgtStroke = 0.0; tgtExplode = 0.0;
      if (hudTitle) hudTitle.textContent = '手动静态检查 · 200 kg 断电锁死';
      if (hudSpeed) hudSpeed.textContent = '静态交互';
      if (statusBadge) { statusBadge.textContent = '200 kg 断电锁死'; statusBadge.className = 'latch3d-badge badge-green'; }
      if (statusDesc) statusDesc.textContent = '螺旋弹簧压底 → 蓝绿外爪锁死红钩舌顶肩 + 下铰链自咬紧 + 载荷微动开关断开舵机供电。';
    } else if (name === 'stall') {
      tgtStroke = STALL_LIFT_MM / 24.0; tgtExplode = 0.0;
      if (hudTitle) hudTitle.textContent = '手动静态检查 · 200 kg 带载误触堵转';
      if (hudSpeed) hudSpeed.textContent = '物理堵转';
      if (statusBadge) { statusBadge.textContent = '200 kg 带载堵转'; statusBadge.className = 'latch3d-badge badge-amber'; }
      if (statusDesc) statusDesc.textContent = '橙色 ▲ 楔块精确顶在两颗不锈钢滚销上即被 15.7 N·m/侧自咬紧堵转，双红钩舌纹丝不动。';
    } else if (name === 'release') {
      tgtStroke = 1.0; tgtExplode = 0.0;
      if (hudTitle) hudTitle.textContent = '手动静态检查 · 0 N 触地卸力脱钩';
      if (hudSpeed) hudSpeed.textContent = '满行程开爪';
      if (statusBadge) { statusBadge.textContent = '0 N 卸力脱钩'; statusBadge.className = 'latch3d-badge badge-blue'; }
      if (statusDesc) statusDesc.textContent = '拨叉提套 24 mm → 外爪升离解锁 → ▲ 楔块两侧 11 mm 竖直保位面稳住双爪 22.8°，顶杆顺畅脱出。';
    } else if (name === 'explode') {
      tgtStroke = 0.0; tgtExplode = 0.85;
      if (hudTitle) hudTitle.textContent = '3D 轴向爆炸拆解视图';
      if (hudSpeed) hudSpeed.textContent = '爆炸视图';
      if (statusBadge) { statusBadge.textContent = '3D 爆炸拆解'; statusBadge.className = 'latch3d-badge badge-purple'; }
      if (statusDesc) statusDesc.textContent = '完整展示半剖壳体、载荷微动开关、一体成型 ┓/┏ 双钩舌、螺旋弹簧死点锁套、▲ 楔块、单舵机与蘑菇头。';
    }
    if (strokeSlider) strokeSlider.value = String(Math.round(tgtStroke * 100));
    if (strokeVal) strokeVal.textContent = `${Math.round(tgtStroke * 100)}%`;
    if (explodeSlider) explodeSlider.value = String(Math.round(tgtExplode * 100));
    if (explodeVal) explodeVal.textContent = `${Math.round(tgtExplode * 100)}%`;
  }

  function animateCameraTo(pos, target) {
    camAnim = {
      startPos: camera.position.clone(),
      endPos: new THREE.Vector3(...pos),
      startTgt: controls.target.clone(),
      endTgt: new THREE.Vector3(...target),
      t: 0,
    };
  }

  // Wire controls
  if (playBtn) {
    playBtn.addEventListener('click', () => {
      if (controlMode !== 'sim') {
        controlMode = 'sim';
        tgtExplode = 0.0;
        if (explodeSlider) explodeSlider.value = '0';
        if (explodeVal) explodeVal.textContent = '0%';
        presetBtns.forEach(b => b.classList.remove('active'));
        isPlaying = true;
      } else {
        isPlaying = !isPlaying;
      }
      updatePlayButtonUI();
    });
  }

  stageBtns.forEach(btn => btn.addEventListener('click', () => jumpToStage(btn.dataset.latchStage)));
  presetBtns.forEach(btn => btn.addEventListener('click', () => setManualPreset(btn.dataset.latchPreset)));

  if (timeSlider) {
    timeSlider.addEventListener('input', () => {
      controlMode = 'sim';
      isPlaying = false;
      simTime = (Number(timeSlider.value) / 1000) * trajMaxT;
      presetBtns.forEach(b => b.classList.remove('active'));
      updatePlayButtonUI();
      highlightStageBtn(simTime);
    });
  }

  viewBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      const v = btn.dataset.latchView;
      if (v === 'iso') animateCameraTo([222, 124, 372], [12, 48, 0]);
      else if (v === 'front') animateCameraTo([12, 48, 420], [12, 48, 0]);
      else if (v === 'side') animateCameraTo([365, 68, 86], [18, 48, 0]);
      else if (v === 'top') animateCameraTo([12, 385, 115], [12, 48, 0]);
      else if (v === 'closeup') animateCameraTo([105, 70, 165], [10, 48, 0]);
    });
  });

  if (strokeSlider) {
    strokeSlider.addEventListener('input', () => {
      controlMode = 'manual';
      isPlaying = false;
      manualPreset = 'slider';
      tgtStroke = Number(strokeSlider.value) / 100;
      presetBtns.forEach(b => b.classList.remove('active'));
      stageBtns.forEach(b => b.classList.remove('active'));
      updatePlayButtonUI();
      if (strokeVal) strokeVal.textContent = `${strokeSlider.value}%`;
      if (hudTitle) hudTitle.textContent = tgtStroke < 0.35 ? '手动拖放 · 锁止与外爪解锁段' : (tgtStroke < 0.85 ? '手动拖放 · ▲ 楔块切触撑开双爪' : '手动拖放 · 满行程脱钩滑出');
      if (hudSpeed) hudSpeed.textContent = '手动拖放';
    });
  }

  if (explodeSlider) {
    explodeSlider.addEventListener('input', () => {
      tgtExplode = Number(explodeSlider.value) / 100;
      if (explodeVal) explodeVal.textContent = `${explodeSlider.value}%`;
    });
  }

  if (coverToggle) {
    coverToggle.addEventListener('change', () => { frontGlass.visible = coverToggle.checked; });
  }

  // Expose deterministic test hook for automated visual verification & diagram capture
  window.__latch3dDebug = {
    setSimTime(tSec, camPreset) {
      controlMode = 'sim';
      isPlaying = false;
      simTime = tSec;
      curExplode = 0; tgtExplode = 0;
      if (camPreset === 'front') { camera.position.set(12, 48, 415); controls.target.set(12, 48, 0); }
      else if (camPreset === 'iso') { camera.position.set(220, 118, 360); controls.target.set(12, 44, 0); }
      else if (camPreset === 'closeup') { camera.position.set(105, 70, 165); controls.target.set(10, 48, 0); }
      controls.update();
    },
    setManual(preset, camPreset) {
      setManualPreset(preset);
      curStroke = tgtStroke;
      curExplode = tgtExplode;
      if (camPreset === 'front') { camera.position.set(12, 48, 415); controls.target.set(12, 48, 0); }
      else if (camPreset === 'iso') { camera.position.set(220, 118, 360); controls.target.set(12, 44, 0); }
      else if (camPreset === 'closeup') { camera.position.set(105, 70, 165); controls.target.set(10, 48, 0); }
      controls.update();
    },
  };

  const ro = new ResizeObserver(() => {
    const w = host.clientWidth;
    const h = host.clientHeight;
    if (w > 20 && h > 20) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    }
  });
  ro.observe(host);

  // Track viewport visibility so off-screen WebGL pauses cleanly and never starves other viewers
  let isCanvasVisible = true;
  if ('IntersectionObserver' in window) {
    const visObs = new IntersectionObserver((entries) => {
      isCanvasVisible = entries.some((e) => e.isIntersecting);
    }, { rootMargin: '250px' });
    visObs.observe(host);
  }

  // Load real MuJoCo 4-stage pure-contact trajectory with timeout + retry (prevents CDN/connection-pool stall)
  async function fetchTrajWithRetry(url, attempts = 3) {
    for (let i = 0; i < attempts; i++) {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), 5000);
      try {
        const res = await fetch(url, { signal: ctrl.signal, cache: 'default' });
        clearTimeout(timer);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return await res.json();
      } catch (err) {
        clearTimeout(timer);
        if (i === attempts - 1) throw err;
        await new Promise((r) => setTimeout(r, 350 * (i + 1)));
      }
    }
  }

  fetchTrajWithRetry('./web/media/latch_sim_traj.json?v=1')
    .then(data => {
      traj = data;
      if (traj && traj.frames && traj.frames.length > 0) {
        trajMaxT = traj.frames[traj.frames.length - 1][0];
      }
      updatePlayButtonUI();
      highlightStageBtn(simTime);
    })
    .catch(() => {
      setManualPreset('locked');
    });

  const clock = new THREE.Clock();
  function tick() {
    requestAnimationFrame(tick);
    const dt = Math.min(clock.getDelta(), 0.05);
    if (!isCanvasVisible) return;
    curExplode += (tgtExplode - curExplode) * Math.min(1, dt * 8.5);

    if (camAnim) {
      camAnim.t = Math.min(1, camAnim.t + dt * 2.8);
      const u = camAnim.t * camAnim.t * (3 - 2 * camAnim.t);
      camera.position.lerpVectors(camAnim.startPos, camAnim.endPos, u);
      controls.target.lerpVectors(camAnim.startTgt, camAnim.endTgt, u);
      if (camAnim.t >= 1) camAnim = null;
    }

    if (controlMode === 'sim' && traj) {
      const sample = sampleTrajectory(simTime);
      if (sample) {
        const [, stemQMm, jawLDeg, jawRDeg, wedgeRawMm, , loadN, phaseId] = sample;
        const pm = PHASE_META[phaseId] || PHASE_META[0];
        if (isPlaying) {
          simTime += dt * pm.speed;
          if (simTime > trajMaxT) simTime = 0.0;
          highlightStageBtn(simTime);
        }
        if (timeSlider) timeSlider.value = String(Math.round((simTime / trajMaxT) * 1000));
        if (timeLabel) timeLabel.textContent = `${simTime.toFixed(2)}s / ${trajMaxT.toFixed(2)}s`;

        // Map MuJoCo wedge stroke (0..29.1 mm) cleanly to 3D CNC hold-open stroke (0..24.0 mm)
        // and guarantee 0.00 mm geometric penetration between beveled ▲ wedge and stainless roller pins!
        const liftMm = THREE.MathUtils.clamp((wedgeRawMm / 29.1) * 24.0, 0.0, 24.0);
        const minCamJawRad = solveExactJawRad(liftMm);
        const jawLRad = Math.max(THREE.MathUtils.degToRad(Math.max(2.2, jawLDeg)), minCamJawRad);
        const jawRRad = Math.max(THREE.MathUtils.degToRad(Math.max(2.2, jawRDeg)), minCamJawRad);

        // Map MuJoCo stem qpos (locked ≈ 89.46 mm -> STEM_LOCKED_Y = 17.5 mm; cap peak insertion slightly so cone never clips ▲ wedge!)
        const lockedQ = traj.locked_stem_qpos_mm || 89.46;
        const stemRelMm = Math.min(4.8, stemQMm - lockedQ);
        const stemY = STEM_LOCKED_Y + stemRelMm;

        // Add subtle realistic 14 Hz vibration shimmer during Stage 2 shock test
        const vibJitter = phaseId === 3 ? Math.sin(simTime * 88.0) * 0.45 : 0.0;

        let ledColor = '#22c55e';
        if (phaseId === 0) ledColor = '#ef4444';
        else if (phaseId >= 5 && phaseId <= 7) ledColor = '#f59e0b';
        else if (phaseId >= 8) ledColor = '#38bdf8';

        applyPoses({
          liftMm,
          jawLRad,
          jawRRad,
          stemY: stemY + vibJitter,
          loadN,
          ledColor,
          explode: curExplode,
          phaseId,
        });
      }
    } else {
      curStroke += (tgtStroke - curStroke) * Math.min(1, dt * 8.5);
      let liftMm = curStroke * 24.0;
      let loadN = 1962.0;
      let ledColor = '#22c55e';
      if (manualPreset === 'stall') {
        stallTime += dt;
        liftMm = STALL_LIFT_MM + Math.sin(stallTime * 36.0) * 0.12;
        loadN = 1962.0;
        ledColor = '#f59e0b';
      } else if (manualPreset === 'release' || curStroke > 0.45) {
        loadN = 0.0;
        ledColor = '#38bdf8';
      }
      const jawRad = solveExactJawRad(liftMm);
      const jawDeg = THREE.MathUtils.radToDeg(jawRad);
      let stemDropMm = 0;
      if (manualPreset !== 'stall' && jawDeg > 18.5) {
        const dFrac = THREE.MathUtils.clamp((jawDeg - 18.5) / 4.2, 0, 1);
        stemDropMm = dFrac * dFrac * 54.0;
      }
      applyPoses({
        liftMm,
        jawLRad: jawRad,
        jawRRad: jawRad,
        stemY: STEM_LOCKED_Y - stemDropMm,
        loadN,
        ledColor,
        explode: curExplode,
        phaseId: null,
      });
    }

    controls.update();
    renderer.render(scene, camera);
  }
  tick();
}
