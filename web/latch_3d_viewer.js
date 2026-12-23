/**
 * Interactive 3D Half-Cutaway Viewer for the Core Single-Servo Self-Energizing Latch Mechanism.
 * Built with real 3D solid extruded / lathe-turned mechanical geometry in Three.js:
 *  - B01 6061-T6 machined cutaway housing with vertical fork slot, throat guide & optional glass front cover
 *  - B02 1-piece forged 42CrMo inverted-L (┓/┏) lower-pivot jaws with 6-deg undercut seats & roller cam pins
 *  - Spring-loaded dead-center locking collar with real 3D helical compression spring & right U-shaped drive fork
 *  - Central solid orange ▲ arrowhead spreader wedge (strictly above golden cone with clean 3D air clearance)
 *  - Right-side 1.6 N·m wireless micro-servo + concentric splined shaft + CNC aluminum horn + steel roller pin
 *  - B05 Lathe-turned 42CrMo 6-deg undercut mushroom stem + forged bottom clevis lug
 */
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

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
  // side = -1 (left jaw ┓, hinged at local (0, 0)), +1 (right jaw ┏, mirrored)
  // Coordinates in mm relative to hinge pin (x = side*28, y = -12) in Three.js Y-up frame!
  const s = side; // -1 for left (extends inward to +X), +1 for right (extends inward to -X)
  const inX = -s; // inward direction toward centerline (+1 for left jaw, -1 for right jaw)
  const outX = s; // outward direction toward housing wall (-1 for left jaw, +1 for right jaw)

  // Single continuous CNC-milled profile (mm):
  // Pivot center at (0, 0), boss radius 8 mm -> rises to 32-deg ramp -> 6-deg undercut seat ->
  // continuous outer step -> vertical outer locking post -> top inward cam ear!
  const pts = [
    [outX * 7.5, -7.5],
    [inX * 7.5, -7.5],
    [inX * 8.0, 9.0],
    [inX * 18.5, 22.5],     // 32-deg lower entry ramp tip
    [inX * 18.5, 29.0],     // inner nose of 6-deg undercut seat
    [inX * 1.0, 27.2],      // 6-deg undercut load-bearing seat shoulder
    [inX * 1.0, 35.0],      // inner corner rising to vertical post
    [outX * 4.5, 39.0],     // smooth inner fillet stepping to outer vertical post
    [outX * 4.5, 76.5],     // inner wall of vertical post (2.5 mm clear above roller pin contact!)
    [inX * 18.0, 76.5],     // raised underside of top horizontal inward ear -> roller pin protrudes cleanly!
    [inX * 18.0, 82.0],     // top of inward ear
    [outX * 11.5, 82.0],    // top-outer locking shoulder corner (locked by cyan outer prongs!)
    [outX * 11.5, 30.0],    // outer face of vertical locking shoulder
    [outX * 7.5, 22.0],     // tapered transition down to lower pivot boss
  ];

  // Ensure counter-clockwise winding in 2D XY for ExtrudeGeometry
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

  // Machined Ø10 mm hinge pin bore hole right through the pivot!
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
  // Solid CNC-milled ▲ prismatic wedge with 11 mm vertical hold-open side flats (mm, local origin at collar y_base)
  // Center arch stays at y=-33 (6.5 mm clear above golden cone tip when locked); side flats extend to y=-42 so pins NEVER slip underneath at 100%!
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
  // Lathe-turned 360° 42CrMo stem (mm, origin at seat shoulder y = 0, stem extends down to -88 mm)
  const profile = [
    new THREE.Vector2(0.01, 21.0),   // bullet tip (sits cleanly BELOW orange ▲ wedge!)
    new THREE.Vector2(3.5, 19.8),
    new THREE.Vector2(15.2, 6.2),    // 36° entry cone outer rim (Ø30.4 mm)
    new THREE.Vector2(15.2, 3.2),    // cylindrical land
    new THREE.Vector2(9.2, 2.5),     // 6° UNDERCUT locking shoulder!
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
  const strokeSlider = document.getElementById('latch3dStrokeSlider');
  const strokeVal = document.getElementById('latch3dStrokeVal');
  const explodeSlider = document.getElementById('latch3dExplodeSlider');
  const explodeVal = document.getElementById('latch3dExplodeVal');
  const coverToggle = document.getElementById('latch3dCoverToggle');
  const presetBtns = Array.from(document.querySelectorAll('[data-latch-preset]'));
  const viewBtns = Array.from(document.querySelectorAll('[data-latch-view]'));

  // Scene & Renderer
  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#0d1626');

  const width = host.clientWidth || 720;
  const height = host.clientHeight || 460;
  const camera = new THREE.PerspectiveCamera(34, width / height, 1, 2500);
  camera.position.set(210, 112, 330);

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
  controls.target.set(12, 32, 0);
  controls.minDistance = 85;
  controls.maxDistance = 680;
  controls.update();

  // Studio 3-point lighting for crisp metal bevel highlights
  scene.add(new THREE.HemisphereLight('#dce9ff', '#1b273a', 0.95));
  const keyLight = new THREE.DirectionalLight('#fff8eb', 1.45);
  keyLight.position.set(180, 260, 220);
  scene.add(keyLight);
  const rimLight = new THREE.DirectionalLight('#7dd3fc', 0.85);
  rimLight.position.set(-220, 120, -180);
  scene.add(rimLight);
  const fillLight = new THREE.DirectionalLight('#fde68a', 0.45);
  fillLight.position.set(40, -140, 160);
  scene.add(fillLight);

  // Subtle dark CAD reference grid underneath
  const grid = new THREE.GridHelper(320, 16, '#263854', '#172337');
  grid.position.y = -112;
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

  const root = new THREE.Group();
  scene.add(root);

  // ==================== 1. B01 MACHINED CUTAWAY HOUSING ====================
  const gHousing = new THREE.Group();
  root.add(gHousing);

  const backPlate = new THREE.Mesh(new THREE.BoxGeometry(168, 174, 8), matHousingBack);
  backPlate.position.set(0, 38, -20);
  gHousing.add(backPlate);

  const wallL = new THREE.Mesh(new THREE.BoxGeometry(10, 174, 42), matHousing);
  wallL.position.set(-79, 38, -3);
  gHousing.add(wallL);

  // Right wall split cleanly around y = 64..112 so the green fork passes through a REAL machined slot!
  const wallRBot = new THREE.Mesh(new THREE.BoxGeometry(10, 114, 42), matHousing);
  wallRBot.position.set(79, 8, -3);
  gHousing.add(wallRBot);

  const wallRTop = new THREE.Mesh(new THREE.BoxGeometry(10, 14, 42), matHousing);
  wallRTop.position.set(79, 118, -3);
  gHousing.add(wallRTop);

  // Rear bridge stiffening the right wall behind the fork slot
  const wallRBackRib = new THREE.Mesh(new THREE.BoxGeometry(10, 50, 12), matHousingBack);
  wallRBackRib.position.set(79, 88, -18);
  gHousing.add(wallRBackRib);

  const topCap = new THREE.Mesh(new THREE.BoxGeometry(172, 12, 42), matHousing);
  topCap.position.set(0, 122, -3);
  gHousing.add(topCap);

  // Top suspension clevis stub (connects to B04 swivel)
  const topStub = new THREE.Mesh(new THREE.CylinderGeometry(12, 12, 26, 28), matSteel);
  topStub.position.set(0, 140, -3);
  gHousing.add(topStub);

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

  // Optional translucent front inspection cover (shows full 3D enclosed envelope!)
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
  const jawLeftMesh = new THREE.Mesh(makeOnePieceJawGeometry(-1), matJaw);
  jawLeftPivot.add(jawLeftMesh);
  const rollerGeo = new THREE.CylinderGeometry(PIN_RADIUS, PIN_RADIUS, 22, 24);
  rollerGeo.rotateX(Math.PI / 2);
  const pinCamL = new THREE.Mesh(rollerGeo, matSteel);
  pinCamL.position.set(PIN_LOCAL_IN, PIN_LOCAL_Y, 0);
  jawLeftPivot.add(pinCamL);

  const jawRightPivot = new THREE.Group();
  jawRightPivot.position.set(28, -12, 0);
  root.add(jawRightPivot);
  const jawRightMesh = new THREE.Mesh(makeOnePieceJawGeometry(+1), matJaw);
  jawRightPivot.add(jawRightMesh);
  const pinCamR = new THREE.Mesh(rollerGeo, matSteel);
  pinCamR.position.set(-PIN_LOCAL_IN, PIN_LOCAL_Y, 0);
  jawRightPivot.add(pinCamR);

  // ==================== 4. BLUE-GREEN DEAD-CENTER LOCKING COLLAR + HORIZONTAL U-FORK + HELICAL SPRING ====================
  const gCollar = new THREE.Group();
  const COLLAR_BASE_Y = 78;
  gCollar.position.set(0, COLLAR_BASE_Y, 0);
  root.add(gCollar);

  const collarBridge = new THREE.Mesh(new THREE.BoxGeometry(110, 9, 22), matCollar);
  collarBridge.position.set(0, 4, 0);
  gCollar.add(collarBridge);

  // Twin outer dead-center locking prongs wrapping the top outer shoulders of ┓/┏ jaws
  const prongGeo = new THREE.BoxGeometry(8, 22, 22);
  const prongL = new THREE.Mesh(prongGeo, matCollar);
  prongL.position.set(-49.2, -7, 0);
  gCollar.add(prongL);
  const prongR = new THREE.Mesh(prongGeo, matCollar);
  prongR.position.set(49.2, -7, 0);
  gCollar.add(prongR);

  // Right-side horizontal U-shaped slotted drive fork protruding through the housing wall!
  const forkNeck = new THREE.Mesh(new THREE.BoxGeometry(28, 16, 18), matCollar);
  forkNeck.position.set(68, 4, 7);
  gCollar.add(forkNeck);
  const forkTop = new THREE.Mesh(new THREE.BoxGeometry(24, 4.5, 14), matCollar);
  forkTop.position.set(87, 10.6, 14);
  gCollar.add(forkTop);
  const forkBot = new THREE.Mesh(new THREE.BoxGeometry(24, 4.5, 14), matCollar);
  forkBot.position.set(87, -2.6, 14);
  gCollar.add(forkBot);

  // Center guide rod (fixed to collar top)
  const guideRod = new THREE.Mesh(new THREE.CylinderGeometry(2.6, 2.6, 28, 16), matSteel);
  guideRod.position.set(0, 21, 0);
  gCollar.add(guideRod);

  // REAL 3D Helical Compression Spring built at nominal 28 mm height (crisp visible coils!)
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

  const wedgeBody = new THREE.Mesh(makeArrowheadWedgeGeometry(), matWedge);
  gWedge.add(wedgeBody);

  // ==================== 6. RIGHT-SIDE 1.6 N·m MICRO-SERVO + CONCENTRIC SHAFT + CRANK HORN ====================
  const gServo = new THREE.Group();
  root.add(gServo);

  const servoBox = new THREE.Mesh(new THREE.BoxGeometry(30, 48, 30), matServoBody);
  servoBox.position.set(110, 95, -2);
  gServo.add(servoBox);
  const servoCap = new THREE.Mesh(new THREE.BoxGeometry(31, 9, 31), matServoDark);
  servoCap.position.set(110, 116, -2);
  gServo.add(servoCap);

  // Top & bottom machined mounting brackets + M3 bolts
  const tabTop = new THREE.Mesh(new THREE.BoxGeometry(16, 7, 26), matThroat);
  tabTop.position.set(90, 118, -2);
  gServo.add(tabTop);
  const tabBot = new THREE.Mesh(new THREE.BoxGeometry(16, 7, 26), matThroat);
  tabBot.position.set(90, 62, -2);
  gServo.add(tabBot);

  // Concentric splined output shaft at EXACTLY (108, 95, 14)
  const SERVO_X = 108;
  const SERVO_Y = 95;
  const HORN_R = 26;
  const shaftHub = new THREE.Mesh(new THREE.CylinderGeometry(6.4, 6.4, 10, 24), matSteel);
  shaftHub.rotation.x = Math.PI / 2;
  shaftHub.position.set(SERVO_X, SERVO_Y, 14);
  gServo.add(shaftHub);

  // Rotating CNC aluminum crank horn + white steel roller pin riding inside the U-fork!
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
  const hornArmMesh = new THREE.Mesh(hornArmGeo, matWedge);
  hornPivot.add(hornArmMesh);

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

  const stemHead = new THREE.Mesh(makeMushroomStemGeometry(), matGoldStem);
  gStem.add(stemHead);

  // Steel visual collar around neck + bottom clevis eye lug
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
    const cx = ax + t * abx;
    const cy = ay + t * aby;
    return Math.hypot(px - cx, py - cy);
  }

  function rightPinWorldPos(jawRad) {
    // Right jaw pivots around (28, -12) by rotation.z = -jawRad
    const c = Math.cos(-jawRad);
    const s = Math.sin(-jawRad);
    const lx = -PIN_LOCAL_IN;
    const ly = PIN_LOCAL_Y;
    return [28 + lx * c - ly * s, -12 + lx * s + ly * c];
  }

  function pinPenetratesWedge(jawRad, liftMm) {
    const [px, py] = rightPinWorldPos(jawRad);
    const yApex = COLLAR_BASE_Y + liftMm - 17.0;
    const yCorner = COLLAR_BASE_Y + liftMm - 31.0;
    const yBot = COLLAR_BASE_Y + liftMm - 42.0;
    const wMax = 30.5;
    const minDist = PIN_RADIUS + 0.85; // Roller radius 4.0 + wedge bevel 0.80 + 0.05 mm hairline clearance

    // Check if pin center is strictly inside the right half of the wedge envelope (incl. hold-open side tab down to yBot)
    if (px >= 0 && px <= wMax && py >= yBot && py <= yApex) {
      const yRampAtX = yApex + (yCorner - yApex) * (px / wMax);
      if (py <= yRampAtX) return true;
    }
    const dRamp = pointToSegDist(px, py, 0, yApex, wMax, yCorner);
    const dSide = pointToSegDist(px, py, wMax, yCorner, wMax, yBot);
    return Math.min(dRamp, dSide) < minDist;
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

  // Dynamically find the EXACT liftMm where the ▲ wedge first kisses the closed roller pins (0.00 mm overlap!)
  let STALL_LIFT_MM = 8.0;
  {
    let lo = 0.0;
    let hi = 24.0;
    for (let i = 0; i < 18; i++) {
      const mid = 0.5 * (lo + hi);
      if (pinPenetratesWedge(JAW_MIN_RAD, mid)) hi = mid;
      else lo = mid;
    }
    STALL_LIFT_MM = lo;
  }

  // ==================== KINEMATIC STATE & ANIMATION ====================
  let curStroke = 0.0;       // 0.0 (locked) -> 1.0 (full release)
  let tgtStroke = 0.0;
  let curExplode = 0.0;      // 0.0 (assembled) -> 1.0 (exploded)
  let tgtExplode = 0.0;
  let curMode = 'locked';    // 'locked' | 'stall' | 'release' | 'explode'
  let stallTime = 0.0;

  // Camera transition target
  let camAnim = null;

  function applyKinematics(stroke, explode, mode, dt) {
    // Collar lift: 0 -> 24.0 mm so at 100% stroke the vertical hold-open flats (y = 60..71 mm) cradle the pins (y = 65.6 mm) dead-center!
    let liftMm = stroke * 24.0;
    if (mode === 'stall') {
      stallTime += dt;
      liftMm = STALL_LIFT_MM + Math.sin(stallTime * 36.0) * 0.12;
    }

    // Exact crank-in-slot trigonometry: collar fork slot center is at y = COLLAR_BASE_Y + 4 + liftMm
    const forkSlotY = COLLAR_BASE_Y + 4.0 + liftMm;
    const sinA = THREE.MathUtils.clamp((forkSlotY - SERVO_Y) / HORN_R, -0.92, 0.92);
    const hornAngle = Math.asin(sinA);
    // For arm pointing along -X, rotating around -Z lifts -X tip UP (+Y)!
    hornPivot.rotation.z = -hornAngle;

    // Exact tangent-contact jaw angle -> ZERO penetration at EVERY stroke value 0%..100%!
    const jawRad = mode === 'stall'
      ? Math.max(JAW_MIN_RAD, solveExactJawRad(liftMm))
      : solveExactJawRad(liftMm);
    const jawDeg = THREE.MathUtils.radToDeg(jawRad);
    jawLeftPivot.rotation.z = jawRad;    // CCW opens left jaw outward (-X)
    jawRightPivot.rotation.z = -jawRad;  // CW opens right jaw outward (+X)

    // Stem drop once jaws clear 18.5° (unloaded release only!)
    let stemDropMm = 0;
    if (mode !== 'stall' && jawDeg > 18.5) {
      const dFrac = THREE.MathUtils.clamp((jawDeg - 18.5) / 5.0, 0, 1);
      stemDropMm = dFrac * dFrac * 54.0;
    }

    // LED color feedback
    if (mode === 'stall') {
      matLed.color.set('#f59e0b');
      matLed.emissive.set('#f59e0b');
    } else if (jawDeg > 14.0) {
      matLed.color.set('#38bdf8');
      matLed.emissive.set('#38bdf8');
    } else {
      matLed.color.set('#22c55e');
      matLed.emissive.set('#22c55e');
    }

    // Apply exploded view offsets smoothly along real assembly axes!
    const ex = explode;
    gHousing.position.set(0, 0, -ex * 38);
    gPins.position.set(0, 0, ex * 44);
    jawLeftPivot.position.set(-28 - ex * 34, -12, ex * 8);
    jawRightPivot.position.set(28 + ex * 34, -12, ex * 8);
    gCollar.position.set(0, COLLAR_BASE_Y + liftMm + ex * 34, ex * 10);
    gWedge.position.set(0, -ex * 16, ex * 26);
    gServo.position.set(ex * 46, 0, ex * 14);
    gStem.position.set(0, STEM_LOCKED_Y - stemDropMm - ex * 44, 0);

    // Compress / stretch the real 3D helical spring between housing top cap and collar bridge!
    const springTopY = 116;
    const springBotY = COLLAR_BASE_Y + liftMm + 8.5 + ex * 34;
    const springH = Math.max(7.5, springTopY - springBotY);
    springMesh.position.set(0, springBotY, ex * 10);
    springMesh.scale.set(1, springH / SPRING_NOMINAL_H, 1);
  }

  function setPreset(name) {
    curMode = name;
    presetBtns.forEach(b => b.classList.toggle('active', b.dataset.latchPreset === name));
    if (name === 'locked') {
      tgtStroke = 0.0;
      tgtExplode = 0.0;
      if (statusBadge) { statusBadge.textContent = '200 kg 断电锁死'; statusBadge.className = 'latch3d-badge badge-green'; }
      if (statusDesc) statusDesc.textContent = '弹簧压底 → 蓝绿外爪包住红钩舌顶肩 + 下铰链自咬紧 15.7 N·m/侧；橙色 ▲ 楔块与金色蘑菇头留有清晰空隙。';
    } else if (name === 'stall') {
      tgtStroke = 0.40;
      tgtExplode = 0.0;
      if (statusBadge) { statusBadge.textContent = '200 kg 带载误触 · 物理堵转'; statusBadge.className = 'latch3d-badge badge-amber'; }
      if (statusDesc) statusDesc.textContent = '强行触发 1.6 N·m 舵机，橙色 ▲ 楔块顶在两颗白色滚销上即被 200 kg 自咬紧力矩顶死堵转，双红钩舌纹丝不动。';
    } else if (name === 'release') {
      tgtStroke = 1.0;
      tgtExplode = 0.0;
      if (statusBadge) { statusBadge.textContent = '0 N 触地卸力 · 顺畅开爪脱钩'; statusBadge.className = 'latch3d-badge badge-blue'; }
      if (statusDesc) statusDesc.textContent = '摇臂上转 +30° 沿水平 U 形拨叉拉起蓝绿锁套 → 外爪先升离解锁 → 橙色 ▲ 楔块推白销张开双爪 23.5°，顶杆脱出。';
    } else if (name === 'explode') {
      tgtStroke = 0.0;
      tgtExplode = 0.85;
      if (statusBadge) { statusBadge.textContent = '3D 爆炸拆解视图'; statusBadge.className = 'latch3d-badge badge-purple'; }
      if (statusDesc) statusDesc.textContent = '已按真实装配轴向展开：半剖壳体、一体成型 ┓/┏ 双钩舌、螺旋弹簧死点锁套、居中 ▲ 楔块、右侧微舵机与车削蘑菇头。';
    }
    if (strokeSlider) { strokeSlider.value = String(Math.round(tgtStroke * 100)); }
    if (strokeVal) { strokeVal.textContent = `${Math.round(tgtStroke * 100)}%`; }
    if (explodeSlider) { explodeSlider.value = String(Math.round(tgtExplode * 100)); }
    if (explodeVal) { explodeVal.textContent = `${Math.round(tgtExplode * 100)}%`; }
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

  presetBtns.forEach(btn => {
    btn.addEventListener('click', () => setPreset(btn.dataset.latchPreset));
  });

  viewBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      const v = btn.dataset.latchView;
      if (v === 'iso') animateCameraTo([210, 112, 330], [12, 32, 0]);
      else if (v === 'front') animateCameraTo([12, 32, 385], [12, 32, 0]);
      else if (v === 'side') animateCameraTo([345, 58, 80], [18, 38, 0]);
      else if (v === 'top') animateCameraTo([12, 365, 110], [12, 38, 0]);
      else if (v === 'closeup') animateCameraTo([115, 72, 165], [10, 44, 0]);
    });
  });

  if (strokeSlider) {
    strokeSlider.addEventListener('input', () => {
      const v = Number(strokeSlider.value) / 100;
      tgtStroke = v;
      curMode = v > 0.42 ? 'release' : 'locked';
      presetBtns.forEach(b => b.classList.remove('active'));
      if (strokeVal) strokeVal.textContent = `${strokeSlider.value}%`;
      if (statusBadge) {
        statusBadge.textContent = v < 0.35 ? '手动拖放 · 锁止/解锁行程' : (v < 0.80 ? '手动拖放 · ▲ 楔块撑开双爪' : '手动拖放 · 脱钩滑出');
        statusBadge.className = 'latch3d-badge badge-blue';
      }
    });
  }

  if (explodeSlider) {
    explodeSlider.addEventListener('input', () => {
      tgtExplode = Number(explodeSlider.value) / 100;
      if (explodeVal) explodeVal.textContent = `${explodeSlider.value}%`;
    });
  }

  if (coverToggle) {
    coverToggle.addEventListener('change', () => {
      frontGlass.visible = coverToggle.checked;
    });
  }

  // Responsive resize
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

  // Default: start at sleek isometric 3D view showing locked state!
  setPreset('locked');

  const clock = new THREE.Clock();
  function tick() {
    requestAnimationFrame(tick);
    const dt = Math.min(clock.getDelta(), 0.05);
    curStroke += (tgtStroke - curStroke) * Math.min(1, dt * 8.5);
    curExplode += (tgtExplode - curExplode) * Math.min(1, dt * 8.5);

    if (camAnim) {
      camAnim.t = Math.min(1, camAnim.t + dt * 2.8);
      const u = camAnim.t * camAnim.t * (3 - 2 * camAnim.t);
      camera.position.lerpVectors(camAnim.startPos, camAnim.endPos, u);
      controls.target.lerpVectors(camAnim.startTgt, camAnim.endTgt, u);
      if (camAnim.t >= 1) camAnim = null;
    }

    applyKinematics(curStroke, curExplode, curMode, dt);
    controls.update();
    renderer.render(scene, camera);
  }
  tick();
}
