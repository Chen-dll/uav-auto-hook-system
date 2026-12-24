import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

// SolidWorks Y-up -> MuJoCo Z-up rotation: +90 deg around X
const SW_TO_MJ = new THREE.Quaternion(0.70710678, 0, 0, 0.70710678);
const SW_TO_MJ_FLIP = new THREE.Quaternion(0, 0.70710678, 0.70710678, 0);
const SW_TO_MJ_ROT45Z = new THREE.Quaternion()
  .setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 4)
  .multiply(SW_TO_MJ);
const SW_TO_MJ_CAM_FRONT = new THREE.Quaternion()
  .setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 9)
  .multiply(SW_TO_MJ);
const SW_TO_MJ_CAM_BACK = new THREE.Quaternion()
  .setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI)
  .multiply(SW_TO_MJ_CAM_FRONT);

function orientCylinderBetween(mesh, p1, p2) {
  const dir = new THREE.Vector3().subVectors(p2, p1);
  const len = dir.length();
  if (len < 0.01) {
    mesh.visible = false;
    return;
  }
  mesh.visible = true;
  mesh.position.copy(p1).add(p2).multiplyScalar(0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
}

export async function initInteractiveSimB() {
  const stage = document.getElementById('sim3d-stage-b');
  const loadingEl = document.getElementById('sim3d-loading-b');
  if (!stage) return;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x88b4d8);
  scene.fog = new THREE.Fog(0xa8c9e4, 38, 120);

  const camera = new THREE.PerspectiveCamera(42, Math.max(1, stage.clientWidth) / Math.max(1, stage.clientHeight), 0.02, 220);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(stage.clientWidth || 800, stage.clientHeight || 480);
  stage.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 0.25;
  controls.maxDistance = 65.0;

  // Live telemetry HUD pill inside top-left of 3D stage
  const hud = document.createElement('div');
  hud.style.cssText =
    'position:absolute;top:10px;left:12px;z-index:5;background:rgba(15,23,42,0.82);color:#f8fafc;' +
    'padding:7px 12px;border-radius:8px;font-size:12px;line-height:1.5;pointer-events:none;' +
    'border:1px solid rgba(148,163,184,0.3);backdrop-filter:blur(4px);font-family:system-ui,sans-serif;';
  stage.appendChild(hud);

  scene.add(new THREE.HemisphereLight(0xf0f7ff, 0x3b4a3a, 1.1));
  const sun = new THREE.DirectionalLight(0xfffcf2, 1.25);
  sun.position.set(14, 36, 18);
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xc7e0ff, 0.45);
  fill.position.set(-14, 18, -12);
  scene.add(fill);

  // Rotate world root -90 deg X so MuJoCo Z-up maps natively to Three.js Y-up
  const simRoot = new THREE.Group();
  simRoot.rotation.x = -Math.PI / 2;
  scene.add(simRoot);

  const mats = {
    ground: new THREE.MeshStandardMaterial({ color: 0x4d5d4b, roughness: 0.94 }),
    padPick: new THREE.MeshStandardMaterial({ color: 0x2a3744, roughness: 0.8 }),
    padDrop: new THREE.MeshStandardMaterial({ color: 0x1e6f4c, roughness: 0.8 }),
    ringY: new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.5 }),
    cargo: new THREE.MeshStandardMaterial({ color: 0x9c7349, roughness: 0.82 }),
    strap: new THREE.MeshStandardMaterial({ color: 0x262b33, roughness: 0.6 }),
    housing: new THREE.MeshStandardMaterial({ color: 0x2563eb, metalness: 0.35, roughness: 0.35 }),
    jaw: new THREE.MeshStandardMaterial({ color: 0xdc2626, metalness: 0.5, roughness: 0.32 }),
    cone: new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.25, roughness: 0.45 }),
    steel: new THREE.MeshStandardMaterial({ color: 0xb8c2cc, metalness: 0.65, roughness: 0.28 }),
    stem: new THREE.MeshStandardMaterial({ color: 0xeab308, metalness: 0.55, roughness: 0.3 }),
    orange: new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.48 }),
    duct: new THREE.MeshStandardMaterial({ color: 0x10b981, metalness: 0.3, roughness: 0.38 }),
    avionics: new THREE.MeshStandardMaterial({ color: 0xea580c, metalness: 0.25, roughness: 0.42 }),
    camPod: new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.35, roughness: 0.4 }),
    camLens: new THREE.MeshStandardMaterial({ color: 0x38bdf8, metalness: 0.2, roughness: 0.15 }),
    targetW: new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.35 }),
    targetB: new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.5 }),
    led: new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xef4444, emissiveIntensity: 0.65, roughness: 0.2 }),
    rope: new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.5 }),
    uavDark: new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.3, roughness: 0.45 }),
    rotor: new THREE.MeshStandardMaterial({ color: 0x334155, transparent: true, opacity: 0.38 }),
  };

  // Terrain + Grid + Pickup (X=0) & Drop-off (X=+12 m) pads
  const gnd = new THREE.Mesh(new THREE.PlaneGeometry(110, 80), mats.ground);
  gnd.position.set(6, 0, -0.005);
  simRoot.add(gnd);

  const grid = new THREE.GridHelper(60, 30, 0x6b7f68, 0x566954);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(6, 0, 0.002);
  simRoot.add(grid);

  function addPad(x, matPad) {
    const p = new THREE.Mesh(new THREE.CylinderGeometry(1.45, 1.45, 0.014, 36), matPad);
    p.rotation.x = Math.PI / 2;
    p.position.set(x, 0, 0.007);
    simRoot.add(p);
    const r = new THREE.Mesh(new THREE.TorusGeometry(1.52, 0.04, 10, 48), mats.ringY);
    r.position.set(x, 0, 0.012);
    simRoot.add(r);
  }
  addPad(0, mats.padPick);
  addPad(12.0, mats.padDrop);

  // Load updated Route B STLs (including internal single-servo latch B01_v2, B02_v2, B11-B14!) in bounded batches with retry
  const stlLoader = new STLLoader();
  const stlMap = {
    housing: 'web/models/B01_Latch_Housing_v2.STL?v=1',
    jaw: 'web/models/B02_Load_Latch_Jaw_v2.STL?v=1',
    collar: 'web/models/B11_DeadCenter_Collar.STL?v=1',
    wedge: 'web/models/B12_Arrowhead_Wedge.STL?v=1',
    servo: 'web/models/B13_Release_Servo_Horn.STL?v=1',
    interlock: 'web/models/B14_Load_Interlock_Switch.STL?v=1',
    cone: 'web/models/B03_Vented_Funnel_Cone.STL?v=4',
    clevis: 'web/models/B04_Upper_Swivel_Clevis.STL?v=3',
    stem: 'web/models/B05_Target_Mushroom_Stem_v2.STL?v=1',
    tripod: 'web/models/B06_Side_Ground_Pyramid_v7.STL?v=1',
    ducts: 'web/models/B07_MidCone_Thruster_Ring_v6.STL?v=2',
    avionics: 'web/models/B08_Avionics_Battery_LED_v7.STL?v=2',
    camPod: 'web/models/B09_Rim_Vision_Pod_v6.STL?v=2',
    targetRing: 'web/models/B10_Optical_Target_Ring_v5.STL?v=1',
  };
  const geoms = {};
  const entries = Object.entries(stlMap);
  for (let i = 0; i < entries.length; i += 3) {
    await Promise.all(
      entries.slice(i, i + 3).map(async ([k, url]) => {
        for (let attempt = 0; attempt < 3; attempt++) {
          const ctrl = new AbortController();
          const timer = setTimeout(() => ctrl.abort(), 8000);
          try {
            const res = await fetch(`./${url}`, { signal: ctrl.signal });
            clearTimeout(timer);
            if (!res.ok) throw new Error(`HTTP ${res.status}`);
            const g = stlLoader.parse(await res.arrayBuffer());
            g.computeVertexNormals();
            geoms[k] = g;
            return;
          } catch (err) {
            clearTimeout(timer);
            if (attempt === 2) throw err;
            await new Promise((r) => setTimeout(r, 300 * (attempt + 1)));
          }
        }
      })
    );
  }

  function addSTL(parent, key, mat, posXYZ = [0, 0, 0], quat = SW_TO_MJ) {
    const m = new THREE.Mesh(geoms[key], mat);
    m.scale.set(0.001, 0.001, 0.001);
    m.position.set(posXYZ[0], posXYZ[1], posXYZ[2]);
    m.quaternion.copy(quat);
    parent.add(m);
    return m;
  }

  const bodyMap = {};
  const makeBody = (name) => {
    const g = new THREE.Group();
    simRoot.add(g);
    bodyMap[name] = g;
    return g;
  };

  // 1. FC200-class heavy-lift UAV (at Z ~ 31.85 m)
  const bUav = makeBody('uav_carrier');
  bUav.add(new THREE.Mesh(new THREE.BoxGeometry(0.72, 0.72, 0.34), mats.uavDark));
  const hood = new THREE.Mesh(new THREE.BoxGeometry(0.54, 0.44, 0.16), mats.orange);
  hood.position.set(0, 0, 0.22);
  bUav.add(hood);
  [45, 135, 225, 315].forEach((deg) => {
    const a = (deg * Math.PI) / 180;
    const ax = 1.25 * Math.cos(a);
    const ay = 1.25 * Math.sin(a);
    const arm = new THREE.Mesh(new THREE.BoxGeometry(1.35, 0.075, 0.065), mats.uavDark);
    arm.position.set(ax * 0.5, ay * 0.5, 0.04);
    arm.rotation.z = a;
    bUav.add(arm);
    const rot = new THREE.Mesh(new THREE.CylinderGeometry(0.72, 0.72, 0.02, 24), mats.rotor);
    rot.rotation.x = Math.PI / 2;
    rot.position.set(ax, ay, 0.14);
    bUav.add(rot);
  });

  // 2. Long sling body
  makeBody('long_sling_30m');

  // 3. Aerial Funnel Unit (Updated B01_v2 + B11-B14 internal latch + B03 + B04 + B07 + B08 + 2x B09 + live Status LED!)
  const bFunnel = makeBody('aerial_funnel_unit');
  addSTL(bFunnel, 'housing', mats.housing, [0, 0, -0.006]);
  addSTL(bFunnel, 'collar', mats.duct, [0, 0, 0.042]);
  addSTL(bFunnel, 'wedge', mats.orange, [0, 0, 0.042]);
  addSTL(bFunnel, 'servo', mats.avionics, [0, 0, -0.006]);
  addSTL(bFunnel, 'interlock', mats.uavDark, [0, 0, -0.006]);
  addSTL(bFunnel, 'cone', mats.cone, [0, 0, -0.046]);
  addSTL(bFunnel, 'clevis', mats.steel, [0, 0, 0.072]);
  addSTL(bFunnel, 'ducts', mats.duct, [0, 0, -0.150], SW_TO_MJ_ROT45Z);
  addSTL(bFunnel, 'avionics', mats.avionics, [0, 0, -0.006]);
  addSTL(bFunnel, 'camPod', mats.camPod, [0, -0.288, -0.302], SW_TO_MJ_CAM_BACK);
  addSTL(bFunnel, 'camPod', mats.camPod, [0, 0.288, -0.302], SW_TO_MJ_CAM_FRONT);

  // 360-deg Live Status LED Collar (RED -> AMBER -> GREEN)
  const ledRing = new THREE.Mesh(new THREE.CylinderGeometry(0.059, 0.059, 0.013, 32), mats.led);
  ledRing.rotation.x = Math.PI / 2;
  ledRing.position.set(0, 0, 0.056);
  bFunnel.add(ledRing);

  // Shackle cross-pin on B04 upper ring; rope ferrule stays on simRoot coaxial with the 30m sling
  const shacklePin = new THREE.Mesh(new THREE.CylinderGeometry(0.0085, 0.0085, 0.062, 16), mats.steel);
  shacklePin.position.set(0, 0, 0.139);
  bFunnel.add(shacklePin);
  const ferrule = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 1.0, 16), mats.steel);
  simRoot.add(ferrule);
  const pFerruleA = new THREE.Vector3();
  const pFerruleB = new THREE.Vector3();
  const ropeDir = new THREE.Vector3();

  // 4 Spinning 5-Blade Impellers + Translucent Airflow Plumes inside the 4 Ø80 mm green ducts (45/135/225/315 deg)
  const ductImpellers = [];
  const ductPlumes = [];
  const bladeMat = new THREE.MeshStandardMaterial({ color: 0xfbbf24, metalness: 0.55, roughness: 0.28 });
  const hubMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.45, roughness: 0.35 });
  const plumeMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.0,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  [45, 135, 225, 315].forEach((deg, idx) => {
    const a = (deg * Math.PI) / 180;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const ductMount = new THREE.Group();
    ductMount.position.set(0.235 * ca, 0.235 * sa, -0.150);
    // Align local +Y of ductMount along radial outward axis (ca, sa, 0)
    ductMount.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(ca, sa, 0));

    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.010, 0.010, 0.022, 14), hubMat);
    ductMount.add(hub);

    const spinner = new THREE.Group();
    for (let b = 0; b < 5; b++) {
      const ba = (b / 5) * Math.PI * 2;
      const blade = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.003, 0.0085), bladeMat);
      blade.position.set(Math.cos(ba) * 0.018, 0, Math.sin(ba) * 0.018);
      blade.rotation.y = -ba;
      blade.rotation.x = 0.38; // aerodynamic pitch
      spinner.add(blade);
    }
    ductMount.add(spinner);
    ductImpellers.push({ spinner, chirality: idx % 2 === 0 ? 1 : -1 });

    // Translucent jet plume cone extending outward (+Y of ductMount)
    const plume = new THREE.Mesh(new THREE.ConeGeometry(0.036, 0.14, 16, 1, true), plumeMat);
    plume.rotation.x = Math.PI; // narrow at duct, flares outward
    plume.position.set(0, 0.088, 0);
    ductMount.add(plume);
    ductPlumes.push(plume);

    bFunnel.add(ductMount);
  });

  // Orange bumper trim around Ø580 mm funnel bottom rim + blue lenses on dual rim cams
  const rimTrim = new THREE.Mesh(new THREE.TorusGeometry(0.290, 0.007, 10, 48), mats.ringY);
  rimTrim.position.set(0, 0, -0.308);
  bFunnel.add(rimTrim);
  [-0.305, 0.305].forEach((cy) => {
    const lens = new THREE.Mesh(new THREE.SphereGeometry(0.009, 12, 12), mats.camLens);
    lens.position.set(0, cy, -0.308);
    bFunnel.add(lens);
  });

  // 4 & 5. Dual Load Latch Jaws (B02)
  const bJawL = makeBody('b02_latch_jaw_left');
  addSTL(bJawL, 'jaw', mats.jaw, [0, 0, 0], SW_TO_MJ);
  const bJawR = makeBody('b02_latch_jaw_right');
  addSTL(bJawR, 'jaw', mats.jaw, [0, 0, 0], SW_TO_MJ_FLIP);

  // 6. Cargo Crate (200 kg) wrapped in Soft 4-Corner Lifting Net + Dynamic Collapsing Apex Ring!
  const bCargo = makeBody('cargo_load');
  bCargo.add(new THREE.Mesh(new THREE.BoxGeometry(0.90, 0.70, 0.60), mats.cargo));
  // Translucent dark mesh cargo net wrapping the bundle
  const netMat = new THREE.MeshBasicMaterial({ color: 0x1e293b, wireframe: true, transparent: true, opacity: 0.72 });
  bCargo.add(new THREE.Mesh(new THREE.BoxGeometry(0.925, 0.725, 0.620, 6, 5, 4), netMat));

  // 4 soft corner net riser straps + gathering ring live on simRoot so they collapse flat onto cargo top when slack
  // and pull straight & taut into a pyramid ONLY when the main tether lifts up!
  const netCornersLocal = [
    new THREE.Vector3(0.42, 0.32, 0.29),
    new THREE.Vector3(-0.42, 0.32, 0.29),
    new THREE.Vector3(-0.42, -0.32, 0.29),
    new THREE.Vector3(0.42, -0.32, 0.29),
  ];
  const netRiserMeshes = netCornersLocal.map(() => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.0085, 0.0085, 1.0, 10), mats.strap);
    simRoot.add(m);
    return m;
  });
  const apexRing = new THREE.Mesh(new THREE.TorusGeometry(0.032, 0.008, 10, 24), mats.steel);
  simRoot.add(apexRing);

  // 7. Side Foldable Orange Pyramid + B10 Optical Ring + B05 Mushroom Stem (FLIES UP WITH FUNNEL & SETS DOWN AT DROP-OFF!)
  const bTarget = makeBody('folding_orange_target');
  addSTL(bTarget, 'tripod', mats.orange, [0, 0, 0]);
  addSTL(bTarget, 'targetRing', mats.targetW, [0, 0, 0.008]);
  const blackRing = new THREE.Mesh(new THREE.RingGeometry(0.036, 0.051, 36), mats.targetB);
  blackRing.position.set(0, 0, 0.015);
  bTarget.add(blackRing);
  addSTL(bTarget, 'stem', mats.stem, [0, 0, 0.175]);

  const shackleRing = new THREE.Mesh(new THREE.TorusGeometry(0.022, 0.0055, 10, 24), mats.steel);
  shackleRing.position.set(0, 0, -0.115);
  shackleRing.rotation.y = Math.PI / 2;
  bTarget.add(shackleRing);

  // Multi-segment dynamic yellow 3T main tether (sags naturally along grass when slack, pulls straight when lifting!)
  const TETHER_SEGS = 10;
  const tetherSegMeshes = Array.from({ length: TETHER_SEGS }, () => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 1.0, 10), mats.rope);
    simRoot.add(m);
    return m;
  });

  // Dynamic 30 m Dyneema tether connecting UAV belly to Funnel shackle ferrule
  const ropeMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 1.0, 12), mats.rope);
  simRoot.add(ropeMesh);

  // Load manifest + scenarios
  const manifest = await (await fetch('./web/media/sim_manifest_b.json?v=5')).json();
  const bodyNames = manifest.bodies;
  const siteNames = manifest.sites;
  const stride = manifest.floats_per_frame;
  const nFrames = manifest.frames;
  const fps = manifest.fps;
  const durationS = manifest.duration_s;
  const phaseNames = manifest.phase_names || [];

  const scenarioCache = new Map();
  let activeData = null;
  let activeScenarioKey = 'm1';

  const chapBar = document.getElementById('sim3d-chapters-b');
  let chapBtns = [];

  function rebuildChapterBar(scenKey) {
    if (!chapBar) return;
    chapBar.innerHTML = '';
    chapBtns = [];
    const pt = manifest.scenarios[scenKey]?.phase_times || {};
    phaseNames.forEach((label, idx) => {
      const tVal = pt[String(idx)];
      if (tVal === undefined) return;
      const b = document.createElement('button');
      b.className = 'chapter-btn' + (idx === 0 ? ' active' : '');
      b.textContent = label;
      b.dataset.phaseIdx = String(idx);
      b.addEventListener('click', () => {
        simTime = tVal;
        applyFrame(simTime);
      });
      chapBar.appendChild(b);
      chapBtns.push(b);
    });
  }

  async function loadScenario(key) {
    activeScenarioKey = manifest.scenarios[key] ? key : Object.keys(manifest.scenarios)[0];
    if (!scenarioCache.has(activeScenarioKey)) {
      if (loadingEl) {
        loadingEl.style.display = 'flex';
        loadingEl.textContent = '正在加载 30 m 长绳与 4 涵道微桨物理轨迹...';
      }
      const resp = await fetch(`./${manifest.scenarios[activeScenarioKey].file}?v=5`);
      const buf = await resp.arrayBuffer();
      scenarioCache.set(activeScenarioKey, new Float32Array(buf));
    }
    activeData = scenarioCache.get(activeScenarioKey);
    rebuildChapterBar(activeScenarioKey);
    if (loadingEl) loadingEl.style.display = 'none';
  }

  const scenSel = document.getElementById('sim3d-scenario-b');
  await loadScenario(scenSel?.value || 'm1');

  let currentThrustN = 0.0;
  let simTime = 0.0;
  let isPlaying = true;
  let playSpeed = 1.0;
  let followCam = true;
  let camMode = 'dock';
  const lastTarget = new THREE.Vector3(0, 1.3, 0);

  const scrub = document.getElementById('sim3d-scrub-b');
  const timeLbl = document.getElementById('sim3d-time-b');
  const playBtn = document.getElementById('sim3d-play-b');
  const speedSel = document.getElementById('sim3d-speed-b');
  const followBtn = document.getElementById('sim3d-follow-b');

  if (scrub) scrub.max = String(durationS);

  function setCamPreset(mode) {
    camMode = mode;
    if (mode === 'dock') {
      camera.position.set(lastTarget.x + 1.15, lastTarget.y + 0.72, lastTarget.z + 1.85);
      controls.target.copy(lastTarget);
    } else if (mode === 'mission') {
      camera.position.set(lastTarget.x + 2.5, 4.5, 11.5);
      controls.target.set(lastTarget.x, 1.8, 0);
    } else if (mode === 'full30m') {
      camera.position.set(6.0, 17.5, 42.0);
      controls.target.set(6.0, 14.5, 0);
    }
    controls.update();
  }

  document.getElementById('sim3d-view-dock-b')?.addEventListener('click', () => setCamPreset('dock'));
  document.getElementById('sim3d-view-mission-b')?.addEventListener('click', () => setCamPreset('mission'));
  document.getElementById('sim3d-view-30m-b')?.addEventListener('click', () => {
    followCam = false;
    if (followBtn) {
      followBtn.textContent = '视角跟随：关';
      followBtn.classList.remove('active');
    }
    setCamPreset('full30m');
  });

  playBtn?.addEventListener('click', () => {
    isPlaying = !isPlaying;
    playBtn.textContent = isPlaying ? '暂停' : '播放';
  });
  speedSel?.addEventListener('change', (e) => {
    playSpeed = Number(e.target.value) || 1.0;
  });
  scenSel?.addEventListener('change', async (e) => {
    await loadScenario(e.target.value);
    simTime = 0.0;
    applyFrame(0.0);
  });
  followBtn?.addEventListener('click', () => {
    followCam = !followCam;
    followBtn.textContent = `视角跟随：${followCam ? '开' : '关'}`;
    followBtn.classList.toggle('active', followCam);
  });
  scrub?.addEventListener('input', (e) => {
    simTime = Number(e.target.value);
    applyFrame(simTime);
  });

  const pAnchor = new THREE.Vector3();
  const pClevis = new THREE.Vector3();
  const pFunnelWorld = new THREE.Vector3();
  const pCargoWorld = new THREE.Vector3();
  const pShackleTop = new THREE.Vector3();
  const pDringWorld = new THREE.Vector3();
  const tmpPos = new THREE.Vector3();
  const tmpQuat = new THREE.Quaternion();
  const shackleLocal = new THREE.Vector3(0, 0, -0.115);

  function applyFrame(t) {
    if (!activeData) return;
    const fFloat = Math.max(0, Math.min(nFrames - 1, t * fps));
    const f0 = Math.floor(fFloat);
    const f1 = Math.min(nFrames - 1, f0 + 1);
    const a = fFloat - f0;
    const off0 = f0 * stride;
    const off1 = f1 * stride;

    let col = 0;
    for (let i = 0; i < bodyNames.length; i++) {
      const grp = bodyMap[bodyNames[i]];
      if (grp) {
        grp.position.set(
          activeData[off0 + col] * (1 - a) + activeData[off1 + col] * a,
          activeData[off0 + col + 1] * (1 - a) + activeData[off1 + col + 1] * a,
          activeData[off0 + col + 2] * (1 - a) + activeData[off1 + col + 2] * a
        );
        tmpQuat.set(
          activeData[off0 + col + 4],
          activeData[off0 + col + 5],
          activeData[off0 + col + 6],
          activeData[off0 + col + 3]
        );
        grp.quaternion.copy(tmpQuat);
        grp.updateMatrix();
      }
      col += 7;
    }

    // Sites: [uav_sling_anchor, funnel_clevis_site, funnel_latch_center, target_latch_neck]
    pAnchor.set(
      activeData[off0 + col] * (1 - a) + activeData[off1 + col] * a,
      activeData[off0 + col + 1] * (1 - a) + activeData[off1 + col + 1] * a,
      activeData[off0 + col + 2] * (1 - a) + activeData[off1 + col + 2] * a
    );
    col += 3;
    pClevis.set(
      activeData[off0 + col] * (1 - a) + activeData[off1 + col] * a,
      activeData[off0 + col + 1] * (1 - a) + activeData[off1 + col + 1] * a,
      activeData[off0 + col + 2] * (1 - a) + activeData[off1 + col + 2] * a
    );
    orientCylinderBetween(ropeMesh, pAnchor, pClevis);
    ropeDir.subVectors(pAnchor, pClevis).normalize();
    pFerruleA.copy(pClevis).addScaledVector(ropeDir, 0.014);
    pFerruleB.copy(pClevis).addScaledVector(ropeDir, 0.056);
    orientCylinderBetween(ferrule, pFerruleA, pFerruleB);

    // Soft Cargo Net + Sagging Main Tether kinematics:
    // When slack (on ground before lift-off / after drop-off), the gathering ring rests flat on top of the cargo
    // and the 4 soft net straps lie collapsed across the cargo top while the yellow main tether sags naturally to the grass!
    // When the orange pyramid rises and pulls the tether taut, the gathering ring lifts smoothly up to +0.62 m above cargo top!
    pShackleTop.copy(shackleLocal).applyMatrix4(bTarget.matrix);
    const pCargoTop = new THREE.Vector3(0, 0, 0.315).applyMatrix4(bCargo.matrix);
    const dirToShackle = new THREE.Vector3().subVectors(pShackleTop, pCargoTop);
    const distSC = dirToShackle.length();
    // Smooth tautness factor: 0 when slack on ground (distSC < 1.65 or shackle low), 1 when lifting (distSC >= 2.15)
    const liftZ = Math.max(0, pShackleTop.z - pCargoTop.z);
    const tautness = Math.max(0, Math.min(1, Math.min((liftZ - 0.15) / 0.75, (distSC - 1.55) / 0.55)));
    const pApex = pCargoTop.clone().add(new THREE.Vector3(0, 0, 0.02));
    if (distSC > 0.05 && tautness > 0.001) {
      const pullVec = dirToShackle.clone().normalize().multiplyScalar(0.62 * tautness);
      if (pullVec.z < 0.02) pullVec.z = 0.02;
      pApex.copy(pCargoTop).add(pullVec);
    }
    apexRing.position.copy(pApex);
    apexRing.rotation.set(tautness > 0.3 ? 0 : Math.PI / 2, Math.PI / 2, 0);

    // Orient the 4 soft corner net straps from cargo corners to live gathering ring
    for (let k = 0; k < 4; k++) {
      pDringWorld.copy(netCornersLocal[k]).applyMatrix4(bCargo.matrix);
      orientCylinderBetween(netRiserMeshes[k], pDringWorld, pApex);
    }

    // Orient multi-segment yellow main tether: when slack, route cleanly OVER the near cargo top-edge
    // so it NEVER clips through the cargo crate wall; smoothly straightens as tautness -> 1!
    const cargoLocalShackle = pShackleTop.clone().applyMatrix4(bCargo.matrix.clone().invert());
    const edgeX = Math.max(-0.465, Math.min(0.465, cargoLocalShackle.x));
    const edgeY = Math.max(-0.365, Math.min(0.365, cargoLocalShackle.y));
    // Snap edge waypoint onto the nearest vertical side face at cargo top-rim (Z = +0.325)
    const pEdgeLocal = new THREE.Vector3(
      Math.abs(cargoLocalShackle.x) / 0.465 >= Math.abs(cargoLocalShackle.y) / 0.365
        ? Math.sign(cargoLocalShackle.x || -1) * 0.472
        : edgeX,
      Math.abs(cargoLocalShackle.x) / 0.465 >= Math.abs(cargoLocalShackle.y) / 0.365
        ? edgeY
        : Math.sign(cargoLocalShackle.y || 1) * 0.372,
      0.325
    );
    const pEdgeWorld = pEdgeLocal.applyMatrix4(bCargo.matrix);
    // Blend control point between over-edge waypoint (slack) and straight midpoint (taut)
    const pMidStraight = new THREE.Vector3().lerpVectors(pShackleTop, pApex, 0.55);
    const pCtrl = new THREE.Vector3().lerpVectors(pEdgeWorld, pMidStraight, tautness);
    const pPrev = new THREE.Vector3();
    const pCurr = new THREE.Vector3();
    // Quadratic Bezier through pShackleTop -> pCtrl -> pApex with ground clamp Z >= 0.016
    const evalTether = (u, out) => {
      const a = (1 - u) * (1 - u);
      const b = 2 * (1 - u) * u;
      const c = u * u;
      out.set(
        a * pShackleTop.x + b * pCtrl.x + c * pApex.x,
        a * pShackleTop.y + b * pCtrl.y + c * pApex.y,
        a * pShackleTop.z + b * pCtrl.z + c * pApex.z
      );
      // Slight ground-side sag only on the outside span (u < 0.48) when slack
      if (tautness < 0.85 && u < 0.50) {
        const s = u / 0.50;
        out.z -= (1 - tautness) * 0.22 * 4 * s * (1 - s);
      }
      if (out.z < 0.016) out.z = 0.016;
      return out;
    };
    for (let s = 0; s < TETHER_SEGS; s++) {
      evalTether(s / TETHER_SEGS, pPrev);
      evalTether((s + 1) / TETHER_SEGS, pCurr);
      orientCylinderBetween(tetherSegMeshes[s], pPrev, pCurr);
    }

    const metaBase = off0 + bodyNames.length * 7 + siteNames.length * 3;
    const latched = activeData[metaBase] > 0.5;
    const phaseIdx = Math.round(activeData[metaBase + 1]);
    const thrustN = activeData[metaBase + 2] || 0;
    currentThrustN = thrustN;
    const proofPassed = activeData[metaBase + 3] > 0.5;
    const radErrMm = activeData[metaBase + 4] || 0;

    // Live 360-deg Status LED ring color: RED -> AMBER (30cm proof-lift) -> GREEN (verified locked)
    let ledHex = 0xef4444;
    let ledText = '红灯 · 待锁';
    let ledDot = '#ef4444';
    if (latched && !proofPassed) {
      ledHex = 0xf59e0b;
      ledText = '黄灯 · 微提 30 cm 验锁中';
      ledDot = '#f59e0b';
    } else if (latched && proofPassed) {
      ledHex = 0x22c55e;
      ledText = '绿灯 · 验锁通过起吊';
      ledDot = '#22c55e';
    }
    mats.led.color.setHex(ledHex);
    mats.led.emissive.setHex(ledHex);

    const pName = phaseNames[phaseIdx] || `阶段 ${phaseIdx}`;
    hud.innerHTML =
      `<div><span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${ledDot};margin-right:6px;"></span><strong>${ledText}</strong></div>` +
      `<div style="color:#cbd5e1;">阶段：${pName}</div>` +
      `<div style="color:#94a3b8;">中腰 4 涵道推力：<strong style="color:#6ee7b7;">${thrustN.toFixed(1)} N</strong> / 15 N · 水平偏差：${radErrMm.toFixed(0)} mm</div>`;

    chapBtns.forEach((b) => b.classList.toggle('active', Number(b.dataset.phaseIdx) === phaseIdx));

    // Smooth camera follow
    const bf = bodyMap['aerial_funnel_unit'].position;
    const bc = bodyMap['cargo_load'].position;
    pFunnelWorld.set(bf.x, bf.z, -bf.y);
    pCargoWorld.set(bc.x, bc.z + 0.55, -bc.y);

    const desiredTarget = tmpPos.copy(pFunnelWorld).multiplyScalar(0.55).addScaledVector(pCargoWorld, 0.45);
    if (followCam && camMode !== 'full30m') {
      const delta = desiredTarget.clone().sub(lastTarget);
      camera.position.add(delta);
      controls.target.add(delta);
    }
    lastTarget.copy(desiredTarget);

    if (scrub) scrub.value = t.toFixed(2);
    if (timeLbl) timeLbl.textContent = `${t.toFixed(1)}s / ${durationS.toFixed(0)}s`;
  }

  applyFrame(0.0);
  setCamPreset('dock');

  let prevMs = performance.now();
  function animate(now) {
    requestAnimationFrame(animate);
    const dt = Math.min(0.05, (now - prevMs) / 1000);
    prevMs = now;
    if (isPlaying && activeData) {
      simTime += dt * playSpeed;
      if (simTime > durationS) simTime = 0.0;
      applyFrame(simTime);
    }
    // Spin the 4 mid-cone ducted impellers proportional to live MuJoCo thrustN (stops dead when latched / 0 N)
    const activeSpin = currentThrustN > 0.15;
    const omega = activeSpin ? (12.0 + currentThrustN * 2.4) * Math.max(0.5, playSpeed) : 0.0;
    for (let i = 0; i < ductImpellers.length; i++) {
      if (activeSpin) {
        ductImpellers[i].spinner.rotation.y += ductImpellers[i].chirality * omega * dt;
      }
      const pScale = activeSpin ? Math.min(1.2, 0.35 + (currentThrustN / 15.0) * 0.85) : 0.001;
      ductPlumes[i].scale.set(1, pScale, 1);
      ductPlumes[i].visible = activeSpin;
    }
    plumeMat.opacity = activeSpin ? Math.min(0.42, 0.12 + (currentThrustN / 15.0) * 0.28) : 0.0;

    controls.update();
    renderer.render(scene, camera);
  }
  requestAnimationFrame(animate);

  const ro = new ResizeObserver(() => {
    const w = stage.clientWidth;
    const h = stage.clientHeight;
    if (w > 20 && h > 20) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    }
  });
  ro.observe(stage);
}
