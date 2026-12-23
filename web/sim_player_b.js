import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

// SolidWorks Y-up -> MuJoCo Z-up rotation: +90 deg around X
const SW_TO_MJ = new THREE.Quaternion(0.70710678, 0, 0, 0.70710678);
const SW_TO_MJ_FLIP = new THREE.Quaternion(0, 0.70710678, 0.70710678, 0);

const PHASE_CHAPTERS_B = [
  { label: '0. 30m 进场摆动', t: 0.0 },
  { label: '1. 闭环消摆配平', t: 1.55 },
  { label: '2. 快速垂直下放', t: 8.85 },
  { label: '3. 漏斗导引自锁', t: 9.7 },
  { label: '4. 200kg 垂直起吊', t: 10.3 },
  { label: '5. 消摆巡航 +12m', t: 12.9 },
  { label: '6. 卸货区缓降触地', t: 24.75 },
  { label: '7. 延时脱钩升空', t: 28.0 },
];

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

  const camera = new THREE.PerspectiveCamera(42, Math.max(1, stage.clientWidth) / Math.max(1, stage.clientHeight), 0.05, 220);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(stage.clientWidth || 800, stage.clientHeight || 480);
  stage.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 0.45;
  controls.maxDistance = 65.0;

  // Natural mountain daylight
  scene.add(new THREE.HemisphereLight(0xf0f7ff, 0x3b4a3a, 1.05));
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
    strap: new THREE.MeshStandardMaterial({ color: 0x2c323b, roughness: 0.6 }),
    housing: new THREE.MeshStandardMaterial({ color: 0x2563eb, metalness: 0.35, roughness: 0.35 }),
    jaw: new THREE.MeshStandardMaterial({ color: 0xdc2626, metalness: 0.5, roughness: 0.32 }),
    cone: new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.2, roughness: 0.45 }),
    steel: new THREE.MeshStandardMaterial({ color: 0xb8c2cc, metalness: 0.65, roughness: 0.28 }),
    stem: new THREE.MeshStandardMaterial({ color: 0xeab308, metalness: 0.55, roughness: 0.3 }),
    orange: new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.48 }),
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

  // Load real SolidWorks Route B STLs!
  const stlLoader = new STLLoader();
  const stlMap = {
    housing: 'web/models/B01_Latch_Housing.STL?v=3',
    jaw: 'web/models/B02_Load_Latch_Jaw.STL?v=3',
    cone: 'web/models/B03_Vented_Funnel_Cone.STL?v=3',
    clevis: 'web/models/B04_Upper_Swivel_Clevis.STL?v=3',
    stem: 'web/models/B05_Target_Mushroom_Stem.STL?v=3',
    tripod: 'web/models/B06_Folding_Target_Tripod.STL?v=3',
  };
  const geoms = {};
  await Promise.all(
    Object.entries(stlMap).map(
      ([k, url]) =>
        new Promise((res, rej) => {
          stlLoader.load(
            `./${url}`,
            (g) => {
              g.computeVertexNormals();
              geoms[k] = g;
              res();
            },
            undefined,
            rej
          );
        })
    )
  );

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

  // 1. FC200-class heavy-lift UAV (at Z ~ 31.85 m!)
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

  // 2. Long sling body (rope rendered dynamically between anchor & clevis)
  makeBody('long_sling_30m');

  // 3. Aerial Funnel Auto-Loc Unit (uses exact SolidWorks B01 + B03 + B04!)
  const bFunnel = makeBody('aerial_funnel_unit');
  addSTL(bFunnel, 'housing', mats.housing, [0, 0, 0]);
  addSTL(bFunnel, 'cone', mats.cone, [0, 0, -0.040]);
  addSTL(bFunnel, 'clevis', mats.steel, [0, 0, 0.079]);

  // 4 & 5. Dual Load Latch Jaws (B02)
  const bJawL = makeBody('b02_latch_jaw_left');
  addSTL(bJawL, 'jaw', mats.jaw, [0, 0, 0], SW_TO_MJ);
  const bJawR = makeBody('b02_latch_jaw_right');
  addSTL(bJawR, 'jaw', mats.jaw, [0, 0, 0], SW_TO_MJ_FLIP);

  // 6. Cargo Crate (200 kg / 50 kg) wrapped in full-cradle cross lifting harness
  const bCargo = makeBody('cargo_load');
  bCargo.add(new THREE.Mesh(new THREE.BoxGeometry(0.90, 0.70, 0.60), mats.cargo));
  // Longitudinal & transverse wrap-around lifting cradle straps (wrap completely underneath crate!)
  [-0.31, 0.31].forEach((sx) => {
    const st = new THREE.Mesh(new THREE.BoxGeometry(0.055, 0.716, 0.616), mats.strap);
    st.position.set(sx, 0, 0);
    bCargo.add(st);
  });
  [-0.27, 0.27].forEach((sy) => {
    const st = new THREE.Mesh(new THREE.BoxGeometry(0.916, 0.055, 0.616), mats.strap);
    st.position.set(0, sy, 0);
    bCargo.add(st);
  });
  // 4 forged steel lifting D-rings fixed to the wrap-around harness at 0, 90, 180, 270 deg (zero interference with 45° legs!)
  const matZiptie = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.45 });
  [
    [ 0.31,  0.0,  0.312, 0],
    [-0.31,  0.0,  0.312, 0],
    [ 0.0,   0.27, 0.312, Math.PI / 2],
    [ 0.0,  -0.27, 0.312, Math.PI / 2],
  ].forEach(([dx, dy, dz, rz]) => {
    const pad = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.012), mats.steel);
    pad.position.set(dx, dy, dz - 0.008);
    bCargo.add(pad);
    const dring = new THREE.Mesh(new THREE.TorusGeometry(0.024, 0.006, 10, 20), mats.steel);
    dring.position.set(dx, dy, dz + 0.014);
    dring.rotation.y = Math.PI / 2;
    dring.rotation.z = rz;
    bCargo.add(dring);
  });

  // 7. Ground Folding High-Vis Orange Target (B05 steel stem + B06 4 independent legs at 45/135/225/315 deg)
  // Load-bearing straps pass cleanly at 0/90/180/270 deg THROUGH the open gaps between legs (ZERO clipping!)
  const bTarget = makeBody('folding_orange_target');
  addSTL(bTarget, 'stem', mats.stem, [0, 0, 0.665]);
  addSTL(bTarget, 'tripod', mats.orange, [0, 0, 0.505]);

  // Steel master shackle ring at B05 bottom lug (z = 0.665 - 0.196 = 0.469 m)
  const shackleRing = new THREE.Mesh(new THREE.TorusGeometry(0.024, 0.006, 10, 24), mats.steel);
  shackleRing.position.set(0, 0, 0.462);
  shackleRing.rotation.y = Math.PI / 2;
  bTarget.add(shackleRing);

  // 4 load-bearing yellow cargo sling straps at 0, 90, 180, 270 deg -> hooked onto the 4 steel D-rings on the crate harness!
  const slingAnchorTop = new THREE.Vector3(0, 0, 0.448);
  [
    [ 0.31,  0.0,  0.026],
    [-0.31,  0.0,  0.026],
    [ 0.0,   0.27, 0.026],
    [ 0.0,  -0.27, 0.026],
  ].forEach(([cx, cy, cz]) => {
    const pBot = new THREE.Vector3(cx, cy, cz);
    const dir = new THREE.Vector3().subVectors(pBot, slingAnchorTop);
    const len = dir.length();
    const strapMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, len, 12), mats.rope);
    strapMesh.position.copy(slingAnchorTop).add(pBot).multiplyScalar(0.5);
    strapMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
    bTarget.add(strapMesh);

    // Metallic carabiner hook at bottom of each strap clamping into the cargo harness D-ring
    const hookEye = new THREE.Mesh(new THREE.TorusGeometry(0.016, 0.0045, 8, 18), mats.steel);
    hookEye.position.set(cx, cy, cz + 0.010);
    bTarget.add(hookEye);
  });

  // 4 white breakable nylon zip-tie loops pinning the 4 orange feet (at 45/135/225/315 deg) lightly to the crate harness
  [45, 135, 225, 315].forEach((deg) => {
    const a = (deg * Math.PI) / 180;
    const fx = 0.340 * Math.cos(a);
    const fy = 0.340 * Math.sin(a);
    const ztie = new THREE.Mesh(new THREE.TorusGeometry(0.015, 0.0032, 8, 16), matZiptie);
    ztie.position.set(fx, fy, 0.006);
    ztie.rotation.y = Math.PI / 2;
    ztie.rotation.z = a;
    bTarget.add(ztie);
  });

  // Dynamic 30 m Dyneema tether connecting UAV belly to Funnel swivel clevis
  const ropeMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 1.0, 12), mats.rope);
  simRoot.add(ropeMesh);

  // Load manifest + scenarios
  const manifest = await (await fetch('./web/media/sim_manifest_b.json?v=1')).json();
  const bodyNames = manifest.bodies;
  const siteNames = manifest.sites;
  const stride = manifest.floats_per_frame;
  const nFrames = manifest.frames;
  const fps = manifest.fps;
  const durationS = manifest.duration_s;

  const scenarioCache = new Map();
  let activeData = null;

  async function loadScenario(key) {
    if (!scenarioCache.has(key)) {
      if (loadingEl) {
        loadingEl.style.display = 'flex';
        loadingEl.textContent = '正在加载 30 m 长绳物理轨迹...';
      }
      const resp = await fetch(`./${manifest.scenarios[key].file}?v=1`);
      const buf = await resp.arrayBuffer();
      scenarioCache.set(key, new Float32Array(buf));
    }
    activeData = scenarioCache.get(key);
    if (loadingEl) loadingEl.style.display = 'none';
  }

  await loadScenario('b200');

  // Playback state & camera tracking
  let simTime = 0.0;
  let isPlaying = true;
  let playSpeed = 1.0;
  let followCam = true;
  let camMode = 'dock'; // 'dock' | 'mission' | 'full30m'
  const lastTarget = new THREE.Vector3(0, 1.4, 0);

  const scrub = document.getElementById('sim3d-scrub-b');
  const timeLbl = document.getElementById('sim3d-time-b');
  const playBtn = document.getElementById('sim3d-play-b');
  const speedSel = document.getElementById('sim3d-speed-b');
  const scenSel = document.getElementById('sim3d-scenario-b');
  const followBtn = document.getElementById('sim3d-follow-b');
  const chapBar = document.getElementById('sim3d-chapters-b');

  if (scrub) scrub.max = String(durationS);

  const chapBtns = [];
  if (chapBar) {
    chapBar.innerHTML = '';
    PHASE_CHAPTERS_B.forEach((ch, idx) => {
      const b = document.createElement('button');
      b.className = 'chapter-btn' + (idx === 0 ? ' active' : '');
      b.textContent = ch.label;
      b.addEventListener('click', () => {
        simTime = ch.t;
        applyFrame(simTime);
      });
      chapBar.appendChild(b);
      chapBtns.push(b);
    });
  }

  function setCamPreset(mode) {
    camMode = mode;
    if (mode === 'dock') {
      camera.position.set(lastTarget.x + 1.4, lastTarget.y + 0.9, lastTarget.z + 2.4);
      controls.target.copy(lastTarget);
    } else if (mode === 'mission') {
      camera.position.set(lastTarget.x + 2.5, 4.8, 12.5);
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
  const tmpPos = new THREE.Vector3();
  const tmpQuat = new THREE.Quaternion();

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
        // MuJoCo quat is (w, x, y, z); Three.js Quaternion is (x, y, z, w)
        tmpQuat.set(
          activeData[off0 + col + 4],
          activeData[off0 + col + 5],
          activeData[off0 + col + 6],
          activeData[off0 + col + 3]
        );
        grp.quaternion.copy(tmpQuat);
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

    const phaseIdx = Math.round(activeData[off0 + bodyNames.length * 7 + siteNames.length * 3 + 1]);
    chapBtns.forEach((b, i) => b.classList.toggle('active', i === phaseIdx));

    // Convert MuJoCo (x, y, z) to Three.js world (x, z, -y) for smooth camera follow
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

  function resize() {
    if (!stage.clientWidth || !stage.clientHeight) return;
    camera.aspect = stage.clientWidth / stage.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(stage.clientWidth, stage.clientHeight);
  }
  window.addEventListener('resize', resize);
  window.__resizeSim3DB = resize;

  let prevMs = performance.now();
  function tick(nowMs) {
    requestAnimationFrame(tick);
    const dt = Math.min(0.05, (nowMs - prevMs) / 1000.0);
    prevMs = nowMs;
    if (stage.offsetParent !== null) {
      if (isPlaying) {
        simTime += dt * playSpeed;
        if (simTime > durationS) simTime = 0.0;
        applyFrame(simTime);
      }
      controls.update();
      renderer.render(scene, camera);
    }
  }
  requestAnimationFrame(tick);
}
