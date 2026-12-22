import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

const SW_QUAT = new THREE.Quaternion(0.70710678, 0, 0, 0.70710678);
const SW_QUAT_LEFT = new THREE.Quaternion(0, 0.70710678, 0.70710678, 0);

const PHASE_CHAPTERS = [
  { label: '0. 进场摆动', t: 0.0 },
  { label: '1. 高直板夹筒', t: 2.2 },
  { label: '2. 抓框旋正', t: 4.8 },
  { label: '3. 同轴斜拉套环', t: 9.0 },
  { label: '4. 直角棍顶推闭锁', t: 11.2 },
  { label: '5. 避让与撤离', t: 13.5 },
  { label: '6. 归中爬升', t: 16.5 },
  { label: '7. 消摆巡航 +2.2m', t: 20.0 },
  { label: '8. 降落触地', t: 26.2 },
  { label: '9. 自动脱钩回卷', t: 28.8 },
];

function makeCapsuleBetween(p1, p2, radius, mat) {
  const v1 = new THREE.Vector3(...p1);
  const v2 = new THREE.Vector3(...p2);
  const dir = new THREE.Vector3().subVectors(v2, v1);
  const len = dir.length();
  const geom = new THREE.CapsuleGeometry(radius, Math.max(0.001, len), 8, 14);
  const mesh = new THREE.Mesh(geom, mat);
  mesh.position.copy(v1).add(v2).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
  return mesh;
}

function makeBox(sizeXYZ, posXYZ, mat) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(sizeXYZ[0], sizeXYZ[1], sizeXYZ[2]), mat);
  mesh.position.set(posXYZ[0], posXYZ[1], posXYZ[2]);
  return mesh;
}

function makeCylZ(r, h, posXYZ, mat) {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 20), mat);
  mesh.rotation.x = Math.PI / 2;
  mesh.position.set(posXYZ[0], posXYZ[1], posXYZ[2]);
  return mesh;
}

function makeCylX(r, h, posXYZ, mat) {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 20), mat);
  mesh.rotation.z = Math.PI / 2;
  mesh.position.set(posXYZ[0], posXYZ[1], posXYZ[2]);
  return mesh;
}

function orientCylinderBetween(mesh, p1, p2) {
  const dir = new THREE.Vector3().subVectors(p2, p1);
  const len = dir.length();
  if (len < 0.004) {
    mesh.visible = false;
    return;
  }
  mesh.visible = true;
  mesh.position.copy(p1).add(p2).multiplyScalar(0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
}

export async function initInteractiveSim() {
  const stage = document.getElementById('sim3d-stage');
  const loadingEl = document.getElementById('sim3d-loading');
  if (!stage) return;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x283241);

  const camera = new THREE.PerspectiveCamera(42, stage.clientWidth / stage.clientHeight, 0.02, 40);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  stage.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 0.22;
  controls.maxDistance = 8.0;

  // Balanced studio lighting (crisp contrast, zero overexposure)
  scene.add(new THREE.HemisphereLight(0xdbeafe, 0x334155, 0.95));
  const keyLight = new THREE.DirectionalLight(0xffffff, 1.15);
  keyLight.position.set(2.5, 5.0, 3.2);
  scene.add(keyLight);
  const fillLight = new THREE.DirectionalLight(0xbfdbfe, 0.55);
  fillLight.position.set(-3.0, 2.2, -2.5);
  scene.add(fillLight);

  // World root rotated -90 deg around X so MuJoCo Z-up maps natively to Three.js Y-up!
  const simRoot = new THREE.Group();
  simRoot.rotation.x = -Math.PI / 2;
  scene.add(simRoot);

  // Materials
  const mats = {
    floor: new THREE.MeshStandardMaterial({ color: 0x3b4350, roughness: 0.92, metalness: 0.05 }),
    dropGreen: new THREE.MeshStandardMaterial({ color: 0x1e8e4e, roughness: 0.75 }),
    dropWhite: new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.6 }),
    cargo: new THREE.MeshStandardMaterial({ color: 0x9b764e, roughness: 0.78 }),
    stand: new THREE.MeshStandardMaterial({ color: 0xea6a18, roughness: 0.52 }),
    steel: new THREE.MeshStandardMaterial({ color: 0x9aa6b4, metalness: 0.62, roughness: 0.30 }),
    redbox: new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.42 }),
    barrel: new THREE.MeshStandardMaterial({ color: 0x1d63b8, metalness: 0.22, roughness: 0.42 }),
    plate: new THREE.MeshStandardMaterial({ color: 0x147a6e, metalness: 0.35, roughness: 0.38 }),
    ugv: new THREE.MeshStandardMaterial({ color: 0x262c36, metalness: 0.25, roughness: 0.58 }),
    col: new THREE.MeshStandardMaterial({ color: 0x5c6878, metalness: 0.48, roughness: 0.40 }),
    armW: new THREE.MeshStandardMaterial({ color: 0xd8dee6, roughness: 0.35, metalness: 0.1 }),
    armD: new THREE.MeshStandardMaterial({ color: 0x232830, roughness: 0.45, metalness: 0.2 }),
    finray: new THREE.MeshStandardMaterial({ color: 0x1ea34a, roughness: 0.5 }),
    rope: new THREE.MeshStandardMaterial({ color: 0xf0c824, roughness: 0.55 }),
    rotor: new THREE.MeshStandardMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.35, roughness: 0.4 }),
  };

  // Floor + Grid + Green Drop-Off Pad
  const floorPlane = new THREE.Mesh(new THREE.PlaneGeometry(14, 10), mats.floor);
  floorPlane.position.set(1.1, 0, -0.002);
  simRoot.add(floorPlane);

  const grid = new THREE.GridHelper(12, 24, 0x64748b, 0x4b5563);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(1.1, 0, 0.0005);
  simRoot.add(grid);

  simRoot.add(makeBox([0.90, 1.20, 0.004], [2.20, 0, 0.002], mats.dropGreen));
  simRoot.add(makeCylZ(0.22, 0.003, [2.20, 0, 0.0045], mats.dropWhite));
  simRoot.add(makeCylZ(0.16, 0.004, [2.20, 0, 0.005], mats.dropGreen));

  // Static Arm Base at (0, -0.56, 0.12)
  const armBase = new THREE.Group();
  armBase.position.set(0, -0.56, 0.12);
  armBase.add(makeCylZ(0.095, 0.12, [0, 0, -0.06], mats.ugv));
  armBase.add(makeCylZ(0.065, 0.14, [0, 0, 0.07], mats.armW));
  simRoot.add(armBase);

  // Load STL meshes once
  const stlLoader = new STLLoader();
  const stlFiles = {
    stand: 'web/models/04a_Cargo_RingStand_3DP.STL',
    ring: 'web/models/04b_Cargo_MasterRing.STL',
    housing: 'web/models/01a_Hook_Housing.STL',
    jawL: 'web/models/01b_Hook_Jaw_Left.STL',
    jawR: 'web/models/01c_Hook_Jaw_Right.STL',
    barrel: 'web/models/02a_LimitBarrel_v3.STL',
    swivel: 'web/models/02b_Forged_Swivel_Bypass.STL',
    plate: 'web/models/03a_TallStraightPlate_v3.STL',
    lrod: 'web/models/03b_Squeeze_LRod.STL',
    col: 'web/models/03c_Modular_SupportColumn.STL',
  };

  const geoms = {};
  await Promise.all(
    Object.entries(stlFiles).map(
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

  function addSTL(parent, key, mat, posXYZ = [0, 0, 0], quat = SW_QUAT) {
    const m = new THREE.Mesh(geoms[key], mat);
    m.scale.set(0.001, 0.001, 0.001);
    m.position.set(posXYZ[0], posXYZ[1], posXYZ[2]);
    m.quaternion.copy(quat);
    parent.add(m);
    return m;
  }

  // Create the 17 tracked MuJoCo bodies
  const bodyMap = {};
  const makeBody = (name) => {
    const g = new THREE.Group();
    simRoot.add(g);
    bodyMap[name] = g;
    return g;
  };

  // 1. Cargo
  const bCargo = makeBody('cargo_assembly');
  bCargo.add(makeBox([0.28, 0.84, 0.14], [0, 0, 0.070], mats.cargo));
  addSTL(bCargo, 'stand', mats.stand, [0, 0, 0.140]);
  addSTL(bCargo, 'ring', mats.steel, [0, 0, 0.220]);

  // 2. Drone
  const bDrone = makeBody('drone_hover_body');
  bDrone.add(makeCylZ(0.24, 0.055, [0, 0, 0], mats.ugv));
  bDrone.add(makeCapsuleBetween([-0.45, -0.45, 0.02], [0.45, 0.45, 0.02], 0.015, mats.armD));
  bDrone.add(makeCapsuleBetween([-0.45, 0.45, 0.02], [0.45, -0.45, 0.02], 0.015, mats.armD));
  [[-0.45, -0.45], [0.45, 0.45], [-0.45, 0.45], [0.45, -0.45]].forEach(([rx, ry]) => {
    bDrone.add(makeCylZ(0.032, 0.04, [rx, ry, 0.035], mats.armD));
    bDrone.add(makeCylZ(0.20, 0.006, [rx, ry, 0.055], mats.rotor));
  });

  // 3. Smooth Limit Barrel + Forged Swivel
  const bDisc = makeBody('aerial_limit_disc');
  addSTL(bDisc, 'barrel', mats.barrel, [0, 0, 0]);
  addSTL(bDisc, 'swivel', mats.steel, [0, 0, 0.055]);

  // 4-6. Handcuff Hook + Left/Right Jaws
  const bHook = makeBody('hook_swivel_frame');
  addSTL(bHook, 'housing', mats.steel, [0, 0, 0]);
  bHook.add(makeBox([0.064, 0.024, 0.036], [0, 0, 0.088], mats.redbox));
  addSTL(makeBody('hook_jaw_left'), 'jawL', mats.steel, [0, 0, 0]);
  addSTL(makeBody('hook_jaw_right'), 'jawR', mats.steel, [0, 0, 0]);

  // 7-10. Dual UGVs + 200mm Tall Straight Plates + L-Rods
  const bUgvR = makeBody('ugv_right');
  bUgvR.add(makeBox([0.28, 0.36, 0.14], [0.35, 0, 0.070], mats.ugv));
  addSTL(bUgvR, 'col', mats.col, [0.350, 0, 0.140], SW_QUAT);
  addSTL(bUgvR, 'plate', mats.plate, [0, 0, 0.635], SW_QUAT);
  addSTL(makeBody('lrod_right'), 'lrod', mats.steel, [0, 0, 0], SW_QUAT);

  const bUgvL = makeBody('ugv_left');
  bUgvL.add(makeBox([0.28, 0.36, 0.14], [-0.35, 0, 0.070], mats.ugv));
  addSTL(bUgvL, 'col', mats.col, [-0.350, 0, 0.140], SW_QUAT_LEFT);
  addSTL(bUgvL, 'plate', mats.plate, [0, 0, 0.635], SW_QUAT_LEFT);
  addSTL(makeBody('lrod_left'), 'lrod', mats.steel, [0, 0, 0], SW_QUAT_LEFT);

  // 11-17. 6/7-DOF Arm Links + FinRay Gripper
  makeBody('franka_link1').add(makeCapsuleBetween([0, 0, -0.04], [0, 0, 0.16], 0.052, mats.armW));

  const bL2 = makeBody('franka_link2');
  bL2.add(makeCylX(0.056, 0.11, [0, 0, 0], mats.armD));
  bL2.add(makeCapsuleBetween([0, 0, 0], [0, 0, 0.34], 0.048, mats.armW));

  const bL3 = makeBody('franka_link3');
  bL3.add(makeCylX(0.050, 0.10, [0, 0, 0], mats.armD));
  bL3.add(makeCapsuleBetween([0, 0, 0], [0, 0.38, 0], 0.042, mats.armW));

  makeBody('franka_wrist_pitch').add(makeCylX(0.038, 0.084, [0, 0, 0], mats.armD));

  const bWrist = makeBody('franka_wrist');
  bWrist.add(makeCapsuleBetween([0, -0.10, 0], [-0.135, -0.10, 0], 0.022, mats.armW));
  bWrist.add(makeCapsuleBetween([-0.135, -0.10, 0], [-0.135, 0, 0], 0.022, mats.armW));
  bWrist.add(makeCylX(0.026, 0.024, [-0.118, 0, 0], mats.armD));
  bWrist.add(makeBox([0.036, 0.144, 0.048], [-0.090, 0, 0], mats.armW));
  bWrist.add(makeBox([0.024, 0.090, 0.024], [-0.084, 0, 0.036], mats.col));

  const bFinF = makeBody('finray_front');
  bFinF.add(makeBox([0.028, 0.020, 0.032], [0.014, -0.010, 0], mats.finray));
  bFinF.add(makeBox([0.084, 0.012, 0.028], [0.064, -0.008, 0], mats.armW));
  bFinF.add(makeBox([0.080, 0.003, 0.026], [0.064, -0.0015, 0], mats.armD));

  const bFinB = makeBody('finray_back');
  bFinB.add(makeBox([0.028, 0.020, 0.032], [0.014, 0.010, 0], mats.finray));
  bFinB.add(makeBox([0.084, 0.012, 0.028], [0.064, 0.008, 0], mats.armW));
  bFinB.add(makeBox([0.080, 0.003, 0.026], [0.064, 0.0015, 0], mats.armD));

  // Dynamic Upper & Lower Yellow Tethers
  const ropeGeom = new THREE.CylinderGeometry(0.005, 0.005, 1.0, 10);
  const upperRope = new THREE.Mesh(ropeGeom, mats.rope);
  const lowerRope = new THREE.Mesh(ropeGeom, mats.rope);
  simRoot.add(upperRope);
  simRoot.add(lowerRope);

  // Load manifest + trajectory binary
  const manifest = await (await fetch('./web/media/sim_manifest.json')).json();
  const bodyNames = manifest.bodies;
  const fpf = manifest.floats_per_frame;
  const nFrames = manifest.frames;
  const fps = manifest.fps;
  const durationS = manifest.duration_s;

  const trajCache = {};
  async function loadScenario(key) {
    if (trajCache[key]) return trajCache[key];
    loadingEl.style.display = 'flex';
    loadingEl.textContent = '正在加载物理仿真轨迹...';
    const resp = await fetch(`./${manifest.scenarios[key].file}`);
    const arr = new Float32Array(await resp.arrayBuffer());
    trajCache[key] = arr;
    loadingEl.style.display = 'none';
    return arr;
  }

  let traj = await loadScenario('s30');
  let playing = true;
  let simTime = 0.0;
  let speed = 1.0;
  let followHook = true;
  let lastHookWorld = null;

  // UI elements
  const btnPlay = document.getElementById('sim3d-play');
  const scrub = document.getElementById('sim3d-scrub');
  const timeLabel = document.getElementById('sim3d-time');
  const speedSel = document.getElementById('sim3d-speed');
  const scenSel = document.getElementById('sim3d-scenario');
  const btnFollow = document.getElementById('sim3d-follow');
  const chapterContainer = document.getElementById('sim3d-chapters');

  // Build 10 phase buttons
  PHASE_CHAPTERS.forEach((ch, idx) => {
    const b = document.createElement('button');
    b.className = 'chapter-btn' + (idx === 0 ? ' active' : '');
    b.textContent = ch.label;
    b.addEventListener('click', () => {
      simTime = ch.t;
      lastHookWorld = null;
      applyInterpolatedPose(simTime);
      if (followHook) snapTargetToHook();
    });
    chapterContainer.appendChild(b);
  });

  // Scratch vectors & quaternions
  const pA = new THREE.Vector3();
  const pB = new THREE.Vector3();
  const qA = new THREE.Quaternion();
  const qB = new THREE.Quaternion();
  const sAnchor = new THREE.Vector3();
  const sDisc = new THREE.Vector3();
  const sSwivelBot = new THREE.Vector3();
  const sHookTop = new THREE.Vector3();
  const sHookBore = new THREE.Vector3();

  function readSite(baseA, baseB, siteIdx, alpha, outVec) {
    const off = bodyNames.length * 7 + siteIdx * 3;
    pA.set(traj[baseA + off], traj[baseA + off + 1], traj[baseA + off + 2]);
    pB.set(traj[baseB + off], traj[baseB + off + 1], traj[baseB + off + 2]);
    return outVec.copy(pA).lerp(pB, alpha);
  }

  function mjToWorld(vMj) {
    // simRoot.rotation.x = -PI/2 maps (x, y, z)_mj -> (x, z, -y)_world
    return new THREE.Vector3(vMj.x, vMj.z, -vMj.y);
  }

  function applyInterpolatedPose(tSec) {
    const clamped = Math.max(0, Math.min(durationS, tSec));
    const fFloat = clamped * fps;
    const f0 = Math.min(nFrames - 1, Math.floor(fFloat));
    const f1 = Math.min(nFrames - 1, f0 + 1);
    const alpha = fFloat - f0;
    const baseA = f0 * fpf;
    const baseB = f1 * fpf;

    for (let i = 0; i < bodyNames.length; i++) {
      const grp = bodyMap[bodyNames[i]];
      const o = i * 7;
      pA.set(traj[baseA + o], traj[baseA + o + 1], traj[baseA + o + 2]);
      pB.set(traj[baseB + o], traj[baseB + o + 1], traj[baseB + o + 2]);
      grp.position.copy(pA).lerp(pB, alpha);

      // MuJoCo quat is (w, x, y, z) -> Three.js Quaternion(x, y, z, w)
      qA.set(traj[baseA + o + 4], traj[baseA + o + 5], traj[baseA + o + 6], traj[baseA + o + 3]);
      qB.set(traj[baseB + o + 4], traj[baseB + o + 5], traj[baseB + o + 6], traj[baseB + o + 3]);
      grp.quaternion.copy(qA).slerp(qB, alpha);
    }

    readSite(baseA, baseB, 0, alpha, sAnchor);
    readSite(baseA, baseB, 1, alpha, sDisc);
    readSite(baseA, baseB, 2, alpha, sSwivelBot);
    readSite(baseA, baseB, 3, alpha, sHookTop);
    readSite(baseA, baseB, 4, alpha, sHookBore);

    orientCylinderBetween(upperRope, sAnchor, sDisc);
    orientCylinderBetween(lowerRope, sSwivelBot, sHookTop);

    // Smooth camera follow (preserves user's custom orbit angle and zoom!)
    const hookWorld = mjToWorld(sHookBore);
    if (followHook && lastHookWorld) {
      const delta = new THREE.Vector3().subVectors(hookWorld, lastHookWorld);
      controls.target.add(delta);
      camera.position.add(delta);
    }
    lastHookWorld = hookWorld;

    // Update UI scrub & active chapter
    scrub.value = String(clamped.toFixed(2));
    timeLabel.textContent = `${clamped.toFixed(1)}s / ${durationS.toFixed(0)}s`;

    const phaseIdx = Math.round(traj[baseA + fpf - 1]);
    chapterContainer.querySelectorAll('.chapter-btn').forEach((btn, idx) => {
      btn.classList.toggle('active', idx === phaseIdx);
    });
  }

  function snapTargetToHook() {
    const hw = mjToWorld(sHookBore);
    const offset = new THREE.Vector3().subVectors(camera.position, controls.target);
    controls.target.copy(hw);
    camera.position.copy(hw).add(offset);
    controls.update();
  }

  function setPresetView(mode) {
    const hw = mjToWorld(sHookBore);
    if (mode === 'overview') {
      controls.target.set(hw.x, Math.max(0.45, hw.y + 0.10), hw.z);
      camera.position.set(hw.x - 1.15, Math.max(0.95, hw.y + 0.72), hw.z + 1.55);
    } else if (mode === 'closeup') {
      controls.target.copy(hw);
      camera.position.set(hw.x - 0.28, hw.y + 0.16, hw.z + 0.56);
    } else if (mode === 'top') {
      controls.target.set(hw.x, hw.y + 0.20, hw.z);
      camera.position.set(hw.x + 0.05, hw.y + 1.45, hw.z + 0.65);
    }
    controls.update();
  }

  // Controls events
  btnPlay.addEventListener('click', () => {
    playing = !playing;
    btnPlay.textContent = playing ? '暂停' : '播放';
  });

  scrub.addEventListener('input', () => {
    simTime = parseFloat(scrub.value);
    lastHookWorld = null;
    applyInterpolatedPose(simTime);
    if (followHook) snapTargetToHook();
  });

  speedSel.addEventListener('change', () => {
    speed = parseFloat(speedSel.value);
  });

  scenSel.addEventListener('change', async () => {
    traj = await loadScenario(scenSel.value);
    simTime = 0.0;
    lastHookWorld = null;
    applyInterpolatedPose(0.0);
    setPresetView('overview');
  });

  btnFollow.addEventListener('click', () => {
    followHook = !followHook;
    btnFollow.textContent = `视角跟随：${followHook ? '开' : '关'}`;
    btnFollow.classList.toggle('active', followHook);
    lastHookWorld = null;
  });

  document.getElementById('sim3d-view-overview').addEventListener('click', () => setPresetView('overview'));
  document.getElementById('sim3d-view-close').addEventListener('click', () => setPresetView('closeup'));
  document.getElementById('sim3d-view-top').addEventListener('click', () => setPresetView('top'));

  // Initial pose & camera
  applyInterpolatedPose(0.0);
  setPresetView('overview');

  window.addEventListener('resize', () => {
    if (!stage.clientWidth || !stage.clientHeight) return;
    camera.aspect = stage.clientWidth / stage.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(stage.clientWidth, stage.clientHeight);
  });

  // Expose resize trigger when switching tabs
  window.__resizeSim3D = () => {
    if (!stage.clientWidth || !stage.clientHeight) return;
    camera.aspect = stage.clientWidth / stage.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(stage.clientWidth, stage.clientHeight);
  };

  let prevTs = performance.now();
  function tick(now) {
    requestAnimationFrame(tick);
    const dt = Math.min(0.08, (now - prevTs) / 1000.0);
    prevTs = now;
    if (playing && stage.offsetParent !== null) {
      simTime += dt * speed;
      if (simTime > durationS) {
        simTime = 0.0;
        lastHookWorld = null;
      }
      applyInterpolatedPose(simTime);
    }
    controls.update();
    renderer.render(scene, camera);
  }
  requestAnimationFrame(tick);
}
