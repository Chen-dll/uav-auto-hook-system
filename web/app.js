import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

// ============================================================================
// 1. V3 Parts & Assembly Catalog (Exact SolidWorks 2024 V3 Coordinates in mm)
// ============================================================================
const PARTS = {
  assembly_v3: {
    id: 'assembly_v3',
    group: 'assembly',
    name: '05_Master_System_Assembly_v3（全系统总装配体）',
    shortName: '05_Master_System_Assembly_v3',
    cadFile: 'cad/05_Master_System_Assembly_v3.SLDASM',
    stepFile: 'cad/exports/05_Master_System_Assembly_v3.STEP',
    stlFile: null,
    color: '#1d4ed8',
    desc: '包含全部 13 个零件实例的 V3 定型总装配体：上方为 Ø120×160 mm 光滑限位长筒与一对 200 mm 高平行直板（带 38° 喇叭导引口），内部同轴贯穿锻造旋转卸扣；下方为手铐式自动脱钩器、双直角挤压棍与货物立式吊环底座。经 SolidWorks 原生干涉检查确认零干涉（clash_count = 0）。拖动上方“爆炸视图”滑块可三维拆解观察内部装配关系。',
    specs: [
      { k: '组件实例数', v: '13 件（10 种核心零件）' },
      { k: '整站包络尺寸', v: '880 × 595 × 370 mm' },
      { k: '总装质量', v: '29.55 kg' },
      { k: '原生干涉检查', v: '0 处干涉 / 0 重建报错' },
    ],
  },
  '02a_LimitBarrel_v3': {
    id: '02a_LimitBarrel_v3',
    group: 'aerial',
    name: '02a_LimitBarrel_v3（光滑限位长筒 · V3 升级）',
    shortName: '光滑限位长筒 Ø120×160',
    cadFile: 'cad/02a_LimitBarrel_v3.SLDPRT',
    stepFile: 'cad/exports/02a_LimitBarrel_v3.STEP',
    stlFile: 'web/models/02a_LimitBarrel_v3.STL',
    color: '#2563eb',
    desc: 'V3 核心升级件：取消原窄卡槽圆盘，改为外径 Ø120 mm、高 160 mm 的光滑圆柱阻尼长筒（上下 8 mm 防挂倒角、6×Ø14 mm 轴向减重孔、中心 Ø64 mm 轴承通孔）。彻底摆脱毫米级定高对齐依赖，可容忍无人机 ±70~100 mm 悬停高差。',
    specs: [
      { k: '外径 × 高度', v: 'Ø120 × 160 mm' },
      { k: '中心通孔', v: 'Ø64 mm（全周避让卸扣）' },
      { k: '材料建议', v: '6061-T6 铝合金 + 高摩擦 PU 覆层' },
      { k: '高度容差', v: '±70 ~ ±100 mm' },
    ],
  },
  '02b_Forged_Swivel_Bypass': {
    id: '02b_Forged_Swivel_Bypass',
    group: 'aerial',
    name: '02b_Forged_Swivel_Bypass_v2（锻造旋转主承重卸扣）',
    shortName: '锻造旋转承重卸扣',
    cadFile: 'cad/02b_Forged_Swivel_Bypass_v2.SLDPRT',
    stepFile: 'cad/exports/02b_Forged_Swivel_Bypass_v2.STEP',
    stlFile: 'web/models/02b_Forged_Swivel_Bypass.STL',
    color: '#64748b',
    desc: '同轴贯穿限位长筒中心的重载受力件，上耳连接无人机主吊绳，下耳连接 24 cm 单根同轴复合迪尼玛承重套。确保 200~500 kg 重载拉升时全部载荷直通主绳，不经过回缩弹性芯与外筒。',
    specs: [
      { k: '包络尺寸', v: '56 × 182 × 46 mm' },
      { k: '额定安全载荷', v: '≥ 500 kg（静载系数 ≥ 4）' },
      { k: '材料建议', v: '42CrMo 锻造合金钢' },
      { k: '核心功能', v: '360° 消扭 + 重载直通力路径' },
    ],
  },
  '01a_Hook_Housing': {
    id: '01a_Hook_Housing',
    group: 'aerial',
    name: '01a_Hook_Housing（手铐式脱钩器主壳体）',
    shortName: '手铐脱钩器壳体',
    cadFile: 'cad/01a_Hook_Housing.SLDPRT',
    stepFile: 'cad/exports/01a_Hook_Housing.STEP',
    stlFile: 'web/models/01a_Hook_Housing.STL',
    color: '#dc2626',
    desc: '对应易飞云丰商用 304 不锈钢手铐式自动脱钩器外壳。上部平坦梯形壳体（厚 22 mm）预留红色高对比度视觉/夹持区，供 Franka 机械臂 FinRay 柔性夹爪横向稳固夹持并旋正对准。',
    specs: [
      { k: '包络尺寸', v: '104 × 150 × 25 mm' },
      { k: '夹持区厚度', v: '22 mm 平行不锈钢平面' },
      { k: '材料', v: '304 不锈钢（商用成品）' },
      { k: '自重', v: '含钳口约 0.85 kg' },
    ],
  },
  '01b_Hook_Jaw_Left': {
    id: '01b_Hook_Jaw_Left',
    group: 'aerial',
    name: '01b_Hook_Jaw_Left_v2（手铐左半环钳口）',
    shortName: '手铐左钳口',
    cadFile: 'cad/01b_Hook_Jaw_Left_v2.SLDPRT',
    stepFile: 'cad/exports/01b_Hook_Jaw_Left.STEP',
    stlFile: 'web/models/01b_Hook_Jaw_Left.STL',
    color: '#94a3b8',
    desc: '手铐式脱钩器左侧弧形钳口，空载默认向外弹开 55°；挂钩套入货环后，由左侧直角棍水平顶推外弧面至 0° 锁闭，起吊受力自锁，落地卸力后纯机械自动弹开。',
    specs: [
      { k: '张开角度', v: '空载 55° 外张 / 闭锁 0°' },
      { k: '触发方式', v: '外推机械闭锁 · 卸力自动弹开' },
      { k: '材料', v: '304 不锈钢精密铸造/线切割' },
      { k: '与右钳口间隙', v: '1.8 mm 闭锁防卡死间隙' },
    ],
  },
  '01c_Hook_Jaw_Right': {
    id: '01c_Hook_Jaw_Right',
    group: 'aerial',
    name: '01c_Hook_Jaw_Right_v2（手铐右半环钳口）',
    shortName: '手铐右钳口',
    cadFile: 'cad/01c_Hook_Jaw_Right_v2.SLDPRT',
    stepFile: 'cad/exports/01c_Hook_Jaw_Right.STEP',
    stlFile: 'web/models/01c_Hook_Jaw_Right.STL',
    color: '#94a3b8',
    desc: '与左钳口对称铰接于壳体下方，配合右侧直角棍同步对向挤压，将货环严密包裹在封闭圆孔内，消除偏载与意外脱环风险。',
    specs: [
      { k: '张开角度', v: '空载 55° 外张 / 闭锁 0°' },
      { k: '额定承载', v: '200 ~ 500 kg 级' },
      { k: '材料', v: '304 不锈钢' },
      { k: '脱钩速度', v: '触地卸力后 < 0.3 s 自动弹开' },
    ],
  },
  '03a_TallStraightPlate_v3': {
    id: '03a_TallStraightPlate_v3',
    group: 'ground',
    name: '03a_TallStraightPlate_v3（200 mm 高平行直板 · V3 升级）',
    shortName: '200mm 高平行直板（一对）',
    cadFile: 'cad/03a_TallStraightPlate_v3.SLDPRT',
    stepFile: 'cad/exports/03a_TallStraightPlate_v3.STEP',
    stlFile: 'web/models/03a_TallStraightPlate_v3.STL',
    color: '#0f766e',
    desc: 'V3 核心升级件：左右对称布置的一对 200 mm 高平行夹紧直板（直段长 260 mm，前后各带 38° 喇叭导引翼，总开口宽 370 mm），取消多余顶部 45° 斜面。后端配轻量化掏空安装梁，与立柱无缝螺栓对接。',
    specs: [
      { k: '直板高度 × 总宽', v: '200 mm 高 × 370 mm 喇叭口' },
      { k: '板厚与材料', v: '16 mm 6061-T6 铝合金' },
      { k: '待机开度', v: '双车退至 ±500 mm（防强风碰偏）' },
      { k: '侧偏/高度容差', v: 'Y ±95 mm / Z ±70 mm' },
    ],
  },
  '03b_Squeeze_LRod': {
    id: '03b_Squeeze_LRod',
    group: 'ground',
    name: '03b_Squeeze_LRod（双侧直角挤压棍）',
    shortName: '直角挤压棍（一对）',
    cadFile: 'cad/03b_Squeeze_LRod.SLDPRT',
    stepFile: 'cad/exports/03b_Squeeze_LRod.STEP',
    stlFile: 'web/models/03b_Squeeze_LRod.STL',
    color: '#475569',
    desc: '安装于双车立柱下方的水平电动推杆末端，沿 ±X 轴相向平动伸出，端部配聚氨酯防滑顶块，直接水平顶推手铐左右钳口外侧使其顺滑闭锁。',
    specs: [
      { k: '单根包络', v: '217 × 84 × 64 mm' },
      { k: '驱动方式', v: '150 mm 行程 500 N 直流电动推杆' },
      { k: '材料建议', v: '45# 钢 / 6061 铝弯臂 + PU 缓冲垫' },
      { k: '作业高度', v: '对齐货环中心线（Z = 262 mm）' },
    ],
  },
  '03c_Modular_SupportColumn': {
    id: '03c_Modular_SupportColumn',
    group: 'ground',
    name: '03c_Modular_SupportColumn（模块化支撑立柱）',
    shortName: '模块化支撑立柱（一对）',
    cadFile: 'cad/03c_Modular_SupportColumn.SLDPRT',
    stepFile: 'cad/exports/03c_Modular_SupportColumn.STEP',
    stlFile: 'web/models/03c_Modular_SupportColumn.STL',
    color: '#334155',
    desc: '连接无人车底盘与上方高平行直板、下方直角挤压棍的标准模块化立柱。实验室用 4040 铝型材低成本快搭，迁移至南网重载现场时可直接快换装到履带底盘或固定支架上。',
    specs: [
      { k: '单柱包络', v: '225 × 540 × 220 mm' },
      { k: '安装底板', v: '4×M10 标准快换孔位' },
      { k: '材料建议', v: '4040 工业铝型材 + 6061 法兰板' },
      { k: '迁移优势', v: '底盘无关，支持小车/履带/固定架' },
    ],
  },
  '04a_Cargo_RingStand_3DP': {
    id: '04a_Cargo_RingStand_3DP',
    group: 'cargo',
    name: '04a_Cargo_RingStand_3DP（货物立环 3D 打印限位底座）',
    shortName: '货物立环 3D 打印底座',
    cadFile: 'cad/04a_Cargo_RingStand_3DP.SLDPRT',
    stepFile: 'cad/exports/04a_Cargo_RingStand_3DP.STEP',
    stlFile: 'web/models/04a_Cargo_RingStand_3DP.STL',
    color: '#ea580c',
    desc: '固定在货物重心正上方（0 mm 偏心），内置双侧柔性卡槽，将松软吊环可靠扶正立起，避免吊环平躺导致机械臂无法套环；起吊时吊环自由滑脱不承重，直接 3D 打印即可使用。',
    specs: [
      { k: '包络尺寸', v: '130 × 88 × 170 mm' },
      { k: '制造工艺', v: 'FDM 3D 打印（PETG / ABS，单件 < 20 元）' },
      { k: '安装位置', v: '货物重心正上方（消除起吊偏摆）' },
      { k: '受力特性', v: '仅扶正定位，不承受起吊拉力' },
    ],
  },
  '04b_Cargo_MasterRing': {
    id: '04b_Cargo_MasterRing',
    group: 'cargo',
    name: '04b_Cargo_MasterRing（货物锻造主吊环）',
    shortName: '货物锻造主吊环',
    cadFile: 'cad/04b_Cargo_MasterRing.SLDPRT',
    stepFile: 'cad/exports/04b_Cargo_MasterRing.STEP',
    stlFile: 'web/models/04b_Cargo_MasterRing.STL',
    color: '#64748b',
    desc: '与货物绑带/吊耳相连的标准工业锻造强力主环（外径 Ø96 mm，线径 Ø12 mm），竖直立于 3D 打印底座中，环平面沿 YZ 方向与手铐钳口正交对正，便于一插即套。',
    specs: [
      { k: '外径 × 线径', v: 'Ø96 mm × Ø12 mm' },
      { k: '安全载荷', v: '≥ 500 kg 级工业强力环' },
      { k: '材料', v: 'G80 合金钢锻造' },
      { k: '挂钩匹配', v: '适配手铐内径，提供充足套环间隙' },
    ],
  },
};

// Exact SolidWorks v3 Assembly transforms (pos in mm, mirrorX = -1 rotates 180 deg around Y!)
const ASSEMBLY_INSTANCES = [
  { partId: '04a_Cargo_RingStand_3DP',  pos: [0, 0, 0],      mirrorY: false, explode: [0, -90, 0] },
  { partId: '04b_Cargo_MasterRing',     pos: [0, 80, 0],     mirrorY: false, explode: [0, -30, 0] },
  { partId: '01a_Hook_Housing',         pos: [0, 122, 0],    mirrorY: false, explode: [0, 45, 0] },
  { partId: '01b_Hook_Jaw_Left',        pos: [-38, 156, 0],  mirrorY: false, explode: [-45, 30, 0] },
  { partId: '01c_Hook_Jaw_Right',       pos: [38, 156, 0],   mirrorY: false, explode: [45, 30, 0] },
  { partId: '02a_LimitBarrel_v3',       pos: [0, 495, 0],    mirrorY: false, explode: [0, 110, 0] },
  { partId: '02b_Forged_Swivel_Bypass', pos: [0, 495, 0],    mirrorY: false, explode: [0, 210, 0] },
  { partId: '03a_TallStraightPlate_v3', pos: [0, 495, 0],    mirrorY: false, explode: [140, 110, 0] },
  { partId: '03a_TallStraightPlate_v3', pos: [0, 495, 0],    mirrorY: true,  explode: [-140, 110, 0] },
  { partId: '03b_Squeeze_LRod',         pos: [0, 122, 0],    mirrorY: false, explode: [120, 0, 0] },
  { partId: '03b_Squeeze_LRod',         pos: [0, 122, 0],    mirrorY: true,  explode: [-120, 0, 0] },
  { partId: '03c_Modular_SupportColumn',pos: [350, 0, 0],    mirrorY: false, explode: [210, 0, 0] },
  { partId: '03c_Modular_SupportColumn',pos: [-350, 0, 0],   mirrorY: true,  explode: [-210, 0, 0] },
];

// ============================================================================
// 2. Build Sidebar Part Buttons
// ============================================================================
function buildSidebar() {
  const containers = {
    aerial: document.getElementById('list-aerial'),
    ground: document.getElementById('list-ground'),
    cargo: document.getElementById('list-cargo'),
  };
  Object.values(PARTS).forEach((p) => {
    if (!containers[p.group]) return;
    const btn = document.createElement('button');
    btn.className = 'part-btn';
    btn.dataset.partId = p.id;
    btn.innerHTML = `
      <span class="dot" style="background:${p.color}"></span>
      <div>
        <div class="part-btn-name">${p.shortName}</div>
        <div class="part-btn-meta">${p.id}</div>
      </div>
    `;
    containers[p.group].appendChild(btn);
  });

  document.querySelectorAll('.part-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.part-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      showSelection(btn.dataset.partId);
    });
  });
}

// ============================================================================
// 3. Three.js Interactive Studio Setup
// ============================================================================
const stage = document.getElementById('canvas-stage');
const loadingEl = document.getElementById('viewer-loading');
const scene = new THREE.Scene();

const camera = new THREE.PerspectiveCamera(42, stage.clientWidth / stage.clientHeight, 1, 8000);
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(stage.clientWidth, stage.clientHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
stage.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.autoRotate = true;
controls.autoRotateSpeed = 1.2;

// Studio lighting
scene.add(new THREE.HemisphereLight(0xffffff, 0x94a3b8, 1.15));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.25);
keyLight.position.set(600, 1100, 800);
keyLight.castShadow = true;
scene.add(keyLight);

const fillLight = new THREE.DirectionalLight(0xc7dcff, 0.65);
fillLight.position.set(-700, 400, -600);
scene.add(fillLight);

const rimLight = new THREE.DirectionalLight(0xffffff, 0.45);
rimLight.position.set(0, -300, -900);
scene.add(rimLight);

const gridHelper = new THREE.GridHelper(1400, 28, 0x94a3b8, 0xcbd5e1);
scene.add(gridHelper);

const activeGroup = new THREE.Group();
scene.add(activeGroup);

const loader = new STLLoader();
const geometryCache = new Map();
let currentSelection = 'assembly_v3';
let wireframeMode = false;
let assemblyMeshes = [];
let defaultCamPos = new THREE.Vector3(780, 620, 860);
let defaultTarget = new THREE.Vector3(0, 290, 0);

function loadGeometry(partId) {
  if (geometryCache.has(partId)) {
    return Promise.resolve(geometryCache.get(partId));
  }
  const url = PARTS[partId].stlFile;
  return new Promise((resolve, reject) => {
    loader.load(
      url,
      (geom) => {
        geom.computeVertexNormals();
        geometryCache.set(partId, geom);
        resolve(geom);
      },
      undefined,
      (err) => reject(err)
    );
  });
}

function makeMaterial(hexColor) {
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color(hexColor),
    metalness: 0.32,
    roughness: 0.36,
    wireframe: wireframeMode,
  });
}

function frameObject(obj) {
  const box = new THREE.Box3().setFromObject(obj);
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  const maxDim = Math.max(size.x, size.y, size.z, 100);
  const dist = maxDim * 1.55;

  gridHelper.position.y = box.min.y - 2;
  defaultTarget.copy(center);
  defaultCamPos.set(center.x + dist * 0.72, center.y + dist * 0.52, center.z + dist * 0.85);
  camera.position.copy(defaultCamPos);
  controls.target.copy(defaultTarget);
  controls.update();
}

function clearActiveGroup() {
  while (activeGroup.children.length > 0) {
    const child = activeGroup.children.pop();
    if (child.material) child.material.dispose();
  }
  assemblyMeshes = [];
}

function updateSpecPanel(partId) {
  const p = PARTS[partId];
  document.getElementById('spec-title').textContent = p.name;
  document.getElementById('spec-file').textContent = p.cadFile;
  document.getElementById('spec-desc').textContent = p.desc;

  const dl = document.getElementById('spec-downloads');
  dl.innerHTML = '';
  if (p.stlFile) {
    dl.innerHTML += `<a class="dl-link" href="./${p.stlFile}" download>下载 .STL 网格</a>`;
  }
  if (p.stepFile) {
    dl.innerHTML += `<a class="dl-link secondary" href="./${p.stepFile}" download>下载 .STEP 实体</a>`;
  }

  const kv = document.getElementById('spec-kv');
  kv.innerHTML = p.specs
    .map((s) => `<div class="kv-item"><div class="kv-k">${s.k}</div><div class="kv-v">${s.v}</div></div>`)
    .join('');
}

async function showSelection(partId) {
  currentSelection = partId;
  updateSpecPanel(partId);
  loadingEl.style.display = 'flex';
  loadingEl.textContent = '正在加载 SolidWorks V3 三维模型...';
  clearActiveGroup();

  const explodeWrap = document.getElementById('explode-wrap');
  const explodeSlider = document.getElementById('explode-slider');
  const explodeVal = document.getElementById('explode-val');

  try {
    if (partId === 'assembly_v3') {
      explodeWrap.style.display = 'flex';
      explodeSlider.value = '0';
      explodeVal.textContent = '0%';

      const uniqueIds = [...new Set(ASSEMBLY_INSTANCES.map((i) => i.partId))];
      await Promise.all(uniqueIds.map((id) => loadGeometry(id)));

      ASSEMBLY_INSTANCES.forEach((inst) => {
        const geom = geometryCache.get(inst.partId);
        const mesh = new THREE.Mesh(geom, makeMaterial(PARTS[inst.partId].color));
        mesh.position.set(inst.pos[0], inst.pos[1], inst.pos[2]);
        if (inst.mirrorY) {
          mesh.rotation.y = Math.PI;
        }
        mesh.userData = {
          basePos: new THREE.Vector3(inst.pos[0], inst.pos[1], inst.pos[2]),
          explodeVec: new THREE.Vector3(inst.explode[0], inst.explode[1], inst.explode[2]),
        };
        activeGroup.add(mesh);
        assemblyMeshes.push(mesh);
      });
      frameObject(activeGroup);
    } else {
      explodeWrap.style.display = 'none';
      const geom = await loadGeometry(partId);
      const mesh = new THREE.Mesh(geom, makeMaterial(PARTS[partId].color));
      activeGroup.add(mesh);
      frameObject(activeGroup);
    }
    loadingEl.style.display = 'none';
  } catch (err) {
    loadingEl.textContent = '三维模型加载失败，请确认已通过 HTTP / GitHub Pages 访问。';
    console.error(err);
  }
}

// Toolbar interactions
document.getElementById('btn-reset-cam').addEventListener('click', () => {
  camera.position.copy(defaultCamPos);
  controls.target.copy(defaultTarget);
  controls.update();
});

const btnAuto = document.getElementById('btn-autorotate');
btnAuto.classList.add('active');
btnAuto.addEventListener('click', () => {
  controls.autoRotate = !controls.autoRotate;
  btnAuto.textContent = `自动旋转：${controls.autoRotate ? '开' : '关'}`;
  btnAuto.classList.toggle('active', controls.autoRotate);
});

const btnWire = document.getElementById('btn-wireframe');
btnWire.addEventListener('click', () => {
  wireframeMode = !wireframeMode;
  btnWire.textContent = `线框：${wireframeMode ? '开' : '关'}`;
  btnWire.classList.toggle('active', wireframeMode);
  activeGroup.traverse((obj) => {
    if (obj.isMesh && obj.material) {
      obj.material.wireframe = wireframeMode;
    }
  });
});

document.getElementById('explode-slider').addEventListener('input', (e) => {
  const pct = Number(e.target.value);
  document.getElementById('explode-val').textContent = `${pct}%`;
  const k = pct / 100.0;
  assemblyMeshes.forEach((mesh) => {
    const { basePos, explodeVec } = mesh.userData;
    mesh.position.set(
      basePos.x + explodeVec.x * k,
      basePos.y + explodeVec.y * k,
      basePos.z + explodeVec.z * k
    );
  });
});

window.addEventListener('resize', () => {
  if (!stage.clientWidth) return;
  camera.aspect = stage.clientWidth / stage.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(stage.clientWidth, stage.clientHeight);
});

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}

// ============================================================================
// 4. SolidWorks Render Tabs & MuJoCo 10-Phase Video Chapter Jump
// ============================================================================
document.querySelectorAll('.tab-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    document.getElementById('render-img').src = btn.dataset.img;
    document.getElementById('render-caption').textContent = btn.dataset.cap;
  });
});

const CHAPTERS = [
  { label: '0. 进场摆动 (0s)', t: 0.0 },
  { label: '1. 高直板夹筒 (2.2s)', t: 2.2 },
  { label: '2. 机械臂抓红框旋正 (4.8s)', t: 4.8 },
  { label: '3. 同轴斜拉套环 (9.0s)', t: 9.0 },
  { label: '4. 直角棍顶推闭锁 (11.2s)', t: 11.2 },
  { label: '5. 78° 避让与双车撤离 (13.5s)', t: 13.5 },
  { label: '6. 归中爬升越障 (16.5s)', t: 16.5 },
  { label: '7. ZV 消摆巡航 +2.2m (20.0s)', t: 20.0 },
  { label: '8. 定点慢降触地 (26.2s)', t: 26.2 },
  { label: '9. 自动开爪脱钩回卷 (28.8s)', t: 28.8 },
];

const simVideo = document.getElementById('sim-video');
const chapterBar = document.getElementById('chapter-bar');
CHAPTERS.forEach((ch, idx) => {
  const b = document.createElement('button');
  b.className = 'chapter-btn' + (idx === 0 ? ' active' : '');
  b.textContent = ch.label;
  b.addEventListener('click', () => {
    document.querySelectorAll('.chapter-btn').forEach((x) => x.classList.remove('active'));
    b.classList.add('active');
    simVideo.currentTime = ch.t;
    simVideo.play().catch(() => {});
  });
  chapterBar.appendChild(b);
});

simVideo.addEventListener('timeupdate', () => {
  const cur = simVideo.currentTime;
  let activeIdx = 0;
  for (let i = 0; i < CHAPTERS.length; i++) {
    if (cur >= CHAPTERS[i].t - 0.15) activeIdx = i;
  }
  document.querySelectorAll('.chapter-btn').forEach((btn, i) => {
    btn.classList.toggle('active', i === activeIdx);
  });
});

// Init
buildSidebar();
showSelection('assembly_v3');
animate();
