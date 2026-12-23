import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';
import { initInteractiveSim } from './sim_player.js';

// ============================================================================
// 1. V3 Parts & Assembly Catalog (Exact SolidWorks 2024 V3 Coordinates in mm)
// ============================================================================
const PARTS = {
  assembly_v3: {
    id: 'assembly_v3',
    group: 'assembly',
    name: '全系统总装配体',
    shortName: '全系统总装配体',
    cadFile: 'cad/v4_production/05_Master_System_Assembly_v4.SLDASM',
    stepFile: 'cad/v4_production/exports/05_Master_System_Assembly_v4.STEP',
    stlFile: null,
    color: '#1d4ed8',
    desc: '包含全部 13 个零件实例的工程合规总装配体：薄壁尼龙限位长筒内含推力限位台阶并套在合金钢旋转卸扣外，两侧 6 mm 折弯高平行直板经 4×M8 螺栓法兰直接贴合中空铝立柱，下方轻量化直角挤压棍配双 Ø12 导向套。全部 35 条草图 100% 完全定义黑线，总装施加 36 个真实装配配合，经 OpenCASCADE 与 SolidWorks 核验 0 干涉。拖动上方“爆炸视图”滑块可拆解查看内部结构。',
    specs: [
      { k: '组件实例与配合', v: '13 件 / 36 个真实配合' },
      { k: '整站包络尺寸', v: '920 × 628 × 370 mm' },
      { k: '真实材料总重', v: '20.72 kg（减重 57%）' },
      { k: '草图与干涉审计', v: '35/35 全定义黑线 · 0 干涉' },
    ],
  },
  '02a_LimitBarrel_v3': {
    id: '02a_LimitBarrel_v3',
    group: 'aerial',
    name: '薄壁尼龙光滑限位长筒（Ø120×160 mm）',
    shortName: '薄壁光滑限位长筒 Ø120×160',
    cadFile: 'cad/v4_production/02a_LimitBarrel_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/02a_LimitBarrel_v4.STEP',
    stlFile: 'web/models/02a_LimitBarrel_v4.STL',
    color: '#2563eb',
    desc: '采用尼龙 101 薄壁空心结构（壁厚 6 mm + 4 道径向加强筋，实重仅 0.83 kg），内部设有 Ø56 mm 推力轴承腔与 Ø34 mm 轴向挡肩，可将蓝筒可靠限位在旋转卸扣台阶上防止下滑；上下端带 22° 防挂锥面与 6×M5 端盖螺孔。',
    specs: [
      { k: '外径 × 高度', v: 'Ø120 × 160 mm（壁厚 6 mm）' },
      { k: '材料与实重', v: '尼龙 101 · 0.83 kg' },
      { k: '防下滑设计', v: '内腔 Ø56/Ø34 mm 阶梯轴肩限位' },
      { k: '高度容差', v: '±70 ~ ±100 mm' },
    ],
  },
  '02b_Forged_Swivel_Bypass': {
    id: '02b_Forged_Swivel_Bypass',
    group: 'aerial',
    name: '合金钢锻造旋转主承重卸扣',
    shortName: '合金钢旋转承重卸扣',
    cadFile: 'cad/v4_production/02b_Forged_Swivel_Bypass_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/02b_Forged_Swivel_Bypass_v4.STEP',
    stlFile: 'web/models/02b_Forged_Swivel_Bypass_v4.STL',
    color: '#64748b',
    desc: '同轴贯穿限位长筒中心的主受力件（合金钢 42CrMo 级），中部加工 Ø52 mm 推力限位轴肩嵌入蓝筒内部轴承腔；上下锻造吊耳伸出端盖外侧 3 mm 无干涉，重载拉力直接经主绳传递，不经过弹性回缩芯与外筒。',
    specs: [
      { k: '包络尺寸', v: '52 × 266 × 52 mm' },
      { k: '材料与实重', v: '合金钢（42CrMo 级）· 1.25 kg' },
      { k: '选型载荷', v: '≥ 500 kg 级（含 2 倍动载校核）' },
      { k: '核心功能', v: '360° 消扭 + 蓝筒轴向承托' },
    ],
  },
  '01a_Hook_Housing': {
    id: '01a_Hook_Housing',
    group: 'aerial',
    name: '手铐式脱钩器主壳体',
    shortName: '手铐脱钩器壳体',
    cadFile: 'cad/v4_production/01a_Hook_Housing_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/01a_Hook_Housing_v4.STEP',
    stlFile: 'web/models/01a_Hook_Housing_v4.STL',
    color: '#dc2626',
    desc: '对应商用 304 不锈钢手铐式自动脱钩器外壳，内部切除 11.6 mm 宽钳口铰接槽并配双 Ø8 mm 销轴孔与边部倒圆；上部平坦梯形壳体（厚 22 mm）便于 6/7 轴协作机械臂柔性夹爪横向夹持与旋正。',
    specs: [
      { k: '包络尺寸', v: '104 × 150 × 22 mm' },
      { k: '材料', v: 'AISI 304 不锈钢（商用外购件）' },
      { k: '钳口槽宽', v: '11.6 mm（适配 10 mm 钳口）' },
      { k: '销轴孔径', v: '2×Ø8 mm 铰接孔' },
    ],
  },
  '01b_Hook_Jaw_Left': {
    id: '01b_Hook_Jaw_Left',
    group: 'aerial',
    name: '手铐左半环钳口',
    shortName: '手铐左钳口',
    cadFile: 'cad/v4_production/01b_Hook_Jaw_Left_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/01b_Hook_Jaw_Left_v4.STEP',
    stlFile: 'web/models/01b_Hook_Jaw_Left_v4.STL',
    color: '#94a3b8',
    desc: '单实体 304 不锈钢弧形左钳口（带 Ø8 mm 铰接销孔与 R1 圆角），空载默认向外张开约 55°；挂钩套入货环后由左侧直角棍水平顶推外弧面至闭合锁紧，触地卸力后自动弹开。',
    specs: [
      { k: '张开角度', v: '空载 55° 外张 / 闭锁 0°' },
      { k: '材料与实重', v: 'AISI 304 · 0.12 kg' },
      { k: '厚度与孔径', v: '厚 10 mm · Ø8 mm 铰接孔' },
      { k: '闭锁间隙', v: '2.4 mm 防卡死间隙' },
    ],
  },
  '01c_Hook_Jaw_Right': {
    id: '01c_Hook_Jaw_Right',
    group: 'aerial',
    name: '手铐右半环钳口',
    shortName: '手铐右钳口',
    cadFile: 'cad/v4_production/01c_Hook_Jaw_Right_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/01c_Hook_Jaw_Right_v4.STEP',
    stlFile: 'web/models/01c_Hook_Jaw_Right_v4.STL',
    color: '#94a3b8',
    desc: '与左钳口对称铰接于壳体下方，配合右侧直角棍同步对向挤压，将货环包裹在封闭圆孔内。',
    specs: [
      { k: '张开角度', v: '空载 55° 外张 / 闭锁 0°' },
      { k: '材料与实重', v: 'AISI 304 · 0.12 kg' },
      { k: '额定载荷', v: '200 ~ 500 kg 级' },
      { k: '脱钩方式', v: '触地卸力纯机械弹开' },
    ],
  },
  '03a_TallStraightPlate_v3': {
    id: '03a_TallStraightPlate_v3',
    group: 'ground',
    name: '轻量化 200 mm 高平行直板（一对）',
    shortName: '200mm 高平行直板（一对）',
    cadFile: 'cad/v4_production/03a_TallStraightPlate_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/03a_TallStraightPlate_v4.STEP',
    stlFile: 'web/models/03a_TallStraightPlate_v4.STL',
    color: '#0f766e',
    desc: '轻量化 6 mm 折弯 6061-T6 铝板（高 200 mm、前后 38° 喇叭导引翼总开口宽 370 mm），背部带双层 8 mm 水平加强筋、中央抗剪腹板与 10 mm 螺栓安装法兰（4×Ø9 mm M8 过孔），与立柱法兰 0 mm 贴合紧固。',
    specs: [
      { k: '直板高度 × 开口宽', v: '200 mm × 370 mm（板厚 6 mm）' },
      { k: '材料与实重', v: '6061-T6 铝 · 2.55 kg/块' },
      { k: '安装接口', v: '10 mm 法兰 + 4×M8 螺栓孔' },
      { k: '设计容差', v: 'Y ±95 mm / Z ±70 mm' },
    ],
  },
  '03b_Squeeze_LRod': {
    id: '03b_Squeeze_LRod',
    group: 'ground',
    name: '双导向轻量化直角挤压棍（一对）',
    shortName: '双导向直角挤压棍（一对）',
    cadFile: 'cad/v4_production/03b_Squeeze_LRod_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/03b_Squeeze_LRod_v4.STEP',
    stlFile: 'web/models/03b_Squeeze_LRod_v4.STL',
    color: '#475569',
    desc: '采用 6061-T6 铝合金双掏空减重臂（单件仅 0.50 kg），后端集成直线导向滑块（带双 Ø12 mm 光轴导向套孔 + 中心 Ø10 mm 电动推杆连接孔），有效抵抗偏载弯矩防止卡滞。',
    specs: [
      { k: '单根包络', v: '217 × 72 × 80 mm' },
      { k: '材料与实重', v: '6061-T6 铝 · 0.50 kg/根' },
      { k: '防偏载结构', v: '2×Ø12 mm 光轴导向孔 + Ø10 推杆孔' },
      { k: '作业高度', v: '对齐货环中心线' },
    ],
  },
  '03c_Modular_SupportColumn': {
    id: '03c_Modular_SupportColumn',
    group: 'ground',
    name: '中空模块化支撑立柱（一对）',
    shortName: '中空模块化立柱（一对）',
    cadFile: 'cad/v4_production/03c_Modular_SupportColumn_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/03c_Modular_SupportColumn_v4.STEP',
    stlFile: 'web/models/03c_Modular_SupportColumn_v4.STL',
    color: '#334155',
    desc: '中空 60×60×6 mm 方管立柱（配 220×220 mm 4×M10 底板与双三角加强肋），顶部集成 4×M8 螺栓法兰与高直板 0 mm 贴合，底部集成双 Ø12 导向光轴支座与 Ø16 推杆过孔。',
    specs: [
      { k: '单柱包络', v: '245 × 540 × 220 mm' },
      { k: '材料与实重', v: '6061-T6 中空方管 · 4.93 kg/根' },
      { k: '上下接口', v: '上 4×M8 法兰 · 下双 Ø12 导向座' },
      { k: '适配载体', v: '加宽轮距无人车 / 履带车 / 地面架' },
    ],
  },
  '04a_Cargo_RingStand_3DP': {
    id: '04a_Cargo_RingStand_3DP',
    group: 'cargo',
    name: '货物立环 3D 打印底座',
    shortName: '货物立环 3D 打印底座',
    cadFile: 'cad/v4_production/04a_Cargo_RingStand_3DP_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/04a_Cargo_RingStand_3DP_v4.STEP',
    stlFile: 'web/models/04a_Cargo_RingStand_3DP_v4.STL',
    color: '#ea580c',
    desc: '固定在货物重心正上方（4×M6 螺栓孔），在无人机进场作业前由人工预先调好吊环高度、挂钩阶段位置固定；中部留出 36 mm 宽避让槽确保闭合手铐底缘零干涉，起吊时吊环自由滑脱、底座不承重。',
    specs: [
      { k: '包络尺寸', v: '130 × 82 × 170 mm' },
      { k: '材料与实重', v: 'ABS PC（3D 打印）· 0.43 kg' },
      { k: '安装接口', v: '4×Ø6.6 mm（M6）固定孔' },
      { k: '避让设计', v: '中部避让闭合手铐钳口（0 干涉）' },
    ],
  },
  '04b_Cargo_MasterRing': {
    id: '04b_Cargo_MasterRing',
    group: 'cargo',
    name: '货物锻造主吊环',
    shortName: '货物锻造主吊环',
    cadFile: 'cad/v4_production/04b_Cargo_MasterRing_v4.SLDPRT',
    stepFile: 'cad/v4_production/exports/04b_Cargo_MasterRing_v4.STEP',
    stlFile: 'web/models/04b_Cargo_MasterRing_v4.STL',
    color: '#64748b',
    desc: 'G80 合金钢工业锻造强力主环（外径 Ø96 mm，圆形线径 Ø12 mm），竖直插于底座内与手铐钳口正交对准。',
    specs: [
      { k: '外径 × 线径', v: 'Ø96 mm × Ø12 mm（R5.5 圆截）' },
      { k: '材料与实重', v: '合金钢（G80 级）· 0.24 kg' },
      { k: '安全载荷', v: '≥ 500 kg 级强力环' },
      { k: '匹配关系', v: '适配手铐内径，便于套入' },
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
        <div class="part-btn-meta">${p.specs[0].v}</div>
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
  loadingEl.textContent = '正在加载三维模型...';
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

// Mode switcher: Interactive 3D MuJoCo Replay vs MP4 Video
const modeBtn3d = document.getElementById('mode-btn-3d');
const modeBtnMp4 = document.getElementById('mode-btn-mp4');
const pane3d = document.getElementById('sim-pane-3d');
const paneMp4 = document.getElementById('sim-pane-mp4');

if (modeBtn3d && modeBtnMp4) {
  modeBtn3d.addEventListener('click', () => {
    modeBtn3d.classList.add('active');
    modeBtnMp4.classList.remove('active');
    pane3d.style.display = 'block';
    paneMp4.style.display = 'none';
    if (window.__resizeSim3D) window.__resizeSim3D();
  });
  modeBtnMp4.addEventListener('click', () => {
    modeBtnMp4.classList.add('active');
    modeBtn3d.classList.remove('active');
    pane3d.style.display = 'none';
    paneMp4.style.display = 'block';
  });
}

// Init
buildSidebar();
showSelection('assembly_v3');
animate();
initInteractiveSim().catch((err) => console.error('Interactive 3D sim init failed:', err));
