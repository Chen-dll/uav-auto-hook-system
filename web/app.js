import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';
import { initInteractiveSim } from './sim_player.js';
import { initInteractiveSimB } from './sim_player_b.js?v=5';

// ============================================================================
// 1. Route B & Route A Parts & Assembly Catalogs (Exact SolidWorks 2024 coords in mm)
// ============================================================================
const PARTS_B = {
  assembly_b: {
    id: 'assembly_b',
    group: 'assembly',
    name: '方案 B 总装配体（中腰 4 涵道漏斗自锁 + 四吊带桁架靶标）',
    shortName: '方案 B 总装配体',
    cadFile: 'cad/route_b_funnel/B00_RouteB_Master_Assembly_v5.SLDASM',
    stepFile: 'cad/route_b_funnel/B00_RouteB_Master_Assembly_v5.STEP',
    stlFile: null,
    color: '#2563eb',
    desc: '针对野外山区 30 m 长绳吊运（原厂大疆 FC100 / FC200 零改飞控、即插即用）的完整总装：上部为 66 孔 Ø16 mm 防穿出一体穿孔漏斗、中腰 45° X 型 4 涵道微桨环（15 N 抗 6 级阵风，全藏在 Ø580 外轮廓内）、360° 状态灯与对称电池/电控仓、底缘内倾 20° 双视觉镜头（0% 漏斗遮挡）及双 42CrMo 弹簧自锁钩舌；下部为闭合上桁架圈四脚靶标（4×Ø76 mm 防滑脚垫）、Ø136 mm 同心光学靶环与 42CrMo 蘑菇头承重顶杆。全部新增草图 100% 全定义，12 个实体件 0.000 mm³ 实测零干涉，0 配合报错。',
    specs: [
      { k: '组件与干涉核验', v: '12 个单实体件 · 0.000 mm³ 零干涉' },
      { k: '总装包络尺寸', v: '652 × 1039 × 652 mm' },
      { k: '空中端目标总重', v: '~3.1 kg（含 4 涵道 + 电池 + 双镜头）' },
      { k: '抗风与防穿出', v: '15 N 抗 11 m/s 阵风 · Ø16 孔 < Ø30 球头' },
    ],
  },
  B01_Latch_Housing: {
    id: 'B01_Latch_Housing',
    group: 'aerial',
    name: 'B01 轻量化自锁钩主壳体',
    shortName: 'B01 自锁钩主壳体',
    cadFile: 'cad/route_b_funnel/B01_Latch_Housing.SLDPRT',
    stepFile: 'cad/route_b_funnel/B01_Latch_Housing.STEP',
    stlFile: 'web/models/B01_Latch_Housing.STL?v=3',
    color: '#2563eb',
    desc: '6061-T6 铝合金机加壳体，中心 Ø34 mm 导引孔承接蘑菇头顶杆，中部横向槽容纳双对称 42CrMo 弹簧自锁舌，底法兰 6×M6 螺栓直连漏斗锥，顶部双耳经不锈钢横销连接 B04 万向吊耳。',
    specs: [
      { k: '外廓尺寸', v: 'Ø106（法兰）× 130 mm' },
      { k: '材料与实重', v: '6061-T6 铝 · 0.81 kg' },
      { k: '脱钩方式', v: '兼容无线 0.5 s 延时 / 触地纯机械' },
      { k: '连接接口', v: '底 6×M6 法兰 · 顶 Ø14 销轴' },
    ],
  },
  B02_Load_Latch_Jaw: {
    id: 'B02_Load_Latch_Jaw',
    group: 'aerial',
    name: 'B02 42CrMo 对称自锁承重钩舌（一对）',
    shortName: 'B02 对称自锁钩舌（一对）',
    cadFile: 'cad/route_b_funnel/B02_Load_Latch_Jaw.SLDPRT',
    stepFile: 'cad/route_b_funnel/B02_Load_Latch_Jaw.STEP',
    stlFile: 'web/models/B02_Load_Latch_Jaw.STL?v=3',
    color: '#dc2626',
    desc: '对称布置在壳体两侧 Ø10 mm 硬化销轴上，底面带 35° 斜坡方便顶杆向上冲入时被动推开、过肩后弹簧回弹抱死 Ø18 mm 锁颈（断电不松）。经 SOLIDWORKS Simulation 4 倍静载（单侧 3,924 N / 双侧 7,848 N）校核，峰值应力仅 19.27 MPa，变形 0.0024 mm。',
    specs: [
      { k: '厚度与销孔', v: '厚 18 mm · Ø10 mm 铰接孔' },
      { k: '材料与实重', v: '42CrMo 合金钢 · 0.14 kg/件' },
      { k: '4 倍静载应力', v: '19.27 MPa（安全系数 > 32）' },
      { k: '锁紧方式', v: '纯弹簧机械自锁 · 断电不松' },
    ],
  },
  B03_Vented_Funnel_Cone: {
    id: 'B03_Vented_Funnel_Cone',
    group: 'aerial',
    name: 'B03 Ø580 mm 66 孔一体穿孔防戳漏斗',
    shortName: 'B03 Ø580 穿孔防戳漏斗',
    cadFile: 'cad/route_b_funnel/B03_Vented_Funnel_Cone_v2.SLDPRT',
    stepFile: 'cad/route_b_funnel/B03_Vented_Funnel_Cone_v2.STEP',
    stlFile: 'web/models/B03_Vented_Funnel_Cone.STL?v=4',
    color: '#334155',
    desc: '一体成型 Ø580 mm 锥壳（锥深 262 mm，壁厚 2.4 mm），错列开设 4 圈共 66 个 Ø16 mm 圆形泄风孔：既显著降低横风阻力，又严格满足孔径 Ø16 mm < 0.54 × Ø30 mm 蘑菇头直径，从几何上 100% 杜绝顶杆偏心戳出卡死。',
    specs: [
      { k: '外径 × 锥深', v: 'Ø580 × 262 mm（壁厚 2.4 mm）' },
      { k: '材料与实重', v: '尼龙玻纤 / 碳纤 · 1.13 kg' },
      { k: '防穿出泄风孔', v: '66×Ø16 mm 错列圆孔（< Ø30 球头）' },
      { k: '被动导引容差', v: '水平 ±260 mm 顺滑导入喉口' },
    ],
  },
  B04_Upper_Swivel_Clevis: {
    id: 'B04_Upper_Swivel_Clevis',
    group: 'aerial',
    name: 'B04 不锈钢上端消扭吊耳卸扣',
    shortName: 'B04 不锈钢消扭吊耳',
    cadFile: 'cad/route_b_funnel/B04_Upper_Swivel_Clevis.SLDPRT',
    stepFile: 'cad/route_b_funnel/B04_Upper_Swivel_Clevis.STEP',
    stlFile: 'web/models/B04_Upper_Swivel_Clevis.STL?v=3',
    color: '#64748b',
    desc: '连接 30 m 迪尼玛主吊绳（绳端压接铝套 + 鸡心环 + 锻造横销）与自锁钩壳体，因取消了 30 m 随绳强电线，无需昂贵的直升机电滑环，仅用紧凑机械消扭吊耳即可隔离长绳扭转。',
    specs: [
      { k: '上吊孔 / 下销孔', v: 'Ø28 mm 绳眼 / Ø14 mm 销孔' },
      { k: '材料与实重', v: 'AISI 304 不锈钢 · 0.30 kg' },
      { k: '额定等级', v: '200 kg 级（SF ≥ 4）' },
      { k: '关键减配', v: '零随绳电缆 · 零电滑环' },
    ],
  },
  B07_MidCone_Thruster_Ring: {
    id: 'B07_MidCone_Thruster_Ring',
    group: 'aerial',
    name: 'B07 中腰 4 涵道微桨抗风对中环（15 N）',
    shortName: 'B07 中腰 4 涵道微桨环',
    cadFile: 'cad/route_b_funnel/B07_MidCone_Thruster_Ring_v5.SLDPRT',
    stepFile: 'cad/route_b_funnel/B07_MidCone_Thruster_Ring_v5.STEP',
    stlFile: 'web/models/B07_MidCone_Thruster_Ring_v5.STL?v=1',
    color: '#10b981',
    desc: '安装在漏斗中腰 Y = -150 mm 处（Ø290/Ø316 铝夹环 + 4 根径向臂 + 4×Ø80×30 mm 水平涵道微桨，45° X 型对称布局）：推力线与风压中心力臂几乎重合，侧推 15 N 时漏斗几乎不歪；涵道最外缘 R = 244 mm 完全缩在 Ø580 漏斗轮廓保护伞内、底边高于漏斗口 112 mm，擦碰货箱不打桨。',
    specs: [
      { k: '涵道尺寸与布局', v: '4×Ø80×30 mm · 45° X 型' },
      { k: '峰值推力 / 抗风', v: '15 N · 顶着 11 m/s 6 级阵风对中' },
      { k: '外廓防撞保护', v: 'R = 244 mm < 漏斗底缘 290 mm' },
      { k: '锁死断电逻辑', v: '自锁瞬间微桨归零断电' },
    ],
  },
  B08_Avionics_Battery_LED: {
    id: 'B08_Avionics_Battery_LED',
    group: 'aerial',
    name: 'B08 360° 状态灯环与对称电池/电控仓',
    shortName: 'B08 状态灯与电池电控仓',
    cadFile: 'cad/route_b_funnel/B08_Avionics_Battery_LED_v6.SLDPRT',
    stepFile: 'cad/route_b_funnel/B08_Avionics_Battery_LED_v6.STEP',
    stlFile: 'web/models/B08_Avionics_Battery_LED_v6.STL?v=1',
    color: '#ea580c',
    desc: '顶部 Ø102/Ø118 mm 360° 高亮状态指示灯环（红=待锁、黄=微提 30 cm 验锁中、绿=验锁通过放行起吊），左右对称集成 -X 侧 4S 1500 mAh 独立锂电池仓与 +X 侧 4 合 1 电调/MCU/无线脱钩模块仓，重心严格落在中心轴线上且 100% 避让双锁舌最大张开行程。',
    specs: [
      { k: '状态灯指示', v: '红待锁 → 黄30cm验锁 → 绿锁死' },
      { k: '独立供电续航', v: '4S 1500 mAh（单块 25–30 架次）' },
      { k: '质心配平', v: '±X 左右对称，零偏心干扰' },
      { k: '干涉检查', v: '内径 Ø102 避开 B01 方角（0 干涉）' },
    ],
  },
  B09_Rim_Vision_Pod: {
    id: 'B09_Rim_Vision_Pod',
    group: 'aerial',
    name: 'B09 底缘内倾 20° 双广角下视视觉相机（×2）',
    shortName: 'B09 底缘双下视视觉相机',
    cadFile: 'cad/route_b_funnel/B09_Rim_Vision_Pod_v5.SLDPRT',
    stepFile: 'cad/route_b_funnel/B09_Rim_Vision_Pod_v5.STEP',
    stlFile: 'web/models/B09_Rim_Vision_Pod_v5.STL?v=1',
    color: '#0284c7',
    desc: '前后对称安装在 Ø580 漏斗最外沿（Z = ±307 mm），镜头向中心轴线内倾 20°、配 105°~120° 广角全局快门模组：完全避开漏斗锥壳遮挡（0% 视野遮挡），从 5 m 一路清晰追踪三脚架顶部 B10 同心靶环至漏斗口前 8 cm，随后无缝交棒给锥面机械自锁。',
    specs: [
      { k: '安装倾角与位置', v: '底缘 Z = ±307 mm · 内倾 20°' },
      { k: '视野遮挡率', v: '0%（完全位于锥壳外沿）' },
      { k: '识别目标', v: '三脚架顶部 Ø136 同心靶环（不依赖箱面）' },
      { k: '冗余防护', v: '前后双镜头互备 + 外侧防撞护圈' },
    ],
  },
  B05_Target_Mushroom_Stem: {
    id: 'B05_Target_Mushroom_Stem',
    group: 'ground',
    name: 'B05 42CrMo 蘑菇头承重顶杆（直通受力）',
    shortName: 'B05 42CrMo 蘑菇头顶杆',
    cadFile: 'cad/route_b_funnel/B05_Target_Mushroom_Stem.SLDPRT',
    stepFile: 'cad/route_b_funnel/B05_Target_Mushroom_Stem.STEP',
    stlFile: 'web/models/B05_Target_Mushroom_Stem.STL?v=3',
    color: '#d97706',
    desc: '地面端唯一主承重件：顶部 Ø30 mm 锥形子弹头顺滑贴着漏斗内壁滑入锁口，下方 Ø18 mm 锁颈承接双钩舌，底端 Ø18 mm 吊耳直连 4 根预紧黄色主承载吊带——200 kg 重载 100% 走钢杆直通路径，三脚架零承拉。4 倍静载（7,848 N）实测 FEA 峰值应力 99.01 MPa（安全系数 6.27×）。',
    specs: [
      { k: '蘑菇头 / 锁颈', v: 'Ø30 mm 球头 / Ø18 mm 锁颈' },
      { k: '材料与实重', v: '42CrMo 合金钢 · 0.77 kg' },
      { k: '4 倍静载 FEA', v: '99.01 MPa / 位移 0.108 mm' },
      { k: '分级扩展', v: '50/100/200 kg 仅换锁颈直径' },
    ],
  },
  B06_Folding_Target_Tripod: {
    id: 'B06_Folding_Target_Tripod',
    group: 'ground',
    name: 'B06 闭合上桁架四脚靶标架（4×Ø76 防滑脚垫）',
    shortName: 'B06 闭合桁架四脚靶标架',
    cadFile: 'cad/route_b_funnel/B06_Truss_Tripod_v5.SLDPRT',
    stepFile: 'cad/route_b_funnel/B06_Truss_Tripod_v5.STEP',
    stlFile: 'web/models/B06_Truss_Tripod_v5.STL?v=1',
    color: '#f97316',
    desc: '零供电纯机械支撑架，升级为 360° 闭合上桁架罩环 + 4 条高刚度独立支腿（底部留空 345 mm 适配凸起铁桶与不平货堆）+ 4 只 Ø76 mm 圆形防滑橡胶脚垫（总面积 181.5 cm²，放大 3.5×）。对接前由 4 根主承载吊带略微预紧向下压稳（碰撞最大倾角 < 0.7°），起吊时零承拉。',
    specs: [
      { k: '桁架与脚垫', v: '上闭环加筋 + 4×Ø76 mm 防滑垫' },
      { k: '下方净空', v: '345 mm 开放净空（适配圆桶/货堆）' },
      { k: '铝管屈曲余量', v: 'Ø16×1.5 6061 铝管 · 7,007 N/腿' },
      { k: '固定方式', v: '4 根主吊带预紧压稳（零拉脱）' },
    ],
  },
  B10_Optical_Target_Ring: {
    id: 'B10_Optical_Target_Ring',
    group: 'ground',
    name: 'B10 Ø136 mm 同心阶梯光学视觉靶环',
    shortName: 'B10 Ø136 同心光学靶环',
    cadFile: 'cad/route_b_funnel/B10_Optical_Target_Ring_v5.SLDPRT',
    stepFile: 'cad/route_b_funnel/B10_Optical_Target_Ring_v5.STEP',
    stlFile: 'web/models/B10_Optical_Target_Ring_v5.STL?v=1',
    color: '#e2e8f0',
    desc: '直接安装在三脚架顶部中心套筒（内孔 Ø48 mm 避开 B05 顶杆），不依赖货箱顶面是否平整（木箱、敞口砂石桶、钢架全通用）。已知外径 Ø136 mm，供底缘广角相机单目解算三维相对偏差 (Δx, Δy, Δz)。',
    specs: [
      { k: '内外径尺寸', v: 'OD Ø136 mm / ID Ø48 mm / 厚 6 mm' },
      { k: '识别特征', v: '高反差防水黑白同心阶梯环' },
      { k: '安装位置', v: '三脚架顶部套筒（高出货面 500 mm）' },
      { k: '适用货物', v: '木箱 / 敞口铁桶 / 电力角钢通用' },
    ],
  },
};

const ASSEMBLY_B = [
  { partId: 'B01_Latch_Housing',         pos: [0, 0, 0],        rot: [0, 0, 0],                        explode: [0, 75, 0] },
  { partId: 'B02_Load_Latch_Jaw',        pos: [-26, 14, 0],     rot: [0, 0, 0],                        explode: [-85, 75, 0] },
  { partId: 'B02_Load_Latch_Jaw',        pos: [26, 14, 0],      rot: [0, Math.PI, 0],                  explode: [85, 75, 0] },
  { partId: 'B03_Vented_Funnel_Cone',    pos: [0, -40, 0],      rot: [0, 0, 0],                        explode: [0, -15, 0] },
  { partId: 'B04_Upper_Swivel_Clevis',   pos: [0, 79, 0],       rot: [0, 0, 0],                        explode: [0, 210, 0] },
  { partId: 'B07_MidCone_Thruster_Ring', pos: [0, -150, 0],     rot: [0, Math.PI / 4, 0],              explode: [0, 25, 0] },
  { partId: 'B08_Avionics_Battery_LED',  pos: [0, 0, 0],        rot: [0, 0, 0],                        explode: [0, 145, 0] },
  { partId: 'B09_Rim_Vision_Pod',        pos: [0, -294, 307],   rot: [Math.PI / 9, 0, 0],              explode: [0, -45, 95] },
  { partId: 'B09_Rim_Vision_Pod',        pos: [0, -294, -307],  rot: [-Math.PI / 9, 0, 0],             explode: [0, -45, -95] },
  { partId: 'B05_Target_Mushroom_Stem',  pos: [0, -215, 0],     rot: [0, 0, 0],                        explode: [0, -165, 0] },
  { partId: 'B10_Optical_Target_Ring',   pos: [0, -362.5, 0],   rot: [0, 0, 0],                        explode: [0, -215, 0] },
  { partId: 'B06_Folding_Target_Tripod', pos: [0, -375, 0],     rot: [0, 0, 0],                        explode: [0, -275, 0] },
];

// Preserved Route A Production v4 Parts Catalog
const PARTS_A = {
  assembly_a: {
    id: 'assembly_a',
    group: 'assembly',
    name: '方案 A 总装配体（固定场站机械臂 + 双车协同）',
    shortName: '方案 A 总装配体',
    cadFile: 'cad/v4_production/05_Master_System_Assembly_v4.SLDASM',
    stepFile: 'cad/v4_production/exports/05_Master_System_Assembly_v4.STEP',
    stlFile: null,
    color: '#1d4ed8',
    desc: '包含全部 13 个零件实例的固定场站总装：薄壁尼龙限位长筒内含推力限位台阶并套在合金钢旋转卸扣外，两侧 6 mm 折弯高平行直板经 4×M8 法兰贴合中空铝立柱，下方轻量化直角挤压棍配双 Ø12 导向套。35/35 条草图 100% 全定义，36 个真实配合，0 干涉，实重 20.72 kg。',
    specs: [
      { k: '组件实例与配合', v: '13 件 / 36 个真实配合' },
      { k: '整站包络尺寸', v: '920 × 628 × 370 mm' },
      { k: '真实材料总重', v: '20.72 kg（不含机械臂与双车）' },
      { k: '适用场景', v: '固定起降坪 / 无人化流水线' },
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
    desc: '尼龙 101 薄壁空心结构（壁厚 6 mm + 4 道加强筋，实重 0.83 kg），内设 Ø56/Ø34 mm 阶梯轴肩防下滑，兼容 ±70 mm 悬停高度偏差。',
    specs: [
      { k: '外径 × 高度', v: 'Ø120 × 160 mm（壁厚 6 mm）' },
      { k: '材料与实重', v: '尼龙 101 · 0.83 kg' },
      { k: '防下滑设计', v: '内腔阶梯轴肩限位' },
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
    desc: '同轴贯穿限位长筒中心的主受力件（合金钢 42CrMo 级），中部加工 Ø52 mm 推力限位轴肩承托蓝筒，重载拉力直通主绳。',
    specs: [
      { k: '包络尺寸', v: '52 × 266 × 52 mm' },
      { k: '材料与实重', v: '合金钢 · 1.25 kg' },
      { k: '选型载荷', v: '≥ 500 kg 级' },
      { k: '核心功能', v: '360° 消扭 + 轴向承托' },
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
    desc: '商用 304 不锈钢手铐式自动脱钩器外壳，上部平坦壳体便于 6/7 轴协作机械臂柔性夹爪横向夹持与旋正。',
    specs: [
      { k: '包络尺寸', v: '104 × 150 × 22 mm' },
      { k: '材料', v: 'AISI 304 不锈钢' },
      { k: '钳口槽宽', v: '11.6 mm' },
      { k: '销轴孔径', v: '2×Ø8 mm' },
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
    desc: '304 不锈钢左钳口，空载外张 55°，由左侧直角棍水平顶推闭锁，触地卸力自动弹开。',
    specs: [
      { k: '张开角度', v: '55° 外张 / 0° 闭锁' },
      { k: '材料与实重', v: 'AISI 304 · 0.12 kg' },
      { k: '厚度', v: '10 mm' },
      { k: '闭锁间隙', v: '2.4 mm' },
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
    desc: '与左钳口对称铰接于壳体下方，配合右侧直角棍同步对向挤压闭锁货环。',
    specs: [
      { k: '张开角度', v: '55° 外张 / 0° 闭锁' },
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
    desc: '6 mm 折弯 6061-T6 铝板（高 200 mm，前后 38° 导引翼开口宽 370 mm），带背部双层加强筋与 4×M8 安装法兰。',
    specs: [
      { k: '直板高度 × 开口宽', v: '200 × 370 mm' },
      { k: '材料与实重', v: '6061-T6 铝 · 2.55 kg/块' },
      { k: '安装接口', v: '4×M8 螺栓法兰' },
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
    desc: '6061-T6 掏空减重臂（0.50 kg/根），后端配双 Ø12 光轴导向孔防偏载卡滞。',
    specs: [
      { k: '单根包络', v: '217 × 72 × 80 mm' },
      { k: '材料与实重', v: '6061-T6 铝 · 0.50 kg/根' },
      { k: '防偏载', v: '2×Ø12 光轴导向' },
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
    desc: '中空 60×60×6 mm 铝方管立柱（4.93 kg/根），上下集成直板安装法兰与双光轴支座。',
    specs: [
      { k: '单柱包络', v: '245 × 540 × 220 mm' },
      { k: '材料与实重', v: '6061-T6 · 4.93 kg/根' },
      { k: '接口', v: '上 4×M8 · 下双 Ø12 导向座' },
      { k: '载体', v: '双无人车 / 地面架' },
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
    desc: '固定在货物重心正上方，无人机进场前由人工预先调好吊环高度，中部避让闭合手铐钳口。',
    specs: [
      { k: '包络尺寸', v: '130 × 82 × 170 mm' },
      { k: '材料与实重', v: 'ABS PC · 0.43 kg' },
      { k: '固定方式', v: '4×M6 螺栓孔' },
      { k: '避让槽', v: '36 mm 宽零干涉槽' },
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
    desc: 'G80 合金钢工业锻造强力主环（外径 Ø96 mm，线径 Ø12 mm）。',
    specs: [
      { k: '外径 × 线径', v: 'Ø96 × Ø12 mm' },
      { k: '材料与实重', v: '合金钢 · 0.24 kg' },
      { k: '额定载荷', v: '≥ 500 kg 级' },
      { k: '用途', v: '竖直插立于货顶底座' },
    ],
  },
};

const ASSEMBLY_A = [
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
// 2. Shared Interactive 3D CAD Viewer (Supports Route B & Route A cleanly!)
// ============================================================================
let activeRoute = 'route-b'; // Default to Route B (industry-recommended field kit)
let simAInitialized = false;

const stage = document.getElementById('canvas-stage');
const loadingEl = document.getElementById('viewer-loading');
const scene = new THREE.Scene();

const camera = new THREE.PerspectiveCamera(42, Math.max(1, stage.clientWidth) / Math.max(1, stage.clientHeight), 1, 8000);
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(stage.clientWidth || 800, stage.clientHeight || 500);
stage.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.autoRotate = true;
controls.autoRotateSpeed = 1.1;

scene.add(new THREE.HemisphereLight(0xffffff, 0x94a3b8, 1.15));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.25);
keyLight.position.set(600, 1100, 800);
scene.add(keyLight);
const fillLight = new THREE.DirectionalLight(0xc7dcff, 0.65);
fillLight.position.set(-700, 400, -600);
scene.add(fillLight);

const gridHelper = new THREE.GridHelper(1600, 32, 0x94a3b8, 0xcbd5e1);
scene.add(gridHelper);

const activeGroup = new THREE.Group();
scene.add(activeGroup);

const loader = new STLLoader();
const geometryCache = new Map();
let wireframeMode = false;
let assemblyMeshes = [];
let defaultCamPos = new THREE.Vector3(780, 620, 860);
let defaultTarget = new THREE.Vector3(0, 0, 0);

function getActiveCatalog() {
  return activeRoute === 'route-b' ? PARTS_B : PARTS_A;
}

function getActiveInstances() {
  return activeRoute === 'route-b' ? ASSEMBLY_B : ASSEMBLY_A;
}

function loadGeometry(partId) {
  const parts = getActiveCatalog();
  const key = `${activeRoute}:${partId}`;
  if (geometryCache.has(key)) return Promise.resolve(geometryCache.get(key));
  const url = parts[partId].stlFile;
  return new Promise((resolve, reject) => {
    loader.load(
      url,
      (geom) => {
        geom.computeVertexNormals();
        geometryCache.set(key, geom);
        resolve(geom);
      },
      undefined,
      reject
    );
  });
}

function makeMaterial(hexColor) {
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color(hexColor),
    metalness: 0.30,
    roughness: 0.38,
    wireframe: wireframeMode,
  });
}

function frameObject(obj) {
  const box = new THREE.Box3().setFromObject(obj);
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  const maxDim = Math.max(size.x, size.y, size.z, 100);
  const dist = maxDim * 1.48;

  gridHelper.position.y = box.min.y - 2;
  defaultTarget.copy(center);
  defaultCamPos.set(center.x + dist * 0.72, center.y + dist * 0.45, center.z + dist * 0.85);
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
  const p = getActiveCatalog()[partId];
  if (!p) return;
  document.getElementById('spec-title').textContent = p.name;
  document.getElementById('spec-file').textContent = p.cadFile;
  document.getElementById('spec-desc').textContent = p.desc;

  const dl = document.getElementById('spec-downloads');
  dl.innerHTML = '';
  if (p.stlFile) dl.innerHTML += `<a class="dl-link" href="./${p.stlFile}" download>下载 .STL 网格</a>`;
  if (p.stepFile) dl.innerHTML += `<a class="dl-link secondary" href="./${p.stepFile}" download>下载 .STEP 实体</a>`;

  const kv = document.getElementById('spec-kv');
  kv.innerHTML = p.specs
    .map((s) => `<div class="kv-item"><div class="kv-k">${s.k}</div><div class="kv-v">${s.v}</div></div>`)
    .join('');
}

async function showSelection(partId) {
  const parts = getActiveCatalog();
  if (!parts[partId]) return;
  updateSpecPanel(partId);
  loadingEl.style.display = 'flex';
  loadingEl.textContent = '正在加载三维模型...';
  clearActiveGroup();

  const explodeWrap = document.getElementById('explode-wrap');
  const explodeSlider = document.getElementById('explode-slider');
  const explodeVal = document.getElementById('explode-val');

  try {
    if (partId === 'assembly_b' || partId === 'assembly_a') {
      explodeWrap.style.display = 'flex';
      explodeSlider.value = '0';
      explodeVal.textContent = '0%';
      const insts = getActiveInstances();
      const uniqueIds = [...new Set(insts.map((i) => i.partId))];
      await Promise.all(uniqueIds.map((id) => loadGeometry(id)));

      insts.forEach((inst) => {
        const geom = geometryCache.get(`${activeRoute}:${inst.partId}`);
        const mesh = new THREE.Mesh(geom, makeMaterial(parts[inst.partId].color));
        mesh.position.set(inst.pos[0], inst.pos[1], inst.pos[2]);
        if (inst.rot) {
          mesh.rotation.set(inst.rot[0], inst.rot[1], inst.rot[2]);
        } else if (inst.mirrorY) {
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
      const mesh = new THREE.Mesh(geom, makeMaterial(parts[partId].color));
      activeGroup.add(mesh);
      frameObject(activeGroup);
    }
    loadingEl.style.display = 'none';
  } catch (err) {
    loadingEl.textContent = '三维模型加载失败，请确认通过 HTTP / GitHub Pages 访问。';
    console.error(err);
  }
}

function buildSidebarForRoute() {
  const parts = getActiveCatalog();
  const sidebar = document.getElementById('part-sidebar');
  if (!sidebar) return;

  const isB = activeRoute === 'route-b';
  const asmKey = isB ? 'assembly_b' : 'assembly_a';
  const asmMeta = isB ? '12 个零件实例 · 0 干涉 · 支持爆炸视图' : '13 个零件实例 · 支持爆炸视图';

  let html = `
    <div class="part-group-title">总装配体</div>
    <button class="part-btn active" data-part-id="${asmKey}">
      <span class="dot dot-accent"></span>
      <div>
        <div class="part-btn-name">${parts[asmKey].shortName}</div>
        <div class="part-btn-meta">${asmMeta}</div>
      </div>
    </button>
  `;

  const groups = isB
    ? [
        { key: 'aerial', title: '空中端（漏斗、4 涵道微桨与双相机）' },
        { key: 'ground', title: '地面端（桁架三脚架、靶环与顶杆）' },
      ]
    : [
        { key: 'aerial', title: '空中端（挂钩与限位组件）' },
        { key: 'ground', title: '地面端（捕获与顶推组件）' },
        { key: 'cargo', title: '货物接口端（立环与底座）' },
      ];

  groups.forEach((g) => {
    html += `<div class="part-group-title">${g.title}</div>`;
    Object.values(parts)
      .filter((p) => p.group === g.key)
      .forEach((p) => {
        html += `
          <button class="part-btn" data-part-id="${p.id}">
            <span class="dot" style="background:${p.color}"></span>
            <div>
              <div class="part-btn-name">${p.shortName}</div>
              <div class="part-btn-meta">${p.specs[0].v}</div>
            </div>
          </button>
        `;
      });
  });

  sidebar.innerHTML = html;
  sidebar.querySelectorAll('.part-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      sidebar.querySelectorAll('.part-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      showSelection(btn.dataset.partId);
    });
  });
}

// CAD Viewer Toolbar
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
    if (obj.isMesh && obj.material) obj.material.wireframe = wireframeMode;
  });
});
document.getElementById('explode-slider').addEventListener('input', (e) => {
  const pct = Number(e.target.value);
  document.getElementById('explode-val').textContent = `${pct}%`;
  const k = pct / 100.0;
  assemblyMeshes.forEach((mesh) => {
    const { basePos, explodeVec } = mesh.userData;
    mesh.position.set(basePos.x + explodeVec.x * k, basePos.y + explodeVec.y * k, basePos.z + explodeVec.z * k);
  });
});

function resizeCad() {
  if (!stage.clientWidth) return;
  camera.aspect = stage.clientWidth / stage.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(stage.clientWidth, stage.clientHeight);
}
window.addEventListener('resize', resizeCad);

function animateCad() {
  requestAnimationFrame(animateCad);
  controls.update();
  renderer.render(scene, camera);
}

// ============================================================================
// 3. Route Switcher Logic (Route B Default <-> Route A 1-Click Toggle)
// ============================================================================
function switchRoute(routeId) {
  activeRoute = routeId;
  document.querySelectorAll('.route-tab-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.route === routeId);
  });
  document.querySelectorAll('[data-route-content]').forEach((el) => {
    el.style.display = el.dataset.routeContent === routeId ? '' : 'none';
  });

  // Update 3D CAD viewer for selected route
  buildSidebarForRoute();
  showSelection(routeId === 'route-b' ? 'assembly_b' : 'assembly_a');
  resizeCad();

  // Lazily initialize Route A 3D sim on first switch
  if (routeId === 'route-a' && !simAInitialized) {
    simAInitialized = true;
    initInteractiveSim().catch((err) => console.error('Route A 3D sim init failed:', err));
  }
  setTimeout(() => {
    if (routeId === 'route-b' && window.__resizeSim3DB) window.__resizeSim3DB();
    if (routeId === 'route-a' && window.__resizeSim3D) window.__resizeSim3D();
  }, 60);
}

document.querySelectorAll('.route-tab-btn').forEach((btn) => {
  btn.addEventListener('click', () => switchRoute(btn.dataset.route));
});

// ============================================================================
// 4. SolidWorks Render Tabs (Independent for Route B & Route A)
// ============================================================================
function bindRenderTabs(tabWrapId, imgId, capId) {
  const wrap = document.getElementById(tabWrapId);
  if (!wrap) return;
  wrap.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      wrap.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      document.getElementById(imgId).src = btn.dataset.img;
      document.getElementById(capId).textContent = btn.dataset.cap;
    });
  });
}
bindRenderTabs('render-tabs-b', 'render-img-b', 'render-caption-b');
bindRenderTabs('render-tabs-a', 'render-img-a', 'render-caption-a');

// ============================================================================
// 5. Simulation Mode Switchers & Video Chapter Jump Bars (Route B & Route A)
// ============================================================================
function setupSimPane(mode3dId, modeMp4Id, pane3dId, paneMp4Id, videoId, chapBarId, chapters, resizeCbName) {
  const b3d = document.getElementById(mode3dId);
  const bMp4 = document.getElementById(modeMp4Id);
  const p3d = document.getElementById(pane3dId);
  const pMp4 = document.getElementById(paneMp4Id);
  if (b3d && bMp4) {
    b3d.addEventListener('click', () => {
      b3d.classList.add('active');
      bMp4.classList.remove('active');
      p3d.style.display = 'block';
      pMp4.style.display = 'none';
      if (window[resizeCbName]) window[resizeCbName]();
    });
    bMp4.addEventListener('click', () => {
      bMp4.classList.add('active');
      b3d.classList.remove('active');
      p3d.style.display = 'none';
      pMp4.style.display = 'block';
    });
  }

  const video = document.getElementById(videoId);
  const bar = document.getElementById(chapBarId);
  if (video && bar) {
    bar.innerHTML = '';
    const btns = [];
    chapters.forEach((ch, idx) => {
      const b = document.createElement('button');
      b.className = 'chapter-btn' + (idx === 0 ? ' active' : '');
      b.textContent = ch.label;
      b.addEventListener('click', () => {
        btns.forEach((x) => x.classList.remove('active'));
        b.classList.add('active');
        video.currentTime = ch.t;
        video.play().catch(() => {});
      });
      bar.appendChild(b);
      btns.push(b);
    });
    video.addEventListener('timeupdate', () => {
      const cur = video.currentTime;
      let activeIdx = 0;
      for (let i = 0; i < chapters.length; i++) {
        if (cur >= chapters[i].t - 0.15) activeIdx = i;
      }
      btns.forEach((b, i) => b.classList.toggle('active', i === activeIdx));
    });
  }
}

setupSimPane(
  'mode-btn-3d-b',
  'mode-btn-mp4-b',
  'sim-pane-3d-b',
  'sim-pane-mp4-b',
  'sim-video-b',
  'chapter-bar-b',
  [
    { label: '0. 30m 进场摆动 (0s)', t: 0.0 },
    { label: '1. 闭环消摆配平 (1.6s)', t: 1.55 },
    { label: '2. 快速垂直下放 (8.9s)', t: 8.85 },
    { label: '3. 漏斗导引自锁 (9.7s)', t: 9.7 },
    { label: '4. 200kg 垂直起吊 (10.3s)', t: 10.3 },
    { label: '5. 消摆巡航 +12m (12.9s)', t: 12.9 },
    { label: '6. 卸货区缓降 (24.8s)', t: 24.75 },
    { label: '7. 延时脱钩升空 (28.0s)', t: 28.0 },
  ],
  '__resizeSim3DB'
);

setupSimPane(
  'mode-btn-3d',
  'mode-btn-mp4',
  'sim-pane-3d',
  'sim-pane-mp4',
  'sim-video',
  'chapter-bar',
  [
    { label: '0. 进场摆动 (0s)', t: 0.0 },
    { label: '1. 高直板夹筒 (2.2s)', t: 2.2 },
    { label: '2. 机械臂抓框旋正 (4.8s)', t: 4.8 },
    { label: '3. 同轴斜拉套环 (9.0s)', t: 9.0 },
    { label: '4. 直角棍顶推闭锁 (11.2s)', t: 11.2 },
    { label: '5. 避让与双车撤离 (13.5s)', t: 13.5 },
    { label: '6. 归中爬升越障 (16.5s)', t: 16.5 },
    { label: '7. 消摆巡航 +2.2m (20.0s)', t: 20.0 },
    { label: '8. 定点慢降触地 (26.2s)', t: 26.2 },
    { label: '9. 自动开爪脱钩回卷 (28.8s)', t: 28.8 },
  ],
  '__resizeSim3D'
);

// Init default Route B immediately
switchRoute('route-b');
animateCad();
initInteractiveSimB().catch((err) => console.error('Route B 3D sim init failed:', err));
