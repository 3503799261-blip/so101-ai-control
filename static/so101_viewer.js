// SO-101 本地化 WebGL 3D 数字孪生引擎（Track B）。
//
// 约束：
//   * 只从本地 /static/vendor 与 /static/meshes 取资源，零外网 CDN，零构建步骤。
//   * 原生 ES Module；本文件由 /static/so101_viewer.js 提供，因此 ./vendor/* 解析到 /static/vendor/*。
//   * 运动学树逐值抄自 workspaces/so101_ws/src/so101_mujoco/models/so101.xml（Z-up，米制）。
//   * 本模块只读编码器 raw 计数并做 3D 预览，不写串口、不发任何网络请求。
//
// 姿态来源如实说明：后端 raw 是单圈编码器计数（4096 计数/圈），不是 URDF 机械零位。
// 这里的 raw -> 关节弧度映射是“编码器中位 2048 对应关节偏移”的估计，仅用于 3D 预览。
//
// 工位只做真实硬件空间的 1:1 几何孪生：800mm x 600mm 实验台面（顶面 y=0，Three.js Y-up 米制）、
// 后缘 4 寸夹具安装位、可摆放的顶视相机支架与 A/B 标定垫、腕部随动相机。
// 台面上不存在任何虚拟工件，前端也不做抓放或绕障规划。

import * as THREE from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/OrbitControls.js";

const JOINT_ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];
const COUNTS_PER_REV = 4096;
const RAW_CENTER = 2048;
const TWO_PI = Math.PI * 2;
const DEG = Math.PI / 180;

// 按 so101.xml 运动学核验的关节方向符号与零位偏移（raw=2048 对应 SO-101 标准 L 姿）。
const JOINT_SIGN = {shoulder_pan: -1, shoulder_lift: 1, elbow_flex: 1, wrist_flex: 1, wrist_roll: 1, gripper: 1};
const JOINT_OFFSET_RAD = {shoulder_pan: 0, shoulder_lift: 0, elbow_flex: 0, wrist_flex: 0, wrist_roll: 0, gripper: 0.55};
// 待机参考姿态：从臂保持标准中位，主臂用轻微不同姿态，让并排待机时两台一眼可辨。
const STANDBY_RAW = [2048, 2048, 2048, 2048, 2048, 2048];
const STANDBY_LEADER_RAW = [2048, 1880, 2620, 2160, 2010, 2300];
// so101.xml 中各 hinge 的 range，仅用于防止网格自穿插的显示钳制。
const JOINT_RANGE_RAD = {
  shoulder_pan: [-1.9198621771937616, 1.9198621771937634],
  shoulder_lift: [-1.7453292519943224, 1.7453292519943366],
  elbow_flex: [-1.69, 1.69],
  wrist_flex: [-1.6580628494556928, 1.6580627293335335],
  wrist_roll: [-2.7438472969992493, 2.841206309382605],
  gripper: [-0.17453297762778586, 1.7453291995659765],
};
// 连杆 -> 六轴序号（与底部六轴卡片一致）：底座/肩 0，大臂 1，小臂 2，腕俯仰 3，腕滚转 4，夹爪 5。
const LINK_JOINT_INDEX = {base: 0, shoulder: 0, upper_arm: 1, lower_arm: 2, wrist: 3, gripper: 4, moving_jaw_so101_v1: 5};
const JOINT_HIGHLIGHT_INTENSITY = 0.24;

// 逐连杆 pos / quat（MuJoCo 顺序 w,x,y,z）与视觉 geom，全部取自 so101.xml。
const LINKS = [
  {
    name: "base", pos: [0, 0, 0], quat: [1, 0, 0, 0], joint: null,
    geoms: [
      {mesh: "base_motor_holder_so101_v1", pos: [-0.00636471, -9.94414e-05, -0.0024], quat: [0.5, 0.5, 0.5, 0.5]},
      {mesh: "base_so101_v2", pos: [-0.00636471, -8.97657e-09, -0.0024], quat: [0.5, 0.5, 0.5, 0.5]},
      {mesh: "sts3215_03a_v1", pos: [0.0263353, -8.97657e-09, 0.0437], quat: [1, -2.85511e-16, -9.64433e-17, 6.12908e-16]},
      {mesh: "waveshare_mounting_plate_so101_v2", pos: [-0.0309827, -0.000199441, 0.0474], quat: [0.5, 0.5, 0.5, 0.5]},
    ],
    sites: [],
  },
  {
    name: "shoulder", pos: [0.0388353, -8.97657e-09, 0.0624], quat: [3.56167e-16, 1.22818e-15, -1, -4.14635e-16], joint: "shoulder_pan",
    geoms: [
      {mesh: "sts3215_03a_v1", pos: [-0.0303992, 0.000422241, -0.0417], quat: [0.5, 0.5, 0.5, -0.5]},
      {mesh: "motor_holder_so101_base_v1", pos: [-0.0675992, -0.000177759, 0.0158499], quat: [0.5, 0.5, -0.5, 0.5]},
      {mesh: "rotation_pitch_so101_v1", pos: [0.0122008, 2.22413e-05, 0.0464], quat: [0.707107, -0.707107, -0, 8.3163e-34]},
    ],
    sites: [],
  },
  {
    name: "upper_arm", pos: [-0.0303992, -0.0182778, -0.0542], quat: [0.5, -0.5, -0.5, -0.5], joint: "shoulder_lift",
    geoms: [
      {mesh: "sts3215_03a_v1", pos: [-0.11257, -0.0155, 0.0187], quat: [4.56308e-16, -0.707107, 0.707107, -1.37383e-16]},
      {mesh: "upper_arm_so101_v1", pos: [-0.065085, 0.012, 0.0182], quat: [0, 1, 0, 0]},
    ],
    sites: [],
  },
  {
    name: "lower_arm", pos: [-0.11257, -0.028, 1.73763e-16], quat: [0.707107, -5.98613e-17, -2.58051e-17, 0.707107], joint: "elbow_flex",
    geoms: [
      {mesh: "under_arm_so101_v1", pos: [-0.0648499, -0.032, 0.0182], quat: [0, 1, 0, 0]},
      {mesh: "motor_holder_so101_wrist_v1", pos: [-0.0648499, -0.032, 0.018], quat: [3.92687e-16, -1, -1.9186e-15, -6.38378e-16]},
      {mesh: "sts3215_03a_v1", pos: [-0.1224, 0.0052, 0.0187], quat: [7.21645e-16, 1.56949e-15, 1, -3.33067e-16]},
    ],
    sites: [],
  },
  {
    name: "wrist", pos: [-0.1349, 0.0052, 3.62355e-17], quat: [0.707107, 9.58722e-16, -7.51313e-16, -0.707107], joint: "wrist_flex",
    geoms: [
      {mesh: "sts3215_03a_no_horn_v1", pos: [8.32667e-17, -0.0424, 0.0306], quat: [0.5, 0.5, 0.5, -0.5]},
      {mesh: "wrist_roll_pitch_so101_v2", pos: [0, -0.028, 0.0181], quat: [0.5, -0.5, -0.5, -0.5]},
    ],
    sites: [],
  },
  {
    name: "gripper", pos: [5.55112e-17, -0.0611, 0.0181], quat: [0.0172091, -0.0172091, 0.706897, 0.706897], joint: "wrist_roll",
    geoms: [
      {mesh: "sts3215_03a_v1", pos: [0.0077, 0.0001, -0.0234], quat: [0.707107, -0.707107, 1.66015e-15, 6.45094e-15]},
      {mesh: "wrist_roll_follower_so101_v1", pos: [8.32667e-17, -0.000218214, 0.000949706], quat: [0, 1, 0, 0]},
    ],
    sites: [{name: "gripperframe", pos: [-0.0079, -0.000218121, -0.0981274], quat: [0.707107, -0, 0.707107, -2.37788e-17]}],
  },
  {
    name: "moving_jaw_so101_v1", pos: [0.0202, 0.0188, -0.0234], quat: [0.707107, 0.707107, -1.85362e-08, 1.85362e-08], joint: "gripper",
    geoms: [
      {mesh: "moving_jaw_so101_v1", pos: [-5.55112e-17, -5.55112e-17, 0.0189], quat: [1, -0, 3.00524e-16, -2.00834e-17]},
    ],
    sites: [],
  },
];

// 16 个官方 SO-101 STL（含 7.4V 主臂握把与扳机）；每个文件只 fetch 一次，网格几何在实体臂/虚影臂/主臂之间复用。
const MESH_NAMES = [
  "base_motor_holder_so101_v1", "base_so101_v2", "sts3215_03a_v1", "waveshare_mounting_plate_so101_v2",
  "motor_holder_so101_base_v1", "rotation_pitch_so101_v1", "upper_arm_so101_v1", "under_arm_so101_v1",
  "motor_holder_so101_wrist_v1", "sts3215_03a_no_horn_v1", "wrist_roll_pitch_so101_v2",
  "wrist_roll_follower_so101_v1", "moving_jaw_so101_v1",
  "wrist_roll_leader_so101_v1", "leader_handle_so101_v1", "leader_trigger_so101_v1",
];
const MESH_BASE_URL = new URL("./meshes/", import.meta.url).href;
// 并排待机时两台底座中心距 400mm：7.4V 主臂在 +Z（屏幕左侧），12V 从臂在 -Z（屏幕右侧）。
const DUAL_HALF_GAP_M = 0.20;

// 800mm x 600mm 标准实验台面：宽沿 Z、深沿 X，台面顶面严格落在 y=0。
const BENCH = {
  widthMm: 800, depthMm: 600, thicknessM: 0.024, gridStepMm: 50,
  minX: -0.10, minZ: -0.40, trimM: 0.0016, gridY: 0.0005,
};
// 12V 从臂扇形可达工作域包络（随并排/叠合切换跟随底座）。
const REACH = {innerM: 0.11, outerM: 0.38, halfAngleDeg: 105, marginM: 0.005, y: 0.0009, opacity: 0.045};

// 相机预设：position/target 给出观察方向与锚点；实际应用时按视口宽高比对整张台面自适应取景，
// 保证 800x600 台面、双臂与顶视支架（最高 800mm 立柱）完整落在画面内。
const SINGLE_VIEW_PRESETS = {
  iso: {position: [1.00, 0.66, 0.46], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  front: {position: [1.17, 0.42, 0.0], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  side: {position: [0.20, 0.46, 1.16], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  top: {position: [0.212, 1.16, 0.0], target: [0.20, 0.16, 0.0], minDistance: 0.40},
};
const DUAL_VIEW_PRESETS = {
  iso: {position: [0.98, 0.68, 0.56], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  front: {position: [1.17, 0.42, 0.0], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  side: {position: [0.20, 0.46, 1.16], target: [0.20, 0.16, 0.0], minDistance: 0.55},
  top: {position: [0.212, 1.16, 0.0], target: [0.20, 0.16, 0.0], minDistance: 0.40},
};
const CAMERA_FOV_DEG = 38;
const VIEW_FIT_MARGIN = 0.94;
const POV_CAMERA_FOV = {overhead_pov: 42, wrist_pov: 58};

// 顶视 200W UVC 工业相机（垂直视场角 42 度，4:3）与腕部 100W 相机（垂直视场角 58 度）。
const OVERHEAD_CAMERA = {vFovDeg: 42, aspect: 4 / 3, farM: 1.2, footprintY: 0.0018};
const WRIST_CAMERA = {vFovDeg: 58, aspect: 4 / 3, frustumFarM: 0.14};
// 腕部相机光心在 wrist_roll 局部系中的默认安装位（米）。该局部系里指尖指向 -Z，
// 标准 L 姿下局部 +X 竖直向上、局部 -Y 指向从臂外侧；定爪在 -X 侧，动爪在 +X 半平面内摆动，
// 两指厚度沿 Y 约 +/-8mm、夹爪基座 y 范围 [-28, 24]mm、腕滚舵机占 z ∈ [-36, -11]mm，
// 因此把紧凑机身贴在基座前外侧（y <= -15mm、z ∈ [-56, -38]mm），避开舵机与两指扫掠，
// 同时让腕部第一视角下方前景清晰带出定爪与动爪。
const WRIST_LENS_Y_M = -0.0275;
const WRIST_LENS_Z_M = -0.056;

// 台面可摆放道具与腕部相机安装偏置的参数范围（单位为毫米 / 度）。
const PROP_SPECS = {
  overhead: {
    xMm: {min: -355, max: 355, fallback: 340},
    yMm: {min: 45, max: 555, fallback: 70},
    heightMm: {min: 300, max: 800, fallback: 550},
    yawDeg: {min: -180, max: 180, fallback: -24},
    pitchDeg: {min: -90, max: 0, fallback: -70},
    visible: {fallback: true},
    showFrustum: {fallback: false},
  },
  matA: {
    xMm: {min: -335, max: 335, fallback: 105},
    yMm: {min: 55, max: 545, fallback: 350},
    yawDeg: {min: -180, max: 180, fallback: 0},
  },
  matB: {
    xMm: {min: -335, max: 335, fallback: 295},
    yMm: {min: 55, max: 545, fallback: 350},
    yawDeg: {min: -180, max: 180, fallback: 0},
  },
  wrist: {
    visible: {fallback: true},
    showFrustum: {fallback: false},
    offsetAxialMm: {min: -40, max: 40, fallback: 0},
    offsetRadialMm: {min: -40, max: 40, fallback: 0},
    pitchDeg: {min: -45, max: 45, fallback: 0},
  },
};

// 自定义 3D 相机支架（可增删、可拖拽摆放、可微调、可切 POV）的参数范围与命名约束。
const CUSTOM_CAMERA_SPECS = {
  xMm: {min: -355, max: 355, fallback: -240},
  yMm: {min: 45, max: 555, fallback: 140},
  heightMm: {min: 180, max: 800, fallback: 420},
  yawDeg: {min: -180, max: 180, fallback: 35},
  pitchDeg: {min: -90, max: 0, fallback: -45},
};
const CUSTOM_CAMERA_ID_PATTERN = /^[a-zA-Z0-9_-]{1,32}$/;
const RESERVED_PROP_IDS = ["overhead", "matA", "matB", "wrist"];
const CUSTOM_CAMERA_MAX = 8;
const CUSTOM_CAMERA_NAME_MAX = 20;
const CUSTOM_CAMERA_FOV_DEG = 48;
const CUSTOM_POV_PREFIX = "custom_pov:";
// 自定义 3D 相机视锥绘制参数：垂直视场角 48 度、4:3；远端放宽到 3m，覆盖 800mm 立柱的斜视台面投影。
const CUSTOM_CAMERA = {
  vFovDeg: CUSTOM_CAMERA_FOV_DEG,
  aspect: OVERHEAD_CAMERA.aspect,
  farM: 3.0,
  footprintY: OVERHEAD_CAMERA.footprintY,
};

// TCP 尾迹：相邻采样点位移超过 1.5mm 才追加，环形缓冲最多 600 点。
const TRAIL_MAX_POINTS = 600;
const TRAIL_MIN_STEP_M = 0.0015;

const COLORS = {
  background: "#e8edf2",
  print: "#c8963e",
  leaderSolid: "#44797c",
  servo: "#252a32",
  ghost: "#1d4ed8",
  leader: "#0f766e",
  accent: "#145c85",
  customStand: "#0f766e",
  customLed: "#38bdf8",
  matB: "#1b6e49",
  gridMajor: "#96a6b4",
  gridMinor: "#cdd7df",
  table: "#f2f5f8",
  tableEdge: "#b8c5d0",
  tableFrame: "#3f474f",
  ringHover: "#5f8dab",
  labelBg: "#f8fafc",
  labelInk: "#172b38",
  trajectory: "#1d4ed8",
};
const UI_FONT = 'system-ui, -apple-system, "Segoe UI", "Microsoft YaHei", "Noto Sans CJK SC", sans-serif';

const doc = typeof document !== "undefined" ? document : null;
const root = typeof window !== "undefined" ? window : globalThis;

function setText(id, text) {
  const node = doc ? doc.getElementById(id) : null;
  if (node) node.textContent = String(text);
}

function setHidden(id, hidden) {
  const node = doc ? doc.getElementById(id) : null;
  if (node) node.hidden = !!hidden;
}

function isServoMesh(name) {
  return name.indexOf("sts3215") === 0;
}

// ---------------------------------------------------------------- STL 解析

function parseBinaryStl(view, triCount) {
  const positions = new Float32Array(triCount * 9);
  const normals = new Float32Array(triCount * 9);
  let offset = 84;
  for (let i = 0; i < triCount; i += 1) {
    const fileNx = view.getFloat32(offset, true);
    const fileNy = view.getFloat32(offset + 4, true);
    const fileNz = view.getFloat32(offset + 8, true);
    offset += 12;
    for (let v = 0; v < 3; v += 1) {
      const base = i * 9 + v * 3;
      positions[base] = view.getFloat32(offset, true);
      positions[base + 1] = view.getFloat32(offset + 4, true);
      positions[base + 2] = view.getFloat32(offset + 8, true);
      offset += 12;
    }
    offset += 2; // attribute byte count
    const a = i * 9;
    const ax = positions[a], ay = positions[a + 1], az = positions[a + 2];
    const bx = positions[a + 3], by = positions[a + 4], bz = positions[a + 5];
    const cx = positions[a + 6], cy = positions[a + 7], cz = positions[a + 8];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const length = Math.sqrt(nx * nx + ny * ny + nz * nz);
    if (length > 1e-12) { nx /= length; ny /= length; nz /= length; }
    else { nx = fileNx; ny = fileNy; nz = fileNz; }
    for (let v = 0; v < 3; v += 1) {
      const base = i * 9 + v * 3;
      normals[base] = nx; normals[base + 1] = ny; normals[base + 2] = nz;
    }
  }
  return {positions, normals};
}

function parseAsciiStl(text) {
  const coords = [];
  const pattern = /vertex\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)/g;
  let match = pattern.exec(text);
  while (match) {
    coords.push(Number(match[1]), Number(match[2]), Number(match[3]));
    match = pattern.exec(text);
  }
  const triCount = Math.floor(coords.length / 9);
  const positions = new Float32Array(triCount * 9);
  const normals = new Float32Array(triCount * 9);
  for (let i = 0; i < triCount; i += 1) {
    const a = i * 9;
    for (let k = 0; k < 9; k += 1) positions[a + k] = coords[a + k];
    const ax = positions[a], ay = positions[a + 1], az = positions[a + 2];
    const bx = positions[a + 3], by = positions[a + 4], bz = positions[a + 5];
    const cx = positions[a + 6], cy = positions[a + 7], cz = positions[a + 8];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const length = Math.sqrt(nx * nx + ny * ny + nz * nz);
    if (length > 1e-12) { nx /= length; ny /= length; nz /= length; } else { nx = 0; ny = 0; nz = 1; }
    for (let v = 0; v < 3; v += 1) {
      const base = a + v * 3;
      normals[base] = nx; normals[base + 1] = ny; normals[base + 2] = nz;
    }
  }
  return {positions, normals};
}

function parseStl(arrayBuffer) {
  if (arrayBuffer.byteLength >= 84) {
    const view = new DataView(arrayBuffer);
    const triCount = view.getUint32(80, true);
    // 二进制 STL 的长度是确定的：80 字节头 + 4 字节计数 + 50 字节/三角。
    if (triCount > 0 && 84 + triCount * 50 === arrayBuffer.byteLength) {
      return parseBinaryStl(view, triCount);
    }
  }
  const text = new TextDecoder("utf-8").decode(arrayBuffer);
  if (/facet\s+normal/i.test(text) || /vertex/i.test(text)) return parseAsciiStl(text);
  throw new Error("无法识别的 STL 文件格式");
}

function toGeometry(parsed) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(parsed.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(parsed.normals, 3));
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

const geometryCache = new Map();

function loadGeometry(name) {
  if (!geometryCache.has(name)) {
    geometryCache.set(name, fetch(MESH_BASE_URL + name + ".stl", {cache: "no-store"})
      .then((response) => {
        if (!response.ok) throw new Error("STL 读取失败 " + response.status);
        return response.arrayBuffer();
      })
      .then(parseStl)
      .then(toGeometry));
  }
  return geometryCache.get(name);
}

// ---------------------------------------------------------------- 姿态映射

function clampNumber(value, low, high) {
  if (!Number.isFinite(value)) return low;
  return Math.min(high, Math.max(low, value));
}

function finiteNumber(value) {
  if (value === undefined || value === null || typeof value === "boolean") return null;
  if (typeof value === "string" && value.trim() === "") return null;
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

function sanitizeRaw6(raw) {
  if (!raw) return null;
  let values = null;
  if (Array.isArray(raw) && raw.length === 6) {
    values = raw.map((item) => (item && typeof item === "object" ? item.raw : item));
  } else if (typeof raw === "object") {
    values = JOINT_ORDER.map((name) => (raw[name] && typeof raw[name] === "object" ? raw[name].raw : raw[name]));
  }
  if (!values || values.some((v) => !Number.isFinite(Number(v)))) return null;
  return values.map((v) => clampNumber(Number(v), 0, 4095));
}

function softLimitFor(limitsJoints, index) {
  if (!Array.isArray(limitsJoints)) return null;
  const name = JOINT_ORDER[index];
  const row = limitsJoints.find((j) => j && j.name === name) || limitsJoints[index];
  if (!row) return null;
  const low = Number(row.min !== undefined ? row.min : row.range_min);
  const high = Number(row.max !== undefined ? row.max : row.range_max);
  if (!Number.isFinite(low) || !Number.isFinite(high) || low >= high) return null;
  return {low, high};
}

function rawToJointRad(index, raw) {
  const name = JOINT_ORDER[index];
  const range = JOINT_RANGE_RAD[name];
  const angle = JOINT_SIGN[name] * (raw - RAW_CENTER) * (TWO_PI / COUNTS_PER_REV) + JOINT_OFFSET_RAD[name];
  return clampNumber(angle, range[0], range[1]);
}

// ---------------------------------------------------------------- 机械臂装配

function createArmRig(rigId) {
  const armRoot = new THREE.Group();
  armRoot.name = "so101-arm-root";
  // MuJoCo Z-up -> Three.js Y-up。
  armRoot.rotation.x = -Math.PI / 2;
  const pivots = {};
  const frames = {};
  const slots = [];
  const baseMeshes = [];
  let parent = armRoot;
  let tcpNode = null;
  LINKS.forEach((link) => {
    const bodyFrame = new THREE.Group();
    bodyFrame.name = link.name;
    frames[link.name] = bodyFrame;
    bodyFrame.position.set(link.pos[0], link.pos[1], link.pos[2]);
    // MuJoCo 四元数顺序为 (w, x, y, z)；Three.js Quaternion.set 为 (x, y, z, w)。
    bodyFrame.quaternion.set(link.quat[1], link.quat[2], link.quat[3], link.quat[0]);
    parent.add(bodyFrame);
    let container = bodyFrame;
    if (link.joint) {
      const jointPivot = new THREE.Group();
      jointPivot.name = link.joint + "-pivot";
      bodyFrame.add(jointPivot);
      pivots[link.joint] = jointPivot;
      container = jointPivot;
    }
    const geoms = rigId === "leader" && link.name === "gripper"
      ? [
        link.geoms[0],
        {mesh: "wrist_roll_leader_so101_v1", pos: link.geoms[1].pos, quat: link.geoms[1].quat},
        {mesh: "leader_handle_so101_v1", pos: link.geoms[1].pos, quat: link.geoms[1].quat},
      ]
      : rigId === "leader" && link.name === "moving_jaw_so101_v1"
        ? [{mesh: "leader_trigger_so101_v1", pos: link.geoms[0].pos, quat: link.geoms[0].quat}]
        : link.geoms;
    geoms.forEach((geom) => {
      slots.push({geom, container, linkName: link.name, isBase: link.name === "base"});
    });
    link.sites.forEach((site) => {
      const node = new THREE.Group();
      node.name = site.name;
      node.position.set(site.pos[0], site.pos[1], site.pos[2]);
      node.quaternion.set(site.quat[1], site.quat[2], site.quat[3], site.quat[0]);
      container.add(node);
      if (site.name === "gripperframe") tcpNode = node;
    });
    parent = container;
  });

  const rig = {
    armRoot, pivots, frames, slots, baseMeshes, tcpNode, meshes: [], mode: "hidden", id: rigId, highlight: new Set(),
    setPose(rad6) {
      JOINT_ORDER.forEach((name, index) => {
        const pivot = pivots[name];
        if (pivot) pivot.rotation.z = rad6[index];
      });
    },
    setMode(mode) {
      rig.mode = mode;
      armRoot.visible = mode !== "hidden";
      rig.meshes.forEach((mesh) => applyMeshMaterial(mesh, mode, rig.highlight.has(mesh.userData.jointIndex)));
    },
    tcpWorld(target) {
      armRoot.updateMatrixWorld(true);
      return tcpNode.getWorldPosition(target);
    },
  };
  return rig;
}

let materials = null;

function buildMaterials() {
  if (materials) return materials;
  materials = {
    solidPrint: new THREE.MeshStandardMaterial({color: COLORS.print, roughness: 0.78, metalness: 0.04}),
    leaderSolidPrint: new THREE.MeshStandardMaterial({color: COLORS.leaderSolid, roughness: 0.76, metalness: 0.06}),
    solidServo: new THREE.MeshStandardMaterial({color: COLORS.servo, roughness: 0.52, metalness: 0.34}),
    ghost: new THREE.MeshStandardMaterial({
      color: COLORS.ghost, roughness: 0.6, metalness: 0.05, transparent: true, opacity: 0.26, depthWrite: false,
    }),
    leader: new THREE.MeshStandardMaterial({
      color: COLORS.leader, roughness: 0.6, metalness: 0.05, transparent: true, opacity: 0.30, depthWrite: false,
    }),
    // 关节高亮材质按 (模式, 舵机/打印件) 独立克隆，避免高亮单个关节时整臂一起变色。
    jointLit: new Map(),
  };
  return materials;
}

function meshMaterial(mode, isServo, highlight) {
  const set = buildMaterials();
  let base = null;
  if (mode === "solid") base = isServo ? set.solidServo : set.solidPrint;
  else if (mode === "leaderSolid") base = isServo ? set.solidServo : set.leaderSolidPrint;
  else if (mode === "leader") base = set.leader;
  else base = set.ghost;
  if (!highlight || (mode !== "solid" && mode !== "leaderSolid")) return base;
  const key = mode + (isServo ? "|servo" : "|print");
  let lit = set.jointLit.get(key);
  if (!lit) {
    lit = base.clone();
    lit.emissive = new THREE.Color(COLORS.accent);
    lit.emissiveIntensity = JOINT_HIGHLIGHT_INTENSITY;
    set.jointLit.set(key, lit);
  }
  return lit;
}

function applyMeshMaterial(mesh, mode, highlight) {
  const isSolid = mode === "solid" || mode === "leaderSolid";
  mesh.material = meshMaterial(mode, isServoMesh(mesh.userData.meshName), !!highlight);
  mesh.castShadow = isSolid;
  mesh.receiveShadow = isSolid;
  mesh.renderOrder = isSolid ? 0 : 2;
}

// ---------------------------------------------------------------- 引擎状态

const state = {
  ready: false,
  webgl: false,
  meshesLoaded: 0,
  meshesTotal: MESH_NAMES.length,
  meshErrors: [],
  framesRendered: 0,
  liveRaw: null,
  ghostRaw: null,
  leaderRaw: null,
  ghostVisible: true,
  standbyActive: false,
  sourceMode: "auto",
  layoutMode: "side_by_side",
  sideBySideActive: false,
  sourceLabel: "",
  limitsJoints: null,
  baseLiftM: 0,
  tcpMm: null,
  previewActive: false,
  viewName: "iso",
  activeCameraMode: "orbit",
  cameraAtPreset: true,
  sceneLayout: defaultSceneLayout(),
  propsLocked: false,
  selectedProp: null,
  hoveredProp: null,
  hoveredJoint: null,
  hoveredRig: null,
  selectedJoint: null,
  selectedRig: null,
  highlightedJoint: null,
  overheadFootprintCorners: [],
  trailVisible: true,
};

let renderer = null;
let scene = null;
let camera = null;
let controls = null;
let rigs = null;
let overheadPovCamera = null;
let wristPovCamera = null;
let customPovCamera = null;
let bench = null;
let props = null;
let wristCamera = null;
let trail = null;
let previewLine = null;
let previewRaf = 0;
let previewRestoreGhost = null;
let rafId = 0;
let drag = null;
let pressInfo = null;

const WORLD_UP = new THREE.Vector3(0, 1, 0);
const tcpVector = new THREE.Vector3();
const hitPoint = new THREE.Vector3();
const fitVector = new THREE.Vector3();
const poseVector = new THREE.Vector3();
const raycaster = new THREE.Raycaster();
const pointerNdc = {x: 0, y: 0};
const dragPlane = new THREE.Plane(WORLD_UP, 0);
const callbacks = {
  onLayoutChange: null,
  onPropSelect: null,
  onJointHover: null,
  onJointSelect: null,
  onCameraModeChange: null,
};
const callbackErrors = new Set();

function emit(name, ...args) {
  const handler = callbacks[name];
  if (typeof handler !== "function") return;
  try {
    handler(...args);
  } catch (error) {
    // 前端回调异常不反灌进 3D 循环；每个回调只报告一次，避免逐帧刷屏。
    if (!callbackErrors.has(name)) {
      callbackErrors.add(name);
      if (root.console && root.console.error) {
        root.console.error("SO101Viewer 回调 " + name + " 异常: " + (error && error.message ? error.message : String(error)));
      }
    }
  }
}

function formatMm(value) {
  return (value * 1000).toFixed(1);
}

// ---------------------------------------------------------------- 场景布局（道具与腕部相机参数）

function defaultSceneLayout() {
  const layout = {};
  Object.keys(PROP_SPECS).forEach((key) => {
    const spec = PROP_SPECS[key];
    const entry = {};
    Object.keys(spec).forEach((field) => { entry[field] = spec[field].fallback; });
    layout[key] = entry;
  });
  layout.customCameras = [];
  return layout;
}

function normalizeCustomCameraName(value, id) {
  const text = typeof value === "string" ? value.trim().slice(0, CUSTOM_CAMERA_NAME_MAX) : "";
  return text || String(id).slice(0, CUSTOM_CAMERA_NAME_MAX);
}

// 解析外部传入的自定义 3D 相机列表：非法 id、保留字与重复 id 一律丢弃，最多保留 8 台。
function normalizeCustomCameras(input) {
  const out = [];
  if (!Array.isArray(input)) return out;
  const seen = new Set();
  for (let i = 0; i < input.length && out.length < CUSTOM_CAMERA_MAX; i += 1) {
    const item = input[i];
    if (!item || typeof item !== "object") continue;
    const id = typeof item.id === "string" ? item.id : "";
    if (!CUSTOM_CAMERA_ID_PATTERN.test(id)) continue;
    if (RESERVED_PROP_IDS.indexOf(id) !== -1) continue;
    if (seen.has(id)) continue;
    seen.add(id);
    const entry = {id, name: normalizeCustomCameraName(item.name, id)};
    Object.keys(CUSTOM_CAMERA_SPECS).forEach((field) => {
      const rule = CUSTOM_CAMERA_SPECS[field];
      const number = finiteNumber(item[field]);
      entry[field] = number === null ? rule.fallback : clampNumber(number, rule.min, rule.max);
    });
    // 读入时 showFrustum 优先于别名 frustum；输出同时带两个字段。
    const flag = item.showFrustum !== undefined && item.showFrustum !== null ? item.showFrustum : item.frustum;
    entry.showFrustum = flag === undefined || flag === null ? false : !!flag;
    entry.frustum = entry.showFrustum;
    out.push(entry);
  }
  return out;
}

function copyCustomCamera(entry) {
  const showFrustum = !!entry.showFrustum;
  return {
    id: entry.id,
    name: normalizeCustomCameraName(entry.name, entry.id),
    xMm: round1(entry.xMm),
    yMm: round1(entry.yMm),
    heightMm: round1(entry.heightMm),
    yawDeg: round1(entry.yawDeg),
    pitchDeg: round1(entry.pitchDeg),
    showFrustum,
    frustum: showFrustum,
  };
}

// 只接收传入的字段，未传入或非法的字段保留当前值；数值一律钳制到对应范围。
// 同时兼容 app.js 的别名字段：overhead.frustum / wrist.frustum、顶层 locked 与 trailEnabled / trail。
function mergeSceneLayout(current, input) {
  const hasInput = input && typeof input === "object";
  if (hasInput) {
    if (typeof input.locked === "boolean") state.propsLocked = input.locked;
    const incomingTrail = input.trailEnabled !== undefined ? input.trailEnabled : input.trail;
    if (typeof incomingTrail === "boolean") state.trailVisible = incomingTrail;
  }
  const next = {};
  Object.keys(PROP_SPECS).forEach((key) => {
    const spec = PROP_SPECS[key];
    const source = hasInput && input[key] && typeof input[key] === "object" ? input[key] : {};
    const entry = {};
    Object.keys(spec).forEach((field) => {
      const rule = spec[field];
      let value = source[field];
      if (field === "showFrustum" && value === undefined && source.frustum !== undefined) {
        value = source.frustum;
      }
      if (typeof rule.fallback === "boolean") {
        entry[field] = value === undefined ? current[key][field] : !!value;
      } else {
        const number = finiteNumber(value);
        entry[field] = number === null ? current[key][field] : clampNumber(number, rule.min, rule.max);
      }
    });
    next[key] = entry;
  });
  // 自定义 3D 相机列表：只有传入数组时才解析更新，否则保留当前列表（从而支持删除）。
  next.customCameras = hasInput && Array.isArray(input.customCameras)
    ? normalizeCustomCameras(input.customCameras)
    : (current && Array.isArray(current.customCameras) ? current.customCameras : []);
  return next;
}

function round1(value) {
  return Math.round(Number(value) * 10) / 10;
}

function copySceneLayout() {
  const layout = state.sceneLayout;
  const overheadFrustum = !!layout.overhead.showFrustum;
  const wristFrustum = !!layout.wrist.showFrustum;
  return {
    overhead: {
      xMm: round1(layout.overhead.xMm),
      yMm: round1(layout.overhead.yMm),
      heightMm: round1(layout.overhead.heightMm),
      yawDeg: round1(layout.overhead.yawDeg),
      pitchDeg: round1(layout.overhead.pitchDeg),
      visible: !!layout.overhead.visible,
      showFrustum: overheadFrustum,
      frustum: overheadFrustum,
    },
    matA: {
      xMm: round1(layout.matA.xMm),
      yMm: round1(layout.matA.yMm),
      yawDeg: round1(layout.matA.yawDeg),
    },
    matB: {
      xMm: round1(layout.matB.xMm),
      yMm: round1(layout.matB.yMm),
      yawDeg: round1(layout.matB.yawDeg),
    },
    wrist: {
      visible: !!layout.wrist.visible,
      showFrustum: wristFrustum,
      frustum: wristFrustum,
      offsetAxialMm: round1(layout.wrist.offsetAxialMm),
      offsetRadialMm: round1(layout.wrist.offsetRadialMm),
      pitchDeg: round1(layout.wrist.pitchDeg),
    },
    customCameras: Array.isArray(layout.customCameras) ? layout.customCameras.map(copyCustomCamera) : [],
    locked: !!state.propsLocked,
    trailEnabled: !!state.trailVisible,
    trail: !!state.trailVisible,
  };
}

// ---------------------------------------------------------------- 台面坐标换算

function benchToWorld(xMm, yMm) {
  return {x: BENCH.minX + yMm / 1000, z: -xMm / 1000};
}

function worldToBench(worldX, worldZ) {
  return {xMm: -worldZ * 1000, yMm: (worldX - BENCH.minX) * 1000};
}

// ---------------------------------------------------------------- Canvas 纹理工具

function makeCanvasTexture(width, height, draw) {
  if (!doc || !doc.createElement) return null;
  const canvas = doc.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext && canvas.getContext("2d");
  if (!ctx) return null;
  draw(ctx, width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  if (renderer && renderer.capabilities && renderer.capabilities.getMaxAnisotropy) {
    texture.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  }
  return texture;
}

// ---------------------------------------------------------------- 800x600 标准实验台面与夹具位

function createGroundLabelPlate(text, accentColor, xPos, zOffset) {
  const texture = makeCanvasTexture(512, 112, (ctx, w, h) => {
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = COLORS.labelBg;
    ctx.fillRect(4, 4, w - 8, h - 8);
    ctx.fillStyle = accentColor;
    ctx.fillRect(4, 4, 18, h - 8);
    ctx.strokeStyle = accentColor;
    ctx.lineWidth = 5;
    ctx.strokeRect(4, 4, w - 8, h - 8);
    ctx.fillStyle = COLORS.labelInk;
    ctx.font = "700 40px " + UI_FONT;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, w / 2 + 8, h / 2 + 2);
  });
  if (!texture) return null;
  const plate = new THREE.Mesh(
    new THREE.PlaneGeometry(0.22, 0.048),
    new THREE.MeshBasicMaterial({map: texture, transparent: true, depthWrite: false}),
  );
  plate.rotation.order = "YXZ";
  plate.rotation.x = -Math.PI / 2;
  plate.rotation.y = Math.PI / 2;
  plate.position.set(xPos, 0.0016, zOffset);
  plate.renderOrder = 2;
  return plate;
}

function createFrontRulerStrip() {
  const texture = makeCanvasTexture(1600, 76, (ctx, w, h) => {
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "rgba(242, 245, 248, 0.88)";
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = COLORS.gridMajor;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, h - 2);
    ctx.lineTo(w, h - 2);
    ctx.stroke();

    const pxPerMm = w / BENCH.widthMm;
    for (let mm = 0; mm <= BENCH.widthMm; mm += 10) {
      const x = mm * pxPerMm;
      const major = mm % 100 === 0;
      const mid = mm % 50 === 0;
      const tickH = major ? 22 : mid ? 14 : 8;
      ctx.strokeStyle = major ? "#5b6d7c" : "#8fa0ad";
      ctx.lineWidth = major ? 2.4 : 1.4;
      ctx.beginPath();
      ctx.moveTo(x, h - 2);
      ctx.lineTo(x, h - 2 - tickH);
      ctx.stroke();
      if (major && mm > 0 && mm < BENCH.widthMm) {
        ctx.fillStyle = "#485966";
        ctx.font = "600 18px " + UI_FONT;
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";
        ctx.fillText(String(mm), x, h - 25);
      }
    }
    ctx.fillStyle = "#485966";
    ctx.font = "600 18px " + UI_FONT;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("0", 6, h - 25);
    ctx.textAlign = "right";
    ctx.fillText("800 mm", w - 6, h - 25);

    ctx.fillStyle = "#364958";
    ctx.font = "700 20px " + UI_FONT;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    ctx.fillText("800 × 600 mm 标准实验台面 · 50mm 刻度", 16, 6);
  });
  if (!texture) return null;
  const strip = new THREE.Mesh(
    new THREE.PlaneGeometry(BENCH.widthMm / 1000, 0.036),
    new THREE.MeshBasicMaterial({map: texture, transparent: true, depthWrite: false}),
  );
  strip.rotation.order = "YXZ";
  strip.rotation.x = -Math.PI / 2;
  strip.rotation.y = Math.PI / 2;
  strip.position.set(BENCH.minX + BENCH.depthMm / 1000 - 0.018, 0.0007, 0);
  strip.renderOrder = 1;
  return strip;
}

function createSideRulerStrip() {
  const texture = makeCanvasTexture(1200, 60, (ctx, w, h) => {
    ctx.clearRect(0, 0, w, h);
    const pxPerMm = w / BENCH.depthMm;
    for (let mm = 0; mm <= BENCH.depthMm; mm += 10) {
      const x = mm * pxPerMm;
      const major = mm % 100 === 0;
      const mid = mm % 50 === 0;
      const tickH = major ? 20 : mid ? 12 : 7;
      ctx.strokeStyle = major ? "#5b6d7c" : "#8fa0ad";
      ctx.lineWidth = major ? 2.2 : 1.3;
      ctx.beginPath();
      ctx.moveTo(x, h - 2);
      ctx.lineTo(x, h - 2 - tickH);
      ctx.stroke();
      if (major && mm > 0 && mm < BENCH.depthMm) {
        ctx.fillStyle = "#485966";
        ctx.font = "600 18px " + UI_FONT;
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";
        ctx.fillText(String(mm), x, h - 24);
      }
    }
    ctx.fillStyle = "#485966";
    ctx.font = "600 17px " + UI_FONT;
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("0", 6, h - 24);
    ctx.textAlign = "right";
    ctx.fillText("600 mm", w - 6, h - 24);
  });
  if (!texture) return null;
  const depthM = BENCH.depthMm / 1000;
  const strip = new THREE.Mesh(
    new THREE.PlaneGeometry(depthM, 0.030),
    new THREE.MeshBasicMaterial({map: texture, transparent: true, depthWrite: false}),
  );
  strip.rotation.x = -Math.PI / 2;
  strip.position.set(BENCH.minX + depthM / 2, 0.0007, -BENCH.minZ - 0.015);
  strip.renderOrder = 1;
  return strip;
}

// 边缘 4 寸木工夹安装位标识与工业 F 夹几何体（严格位于台面后缘 x <= -0.068m，与底座零干涉）。
function createClampFixture(zPos, mats) {
  const group = new THREE.Group();
  group.name = "so101-clamp-fixture";
  group.position.set(0, 0, zPos);

  const rearX = BENCH.minX;
  // 台面印刷夹具区方框（x ∈ [-0.098, -0.056], z ∈ [-0.034, +0.034]）。
  const decalTex = makeCanvasTexture(256, 160, (ctx, w, h) => {
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "rgba(20, 92, 133, 0.06)";
    ctx.fillRect(6, 6, w - 12, h - 12);
    ctx.strokeStyle = COLORS.accent;
    ctx.lineWidth = 5;
    ctx.setLineDash([14, 8]);
    ctx.strokeRect(6, 6, w - 12, h - 12);
    ctx.setLineDash([]);
    ctx.fillStyle = COLORS.accent;
    ctx.font = '700 32px ' + UI_FONT;
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.fillText('4" 夹具位', w / 2, h - 14);
  });
  if (decalTex) {
    const decal = new THREE.Mesh(
      new THREE.PlaneGeometry(0.072, 0.052),
      new THREE.MeshBasicMaterial({map: decalTex, transparent: true, depthWrite: false}),
    );
    decal.rotation.order = "YXZ";
    decal.rotation.x = -Math.PI / 2;
    decal.rotation.y = Math.PI / 2;
    decal.position.set(rearX + 0.028, 0.0011, 0);
    decal.renderOrder = 1;
    group.add(decal);
  }

  // 垂直钢轨（位于台面后缘外侧 x = -0.112）。
  const rail = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.082, 0.016), mats.steel);
  rail.position.set(rearX - 0.012, -0.016, 0);
  rail.castShadow = true;
  group.add(rail);

  // 上压臂与防滑压垫（压垫落在 x ∈ [-0.092, -0.068]、y = 0.004，严格贴合 y=0 台面）。
  const upperArm = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.008, 0.016), mats.body);
  upperArm.position.set(rearX + 0.009, 0.014, 0);
  upperArm.castShadow = true;
  group.add(upperArm);

  const upperPad = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.008, 0.022), mats.pad);
  upperPad.position.set(rearX + 0.020, 0.004, 0);
  upperPad.castShadow = true;
  group.add(upperPad);

  // 下滑块、丝杆与拧紧旋钮（位于台面底面 y = -BENCH.thicknessM 下方）。
  const lowerJaw = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.010, 0.018), mats.body);
  lowerJaw.position.set(rearX + 0.008, -BENCH.thicknessM - 0.014, 0);
  group.add(lowerJaw);

  const lowerPad = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.006, 0.020), mats.pad);
  lowerPad.position.set(rearX + 0.020, -BENCH.thicknessM - 0.003, 0);
  group.add(lowerPad);

  const screw = new THREE.Mesh(new THREE.CylinderGeometry(0.0035, 0.0035, 0.028, 12), mats.steel);
  screw.position.set(rearX + 0.020, -BENCH.thicknessM - 0.022, 0);
  group.add(screw);

  const knob = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.008, 0.016, 16), mats.knob);
  knob.position.set(rearX + 0.020, -BENCH.thicknessM - 0.042, 0);
  group.add(knob);

  return group;
}

// 扇形可达工作域包络（按从臂底座位置生成，并将每条径向射线严格裁剪在台面矩形内）。
function buildReachEnvelope(followerZ) {
  const group = new THREE.Group();
  group.name = "so101-reach-envelope";
  const minX = BENCH.minX + REACH.marginM;
  const maxX = BENCH.minX + BENCH.depthMm / 1000 - REACH.marginM;
  const minZ = BENCH.minZ + REACH.marginM;
  const maxZ = BENCH.minZ + BENCH.widthMm / 1000 - REACH.marginM;
  const steps = 84;
  const halfRad = REACH.halfAngleDeg * DEG;
  const innerPts = [];
  const outerPts = [];

  for (let i = 0; i <= steps; i += 1) {
    const theta = -halfRad + (2 * halfRad * i) / steps;
    const dx = Math.cos(theta);
    const dz = Math.sin(theta);
    let tX = Infinity;
    if (dx > 1e-6) tX = (maxX - 0) / dx;
    else if (dx < -1e-6) tX = (minX - 0) / dx;
    let tZ = Infinity;
    if (dz > 1e-6) tZ = (maxZ - followerZ) / dz;
    else if (dz < -1e-6) tZ = (minZ - followerZ) / dz;
    const rMax = Math.max(0, Math.min(tX, tZ));
    const rOut = Math.min(REACH.outerM, rMax);
    const rIn = Math.min(REACH.innerM, rOut);
    outerPts.push([rOut * dx, followerZ + rOut * dz]);
    innerPts.push([rIn * dx, followerZ + rIn * dz]);
  }

  const fillPositions = [];
  for (let i = 0; i < steps; i += 1) {
    const aIn = innerPts[i];
    const bIn = innerPts[i + 1];
    const aOut = outerPts[i];
    const bOut = outerPts[i + 1];
    fillPositions.push(
      aIn[0], REACH.y, aIn[1],
      aOut[0], REACH.y, aOut[1],
      bOut[0], REACH.y, bOut[1],
      aIn[0], REACH.y, aIn[1],
      bOut[0], REACH.y, bOut[1],
      bIn[0], REACH.y, bIn[1],
    );
  }
  const fillGeo = new THREE.BufferGeometry();
  fillGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(fillPositions), 3));
  const fillMesh = new THREE.Mesh(
    fillGeo,
    new THREE.MeshBasicMaterial({
      color: COLORS.accent,
      transparent: true,
      opacity: REACH.opacity,
      depthWrite: false,
      side: THREE.DoubleSide,
    }),
  );
  fillMesh.renderOrder = 1;
  group.add(fillMesh);

  const loopPositions = [];
  for (let i = 0; i <= steps; i += 1) loopPositions.push(outerPts[i][0], REACH.y + 0.0002, outerPts[i][1]);
  for (let i = steps; i >= 0; i -= 1) loopPositions.push(innerPts[i][0], REACH.y + 0.0002, innerPts[i][1]);
  const loopGeo = new THREE.BufferGeometry();
  loopGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(loopPositions), 3));
  const outline = new THREE.LineLoop(
    loopGeo,
    new THREE.LineBasicMaterial({color: COLORS.accent, transparent: true, opacity: 0.62}),
  );
  outline.renderOrder = 2;
  group.add(outline);

  return group;
}

function buildBench() {
  const group = new THREE.Group();
  group.name = "so101-workbench";
  const widthM = BENCH.widthMm / 1000;
  const depthM = BENCH.depthMm / 1000;
  const centerX = BENCH.minX + depthM / 2;
  const maxX = BENCH.minX + depthM;
  const maxZ = BENCH.minZ + widthM;

  // 台面板（顶面严格 y=0，冷灰哑光实验台面）。
  const slabMat = new THREE.MeshStandardMaterial({color: COLORS.table, roughness: 0.88, metalness: 0.02});
  const slab = new THREE.Mesh(new THREE.BoxGeometry(depthM, BENCH.thicknessM, widthM), slabMat);
  slab.position.set(centerX, -BENCH.thicknessM / 2, 0);
  slab.receiveShadow = true;
  group.add(slab);

  // 拉丝金属包边与深色台下承重框架。
  const trimMat = new THREE.MeshStandardMaterial({color: COLORS.tableEdge, roughness: 0.42, metalness: 0.36});
  const trimH = BENCH.thicknessM - 0.002;
  const trimT = BENCH.trimM;
  const trimY = -BENCH.thicknessM / 2 - 0.0006;
  const frontTrim = new THREE.Mesh(new THREE.BoxGeometry(trimT, trimH, widthM + trimT * 2), trimMat);
  frontTrim.position.set(maxX + trimT / 2, trimY, 0);
  const rearTrim = new THREE.Mesh(new THREE.BoxGeometry(trimT, trimH, widthM + trimT * 2), trimMat);
  rearTrim.position.set(BENCH.minX - trimT / 2, trimY, 0);
  const leftTrim = new THREE.Mesh(new THREE.BoxGeometry(depthM, trimH, trimT), trimMat);
  leftTrim.position.set(centerX, trimY, maxZ + trimT / 2);
  const rightTrim = new THREE.Mesh(new THREE.BoxGeometry(depthM, trimH, trimT), trimMat);
  rightTrim.position.set(centerX, trimY, BENCH.minZ - trimT / 2);
  group.add(frontTrim, rearTrim, leftTrim, rightTrim);

  const frameMat = new THREE.MeshStandardMaterial({color: COLORS.tableFrame, roughness: 0.72, metalness: 0.24});
  const underFrame = new THREE.Mesh(new THREE.BoxGeometry(depthM - 0.04, 0.026, widthM - 0.04), frameMat);
  underFrame.position.set(centerX, -BENCH.thicknessM - 0.013, 0);
  group.add(underFrame);

  // 50mm 台面刻度网格（16x12，严格限定在台面边界内，每 100mm 为主线）。
  const majorVerts = [];
  const minorVerts = [];
  const stepM = BENCH.gridStepMm / 1000;
  const xCount = Math.round(BENCH.depthMm / BENCH.gridStepMm);
  const zCount = Math.round(BENCH.widthMm / BENCH.gridStepMm);
  for (let i = 0; i <= xCount; i += 1) {
    const x = BENCH.minX + i * stepM;
    const target = i % 2 === 0 ? majorVerts : minorVerts;
    target.push(x, BENCH.gridY, BENCH.minZ, x, BENCH.gridY, maxZ);
  }
  for (let j = 0; j <= zCount; j += 1) {
    const z = BENCH.minZ + j * stepM;
    const target = j % 2 === 0 ? majorVerts : minorVerts;
    target.push(BENCH.minX, BENCH.gridY, z, maxX, BENCH.gridY, z);
  }
  const makeGridLines = (verts, color) => {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(verts), 3));
    return new THREE.LineSegments(geo, new THREE.LineBasicMaterial({color}));
  };
  group.add(makeGridLines(minorVerts, COLORS.gridMinor));
  group.add(makeGridLines(majorVerts, COLORS.gridMajor));

  const frontRuler = createFrontRulerStrip();
  if (frontRuler) group.add(frontRuler);
  const sideRuler = createSideRulerStrip();
  if (sideRuler) group.add(sideRuler);

  // 夹具共享材质。
  const clampMats = {
    steel: new THREE.MeshStandardMaterial({color: "#697682", roughness: 0.34, metalness: 0.68}),
    body: new THREE.MeshStandardMaterial({color: "#36414c", roughness: 0.52, metalness: 0.32}),
    pad: new THREE.MeshStandardMaterial({color: COLORS.servo, roughness: 0.86, metalness: 0.04}),
    knob: new THREE.MeshStandardMaterial({color: COLORS.print, roughness: 0.62, metalness: 0.08}),
  };

  // 单臂/叠合底座环 + 居中 4 寸木工夹 + 铭牌（铭牌置于前缘 x=0.432，避开机械臂与标定垫）。
  const padFillMat = new THREE.MeshStandardMaterial({color: "#eaf0f5", roughness: 0.9, metalness: 0.0});
  const singleGroup = new THREE.Group();
  singleGroup.name = "so101-single-pad";
  const singlePad = new THREE.Mesh(new THREE.CircleGeometry(0.082, 56), padFillMat);
  singlePad.rotation.x = -Math.PI / 2;
  singlePad.position.set(0, 0.0006, 0);
  singlePad.receiveShadow = true;
  singleGroup.add(singlePad);
  const singleRing = new THREE.Mesh(
    new THREE.RingGeometry(0.080, 0.086, 56),
    new THREE.MeshStandardMaterial({color: COLORS.gridMajor, roughness: 0.8, metalness: 0.05}),
  );
  singleRing.rotation.x = -Math.PI / 2;
  singleRing.position.set(0, 0.0010, 0);
  singleGroup.add(singleRing);
  singleGroup.add(createClampFixture(0, clampMats));
  const singlePlate = createGroundLabelPlate("SO-101 · 居中位", COLORS.accent, 0.432, 0);
  if (singlePlate) singleGroup.add(singlePlate);

  // 双臂并排底座环 + 双 4 寸木工夹 + 中分线 + 前缘铭牌。
  const dualGroup = new THREE.Group();
  dualGroup.name = "so101-dual-stage";
  const addBay = (zOffset, accentColor, labelText) => {
    const pad = new THREE.Mesh(new THREE.CircleGeometry(0.080, 56), padFillMat);
    pad.rotation.x = -Math.PI / 2;
    pad.position.set(0, 0.0006, zOffset);
    pad.receiveShadow = true;
    dualGroup.add(pad);
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.078, 0.085, 56),
      new THREE.MeshStandardMaterial({color: accentColor, roughness: 0.72, metalness: 0.08}),
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(0, 0.0010, zOffset);
    dualGroup.add(ring);
    dualGroup.add(createClampFixture(zOffset, clampMats));
    const plate = createGroundLabelPlate(labelText, accentColor, 0.432, zOffset);
    if (plate) dualGroup.add(plate);
  };
  addBay(DUAL_HALF_GAP_M, COLORS.leaderSolid, "7.4V 主臂 · 只读");
  addBay(-DUAL_HALF_GAP_M, COLORS.print, "12V 从臂");
  const divider = new THREE.Mesh(
    new THREE.PlaneGeometry(depthM - 0.044, 0.003),
    new THREE.MeshBasicMaterial({color: COLORS.gridMajor}),
  );
  divider.rotation.x = -Math.PI / 2;
  divider.position.set(BENCH.minX + (depthM - 0.044) / 2 + 0.004, 0.0011, 0);
  dualGroup.add(divider);
  dualGroup.visible = false;

  // 预构建单臂/并排两份从臂可达域扇形包络，切换排布时零分配瞬切。
  const reachSingle = buildReachEnvelope(0);
  const reachDual = buildReachEnvelope(-DUAL_HALF_GAP_M);
  reachDual.visible = false;

  group.add(singleGroup, dualGroup, reachSingle, reachDual);
  scene.add(group);
  return {group, singleGroup, dualGroup, reachSingle, reachDual};
}

// ---------------------------------------------------------------- 可拖拽台面道具（顶视支架 + A/B 标定垫）

function createSelectionOutline(widthX, widthZ, colorHex) {
  const hx = widthX / 2;
  const hz = widthZ / 2;
  const y = 0.0020;
  const pts = new Float32Array([
    -hx, y, -hz,
    hx, y, -hz,
    hx, y, hz,
    -hx, y, hz,
  ]);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(pts, 3));
  const mat = new THREE.LineBasicMaterial({color: colorHex, transparent: true, opacity: 0.45});
  const loop = new THREE.LineLoop(geo, mat);
  loop.renderOrder = 3;
  return loop;
}

// 台面名牌绘制（自定义 3D 相机专用），改名后原地重绘。
function drawStandLabel(ctx, w, h, text, accentColor) {
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = COLORS.labelBg;
  ctx.fillRect(4, 4, w - 8, h - 8);
  ctx.fillStyle = accentColor;
  ctx.fillRect(4, 4, 16, h - 8);
  ctx.strokeStyle = accentColor;
  ctx.lineWidth = 5;
  ctx.strokeRect(4, 4, w - 8, h - 8);
  ctx.fillStyle = COLORS.labelInk;
  ctx.font = "700 44px " + UI_FONT;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(String(text || ""), w / 2 + 8, h / 2 + 2, w - 44);
}

// 通用相机支架道具：顶视 200W 相机与自定义 3D 相机共用同一套
// 底座 / 立柱 / 悬臂 / 云台 / 镜头 / 光心节点 / 视锥与台面投影框。
function buildCameraStandProp(propId, pickables, options) {
  const opts = options && typeof options === "object" ? options : {};
  const isCustom = opts.variant === "custom";
  const accentColor = opts.accentColor || COLORS.accent;
  const ledColor = opts.ledColor || "#22c55e";
  const labelText = typeof opts.label === "string" ? opts.label : "";

  const rootGroup = new THREE.Group();
  rootGroup.name = "so101-prop-" + propId;

  const baseMat = new THREE.MeshStandardMaterial({color: "#36404a", roughness: 0.46, metalness: 0.44});
  const aluMat = new THREE.MeshStandardMaterial({color: "#b4c0ca", roughness: 0.34, metalness: 0.56});
  const clampMat = new THREE.MeshStandardMaterial({color: "#2b323b", roughness: 0.52, metalness: 0.30});
  const camBodyMat = new THREE.MeshStandardMaterial({color: COLORS.servo, roughness: 0.48, metalness: 0.36});
  const lensBarrelMat = new THREE.MeshStandardMaterial({color: "#181d22", roughness: 0.32, metalness: 0.52});
  const lensGlassMat = new THREE.MeshStandardMaterial({color: "#1b4965", roughness: 0.14, metalness: 0.72});
  const ledMat = new THREE.MeshBasicMaterial({color: ledColor});

  const tagPick = (mesh) => {
    mesh.userData.propId = propId;
    pickables.push(mesh);
    return mesh;
  };

  // 配重阳极氧化铝底座（84 x 10 x 84 mm）。
  const basePlate = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.084, 0.010, 0.084), baseMat));
  basePlate.position.y = 0.005;
  basePlate.castShadow = true;
  basePlate.receiveShadow = true;
  rootGroup.add(basePlate);

  const collar = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.008, 0.036), clampMat));
  collar.position.y = 0.014;
  collar.castShadow = true;
  rootGroup.add(collar);

  // 透明底座拾取扩边，提升鼠标点击容错。
  const hitPad = tagPick(new THREE.Mesh(
    new THREE.BoxGeometry(0.106, 0.020, 0.106),
    new THREE.MeshBasicMaterial({transparent: true, opacity: 0, depthWrite: false}),
  ));
  hitPad.position.y = 0.010;
  rootGroup.add(hitPad);

  // 20x20 铝型材立柱（动态按 heightMm 缩放）。
  const column = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.020, 1.0, 0.020), aluMat));
  column.castShadow = true;
  rootGroup.add(column);

  // 顶部转台与 88mm 悬臂。
  const headGroup = new THREE.Group();
  headGroup.name = "so101-" + propId + "-head";
  rootGroup.add(headGroup);

  const topBracket = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.030, 0.028, 0.030), clampMat));
  topBracket.castShadow = true;
  headGroup.add(topBracket);

  const cantilever = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.094, 0.014, 0.016), aluMat));
  cantilever.position.set(0.044, 0, 0);
  cantilever.castShadow = true;
  headGroup.add(cantilever);

  const yoke = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.018, 0.024), clampMat));
  yoke.position.set(0.088, -0.008, 0);
  headGroup.add(yoke);

  // 云台转轴：rotation.y = -PI/2 使相机局部 -Z 沿悬臂 +X、局部 +Y 竖直向上。
  const gimbalPivot = new THREE.Group();
  gimbalPivot.position.set(0.088, -0.014, 0);
  gimbalPivot.rotation.y = -Math.PI / 2;
  headGroup.add(gimbalPivot);

  const pitchPivot = new THREE.Group();
  gimbalPivot.add(pitchPivot);

  const cameraVisual = new THREE.Group();
  cameraVisual.name = "so101-" + propId + "-camera-visual";
  pitchPivot.add(cameraVisual);

  const camHousing = tagPick(new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.026, 0.044), camBodyMat));
  camHousing.position.set(0, 0, 0.012);
  camHousing.castShadow = true;
  cameraVisual.add(camHousing);

  const lensBarrel = tagPick(new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.010, 0.012, 20), lensBarrelMat));
  lensBarrel.rotation.x = Math.PI / 2;
  lensBarrel.position.set(0, 0, -0.016);
  cameraVisual.add(lensBarrel);

  const lensGlass = new THREE.Mesh(new THREE.CircleGeometry(0.0068, 20), lensGlassMat);
  lensGlass.rotation.y = Math.PI;
  lensGlass.position.set(0, 0, -0.0222);
  cameraVisual.add(lensGlass);

  const led = new THREE.Mesh(new THREE.BoxGeometry(0.003, 0.003, 0.002), ledMat);
  led.position.set(0.009, 0.008, -0.0105);
  cameraVisual.add(led);

  const lensNode = new THREE.Group();
  lensNode.name = "so101-" + propId + "-lens-node";
  lensNode.position.set(0, 0, -0.0225);
  pitchPivot.add(lensNode);

  // 底座悬停/选中环（锁定时自动隐藏）。
  const hoverRing = new THREE.Mesh(
    new THREE.RingGeometry(0.060, 0.067, 48),
    new THREE.MeshBasicMaterial({color: COLORS.ringHover, transparent: true, opacity: 0.34, depthWrite: false}),
  );
  hoverRing.rotation.x = -Math.PI / 2;
  hoverRing.position.y = 0.0014;
  hoverRing.renderOrder = 3;
  rootGroup.add(hoverRing);

  // 实时视锥与台面投影高亮区（世界坐标系动态更新）。
  const frustumGroup = new THREE.Group();
  frustumGroup.name = "so101-" + propId + "-frustum";

  const wireGeo = new THREE.BufferGeometry();
  wireGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(16 * 3), 3));
  const wireLines = new THREE.LineSegments(
    wireGeo,
    new THREE.LineBasicMaterial({color: accentColor, transparent: true, opacity: 0.55}),
  );
  wireLines.renderOrder = 3;
  frustumGroup.add(wireLines);

  const sidesGeo = new THREE.BufferGeometry();
  sidesGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(12 * 3), 3));
  const sidesMesh = new THREE.Mesh(
    sidesGeo,
    new THREE.MeshBasicMaterial({
      color: accentColor, transparent: true, opacity: 0.045, depthWrite: false, side: THREE.DoubleSide,
    }),
  );
  sidesMesh.renderOrder = 2;
  frustumGroup.add(sidesMesh);

  const footprintFillGeo = new THREE.BufferGeometry();
  footprintFillGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * 3), 3));
  const footprintFill = new THREE.Mesh(
    footprintFillGeo,
    new THREE.MeshBasicMaterial({
      color: accentColor, transparent: true, opacity: 0.11, depthWrite: false, side: THREE.DoubleSide,
    }),
  );
  footprintFill.renderOrder = 2;
  frustumGroup.add(footprintFill);

  const footprintBorderGeo = new THREE.BufferGeometry();
  footprintBorderGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(4 * 3), 3));
  const footprintBorder = new THREE.LineLoop(
    footprintBorderGeo,
    new THREE.LineBasicMaterial({color: accentColor, transparent: true, opacity: 0.85}),
  );
  footprintBorder.renderOrder = 3;
  frustumGroup.add(footprintBorder);

  // 自定义 3D 相机：立柱顶部色环、机身顶部标识条与台面名牌，与主顶视支架一眼可辨。
  let namePlate = null;
  let nameTexture = null;
  if (isCustom) {
    const collarBand = tagPick(new THREE.Mesh(
      new THREE.BoxGeometry(0.026, 0.006, 0.026),
      new THREE.MeshBasicMaterial({color: accentColor}),
    ));
    collarBand.position.set(0, -0.026, 0);
    headGroup.add(collarBand);

    const bodyBadge = tagPick(new THREE.Mesh(
      new THREE.BoxGeometry(0.014, 0.003, 0.018),
      new THREE.MeshBasicMaterial({color: accentColor}),
    ));
    bodyBadge.position.set(0, 0.0145, 0.012);
    cameraVisual.add(bodyBadge);

    nameTexture = makeCanvasTexture(384, 96, (ctx, w, h) => drawStandLabel(ctx, w, h, labelText, accentColor));
    if (nameTexture) {
      namePlate = tagPick(new THREE.Mesh(
        new THREE.PlaneGeometry(0.076, 0.019),
        new THREE.MeshBasicMaterial({map: nameTexture, transparent: true, depthWrite: false}),
      ));
      namePlate.rotation.order = "YXZ";
      namePlate.rotation.x = -Math.PI / 2;
      namePlate.rotation.y = Math.PI / 2;
      namePlate.position.set(0.106, 0.0016, 0);
      namePlate.renderOrder = 2;
      rootGroup.add(namePlate);
    }
  }

  scene.add(rootGroup, frustumGroup);
  return {
    id: propId,
    root: rootGroup,
    column,
    headGroup,
    pitchPivot,
    cameraVisual,
    lensNode,
    hoverRing,
    frustumGroup,
    wireGeo,
    sidesGeo,
    footprintFillGeo,
    footprintBorderGeo,
    accentColor,
    namePlate,
    nameTexture,
    labelText,
  };
}

function buildMatProp(propId, titleText, accentColor, pickables) {
  const group = new THREE.Group();
  group.name = "so101-prop-" + propId;

  const thickness = 0.0016;
  const depthX = 0.100;
  const widthZ = 0.120;
  const bodyMat = new THREE.MeshStandardMaterial({color: "#e6ecf1", roughness: 0.86, metalness: 0.02});
  const slab = new THREE.Mesh(new THREE.BoxGeometry(depthX, thickness, widthZ), bodyMat);
  slab.position.y = thickness / 2;
  slab.receiveShadow = true;
  slab.userData.propId = propId;
  pickables.push(slab);
  group.add(slab);

  const texture = makeCanvasTexture(640, 512, (ctx, w, h) => {
    ctx.fillStyle = "#fbfcfd";
    ctx.fillRect(0, 0, w, h);

    // 10mm 边缘刻度（横 12 格、纵 10 格）。
    ctx.strokeStyle = "#bcc8d2";
    ctx.lineWidth = 2;
    for (let i = 1; i < 12; i += 1) {
      const x = (w * i) / 12;
      ctx.beginPath();
      ctx.moveTo(x, 12); ctx.lineTo(x, 26);
      ctx.moveTo(x, h - 12); ctx.lineTo(x, h - 26);
      ctx.stroke();
    }
    for (let j = 1; j < 10; j += 1) {
      const y = (h * j) / 10;
      ctx.beginPath();
      ctx.moveTo(12, y); ctx.lineTo(26, y);
      ctx.moveTo(w - 12, y); ctx.lineTo(w - 26, y);
      ctx.stroke();
    }

    // 外框与四角 L 型标定靶标。
    ctx.strokeStyle = accentColor;
    ctx.lineWidth = 8;
    ctx.strokeRect(10, 10, w - 20, h - 20);

    ctx.lineWidth = 10;
    const arm = 46;
    const pad = 32;
    const corners = [
      [pad, pad, 1, 1], [w - pad, pad, -1, 1],
      [pad, h - pad, 1, -1], [w - pad, h - pad, -1, -1],
    ];
    corners.forEach(([cx, cy, sx, sy]) => {
      ctx.beginPath();
      ctx.moveTo(cx + sx * arm, cy);
      ctx.lineTo(cx, cy);
      ctx.lineTo(cx, cy + sy * arm);
      ctx.stroke();
    });

    // 中心十字与标定圆。
    ctx.strokeStyle = accentColor;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(w / 2, h / 2 + 12, 42, 0, TWO_PI);
    ctx.moveTo(w / 2 - 64, h / 2 + 12);
    ctx.lineTo(w / 2 + 64, h / 2 + 12);
    ctx.moveTo(w / 2, h / 2 - 52);
    ctx.lineTo(w / 2, h / 2 + 76);
    ctx.stroke();

    ctx.fillStyle = COLORS.labelInk;
    ctx.font = "700 66px " + UI_FONT;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(titleText, w / 2, 118);

    ctx.fillStyle = "#526575";
    ctx.font = "600 28px " + UI_FONT;
    ctx.fillText("120×100mm 标定垫", w / 2, h - 56);
  });

  if (texture) {
    const topPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(widthZ, depthX),
      new THREE.MeshBasicMaterial({map: texture, depthWrite: false}),
    );
    topPlane.rotation.order = "YXZ";
    topPlane.rotation.x = -Math.PI / 2;
    topPlane.rotation.y = Math.PI / 2;
    topPlane.position.y = thickness + 0.0001;
    topPlane.renderOrder = 1;
    topPlane.userData.propId = propId;
    pickables.push(topPlane);
    group.add(topPlane);
  }

  const outline = createSelectionOutline(depthX + 0.012, widthZ + 0.012, accentColor);
  group.add(outline);

  scene.add(group);
  return {root: group, outline, accentColor};
}

function buildProps() {
  const pickables = [];
  const overhead = buildCameraStandProp("overhead", pickables, {
    variant: "overhead",
    accentColor: COLORS.accent,
    ledColor: "#22c55e",
  });
  const matA = buildMatProp("matA", "工位 A", COLORS.accent, pickables);
  const matB = buildMatProp("matB", "工位 B", COLORS.matB, pickables);
  return {overhead, matA, matB, pickables, customCameras: new Map()};
}

const standOriginVec = new THREE.Vector3();
const standQuat = new THREE.Quaternion();
const standRayDir = new THREE.Vector3();
const standCorners = [
  new THREE.Vector3(), new THREE.Vector3(),
  new THREE.Vector3(), new THREE.Vector3(),
];

// 按光心位姿与相机规格重算视锥线框、半透明侧面与台面投影四边形，返回台面四角 [x, z]（米）。
function updateStandFrustum(stand, cameraSpec) {
  stand.root.updateMatrixWorld(true);
  stand.lensNode.getWorldPosition(standOriginVec);
  stand.lensNode.getWorldQuaternion(standQuat);

  const tanV = Math.tan((cameraSpec.vFovDeg / 2) * DEG);
  const tanH = tanV * cameraSpec.aspect;
  const localDirs = [
    [-tanH, tanV, -1],
    [tanH, tanV, -1],
    [tanH, -tanV, -1],
    [-tanH, -tanV, -1],
  ];

  const cornersOut = [];
  for (let i = 0; i < 4; i += 1) {
    standRayDir.set(localDirs[i][0], localDirs[i][1], localDirs[i][2]).normalize().applyQuaternion(standQuat);
    let t = cameraSpec.farM;
    if (standRayDir.y < -0.05 && standOriginVec.y > 0) {
      const hitT = -standOriginVec.y / standRayDir.y;
      if (hitT > 0 && hitT < cameraSpec.farM) t = hitT;
    }
    standCorners[i].copy(standOriginVec).addScaledVector(standRayDir, t);
    cornersOut.push([
      Math.round(standCorners[i].x * 10000) / 10000,
      Math.round(standCorners[i].z * 10000) / 10000,
    ]);
  }

  // 更新视锥 8 条棱线（4 条射线 + 4 条底边）。
  const wireArr = stand.wireGeo.attributes.position.array;
  let wi = 0;
  for (let i = 0; i < 4; i += 1) {
    wireArr[wi++] = standOriginVec.x;
    wireArr[wi++] = standOriginVec.y;
    wireArr[wi++] = standOriginVec.z;
    wireArr[wi++] = standCorners[i].x;
    wireArr[wi++] = standCorners[i].y;
    wireArr[wi++] = standCorners[i].z;
  }
  for (let i = 0; i < 4; i += 1) {
    const a = standCorners[i];
    const b = standCorners[(i + 1) % 4];
    wireArr[wi++] = a.x; wireArr[wi++] = a.y; wireArr[wi++] = a.z;
    wireArr[wi++] = b.x; wireArr[wi++] = b.y; wireArr[wi++] = b.z;
  }
  stand.wireGeo.attributes.position.needsUpdate = true;
  stand.wireGeo.computeBoundingSphere();

  // 更新视锥 4 个半透明侧面。
  const sideArr = stand.sidesGeo.attributes.position.array;
  let si = 0;
  for (let i = 0; i < 4; i += 1) {
    const a = standCorners[i];
    const b = standCorners[(i + 1) % 4];
    sideArr[si++] = standOriginVec.x; sideArr[si++] = standOriginVec.y; sideArr[si++] = standOriginVec.z;
    sideArr[si++] = a.x; sideArr[si++] = a.y; sideArr[si++] = a.z;
    sideArr[si++] = b.x; sideArr[si++] = b.y; sideArr[si++] = b.z;
  }
  stand.sidesGeo.attributes.position.needsUpdate = true;
  stand.sidesGeo.computeBoundingSphere();

  // 更新台面投影四边形（y = cameraSpec.footprintY）。
  const fy = cameraSpec.footprintY;
  const fillArr = stand.footprintFillGeo.attributes.position.array;
  const triOrder = [0, 1, 2, 0, 2, 3];
  for (let k = 0; k < 6; k += 1) {
    const c = standCorners[triOrder[k]];
    fillArr[k * 3] = c.x;
    fillArr[k * 3 + 1] = fy;
    fillArr[k * 3 + 2] = c.z;
  }
  stand.footprintFillGeo.attributes.position.needsUpdate = true;
  stand.footprintFillGeo.computeBoundingSphere();

  const borderArr = stand.footprintBorderGeo.attributes.position.array;
  for (let i = 0; i < 4; i += 1) {
    borderArr[i * 3] = standCorners[i].x;
    borderArr[i * 3 + 1] = fy + 0.0002;
    borderArr[i * 3 + 2] = standCorners[i].z;
  }
  stand.footprintBorderGeo.attributes.position.needsUpdate = true;
  stand.footprintBorderGeo.computeBoundingSphere();

  return cornersOut;
}

function updateOverheadFrustum() {
  if (!props || !props.overhead) return;
  const oh = props.overhead;
  const cfg = state.sceneLayout.overhead;
  // 只有顶视相机可见且开启视锥时才显示视锥组；隐藏时不再上报台面投影四角。
  oh.frustumGroup.visible = !!(cfg.visible && cfg.showFrustum);
  const corners = updateStandFrustum(oh, OVERHEAD_CAMERA);
  state.overheadFootprintCorners = cfg.visible ? corners : [];
}

function updatePropHighlights() {
  if (!props) return;
  const locked = state.propsLocked;

  const ohSelected = state.selectedProp === "overhead";
  const ohHovered = !locked && state.hoveredProp === "overhead";
  props.overhead.hoverRing.visible = !locked;
  props.overhead.hoverRing.material.color.set(ohSelected ? COLORS.accent : COLORS.ringHover);
  props.overhead.hoverRing.material.opacity = ohSelected ? 0.88 : ohHovered ? 0.68 : 0.24;

  [["matA", props.matA], ["matB", props.matB]].forEach(([id, item]) => {
    const selected = state.selectedProp === id;
    const hovered = !locked && state.hoveredProp === id;
    item.outline.visible = !locked && (selected || hovered);
    item.outline.material.color.set(selected ? item.accentColor : COLORS.ringHover);
    item.outline.material.opacity = selected ? 0.92 : 0.65;
  });

  if (props.customCameras) {
    props.customCameras.forEach((stand, id) => {
      const selected = state.selectedProp === id;
      const hovered = !locked && state.hoveredProp === id;
      stand.hoverRing.visible = !locked;
      stand.hoverRing.material.color.set(selected ? stand.accentColor : COLORS.ringHover);
      stand.hoverRing.material.opacity = selected ? 0.88 : hovered ? 0.68 : 0.24;
    });
  }
}

// 按布局参数摆放支架：台面位置、立柱高度、云台偏航与俯仰（视锥几何由调用方按相机规格重算）。
function applyStandPose(stand, cfg) {
  const pos = benchToWorld(cfg.xMm, cfg.yMm);
  const heightM = cfg.heightMm / 1000;
  const colH = Math.max(0.05, heightM - 0.010);
  stand.root.position.set(pos.x, 0, pos.z);
  stand.column.scale.y = colH;
  stand.column.position.y = 0.010 + colH / 2;
  stand.headGroup.position.y = heightM;
  stand.headGroup.rotation.y = cfg.yawDeg * DEG;
  stand.pitchPivot.rotation.x = cfg.pitchDeg * DEG;
  updateStandLabel(stand, cfg.name);
}

// 改名后原地重绘台面名牌纹理，避免重建整个支架。
function updateStandLabel(stand, text) {
  if (!stand || !stand.nameTexture || stand.labelText === text) return;
  const canvas = stand.nameTexture.image;
  const ctx = canvas && canvas.getContext ? canvas.getContext("2d") : null;
  if (!ctx) return;
  drawStandLabel(ctx, canvas.width, canvas.height, text, stand.accentColor);
  stand.nameTexture.needsUpdate = true;
  stand.labelText = text;
}

function updateProps() {
  if (!props) return;
  const layout = state.sceneLayout;

  const ohCfg = layout.overhead;
  const ohVisible = !!ohCfg.visible;
  props.overhead.root.visible = ohVisible;
  applyStandPose(props.overhead, ohCfg);

  if (!ohVisible) {
    props.overhead.frustumGroup.visible = false;
    state.overheadFootprintCorners = [];
    if (state.selectedProp === "overhead") {
      state.selectedProp = null;
      emit("onPropSelect", null);
    }
    if (state.hoveredProp === "overhead") state.hoveredProp = null;
    if (drag && drag.propId === "overhead") cancelActiveDrag(false);
  }

  [["matA", props.matA], ["matB", props.matB]].forEach(([id, item]) => {
    const cfg = layout[id];
    const world = benchToWorld(cfg.xMm, cfg.yMm);
    item.root.position.set(world.x, 0, world.z);
    item.root.rotation.y = cfg.yawDeg * DEG;
  });

  syncCustomCameraProps();
  updateOverheadFrustum();
  updatePropHighlights();
  if (overheadPovCamera && props.overhead) syncPovCamera(overheadPovCamera, props.overhead.lensNode);
}

// ---------------------------------------------------------------- 自定义 3D 相机道具同步

function disposeObjectTree(node) {
  if (!node || typeof node.traverse !== "function") return;
  node.traverse((obj) => {
    if (obj.geometry && typeof obj.geometry.dispose === "function") obj.geometry.dispose();
    const materials = Array.isArray(obj.material) ? obj.material : (obj.material ? [obj.material] : []);
    materials.forEach((material) => {
      if (!material || typeof material.dispose !== "function") return;
      if (material.map && typeof material.map.dispose === "function") material.map.dispose();
      material.dispose();
    });
  });
}

// 销毁一台自定义 3D 相机：移除 3D 对象、释放几何/材质、清理拾取与选中/悬停/拖拽/POV 状态。
function destroyCustomCameraProp(id) {
  if (!props || !props.customCameras) return;
  const stand = props.customCameras.get(id);
  if (!stand) return;
  if (drag && drag.propId === id) cancelActiveDrag(false);
  if (scene) {
    scene.remove(stand.root);
    scene.remove(stand.frustumGroup);
  }
  for (let i = props.pickables.length - 1; i >= 0; i -= 1) {
    const item = props.pickables[i];
    if (item && item.userData && item.userData.propId === id) props.pickables.splice(i, 1);
  }
  disposeObjectTree(stand.root);
  disposeObjectTree(stand.frustumGroup);
  props.customCameras.delete(id);
  if (state.selectedProp === id) {
    state.selectedProp = null;
    emit("onPropSelect", null);
  }
  if (state.hoveredProp === id) state.hoveredProp = null;
  if (state.activeCameraMode === CUSTOM_POV_PREFIX + id) fallbackToIsoView();
}

// state.sceneLayout.customCameras -> props.customCameras（Map: id -> 支架对象）的增删改同步。
function syncCustomCameraProps() {
  if (!props || !scene) return;
  if (!props.customCameras) props.customCameras = new Map();
  const stands = props.customCameras;
  const list = Array.isArray(state.sceneLayout.customCameras) ? state.sceneLayout.customCameras : [];

  Array.from(stands.keys()).forEach((id) => {
    if (!list.some((item) => item && item.id === id)) destroyCustomCameraProp(id);
  });

  list.forEach((cfg) => {
    let stand = stands.get(cfg.id);
    if (!stand) {
      stand = buildCameraStandProp(cfg.id, props.pickables, {
        variant: "custom",
        accentColor: COLORS.customStand,
        ledColor: COLORS.customLed,
        label: cfg.name,
      });
      stands.set(cfg.id, stand);
    }
    applyStandPose(stand, cfg);
    stand.frustumGroup.visible = !!cfg.showFrustum;
    updateStandFrustum(stand, CUSTOM_CAMERA);
    if (customPovCamera && state.activeCameraMode === CUSTOM_POV_PREFIX + cfg.id) {
      syncPovCamera(customPovCamera, stand.lensNode);
    }
  });
}

function customCameraConfig(id) {
  const list = state.sceneLayout && Array.isArray(state.sceneLayout.customCameras) ? state.sceneLayout.customCameras : [];
  for (let i = 0; i < list.length; i += 1) {
    if (list[i] && list[i].id === id) return list[i];
  }
  return null;
}

// 道具配置查询：overhead / matA / matB 直接取布局字段，其余按 id 在自定义 3D 相机列表中查找。
function propConfigFor(propId) {
  if (propId === "overhead" || propId === "matA" || propId === "matB") return state.sceneLayout[propId] || null;
  return customCameraConfig(propId);
}

function propRangeSpec(propId) {
  return PROP_SPECS[propId] || CUSTOM_CAMERA_SPECS;
}

// ---------------------------------------------------------------- 100W 腕部随动相机（骨骼绑定 wrist_roll）

const WRIST_HOUSING_CENTER_Z_M = -0.045;

function buildWristCamera(followerRig) {
  const parent = followerRig && followerRig.pivots ? followerRig.pivots.wrist_roll : null;
  if (!parent) return null;

  const wristRoot = new THREE.Group();
  wristRoot.name = "so101-wrist-camera-root";
  parent.add(wristRoot);

  const bracketMat = new THREE.MeshStandardMaterial({color: "#2d353e", roughness: 0.56, metalness: 0.30});
  const bodyMat = new THREE.MeshStandardMaterial({color: COLORS.servo, roughness: 0.46, metalness: 0.36});
  const barrelMat = new THREE.MeshStandardMaterial({color: "#161b20", roughness: 0.32, metalness: 0.50});
  const glassMat = new THREE.MeshStandardMaterial({color: "#164e63", roughness: 0.14, metalness: 0.72});
  const ledMat = new THREE.MeshBasicMaterial({color: "#14b8a6"});

  // 贴附在腕部基座外侧的紧凑支架（z ∈ [-51, -39]mm，严格避开舵机 [-36, -11]mm 与夹爪行程）。
  const mountBracket = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.012, 0.012), bracketMat);
  mountBracket.position.set(0, -0.019, WRIST_HOUSING_CENTER_Z_M);
  wristRoot.add(mountBracket);

  // 云台转轴：rotation.z = -PI/2 使相机局部 +Y 对应 wrist_roll +X（标准 L 姿竖直向上），局部 -Z 沿指尖前向。
  const pivotGroup = new THREE.Group();
  pivotGroup.position.set(0, WRIST_LENS_Y_M, WRIST_HOUSING_CENTER_Z_M);
  pivotGroup.rotation.z = -Math.PI / 2;
  wristRoot.add(pivotGroup);

  const tiltGroup = new THREE.Group();
  pivotGroup.add(tiltGroup);

  const cameraVisual = new THREE.Group();
  cameraVisual.name = "so101-wrist-camera-visual";
  tiltGroup.add(cameraVisual);

  // 紧凑机身 + 镜头筒合计占 z ∈ [-56, -38]mm，完全在舵机前方且不挡两指开合。
  const housing = new THREE.Mesh(new THREE.BoxGeometry(0.020, 0.024, 0.014), bodyMat);
  housing.castShadow = true;
  cameraVisual.add(housing);

  const lensBarrel = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.0072, 0.004, 18), barrelMat);
  lensBarrel.rotation.x = Math.PI / 2;
  lensBarrel.position.set(0, 0, -0.009);
  cameraVisual.add(lensBarrel);

  const lensGlass = new THREE.Mesh(new THREE.CircleGeometry(0.0052, 18), glassMat);
  lensGlass.rotation.y = Math.PI;
  lensGlass.position.set(0, 0, -0.0111);
  cameraVisual.add(lensGlass);

  const statusDot = new THREE.Mesh(new THREE.BoxGeometry(0.0024, 0.0024, 0.0016), ledMat);
  statusDot.position.set(0.0068, 0.0078, -0.0072);
  cameraVisual.add(statusDot);

  // 光心节点：pitch=0 时在 wrist_roll 中恰好位于 (0, WRIST_LENS_Y_M, WRIST_LENS_Z_M)。
  const lensNode = new THREE.Group();
  lensNode.name = "so101-wrist-lens-node";
  lensNode.position.set(0, 0, WRIST_LENS_Z_M - WRIST_HOUSING_CENTER_Z_M);
  tiltGroup.add(lensNode);

  // 严格沿局部 -Z 向指尖方向展开的视锥线框（58° 垂直视场角，4:3，远端 0.14m）。
  const near = 0.012;
  const far = WRIST_CAMERA.frustumFarM;
  const tanV = Math.tan((WRIST_CAMERA.vFovDeg / 2) * DEG);
  const tanH = tanV * WRIST_CAMERA.aspect;
  const nX = near * tanH;
  const nY = near * tanV;
  const fX = far * tanH;
  const fY = far * tanV;
  const nCorners = [[-nX, nY, -near], [nX, nY, -near], [nX, -nY, -near], [-nX, -nY, -near]];
  const fCorners = [[-fX, fY, -far], [fX, fY, -far], [fX, -fY, -far], [-fX, -fY, -far]];
  const verts = [];
  for (let i = 0; i < 4; i += 1) {
    const nc = nCorners[i];
    const ncNext = nCorners[(i + 1) % 4];
    const fc = fCorners[i];
    const fcNext = fCorners[(i + 1) % 4];
    verts.push(0, 0, 0, nc[0], nc[1], nc[2]);
    verts.push(nc[0], nc[1], nc[2], fc[0], fc[1], fc[2]);
    verts.push(nc[0], nc[1], nc[2], ncNext[0], ncNext[1], ncNext[2]);
    verts.push(fc[0], fc[1], fc[2], fcNext[0], fcNext[1], fcNext[2]);
  }
  const frustumGeo = new THREE.BufferGeometry();
  frustumGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(verts), 3));
  const frustum = new THREE.LineSegments(
    frustumGeo,
    new THREE.LineBasicMaterial({color: COLORS.leader, transparent: true, opacity: 0.72}),
  );
  frustum.name = "so101-wrist-camera-frustum";
  frustum.renderOrder = 3;
  lensNode.add(frustum);

  return {root: wristRoot, mountBracket, tiltGroup, cameraVisual, lensNode, frustum};
}

function updateWristCamera() {
  if (!wristCamera) return;
  const cfg = state.sceneLayout.wrist;
  wristCamera.root.visible = !!cfg.visible;
  wristCamera.frustum.visible = !!cfg.showFrustum;
  // 正轴向偏移沿指尖方向（-Z），正径向偏移沿腕部外侧（-Y）。
  wristCamera.root.position.set(0, -cfg.offsetRadialMm / 1000, -cfg.offsetAxialMm / 1000);
  wristCamera.tiltGroup.rotation.x = cfg.pitchDeg * DEG;
  if (wristPovCamera && rigs) {
    rigs.follower.armRoot.updateMatrixWorld(true);
    syncPovCamera(wristPovCamera, wristCamera.lensNode);
  }
}

// ---------------------------------------------------------------- TCP 3D 尾迹

function buildTrail() {
  const positions = new Float32Array(TRAIL_MAX_POINTS * 3);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setDrawRange(0, 0);
  const line = new THREE.Line(
    geometry,
    new THREE.LineBasicMaterial({color: COLORS.trajectory, transparent: true, opacity: 0.78}),
  );
  line.name = "so101-tcp-trail";
  line.frustumCulled = false;
  line.renderOrder = 2;
  scene.add(line);
  return {line, geometry, positions, count: 0};
}

function syncTrailPlacement() {
  if (!trail) return;
  trail.line.position.y = state.baseLiftM;
  trail.line.position.z = state.sideBySideActive ? -DUAL_HALF_GAP_M : 0;
  trail.line.visible = state.trailVisible && trail.count >= 2;
}

function appendTrailPoint(localX, localY, localZ) {
  if (!trail) return;
  if (!Number.isFinite(localX) || !Number.isFinite(localY) || !Number.isFinite(localZ)) return;
  const arr = trail.positions;
  if (trail.count > 0) {
    const last = (trail.count - 1) * 3;
    const dx = localX - arr[last];
    const dy = localY - arr[last + 1];
    const dz = localZ - arr[last + 2];
    if (dx * dx + dy * dy + dz * dz < TRAIL_MIN_STEP_M * TRAIL_MIN_STEP_M) return;
  }
  if (trail.count < TRAIL_MAX_POINTS) {
    const idx = trail.count * 3;
    arr[idx] = localX;
    arr[idx + 1] = localY;
    arr[idx + 2] = localZ;
    trail.count += 1;
  } else {
    arr.copyWithin(0, 3);
    const idx = (TRAIL_MAX_POINTS - 1) * 3;
    arr[idx] = localX;
    arr[idx + 1] = localY;
    arr[idx + 2] = localZ;
  }
  trail.geometry.setDrawRange(0, trail.count);
  trail.geometry.attributes.position.needsUpdate = true;
  syncTrailPlacement();
}

function appendTrailFromRig(rig) {
  if (!rig || !rig.tcpNode) return;
  rig.tcpWorld(tcpVector);
  appendTrailPoint(
    tcpVector.x - rig.armRoot.position.x,
    tcpVector.y - rig.armRoot.position.y,
    tcpVector.z - rig.armRoot.position.z,
  );
}

function clearTrail() {
  if (!trail) return;
  trail.count = 0;
  trail.geometry.setDrawRange(0, 0);
  trail.geometry.attributes.position.needsUpdate = true;
  syncTrailPlacement();
}

// ---------------------------------------------------------------- 姿态与双臂排布同步

function refreshTcpReadout() {
  if (!rigs) return;
  let rig = null;
  if (state.standbyActive) rig = rigs.follower;
  else if (state.sourceMode === "leader" && state.leaderRaw) rig = rigs.leader;
  else if (state.liveRaw) rig = rigs.follower;
  else if (state.leaderRaw) rig = rigs.leader;
  if (!rig || rig.armRoot.visible === false) {
    state.tcpMm = null;
    setText("tcpReadout", "TCP 未就绪");
    return;
  }
  rig.tcpWorld(tcpVector);
  // 扣除底座水平偏移（保持 Y 相对 y=0 工作台面），确保并排/叠合切换不漂移 TCP 毫米读数。
  const localX = tcpVector.x - rig.armRoot.position.x;
  const localY = tcpVector.y;
  const localZ = tcpVector.z - rig.armRoot.position.z;
  state.tcpMm = {x: localX * 1000, y: localY * 1000, z: localZ * 1000};
  setText("tcpReadout", "X " + formatMm(localX) + " / Y " + formatMm(localY) + " / Z " + formatMm(localZ) + " mm");
}

function applyRawToRig(rig, raw6) {
  if (!rig) return;
  if (!raw6) { rig.setMode("hidden"); return; }
  rig.setPose(JOINT_ORDER.map((_, index) => rawToJointRad(index, raw6[index])));
}

function refreshJointHighlights() {
  if (!rigs) return;
  const followerSet = rigs.follower.highlight;
  followerSet.clear();
  if (state.highlightedJoint !== null) followerSet.add(state.highlightedJoint);
  if (state.hoveredRig === "follower" && state.hoveredJoint !== null) followerSet.add(state.hoveredJoint);
  if (state.selectedRig === "follower" && state.selectedJoint !== null) followerSet.add(state.selectedJoint);
  rigs.follower.meshes.forEach((mesh) => {
    applyMeshMaterial(mesh, rigs.follower.mode, followerSet.has(mesh.userData.jointIndex));
  });

  const leaderSet = rigs.leader.highlight;
  leaderSet.clear();
  if (state.highlightedJoint !== null && rigs.leader.armRoot.visible) leaderSet.add(state.highlightedJoint);
  if (state.hoveredRig === "leader" && state.hoveredJoint !== null) leaderSet.add(state.hoveredJoint);
  if (state.selectedRig === "leader" && state.selectedJoint !== null) leaderSet.add(state.selectedJoint);
  rigs.leader.meshes.forEach((mesh) => {
    applyMeshMaterial(mesh, rigs.leader.mode, leaderSet.has(mesh.userData.jointIndex));
  });
}

function refreshSourceModes() {
  if (!rigs) return;
  const prevSideBySide = state.sideBySideActive;
  const effectiveSource = state.sourceMode === "leader" && !state.leaderRaw ? "auto" : state.sourceMode;
  const sideBySideActive = state.layoutMode === "side_by_side" && effectiveSource === "auto";
  state.sideBySideActive = sideBySideActive;

  if (sideBySideActive) {
    state.standbyActive = !state.liveRaw && !state.leaderRaw;
    rigs.leader.armRoot.position.z = DUAL_HALF_GAP_M;
    rigs.follower.armRoot.position.z = -DUAL_HALF_GAP_M;
    rigs.ghost.armRoot.position.z = -DUAL_HALF_GAP_M;
    rigs.fk.armRoot.position.z = -DUAL_HALF_GAP_M;
    applyRawToRig(rigs.leader, state.leaderRaw || STANDBY_LEADER_RAW);
    rigs.leader.setMode("leaderSolid");
    applyRawToRig(rigs.follower, state.liveRaw || STANDBY_RAW);
    rigs.follower.setMode("solid");
    if (bench) {
      bench.dualGroup.visible = true;
      bench.singleGroup.visible = false;
      bench.reachDual.visible = true;
      bench.reachSingle.visible = false;
    }
  } else {
    rigs.leader.armRoot.position.z = 0;
    rigs.follower.armRoot.position.z = 0;
    rigs.ghost.armRoot.position.z = 0;
    rigs.fk.armRoot.position.z = 0;
    if (bench) {
      bench.dualGroup.visible = false;
      bench.singleGroup.visible = true;
      bench.reachDual.visible = false;
      bench.reachSingle.visible = true;
    }

    state.standbyActive = !state.liveRaw && !state.leaderRaw;
    if (state.standbyActive) {
      applyRawToRig(rigs.follower, STANDBY_RAW);
      rigs.follower.setMode("solid");
      rigs.leader.setMode("hidden");
    } else if (effectiveSource === "leader") {
      rigs.follower.setMode("hidden");
      rigs.leader.setMode("leaderSolid");
    } else if (effectiveSource === "follower") {
      if (state.liveRaw) {
        applyRawToRig(rigs.follower, state.liveRaw);
      } else {
        state.standbyActive = true;
        applyRawToRig(rigs.follower, STANDBY_RAW);
      }
      rigs.follower.setMode("solid");
      rigs.leader.setMode("hidden");
    } else if (state.liveRaw && state.leaderRaw) {
      applyRawToRig(rigs.follower, state.liveRaw);
      rigs.follower.setMode("solid");
      rigs.leader.setMode("leader");
    } else if (state.liveRaw) {
      applyRawToRig(rigs.follower, state.liveRaw);
      rigs.follower.setMode("solid");
      rigs.leader.setMode("hidden");
    } else {
      rigs.follower.setMode("hidden");
      rigs.leader.setMode("leaderSolid");
    }
  }

  if (previewLine) previewLine.position.z = sideBySideActive ? -DUAL_HALF_GAP_M : 0;
  syncTrailPlacement();
  if (state.ghostRaw && state.ghostVisible) rigs.ghost.setMode("ghost");
  else rigs.ghost.setMode("hidden");
  refreshJointHighlights();
  if (prevSideBySide !== sideBySideActive && state.activeCameraMode === "orbit" && state.cameraAtPreset) {
    applyView(state.viewName);
  }
  refreshTcpReadout();
}

// ---------------------------------------------------------------- STL 挂载与底座着地

function updateMeshProgress() {
  setText("stlProgress", state.meshesLoaded + "/" + state.meshesTotal);
}

function settleBaseOnTable() {
  if (!rigs || state.baseLiftM !== 0) return;
  const base = rigs.follower;
  if (!base.baseMeshes.length) return;
  base.armRoot.position.y = 0;
  base.armRoot.updateMatrixWorld(true);
  const box = new THREE.Box3();
  base.baseMeshes.forEach((mesh) => box.expandByObject(mesh));
  if (!Number.isFinite(box.min.y)) return;
  state.baseLiftM = -box.min.y;
  rigs.list.forEach((rig) => { rig.armRoot.position.y = state.baseLiftM; });
  rigs.fk.armRoot.position.y = state.baseLiftM;
  syncTrailPlacement();
  refreshTcpReadout();
}

function attachGeometries() {
  const unique = new Set();
  rigs.list.forEach((rig) => rig.slots.forEach((slot) => unique.add(slot.geom.mesh)));
  unique.forEach((name) => {
    loadGeometry(name).then((geometry) => {
      state.meshesLoaded += 1;
      rigs.list.forEach((rig) => {
        rig.slots.forEach((slot) => {
          if (slot.geom.mesh !== name) return;
          const mesh = new THREE.Mesh(geometry, buildMaterials().solidPrint);
          mesh.userData.meshName = name;
          mesh.userData.jointIndex = LINK_JOINT_INDEX[slot.linkName];
          mesh.userData.rigId = rig.id;
          mesh.position.set(slot.geom.pos[0], slot.geom.pos[1], slot.geom.pos[2]);
          mesh.quaternion.set(slot.geom.quat[1], slot.geom.quat[2], slot.geom.quat[3], slot.geom.quat[0]);
          slot.container.add(mesh);
          rig.meshes.push(mesh);
          if (slot.isBase) rig.baseMeshes.push(mesh);
          applyMeshMaterial(mesh, rig.mode, rig.highlight.has(mesh.userData.jointIndex));
        });
      });
      updateMeshProgress();
      if (state.meshesLoaded + state.meshErrors.length === state.meshesTotal) settleBaseOnTable();
    }).catch((error) => {
      state.meshErrors.push(name + ": " + (error && error.message ? error.message : String(error)));
      updateMeshProgress();
      if (state.meshesLoaded + state.meshErrors.length === state.meshesTotal) settleBaseOnTable();
    });
  });
}

// ---------------------------------------------------------------- 双摄 POV 切镜与自适应取景

const fitTargetVec = new THREE.Vector3();
const fitDirVec = new THREE.Vector3();
const fitRightVec = new THREE.Vector3();
const fitUpVec = new THREE.Vector3();

function computeFitDistance(preset) {
  const aspect = camera && Number.isFinite(camera.aspect) && camera.aspect > 0 ? camera.aspect : 16 / 9;
  const tanHalfV = Math.tan((CAMERA_FOV_DEG / 2) * DEG);
  const tanHalfH = tanHalfV * aspect;

  fitTargetVec.set(preset.target[0], preset.target[1], preset.target[2]);
  fitDirVec.set(
    preset.position[0] - preset.target[0],
    preset.position[1] - preset.target[1],
    preset.position[2] - preset.target[2],
  ).normalize();

  // 相机基向量：forward = -fitDirVec，right = forward x WORLD_UP = WORLD_UP x fitDirVec。
  fitRightVec.crossVectors(WORLD_UP, fitDirVec);
  if (fitRightVec.lengthSq() < 1e-6) fitRightVec.set(0, 0, -1);
  else fitRightVec.normalize();
  fitUpVec.crossVectors(fitDirVec, fitRightVec).normalize();

  let maxH = Math.max(0.45, state.sceneLayout.overhead.heightMm / 1000 + 0.06);
  if (Array.isArray(state.sceneLayout.customCameras)) {
    state.sceneLayout.customCameras.forEach((item) => {
      if (item) maxH = Math.max(maxH, item.heightMm / 1000 + 0.06);
    });
  }
  const xs = [BENCH.minX - 0.02, BENCH.minX + BENCH.depthMm / 1000 + 0.01];
  const ys = [-BENCH.thicknessM, maxH];
  const zs = [BENCH.minZ - 0.01, BENCH.minZ + BENCH.widthMm / 1000 + 0.01];

  let required = preset.minDistance || 0.45;
  for (let ix = 0; ix < 2; ix += 1) {
    for (let iy = 0; iy < 2; iy += 1) {
      for (let iz = 0; iz < 2; iz += 1) {
        fitVector.set(xs[ix] - fitTargetVec.x, ys[iy] - fitTargetVec.y, zs[iz] - fitTargetVec.z);
        const u = Math.abs(fitVector.dot(fitRightVec));
        const v = Math.abs(fitVector.dot(fitUpVec));
        const w = fitVector.dot(fitDirVec);
        const dH = w + (u * VIEW_FIT_MARGIN) / tanHalfH;
        const dV = w + (v * VIEW_FIT_MARGIN) / tanHalfV;
        if (dH > required) required = dH;
        if (dV > required) required = dV;
      }
    }
  }
  return clampNumber(required, controls ? controls.minDistance : 0.12, controls ? controls.maxDistance : 3.6);
}

function customPovIdFromView(viewName) {
  return typeof viewName === "string" && viewName.startsWith(CUSTOM_POV_PREFIX)
    ? viewName.slice(CUSTOM_POV_PREFIX.length)
    : null;
}

// POV 不可用（相机被隐藏或道具已删除）时统一退回等轴测视角，并通知前端相机模式已变。
function fallbackToIsoView() {
  applyView("iso");
  emit("onCameraModeChange", "iso");
}

function applyView(viewName) {
  const customId = customPovIdFromView(viewName);
  if (customId !== null) {
    const stand = props && props.customCameras ? props.customCameras.get(customId) : null;
    if (!stand || !customPovCamera) {
      fallbackToIsoView();
      return;
    }
    state.viewName = viewName;
    state.activeCameraMode = viewName;
    if (drag) cancelActiveDrag(false);
    if (controls) controls.enabled = false;
    if (renderer && renderer.domElement) renderer.domElement.style.cursor = "";
    stand.root.updateMatrixWorld(true);
    syncPovCamera(customPovCamera, stand.lensNode);
    return;
  }

  if (viewName === "overhead_pov" || viewName === "wrist_pov") {
    if (viewName === "overhead_pov" && !state.sceneLayout.overhead.visible) {
      fallbackToIsoView();
      return;
    }
    if (viewName === "wrist_pov" && !state.sceneLayout.wrist.visible) {
      fallbackToIsoView();
      return;
    }
    state.viewName = viewName;
    state.activeCameraMode = viewName;
    if (drag) cancelActiveDrag(false);
    if (controls) controls.enabled = false;
    if (renderer && renderer.domElement) renderer.domElement.style.cursor = "";
    if (viewName === "overhead_pov" && overheadPovCamera && props && props.overhead) {
      props.overhead.root.updateMatrixWorld(true);
      syncPovCamera(overheadPovCamera, props.overhead.lensNode);
    } else if (viewName === "wrist_pov" && wristPovCamera && wristCamera && rigs) {
      rigs.follower.armRoot.updateMatrixWorld(true);
      syncPovCamera(wristPovCamera, wristCamera.lensNode);
    }
    return;
  }

  const presets = state.sideBySideActive ? DUAL_VIEW_PRESETS : SINGLE_VIEW_PRESETS;
  const key = presets[viewName] ? viewName : "iso";
  const preset = presets[key];
  state.viewName = key;
  state.activeCameraMode = "orbit";
  state.cameraAtPreset = true;
  if (!camera || !controls) return;
  const dist = computeFitDistance(preset);
  camera.position.copy(fitTargetVec).addScaledVector(fitDirVec, dist);
  controls.target.copy(fitTargetVec);
  controls.enabled = !drag;
  controls.update();
}

function syncPovCamera(povCam, lensNode) {
  if (!povCam || !lensNode) return;
  lensNode.getWorldPosition(poseVector);
  lensNode.getWorldQuaternion(povCam.quaternion);
  povCam.position.copy(poseVector);
  povCam.updateMatrixWorld(true);
}

function activeCamera() {
  if (state.activeCameraMode === "overhead_pov" && overheadPovCamera) return overheadPovCamera;
  if (state.activeCameraMode === "wrist_pov" && wristPovCamera) return wristPovCamera;
  if (customPovIdFromView(state.activeCameraMode) !== null && customPovCamera) return customPovCamera;
  return camera;
}

function resizeRenderer() {
  if (!renderer || !camera) return;
  const host = doc ? doc.getElementById("viewerHost") : null;
  const width = host ? host.clientWidth : 0;
  const height = host ? host.clientHeight : 0;
  if (!width || !height) return;
  const aspect = width / height;
  renderer.setSize(width, height, false);
  camera.aspect = aspect;
  camera.updateProjectionMatrix();
  if (overheadPovCamera) {
    overheadPovCamera.aspect = aspect;
    overheadPovCamera.updateProjectionMatrix();
  }
  if (wristPovCamera) {
    wristPovCamera.aspect = aspect;
    wristPovCamera.updateProjectionMatrix();
  }
  if (customPovCamera) {
    customPovCamera.aspect = aspect;
    customPovCamera.updateProjectionMatrix();
  }
  if (state.activeCameraMode === "orbit" && state.cameraAtPreset) applyView(state.viewName);
}

function renderFrame() {
  if (!renderer || !scene || !camera) return;
  if (doc && doc.hidden) { rafId = 0; return; }

  if (state.activeCameraMode === "overhead_pov" && overheadPovCamera && props && props.overhead) {
    const oh = props.overhead;
    oh.root.updateMatrixWorld(true);
    syncPovCamera(overheadPovCamera, oh.lensNode);
    const prevVis = oh.cameraVisual.visible;
    const prevFrustum = oh.frustumGroup.visible;
    const prevRing = oh.hoverRing.visible;
    oh.cameraVisual.visible = false;
    oh.frustumGroup.visible = false;
    oh.hoverRing.visible = false;
    try {
      renderer.render(scene, overheadPovCamera);
    } finally {
      oh.cameraVisual.visible = prevVis;
      oh.frustumGroup.visible = prevFrustum;
      oh.hoverRing.visible = prevRing;
    }
  } else if (customPovIdFromView(state.activeCameraMode) !== null && customPovCamera && props && props.customCameras) {
    const stand = props.customCameras.get(customPovIdFromView(state.activeCameraMode));
    if (stand) {
      stand.root.updateMatrixWorld(true);
      syncPovCamera(customPovCamera, stand.lensNode);
      const prevVis = stand.cameraVisual.visible;
      const prevFrustum = stand.frustumGroup.visible;
      const prevRing = stand.hoverRing.visible;
      stand.cameraVisual.visible = false;
      stand.frustumGroup.visible = false;
      stand.hoverRing.visible = false;
      try {
        renderer.render(scene, customPovCamera);
      } finally {
        stand.cameraVisual.visible = prevVis;
        stand.frustumGroup.visible = prevFrustum;
        stand.hoverRing.visible = prevRing;
      }
    } else {
      // 道具已不存在（updateProps 通常已先退回），兜底切回等轴测再渲染。
      fallbackToIsoView();
      if (controls) controls.update();
      renderer.render(scene, camera);
    }
  } else if (state.activeCameraMode === "wrist_pov" && wristPovCamera && wristCamera && rigs) {
    rigs.follower.armRoot.updateMatrixWorld(true);
    syncPovCamera(wristPovCamera, wristCamera.lensNode);
    const prevVis = wristCamera.cameraVisual.visible;
    const prevFrustum = wristCamera.frustum.visible;
    const prevBracket = wristCamera.mountBracket.visible;
    wristCamera.cameraVisual.visible = false;
    wristCamera.frustum.visible = false;
    wristCamera.mountBracket.visible = false;
    try {
      renderer.render(scene, wristPovCamera);
    } finally {
      wristCamera.cameraVisual.visible = prevVis;
      wristCamera.frustum.visible = prevFrustum;
      wristCamera.mountBracket.visible = prevBracket;
    }
  } else {
    if (controls) controls.update();
    renderer.render(scene, camera);
  }

  state.framesRendered += 1;
  rafId = root.requestAnimationFrame ? root.requestAnimationFrame(renderFrame) : 0;
}

function startLoop() {
  if (!rafId) renderFrame();
}

// ---------------------------------------------------------------- 指针射线拾取与道具拖拽

function updatePointerNdc(event) {
  if (!renderer || !renderer.domElement) return false;
  const rect = renderer.domElement.getBoundingClientRect();
  if (!rect.width || !rect.height) return false;
  pointerNdc.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
  pointerNdc.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
  return true;
}

// 物体自身与全部祖先都可见才算可拾取：隐藏后的顶视相机与已删除道具不会被误点选或误拖拽。
function isObjectVisible(object) {
  let node = object;
  while (node) {
    if (node.visible === false) return false;
    node = node.parent;
  }
  return true;
}

function pickProp() {
  if (!props || !camera || state.propsLocked) return null;
  raycaster.setFromCamera(pointerNdc, camera);
  const hits = raycaster.intersectObjects(props.pickables, false);
  for (let i = 0; i < hits.length; i += 1) {
    const object = hits[i].object;
    if (!object || !isObjectVisible(object)) continue;
    const id = object.userData ? object.userData.propId : null;
    if (!id) continue;
    if (id === "overhead" && !state.sceneLayout.overhead.visible) continue;
    if (!propConfigFor(id)) continue;
    return {propId: id, point: hits[i].point, distance: hits[i].distance};
  }
  return null;
}

function pickJoint() {
  if (!rigs || !camera) return null;
  const targets = [];
  if (rigs.follower.armRoot.visible && rigs.follower.mode === "solid") {
    for (let i = 0; i < rigs.follower.meshes.length; i += 1) targets.push(rigs.follower.meshes[i]);
  }
  if (rigs.leader.armRoot.visible && rigs.leader.mode === "leaderSolid") {
    for (let i = 0; i < rigs.leader.meshes.length; i += 1) targets.push(rigs.leader.meshes[i]);
  }
  if (!targets.length) return null;
  raycaster.setFromCamera(pointerNdc, camera);
  const hits = raycaster.intersectObjects(targets, false);
  if (!hits.length) return null;
  const data = hits[0].object.userData;
  if (!Number.isInteger(data.jointIndex)) return null;
  return {jointIndex: data.jointIndex, rigId: data.rigId, distance: hits[0].distance};
}

function setHoveredJoint(jointIndex, rigId) {
  const nextIndex = Number.isInteger(jointIndex) ? jointIndex : null;
  const nextRig = nextIndex === null ? null : rigId;
  if (state.hoveredJoint === nextIndex && state.hoveredRig === nextRig) return;
  const indexChanged = state.hoveredJoint !== nextIndex;
  state.hoveredJoint = nextIndex;
  state.hoveredRig = nextRig;
  refreshJointHighlights();
  if (indexChanged) emit("onJointHover", state.hoveredJoint);
}

function cancelActiveDrag(emitEnd) {
  if (!drag) return;
  const pointerId = drag.pointerId;
  drag = null;
  if (renderer && renderer.domElement && renderer.domElement.releasePointerCapture) {
    try { renderer.domElement.releasePointerCapture(pointerId); } catch (_) { /* 指针可能已释放 */ }
  }
  if (controls) controls.enabled = state.activeCameraMode === "orbit";
  if (renderer && renderer.domElement) renderer.domElement.style.cursor = "";
  if (emitEnd) emit("onLayoutChange", copySceneLayout(), "drag_end");
}

function setupPointerInteractions() {
  if (!renderer || !renderer.domElement) return;
  const dom = renderer.domElement;

  // 在 OrbitControls 注册之前以 capture 阶段捕获 pointerdown，确保道具拖拽不会触发视角旋转。
  dom.addEventListener("pointerdown", (event) => {
    if (event.button !== 0) return;
    if (state.activeCameraMode !== "orbit") return;
    if (!updatePointerNdc(event)) return;

    const propHit = !state.propsLocked ? pickProp() : null;
    const jointHit = pickJoint();
    if (propHit && (!jointHit || propHit.distance < jointHit.distance)) {
      dragPlane.set(WORLD_UP, -propHit.point.y);
      raycaster.setFromCamera(pointerNdc, camera);
      const propId = propHit.propId;
      const cfg = propConfigFor(propId);
      if (cfg && raycaster.ray.intersectPlane(dragPlane, hitPoint)) {
        const cur = benchToWorld(cfg.xMm, cfg.yMm);
        drag = {
          propId,
          pointerId: event.pointerId,
          offsetX: cur.x - hitPoint.x,
          offsetZ: cur.z - hitPoint.z,
        };
        pressInfo = null;
        if (controls) controls.enabled = false;
        event.stopImmediatePropagation();
        event.preventDefault();
        if (dom.setPointerCapture) {
          try { dom.setPointerCapture(event.pointerId); } catch (_) { /* 忽略合成事件限制 */ }
        }
        setHoveredJoint(null, null);
        state.selectedProp = propId;
        state.hoveredProp = propId;
        updatePropHighlights();
        dom.style.cursor = "grabbing";
        emit("onPropSelect", propId);
        return;
      }
    }

    pressInfo = {x: event.clientX, y: event.clientY, pointerId: event.pointerId};
  }, {capture: true});

  dom.addEventListener("pointermove", (event) => {
    if (drag) {
      if (event.pointerId !== drag.pointerId) return;
      if (!updatePointerNdc(event)) return;
      raycaster.setFromCamera(pointerNdc, camera);
      if (raycaster.ray.intersectPlane(dragPlane, hitPoint)) {
        const cfg = propConfigFor(drag.propId);
        if (!cfg) {
          cancelActiveDrag(false);
          return;
        }
        const spec = propRangeSpec(drag.propId);
        const benchPos = worldToBench(hitPoint.x + drag.offsetX, hitPoint.z + drag.offsetZ);
        cfg.xMm = clampNumber(benchPos.xMm, spec.xMm.min, spec.xMm.max);
        cfg.yMm = clampNumber(benchPos.yMm, spec.yMm.min, spec.yMm.max);
        updateProps();
        emit("onLayoutChange", copySceneLayout(), "drag");
      }
      return;
    }

    if (state.activeCameraMode !== "orbit") {
      dom.style.cursor = "";
      return;
    }
    if (!updatePointerNdc(event)) return;

    const propHit = !state.propsLocked ? pickProp() : null;
    const jointHit = pickJoint();
    if (propHit && (!jointHit || propHit.distance < jointHit.distance)) {
      const propId = propHit.propId;
      if (state.hoveredProp !== propId) {
        state.hoveredProp = propId;
        updatePropHighlights();
      }
      setHoveredJoint(null, null);
      dom.style.cursor = "grab";
      return;
    }
    if (state.hoveredProp !== null) {
      state.hoveredProp = null;
      updatePropHighlights();
    }

    if (jointHit) {
      setHoveredJoint(jointHit.jointIndex, jointHit.rigId);
      dom.style.cursor = "pointer";
    } else {
      setHoveredJoint(null, null);
      dom.style.cursor = "";
    }
  });

  dom.addEventListener("pointerup", (event) => {
    if (drag) {
      if (event.pointerId !== drag.pointerId) return;
      cancelActiveDrag(true);
      return;
    }
    if (!pressInfo || event.pointerId !== pressInfo.pointerId) return;
    const moved = Math.hypot(event.clientX - pressInfo.x, event.clientY - pressInfo.y);
    pressInfo = null;
    if (moved >= 5 || state.activeCameraMode !== "orbit") return;
    if (!updatePointerNdc(event)) return;

    const jointHit = pickJoint();
    if (jointHit) {
      const same = state.selectedJoint === jointHit.jointIndex && state.selectedRig === jointHit.rigId;
      state.selectedJoint = same ? null : jointHit.jointIndex;
      state.selectedRig = same ? null : jointHit.rigId;
      refreshJointHighlights();
      emit("onJointSelect", state.selectedJoint);
      return;
    }

    if (state.selectedJoint !== null) {
      state.selectedJoint = null;
      state.selectedRig = null;
      refreshJointHighlights();
      emit("onJointSelect", null);
    }
    if (state.selectedProp !== null) {
      state.selectedProp = null;
      updatePropHighlights();
      emit("onPropSelect", null);
    }
  });

  dom.addEventListener("pointercancel", (event) => {
    if (pressInfo && event.pointerId === pressInfo.pointerId) pressInfo = null;
    if (drag && event.pointerId === drag.pointerId) cancelActiveDrag(true);
  });

  dom.addEventListener("lostpointercapture", (event) => {
    if (drag && event.pointerId === drag.pointerId) cancelActiveDrag(true);
  });

  if (root && root.addEventListener) {
    root.addEventListener("blur", () => {
      pressInfo = null;
      cancelActiveDrag(true);
    });
  }

  dom.addEventListener("pointerleave", () => {
    if (drag) return;
    if (state.hoveredProp !== null) {
      state.hoveredProp = null;
      updatePropHighlights();
    }
    setHoveredJoint(null, null);
    dom.style.cursor = "";
  });
}

// ---------------------------------------------------------------- 场景初始化与降级

function initScene() {
  const host = doc ? doc.getElementById("viewerHost") : null;
  if (!host) return false;
  try {
    renderer = new THREE.WebGLRenderer({antialias: true, alpha: false, powerPreference: "low-power", preserveDrawingBuffer: true});
  } catch (error) {
    state.webgl = false;
    return false;
  }
  state.webgl = true;
  renderer.setPixelRatio(Math.min(root.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  let softwareWebgl = false;
  try {
    const gl = renderer.getContext();
    if (gl) {
      const ext = gl.getExtension("WEBGL_debug_renderer_info");
      const gpuRenderer = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER);
      softwareWebgl = /swiftshader|llvmpipe|microsoft basic render/i.test(String(gpuRenderer || ""));
    }
  } catch (_) {
    softwareWebgl = false;
  }
  renderer.shadowMap.enabled = !softwareWebgl;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.domElement.className = "viewer-canvas";
  host.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  scene.background = new THREE.Color(COLORS.background);

  camera = new THREE.PerspectiveCamera(CAMERA_FOV_DEG, 1, 0.01, 12);
  camera.position.set(SINGLE_VIEW_PRESETS.iso.position[0], SINGLE_VIEW_PRESETS.iso.position[1], SINGLE_VIEW_PRESETS.iso.position[2]);
  overheadPovCamera = new THREE.PerspectiveCamera(POV_CAMERA_FOV.overhead_pov, OVERHEAD_CAMERA.aspect, 0.01, 6);
  customPovCamera = new THREE.PerspectiveCamera(CUSTOM_CAMERA_FOV_DEG, OVERHEAD_CAMERA.aspect, 0.01, 6);
  wristPovCamera = new THREE.PerspectiveCamera(POV_CAMERA_FOV.wrist_pov, WRIST_CAMERA.aspect, 0.005, 4);

  setupPointerInteractions();

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(SINGLE_VIEW_PRESETS.iso.target[0], SINGLE_VIEW_PRESETS.iso.target[1], SINGLE_VIEW_PRESETS.iso.target[2]);
  controls.minDistance = 0.14;
  controls.maxDistance = 3.6;
  controls.maxPolarAngle = Math.PI / 2;
  controls.addEventListener("start", () => { state.cameraAtPreset = false; });
  controls.update();

  scene.add(new THREE.HemisphereLight("#ffffff", "#b8c4ce", 1.05));
  const keyLight = new THREE.DirectionalLight("#fffdf5", 1.55);
  keyLight.position.set(0.65, 1.15, 0.55);
  keyLight.castShadow = !softwareWebgl;
  keyLight.shadow.mapSize.set(2048, 2048);
  keyLight.shadow.bias = -0.0004;
  keyLight.shadow.camera.near = 0.01;
  keyLight.shadow.camera.far = 10;
  keyLight.shadow.camera.left = -0.85;
  keyLight.shadow.camera.right = 0.85;
  keyLight.shadow.camera.top = 0.85;
  keyLight.shadow.camera.bottom = -0.85;
  scene.add(keyLight);
  const fillLight = new THREE.DirectionalLight("#dfe8f0", 0.55);
  fillLight.position.set(-0.6, 0.50, -0.5);
  scene.add(fillLight);

  bench = buildBench();
  props = buildProps();

  rigs = {
    follower: createArmRig("follower"),
    leader: createArmRig("leader"),
    ghost: createArmRig("ghost"),
    fk: createArmRig("fk"),
    list: null,
  };
  rigs.list = [rigs.follower, rigs.leader, rigs.ghost];
  rigs.fk.armRoot.visible = false;
  scene.add(rigs.follower.armRoot, rigs.leader.armRoot, rigs.ghost.armRoot, rigs.fk.armRoot);
  rigs.follower.setMode("hidden");
  rigs.leader.setMode("hidden");
  rigs.ghost.setMode("hidden");

  wristCamera = buildWristCamera(rigs.follower);
  trail = buildTrail();
  updateProps();
  updateWristCamera();
  syncTrailPlacement();

  attachGeometries();
  resizeRenderer();
  applyView(state.viewName);
  if (root.ResizeObserver) {
    const observer = new root.ResizeObserver(() => resizeRenderer());
    observer.observe(host);
  } else {
    root.addEventListener("resize", resizeRenderer);
  }
  if (doc) doc.addEventListener("visibilitychange", () => { if (!doc.hidden) startLoop(); });
  setHidden("viewerFallback", true);
  updateMeshProgress();
  refreshTcpReadout();
  startLoop();
  return true;
}

function degrade(message) {
  state.ready = false;
  state.webgl = false;
  setHidden("viewerFallback", false);
  setText("viewerFallback", message);
  setText("stlProgress", "0/" + state.meshesTotal);
  setText("tcpReadout", "TCP 不可用");
}

// ---------------------------------------------------------------- 离线轨迹预览

function normalizeFrames(frames) {
  if (!Array.isArray(frames)) return [];
  const out = [];
  frames.forEach((frame) => {
    if (!frame) return;
    const raw = sanitizeRaw6(frame.positions || frame.raw || frame.joints || frame.motors || frame);
    if (!raw) return;
    const time = Number(frame.t !== undefined ? frame.t : frame.time);
    out.push({raw, t: Number.isFinite(time) ? time : null});
  });
  return out;
}

function frameTimeAt(frames, index) {
  if (index < frames.length - 1 && frames[index].t !== null && frames[index + 1].t !== null) {
    const span = frames[index + 1].t - frames[index].t;
    if (span > 0) return span;
  }
  return 1 / 30;
}

function clampRawToSoft(raw6, limitsJoints) {
  if (!raw6) return raw6;
  return raw6.map((value, index) => {
    const limit = softLimitFor(limitsJoints, index);
    return limit ? clampNumber(value, limit.low, limit.high) : value;
  });
}

function buildTrajectory(frames, limitsJoints) {
  if (!scene || !rigs) return null;
  const points = [];
  const savedZ = rigs.fk.armRoot.position.z;
  rigs.fk.armRoot.position.z = 0;
  rigs.fk.armRoot.position.y = state.baseLiftM;
  frames.forEach((frame) => {
    const raw = clampRawToSoft(frame.raw, limitsJoints);
    applyRawToRig(rigs.fk, raw);
    rigs.fk.tcpWorld(tcpVector);
    points.push(tcpVector.x, tcpVector.y, tcpVector.z);
  });
  rigs.fk.armRoot.position.z = savedZ;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(points), 3));
  const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({color: COLORS.trajectory}));
  line.name = "so101-preview-trajectory";
  line.position.z = state.sideBySideActive ? -DUAL_HALF_GAP_M : 0;
  return line;
}

function clearTrajectory() {
  if (previewLine && scene) {
    scene.remove(previewLine);
    previewLine.geometry.dispose();
    previewLine.material.dispose();
  }
  previewLine = null;
}

function finishPreview(done) {
  if (previewRaf && root.cancelAnimationFrame) root.cancelAnimationFrame(previewRaf);
  previewRaf = 0;
  state.previewActive = false;
  clearTrajectory();
  if (previewRestoreGhost !== null) {
    state.ghostVisible = previewRestoreGhost;
    previewRestoreGhost = null;
  }
  refreshSourceModes();
  if (typeof done === "function") done();
}

// ---------------------------------------------------------------- 对外契约

const api = {
  setLivePose(raw6, limitsJoints, sourceLabel) {
    if (Array.isArray(limitsJoints)) state.limitsJoints = limitsJoints;
    if (sourceLabel !== undefined) state.sourceLabel = String(sourceLabel || "");
    state.liveRaw = sanitizeRaw6(raw6);
    if (rigs) {
      applyRawToRig(rigs.follower, state.liveRaw);
      refreshSourceModes();
      if (state.liveRaw) appendTrailFromRig(rigs.follower);
    }
    if (state.sourceLabel) setText("poseSourceLabel", state.sourceLabel);
  },
  setGhostPose(raw6, limitsJoints, visible, label) {
    if (Array.isArray(limitsJoints)) state.limitsJoints = limitsJoints;
    if (state.previewActive) return;
    state.ghostRaw = sanitizeRaw6(raw6);
    if (visible !== undefined) state.ghostVisible = !!visible;
    if (label !== undefined && label) setText("ghostLabel", String(label));
    if (rigs) { applyRawToRig(rigs.ghost, state.ghostRaw); refreshSourceModes(); }
  },
  setLeaderPose(raw6, limitsJoints, visible) {
    if (Array.isArray(limitsJoints)) state.limitsJoints = limitsJoints;
    state.leaderRaw = visible === false ? null : sanitizeRaw6(raw6);
    if (rigs) { applyRawToRig(rigs.leader, state.leaderRaw); refreshSourceModes(); }
  },
  setSourceMode(mode) {
    state.sourceMode = mode === "follower" || mode === "leader" ? mode : "auto";
    refreshSourceModes();
  },
  setLayoutMode(mode) {
    state.layoutMode = mode === "overlay" ? "overlay" : "side_by_side";
    refreshSourceModes();
  },
  setGhostVisible(visible) {
    state.ghostVisible = !!visible;
    refreshSourceModes();
  },
  setCameraView(viewName) {
    applyView(viewName);
  },
  setOverheadCameraVisible(visible) {
    state.sceneLayout.overhead.visible = !!visible;
    updateProps();
    if (!state.sceneLayout.overhead.visible && state.activeCameraMode === "overhead_pov") {
      fallbackToIsoView();
    }
  },
  setWristCameraVisible(visible) {
    state.sceneLayout.wrist.visible = !!visible;
    updateWristCamera();
    if (!state.sceneLayout.wrist.visible && state.activeCameraMode === "wrist_pov") {
      fallbackToIsoView();
    }
  },
  setWristFrustumVisible(visible) {
    state.sceneLayout.wrist.showFrustum = !!visible;
    updateWristCamera();
  },
  setSceneLayout(layout) {
    state.sceneLayout = mergeSceneLayout(state.sceneLayout, layout);
    if (state.propsLocked && drag) cancelActiveDrag(false);
    updateProps();
    updateWristCamera();
    syncTrailPlacement();
    const mode = state.activeCameraMode;
    if ((!state.sceneLayout.overhead.visible && mode === "overhead_pov")
      || (!state.sceneLayout.wrist.visible && mode === "wrist_pov")) {
      fallbackToIsoView();
    }
    return copySceneLayout();
  },
  getSceneLayout() {
    return copySceneLayout();
  },
  resetSceneLayout() {
    if (drag) cancelActiveDrag(false);
    const hadSelectedProp = state.selectedProp !== null;
    state.sceneLayout = defaultSceneLayout();
    state.propsLocked = false;
    state.trailVisible = true;
    state.selectedProp = null;
    state.hoveredProp = null;
    updateProps();
    updateWristCamera();
    syncTrailPlacement();
    if (customPovIdFromView(state.activeCameraMode) !== null) fallbackToIsoView();
    if (hadSelectedProp) emit("onPropSelect", null);
    return copySceneLayout();
  },
  setPropsLocked(locked) {
    state.propsLocked = !!locked;
    if (state.propsLocked) {
      if (drag) cancelActiveDrag(false);
      state.hoveredProp = null;
    }
    updatePropHighlights();
  },
  selectProp(propId) {
    // 顶视相机需可见才可选中；自定义 3D 相机按 id 在列表中查找。
    state.selectedProp = propConfigFor(propId) && (propId !== "overhead" || state.sceneLayout.overhead.visible)
      ? propId
      : null;
    updatePropHighlights();
  },
  setTrailVisible(visible) {
    state.trailVisible = !!visible;
    syncTrailPlacement();
  },
  clearTcpTrail() {
    clearTrail();
  },
  setHighlightedJoint(jointIndex) {
    state.highlightedJoint = Number.isInteger(jointIndex) && jointIndex >= 0 && jointIndex < JOINT_ORDER.length
      ? jointIndex
      : null;
    refreshJointHighlights();
  },
  setCallbacks(handlers) {
    if (!handlers || typeof handlers !== "object") return;
    ["onLayoutChange", "onPropSelect", "onJointHover", "onJointSelect", "onCameraModeChange"].forEach((key) => {
      if (key in handlers) callbacks[key] = typeof handlers[key] === "function" ? handlers[key] : null;
    });
  },
  playPreviewFrames(frames, limitsJoints, onProgress, onDone) {
    const normalized = normalizeFrames(frames);
    if (!normalized.length) {
      if (typeof onDone === "function") onDone();
      return false;
    }
    if (!rigs || !scene) {
      if (typeof onDone === "function") onDone();
      return false;
    }
    if (state.previewActive) finishPreview(null);
    if (Array.isArray(limitsJoints)) state.limitsJoints = limitsJoints;
    state.previewActive = true;
    previewRestoreGhost = state.ghostVisible;
    state.ghostVisible = true;
    previewLine = buildTrajectory(normalized, state.limitsJoints);
    if (previewLine) scene.add(previewLine);
    const durations = [];
    for (let i = 0; i < normalized.length - 1; i += 1) durations.push(frameTimeAt(normalized, i));
    const startedAt = root.performance && root.performance.now ? root.performance.now() : Date.now();
    const tick = () => {
      if (!state.previewActive) return;
      const now = root.performance && root.performance.now ? root.performance.now() : Date.now();
      const elapsed = (now - startedAt) / 1000;
      let index = 0;
      let remaining = elapsed;
      while (index < durations.length && remaining > durations[index]) { remaining -= durations[index]; index += 1; }
      if (index >= normalized.length - 1 && durations.length) {
        state.ghostRaw = clampRawToSoft(normalized[normalized.length - 1].raw, state.limitsJoints);
        applyRawToRig(rigs.ghost, state.ghostRaw);
        refreshSourceModes();
        if (typeof onProgress === "function") onProgress(normalized.length, normalized.length, state.ghostRaw);
        finishPreview(onDone);
        return;
      }
      const current = normalized[index].raw;
      const next = normalized[Math.min(index + 1, normalized.length - 1)].raw;
      const ratio = durations.length ? clampNumber(remaining / durations[index], 0, 1) : 1;
      const blended = current.map((value, k) => value + (next[k] - value) * ratio);
      state.ghostRaw = clampRawToSoft(blended, state.limitsJoints);
      applyRawToRig(rigs.ghost, state.ghostRaw);
      refreshSourceModes();
      if (typeof onProgress === "function") onProgress(index + 1, normalized.length, state.ghostRaw);
      previewRaf = root.requestAnimationFrame ? root.requestAnimationFrame(tick) : 0;
    };
    previewRaf = root.requestAnimationFrame ? root.requestAnimationFrame(tick) : 0;
    if (!previewRaf) { state.ghostRaw = clampRawToSoft(normalized[0].raw, state.limitsJoints); finishPreview(onDone); }
    return true;
  },
  stopPreview() {
    if (!state.previewActive) return false;
    finishPreview(null);
    return true;
  },
  getDebugState() {
    const offsetOf = (rig) => (rig ? {x: rig.armRoot.position.x, y: rig.armRoot.position.y, z: rig.armRoot.position.z} : null);
    const cam = activeCamera();
    const cameraPose = cam ? {
      mode: state.activeCameraMode,
      position: [cam.position.x, cam.position.y, cam.position.z],
      quaternion: [cam.quaternion.x, cam.quaternion.y, cam.quaternion.z, cam.quaternion.w],
      target: state.activeCameraMode === "orbit" && controls
        ? [controls.target.x, controls.target.y, controls.target.z]
        : null,
      fov: cam.fov,
    } : null;
    return {
      ready: state.ready,
      webgl: state.webgl,
      meshesLoaded: state.meshesLoaded,
      meshesTotal: state.meshesTotal,
      framesRendered: state.framesRendered,
      liveRaw: state.liveRaw,
      ghostRaw: state.ghostRaw,
      tcpMm: state.tcpMm,
      leaderRaw: state.leaderRaw,
      ghostVisible: state.ghostVisible,
      standbyActive: state.standbyActive,
      sourceMode: state.sourceMode,
      layoutMode: state.layoutMode,
      sideBySideActive: state.sideBySideActive,
      leaderBaseOffsetM: rigs ? offsetOf(rigs.leader) : null,
      followerBaseOffsetM: rigs ? offsetOf(rigs.follower) : null,
      ghostBaseOffsetM: rigs ? offsetOf(rigs.ghost) : null,
      leaderVisible: rigs ? rigs.leader.armRoot.visible !== false : false,
      followerVisible: rigs ? rigs.follower.armRoot.visible !== false : false,
      viewName: state.viewName,
      activeCameraMode: state.activeCameraMode,
      previewActive: state.previewActive,
      wristCameraVisible: !!state.sceneLayout.wrist.visible,
      wristFrustumVisible: !!state.sceneLayout.wrist.showFrustum,
      overheadCameraVisible: !!state.sceneLayout.overhead.visible,
      overheadFrustumVisible: props && props.overhead && props.overhead.frustumGroup
        ? props.overhead.frustumGroup.visible !== false
        : !!(state.sceneLayout.overhead.visible && state.sceneLayout.overhead.showFrustum),
      customCamerasCount: Array.isArray(state.sceneLayout.customCameras) ? state.sceneLayout.customCameras.length : 0,
      customCameraIds: Array.isArray(state.sceneLayout.customCameras)
        ? state.sceneLayout.customCameras.map((item) => item.id)
        : [],
      benchMm: {width: BENCH.widthMm, depth: BENCH.depthMm, gridStep: BENCH.gridStepMm},
      sceneLayout: copySceneLayout(),
      selectedProp: state.selectedProp,
      hoveredJoint: state.hoveredJoint,
      selectedJoint: state.selectedJoint,
      overheadFootprintCorners: state.overheadFootprintCorners.map((pair) => pair.slice()),
      trailPointsCount: trail ? trail.count : 0,
      trailVisible: state.trailVisible,
      hasFakeObstacle: false,
      cameraPose,
      meshErrors: state.meshErrors.slice(),
      baseLiftMm: state.baseLiftM * 1000,
    };
  },
};

root.SO101Viewer = api;

function boot() {
  if (!doc) return;
  let ok = false;
  try {
    ok = initScene();
  } catch (error) {
    ok = false;
    state.meshErrors.push("init: " + (error && error.message ? error.message : String(error)));
  }
  if (!ok) {
    degrade("当前浏览器或显卡未提供可用的 WebGL，3D 数字孪生已降级为文字提示。六轴读回、滑块、预设点位、录制与回放不受影响。");
    return;
  }
  state.ready = true;
  refreshSourceModes();
}

if (doc) {
  if (doc.readyState === "loading") doc.addEventListener("DOMContentLoaded", boot);
  else boot();
}

