// viewer3d.js — FR20 3D FK visualization (ES module, importmap)
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

/* ── FR20 kinematic chain from URDF ──────────────────────────── */
const CHAIN = [
  { p:[0, 0, 0],       rpy:[0, 0, 0],                ax:[0,0,1], mesh:'base_link.STL',     color:0x8899aa },
  { p:[0, 0, 0.215],   rpy:[Math.PI/2, 0, 0],        ax:[0,0,1], mesh:'shoulder_link.STL',  color:0x8899aa },
  { p:[-1, 0, 0],      rpy:[0, 0, 0],                ax:[0,0,1], mesh:'upperarm_link.STL',  color:0x8899aa },
  { p:[-0.716, 0, 0],  rpy:[0, 0, 0],                ax:[0,0,1], mesh:'forearm_link.STL',   color:0x8899aa },
  { p:[0, 0, 0.16601], rpy:[Math.PI/2, 0, 0],        ax:[0,0,1], mesh:'wrist1_link.STL',    color:0x6688bb },
  { p:[0, 0, 0.138],   rpy:[-Math.PI/2, 0, 0],       ax:[0,0,1], mesh:'wrist2_link.STL',    color:0x6688bb },
];
const EE_MESH = 'wrist3_link.STL';
const EE_COLOR = 0x7788cc;
const JOINT_NAMES = ['j1','j2','j3','j4','j5','j6'];
const stlLoader = new STLLoader();

let scene, camera, renderer, controls;
let bodies = [];
let eeGroup = null;
let simMode = true;
let liveJoints = [0,0,0,0,0,0];
let liveTCP = [0,0,0,0,0,0];
let jointAngles = [0,0,0,0,0,0];

// ── ghost (IK preview) ──
let ghostBodies = [];
let ghostRoot = null;

// ── sequence playback state ──
let seqWaypoints = [];   // [{joints:[deg*6], memo:'...'}]
let seqIdx = -1;         // current target waypoint index (-1 = not playing)
let seqPlaying = false;
let seqSpeed = 1.0;      // deg/frame interpolation speed
let seqCurrent = [0,0,0,0,0,0]; // interpolating joint angles (deg)

/* ── helpers ──────────────────────────────────────────────────── */
function rpyToQuat(r, p, y) {
  return new THREE.Quaternion().setFromEuler(new THREE.Euler(r, p, y, 'XYZ'));
}

function loadMesh(parent, file, color) {
  stlLoader.load('meshes/' + file, (geo) => {
    geo.computeVertexNormals();
    const mat = new THREE.MeshPhongMaterial({ color, specular:0x222222, shininess:20 });
    parent.add(new THREE.Mesh(geo, mat));
  }, undefined, (err) => console.warn('STL load fail:', file, err));
}

/* ── build scene graph ────────────────────────────────────────── */
function buildRobot() {
  const baseGroup = new THREE.Group();
  baseGroup.rotation.x = -Math.PI / 2;
  scene.add(baseGroup);
  loadMesh(baseGroup, 'base_link.STL', 0x8899aa);

  let parent = baseGroup;
  CHAIN.forEach((jnt, i) => {
    const body = new THREE.Group();
    body.position.set(...jnt.p);
    body.quaternion.copy(rpyToQuat(...jnt.rpy));
    parent.add(body);
    const pivot = new THREE.Group();
    body.add(pivot);
    if (i < CHAIN.length - 1) loadMesh(pivot, CHAIN[i + 1].mesh, CHAIN[i + 1].color);
    bodies.push({ body, pivot });
    parent = pivot;
  });
  eeGroup = new THREE.Group();
  parent.add(eeGroup);
  loadMesh(eeGroup, EE_MESH, EE_COLOR);
}

/* ── ghost robot (IK preview overlay) ────────────────────────── */
const GHOST_COLOR = 0xff8800;
const GHOST_OPACITY = 0.3;

function loadGhostMesh(parent, file) {
  stlLoader.load('meshes/' + file, (geo) => {
    geo.computeVertexNormals();
    const mat = new THREE.MeshPhongMaterial({
      color: GHOST_COLOR, transparent: true, opacity: GHOST_OPACITY,
      depthWrite: false, specular: 0x222222, shininess: 20,
    });
    parent.add(new THREE.Mesh(geo, mat));
  });
}

function buildGhostRobot() {
  ghostRoot = new THREE.Group();
  ghostRoot.rotation.x = -Math.PI / 2;
  ghostRoot.visible = false;
  scene.add(ghostRoot);
  loadGhostMesh(ghostRoot, 'base_link.STL');

  let parent = ghostRoot;
  ghostBodies = [];
  CHAIN.forEach((jnt, i) => {
    const body = new THREE.Group();
    body.position.set(...jnt.p);
    body.quaternion.copy(rpyToQuat(...jnt.rpy));
    parent.add(body);
    const pivot = new THREE.Group();
    body.add(pivot);
    if (i < CHAIN.length - 1) loadGhostMesh(pivot, CHAIN[i + 1].mesh);
    ghostBodies.push({ body, pivot });
    parent = pivot;
  });
  const gee = new THREE.Group();
  parent.add(gee);
  loadGhostMesh(gee, EE_MESH);
}

function showGhost(degs) {
  if (!ghostRoot) return;
  ghostRoot.visible = true;
  degs.forEach((d, i) => {
    if (i < ghostBodies.length) {
      ghostBodies[i].pivot.rotation.z = d * Math.PI / 180;
    }
  });
}

function hideGhost() {
  if (ghostRoot) ghostRoot.visible = false;
}

/* ── joint control ────────────────────────────────────────────── */
function setJointRad(idx, rad) {
  if (idx < 0 || idx >= bodies.length) return;
  jointAngles[idx] = rad;
  bodies[idx].pivot.rotation.z = rad;
}

function setAllDeg(degs) {
  degs.forEach((d, i) => setJointRad(i, d * Math.PI / 180));
  syncSliders(degs);
}

/* ── sliders ──────────────────────────────────────────────────── */
const LIMITS_DEG = [
  [-175, 175], [-265, 85], [-162, 162],
  [-265, 85],  [-175, 175], [-175, 175],
];

function buildSliders() {
  const panel = document.getElementById('viewer3d-sliders');
  if (!panel) return;
  panel.innerHTML = '';
  JOINT_NAMES.forEach((name, idx) => {
    const [lo, hi] = LIMITS_DEG[idx];
    const row = document.createElement('div');
    row.className = 'slider-row';
    const lbl = document.createElement('span');
    lbl.className = 'slider-label'; lbl.textContent = 'J' + (idx + 1);
    const slider = document.createElement('input');
    slider.type = 'range'; slider.min = lo; slider.max = hi;
    slider.step = 0.5; slider.value = 0;
    slider.id = 'v3d-j' + idx; slider.className = 'v3d-slider';
    const val = document.createElement('span');
    val.className = 'slider-val'; val.id = 'v3d-j' + idx + '-val'; val.textContent = '0.0';
    slider.addEventListener('input', () => {
      if (!simMode || seqPlaying) return;
      val.textContent = parseFloat(slider.value).toFixed(1);
      setJointRad(idx, parseFloat(slider.value) * Math.PI / 180);
    });
    row.appendChild(lbl); row.appendChild(slider); row.appendChild(val);
    panel.appendChild(row);
  });
}

function syncSliders(degs) {
  degs.forEach((d, i) => {
    const sl = document.getElementById('v3d-j' + i);
    const vl = document.getElementById('v3d-j' + i + '-val');
    if (sl) sl.value = d.toFixed(1);
    if (vl) vl.textContent = d.toFixed(1);
  });
}

/* ── TCP readout ──────────────────────────────────────────────── */
function updateTCP() {
  const el = document.getElementById('v3d-tcp');
  if (!el) return;
  const t = liveTCP;
  el.textContent = 'TCP  X=' + t[0].toFixed(2) +
    '  Y=' + t[1].toFixed(2) + '  Z=' + t[2].toFixed(2) +
    '  Rx=' + t[3].toFixed(2) + '  Ry=' + t[4].toFixed(2) +
    '  Rz=' + t[5].toFixed(2);
}

/* ── sequence playback ────────────────────────────────────────── */
function seqLoadCSV(text) {
  const lines = text.split('\n').filter(l => l.trim());
  if (lines.length < 2) return;
  const header = lines[0].split(',').map(h => h.trim().toLowerCase());
  const wps = [];
  for (let i = 1; i < lines.length; i++) {
    const vals = lines[i].split(',');
    const obj = {};
    header.forEach((h, j) => obj[h] = (vals[j] || '').trim());
    wps.push({
      joints: [parseFloat(obj.j1)||0, parseFloat(obj.j2)||0, parseFloat(obj.j3)||0,
               parseFloat(obj.j4)||0, parseFloat(obj.j5)||0, parseFloat(obj.j6)||0],
      memo: obj.memo || obj.label || '',
    });
  }
  seqLoadWaypoints(wps);
}

function seqLoadWaypoints(wps) {
  seqWaypoints = wps;
  seqIdx = -1;
  seqPlaying = false;
  simMode = true;
  updateSeqUI();
  if (seqWaypoints.length) {
    setAllDeg(seqWaypoints[0].joints);
    seqCurrent = [...seqWaypoints[0].joints];
    seqIdx = 0;
  }
  updateSeqUI();
}

function seqPlay() {
  if (!seqWaypoints.length) return;
  if (seqIdx < 0) seqIdx = 0;
  seqPlaying = true;
  simMode = true;  // SIM 모드로 전환
  const badge = document.getElementById('v3d-mode-badge');
  if (badge) { badge.textContent = 'PLAY SEQ'; badge.className = 'badge busy'; }
  updateSeqUI();
}

function seqPause() {
  seqPlaying = false;
  updateSeqUI();
}

function seqStop() {
  seqPlaying = false;
  seqIdx = 0;
  if (seqWaypoints.length) {
    seqCurrent = [...seqWaypoints[0].joints];
    setAllDeg(seqCurrent);
  }
  updateSeqUI();
}

function seqNext() {
  if (seqIdx < seqWaypoints.length - 1) {
    seqIdx++;
    seqCurrent = [...seqWaypoints[seqIdx].joints];
    setAllDeg(seqCurrent);
  }
  updateSeqUI();
}

function seqPrev() {
  if (seqIdx > 0) {
    seqIdx--;
    seqCurrent = [...seqWaypoints[seqIdx].joints];
    setAllDeg(seqCurrent);
  }
  updateSeqUI();
}

function seqStepAnim() {
  if (!seqPlaying || seqIdx < 0 || seqIdx >= seqWaypoints.length) return;
  const target = seqWaypoints[seqIdx].joints;
  let arrived = true;
  for (let i = 0; i < 6; i++) {
    const diff = target[i] - seqCurrent[i];
    if (Math.abs(diff) > 0.1) {
      arrived = false;
      seqCurrent[i] += Math.sign(diff) * Math.min(Math.abs(diff), seqSpeed);
    } else {
      seqCurrent[i] = target[i];
    }
  }
  setAllDeg(seqCurrent);

  if (arrived) {
    if (seqIdx < seqWaypoints.length - 1) {
      seqIdx++;
      updateSeqUI();
    } else {
      seqPlaying = false;
      const badge = document.getElementById('v3d-mode-badge');
      if (badge) { badge.textContent = 'SEQ DONE'; badge.className = 'badge idle'; }
      updateSeqUI();
    }
  }
}

function updateSeqUI() {
  const el = document.getElementById('v3d-seq-status');
  if (!el) return;
  if (!seqWaypoints.length) {
    el.textContent = '시퀀스 미로드 — 저장된 시퀀스의 [3D] 버튼을 누르세요';
    return;
  }
  const wp = seqWaypoints[seqIdx] || seqWaypoints[0];
  const state = seqPlaying ? '▶ 재생중' : '⏸ 정지';
  el.textContent = state + '  ' + (seqIdx + 1) + '/' + seqWaypoints.length +
    '  [' + wp.memo + ']' +
    '  J=(' + wp.joints.map(v => v.toFixed(1)).join(', ') + ')';
}

/* ── init & animate ───────────────────────────────────────────── */
function init() {
  const container = document.getElementById('viewer3d-canvas');
  if (!container) return;

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1a1a2e);
  camera = new THREE.PerspectiveCamera(50,
    container.clientWidth / container.clientHeight, 0.01, 20);
  camera.position.set(2.0, 1.8, 2.5);

  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.setPixelRatio(window.devicePixelRatio);
  container.appendChild(renderer.domElement);

  scene.add(new THREE.AmbientLight(0xffffff, 0.5));
  const dl = new THREE.DirectionalLight(0xffffff, 0.9);
  dl.position.set(3, 5, 3); scene.add(dl);
  const dl2 = new THREE.DirectionalLight(0xffffff, 0.3);
  dl2.position.set(-2, 3, -1); scene.add(dl2);

  scene.add(new THREE.GridHelper(4, 20, 0x444466, 0x333355));
  scene.add(new THREE.AxesHelper(0.3));

  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.6, 0);
  controls.update();

  new ResizeObserver(() => {
    camera.aspect = container.clientWidth / container.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(container.clientWidth, container.clientHeight);
  }).observe(container);

  buildRobot();
  buildGhostRobot();
  buildSliders();
  setAllDeg([0, -90, 125, -125, -90, 0]);
  seqCurrent = [0, -90, 125, -125, -90, 0];
  animate();
  console.log('[3D] FR20 viewer initialized');
}

function animate() {
  requestAnimationFrame(animate);
  if (seqPlaying) {
    seqStepAnim();
  } else if (!simMode) {
    liveJoints.forEach((d, i) => setJointRad(i, d * Math.PI / 180));
    syncSliders(liveJoints);
  }
  updateTCP();
  controls.update();
  renderer.render(scene, camera);
}

/* ── public API ───────────────────────────────────────────────── */
window.viewer3d = {
  init,
  setSimMode(on) {
    simMode = on;
    seqPlaying = false;
    const badge = document.getElementById('v3d-mode-badge');
    if (badge) {
      badge.textContent = simMode ? 'SIM MODE' : 'LIVE MODE';
      badge.className = simMode ? 'badge idle' : 'badge busy';
    }
    updateSeqUI();
  },
  updateLiveJoints(joints) { liveJoints = joints; },
  updateLiveTCP(tcp) { liveTCP = tcp; },
  setAllJoints: setAllDeg,
  isSimMode() { return simMode; },
  updateTCP,
  // sequence
  seqLoadCSV,
  seqPlay,
  seqPause,
  seqStop,
  seqNext,
  seqPrev,
  setSeqSpeed(v) { seqSpeed = v; },
  getSeqWaypoints() { return seqWaypoints; },
  // sequence (client-side 3D preview)
  seqLoadWaypoints,
  // ghost (IK preview)
  showGhost,
  hideGhost,
};
