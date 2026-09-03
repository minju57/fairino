// ── WebSocket ────────────────────────────────────────────────
let ws;
let connected = false;

function connect() {
  ws = new WebSocket(`ws://${location.hostname}:8765`);
  ws.onopen = () => {
    connected = true;
    document.getElementById('ws-status').textContent = 'WS Connected';
    document.getElementById('ws-status').className = 'connected';
  };
  ws.onclose = () => {
    connected = false;
    document.getElementById('ws-status').textContent = 'WS Disconnected';
    document.getElementById('ws-status').className = 'disconnected';
    setTimeout(connect, 1500);
  };
  ws.onmessage = (e) => {
    try { onTelemetry(JSON.parse(e.data)); } catch (err) {}
  };
}

function send(obj) {
  if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj));
}

function sendStop() { send({ action: 'stop' }); }

// ── Tab switching ────────────────────────────────────────────
let viewer3dInitialized = false;
document.querySelectorAll('.tab').forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach(b => b.classList.remove('active'));
    document.querySelectorAll('main').forEach(m => m.classList.add('hidden'));
    btn.classList.add('active');
    document.getElementById(btn.dataset.tab).classList.remove('hidden');
    // SEQUENCE 탭 처음 열 때 3D viewer 초기화
    if (btn.dataset.tab === 'tab-seq' && !viewer3dInitialized && window.viewer3d) {
      viewer3d.init();
      viewer3dInitialized = true;
    }
  });
});

// ── 3D mode toggle ──────────────────────────────────────────
function toggle3DMode(mode) {
  if (!window.viewer3d) return;
  if (mode === 'live') {
    viewer3d.setSimMode(false);
  } else if (mode === 'sim') {
    viewer3d.setSimMode(true);
  } else if (mode === 'home') {
    viewer3d.setSimMode(true);
    viewer3d.setAllJoints([0, -90, 125, -125, -90, 0]);
  }
}

// ── E-STOP ───────────────────────────────────────────────────
document.getElementById('btn-estop').addEventListener('click', sendStop);

// ── Builder type toggle ──────────────────────────────────────
document.getElementById('sb-type').addEventListener('change', (e) => {
  const v = e.target.value;
  document.getElementById('sb-pose-params').classList.toggle('hidden', v !== 'pose');
  document.getElementById('sb-move-params').classList.toggle('hidden', v !== 'move');
  document.getElementById('sb-grip-params').classList.toggle('hidden', v !== 'gripper');
  document.getElementById('sb-wait-params').classList.toggle('hidden', v !== 'wait');
  document.getElementById('sb-vel-params').classList.toggle('hidden', v === 'wait' || v === 'gripper');
});

// ── Jog buttons (generated) ──────────────────────────────────
const JOINT_LABELS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
const CART_LABELS  = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'];
const CART_COLORS  = ['ax-x', 'ax-y', 'ax-z', 'ax-r', 'ax-r', 'ax-r'];

function buildJogGrid(containerId, labels, actionType, stepId, velId, ovlId, colorClasses) {
  const el = document.getElementById(containerId);
  let html = '';
  labels.forEach((lbl, i) => {
    // 위치/회전 그룹 구분선 (Cartesian에서 Z와 Rx 사이)
    if (colorClasses && i === 3) {
      html += '<div class="sep"></div>';
    }
    const cls = colorClasses ? colorClasses[i] : 'ax-j';
    html += `
      <span class="axis-label ${cls}">${lbl}</span>
      <button class="jog-btn neg" onclick="jogCmd('${actionType}',${i},-1,'${stepId}','${velId}','${ovlId}')">-</button>
      <button class="jog-btn pos" onclick="jogCmd('${actionType}',${i},+1,'${stepId}','${velId}','${ovlId}')">+</button>`;
  });
  el.innerHTML = html;
}
buildJogGrid('jog-joints', JOINT_LABELS, 'jog_joint', 'jog-jstep', 'jog-jvel', 'jog-jovl', null);
buildJogGrid('jog-cart',   CART_LABELS,  'jog_cart',  'jog-cstep', 'jog-cvel', 'jog-covl', CART_COLORS);

function jogCmd(action, axis, sign, stepId, velId, ovlId) {
  send({
    action,
    axis,
    sign,
    step: parseFloat(document.getElementById(stepId).value),
    vel:  parseInt(document.getElementById(velId).value),
    ovl:  parseInt(document.getElementById(ovlId).value),
  });
}

// ── Gripper ──────────────────────────────────────────────────
function gripOpen() {
  send({
    action: 'gripper', pos: 100,
    vel: parseInt(document.getElementById('grip-vel').value),
    force: parseInt(document.getElementById('grip-force').value),
  });
}
function gripClose() {
  send({
    action: 'gripper', pos: 0,
    vel: parseInt(document.getElementById('grip-vel').value),
    force: parseInt(document.getElementById('grip-force').value),
  });
}
function gripGo() {
  send({
    action: 'gripper',
    pos: parseInt(document.getElementById('grip-pos').value),
    vel: parseInt(document.getElementById('grip-vel').value),
    force: parseInt(document.getElementById('grip-force').value),
  });
}

// ── IK Preview ──────────────────────────────────────────────
let _currentTCP = [0,0,0,0,0,0];
let _lastIKJoints = null;
let _lastIKTcp = null;
let _lastIKHash = '';

function ikFillCurrent() {
  document.getElementById('ik-x').value = _currentTCP[0].toFixed(2);
  document.getElementById('ik-y').value = _currentTCP[1].toFixed(2);
  document.getElementById('ik-z').value = _currentTCP[2].toFixed(2);
  document.getElementById('ik-rx').value = _currentTCP[3].toFixed(2);
  document.getElementById('ik-ry').value = _currentTCP[4].toFixed(2);
  document.getElementById('ik-rz').value = _currentTCP[5].toFixed(2);
}

function ikPreview() {
  const tcp = [
    parseFloat(document.getElementById('ik-x').value) || 0,
    parseFloat(document.getElementById('ik-y').value) || 0,
    parseFloat(document.getElementById('ik-z').value) || 0,
    parseFloat(document.getElementById('ik-rx').value) || 0,
    parseFloat(document.getElementById('ik-ry').value) || 0,
    parseFloat(document.getElementById('ik-rz').value) || 0,
  ];
  send({ action: 'ik_solve', tcp });
}

function ikClear() {
  send({ action: 'ik_clear' });
  if (window.viewer3d) viewer3d.hideGhost();
  _lastIKJoints = null;
  _lastIKTcp = null;
  _lastIKHash = '';
  document.getElementById('ik-result').textContent = '';
}

function ikMove(target) {
  if (!_lastIKJoints) return alert('먼저 Preview를 실행하세요');
  const vel = parseInt(document.getElementById('ik-vel').value);
  send({ action: 'pose_save_direct', name: '_ik_target', joints: _lastIKJoints, tcp: _lastIKTcp });
  send({ action: 'pose_go', name: '_ik_target', target, vel, ovl: 100, mode: 'movej' });
  ikClear();
}

// ── Telemetry handler ────────────────────────────────────────
let lastPoseKeys = '';
let lastSeqKeys  = '';

function onTelemetry(d) {
  if (d.type !== 'telemetry') return;

  // Joint angles
  _currentTCP = [...d.tcp];
  for (let i = 0; i < 6; i++) {
    document.getElementById('j' + i).textContent = d.joints[i].toFixed(2);
    document.getElementById('t' + i).textContent = d.tcp[i].toFixed(2);
  }

  // Status badge
  const badge = document.getElementById('status-busy');
  if (d.seq_running) {
    badge.textContent = `SEQ: ${d.seq_name} [${d.seq_step + 1}]`;
    badge.className = 'badge busy';
  } else if (d.busy) {
    badge.textContent = 'BUSY';
    badge.className = 'badge busy';
  } else {
    badge.textContent = 'IDLE';
    badge.className = 'badge idle';
  }

  // Message bar
  const msgPrefix = d.sim_mode ? '[SIM] ' : '';
  document.getElementById('msg-bar').textContent = msgPrefix + (d.msg || '--');

  // Seq status
  const seqSt = document.getElementById('seq-status');
  if (d.seq_running) {
    seqSt.textContent = `Running: ${d.seq_name} step ${d.seq_step + 1}`;
    seqSt.style.color = '#e67e22';
  } else {
    seqSt.textContent = '';
  }

  // Disable jog buttons when busy
  document.querySelectorAll('.jog-btn').forEach(b => b.disabled = d.busy);

  // 3D viewer — 실제 로봇 조인트+TCP 값 전달
  if (window.viewer3d) {
    viewer3d.updateLiveJoints(d.joints);
    viewer3d.updateLiveTCP(d.tcp);
  }

  // Trace
  traceAddPoint(d.tcp);
  if (traceData.length && !document.getElementById('tab-trace').classList.contains('hidden')) {
    traceRender();
  }

  // Logs
  if (d.logs) renderLogs(d.logs);

  // Update pose/sequence lists only when keys change
  _cachedPoses = d.poses || {};
  const pk = Object.keys(_cachedPoses).join(',');
  if (pk !== lastPoseKeys) {
    lastPoseKeys = pk;
    renderPoseList(_cachedPoses);
    renderPoseDropdown(_cachedPoses);
  }
  const sk = Object.keys(d.sequences || {}).join(',');
  if (sk !== lastSeqKeys) {
    lastSeqKeys = sk;
    renderSeqList(d.sequences);
  }

  // SIM/REAL 버튼 — 렌더 후에 적용 (renderSeqList/renderPoseList 이후)
  const isSim = !!d.sim_mode;
  document.querySelectorAll('.seq-sim-btn, .pose-sim-btn').forEach(b => {
    b.disabled = !isSim || d.busy;
    b.style.opacity = isSim ? '1' : '0.35';
  });
  document.querySelectorAll('.seq-real-btn, .pose-real-btn').forEach(b => {
    b.disabled = isSim || d.busy;
    b.style.opacity = isSim ? '0.35' : '1';
  });

  // IK preview ghost
  const ikp = d.ik_preview || null;
  const ikHash = ikp ? JSON.stringify(ikp.joints) : '';
  if (ikHash !== _lastIKHash) {
    _lastIKHash = ikHash;
    if (ikp) {
      _lastIKJoints = ikp.joints;
      _lastIKTcp = ikp.tcp;
      if (window.viewer3d) viewer3d.showGhost(ikp.joints);
      const el = document.getElementById('ik-result');
      if (el) el.innerHTML = `<span style="color:#4ecdc4">IK OK</span> ` +
        `err=${ikp.err_mm}mm  J=(${ikp.joints.map(v => v.toFixed(1)).join(', ')})`;
    } else {
      _lastIKJoints = null;
      _lastIKTcp = null;
      if (window.viewer3d) viewer3d.hideGhost();
      const el = document.getElementById('ik-result');
      if (el) el.textContent = '';
    }
  }
}

// ── Pose functions ───────────────────────────────────────────
function savePose() {
  const name = document.getElementById('pose-name').value.trim();
  if (!name) return alert('Enter a pose name');
  send({ action: 'pose_save', name });
  document.getElementById('pose-name').value = '';
}

function poseGo(name, target) {
  send({
    action: 'pose_go',
    name,
    target,
    vel:  parseInt(document.getElementById('pose-vel').value),
    ovl:  parseInt(document.getElementById('pose-ovl').value),
    mode: document.getElementById('pose-mode').value,
  });
}

function poseDelete(name) {
  if (confirm(`Delete pose "${name}"?`)) {
    send({ action: 'pose_delete', name });
  }
}

function renderPoseList(poses) {
  const el = document.getElementById('pose-list');
  const names = Object.keys(poses || {});
  if (!names.length) { el.innerHTML = '<div style="color:#666;padding:10px">No saved poses</div>'; return; }
  el.innerHTML = names.map(n => {
    const p = poses[n];
    const jStr = p.joints.map(v => v.toFixed(1)).join(', ');
    return `<div class="pose-item">
      <span class="name">${n}</span>
      <span class="info">[${jStr}]</span>
      <button class="btn sm pose-sim-btn" onclick="poseGo('${n}','sim')">SIM</button>
      <button class="btn danger sm pose-real-btn" onclick="poseGo('${n}','real')">REAL</button>
      <button class="btn sm" onclick="poseDelete('${n}')">Del</button>
    </div>`;
  }).join('');
}

function renderPoseDropdown(poses) {
  const sel = document.getElementById('sb-pose');
  const names = Object.keys(poses || {});
  sel.innerHTML = names.map(n => `<option value="${n}">${n}</option>`).join('');
}

// ── Sequence Builder ─────────────────────────────────────────
let seqSteps = [];

const AXIS_NAMES = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'];

function sbAdd() {
  const type = document.getElementById('sb-type').value;
  if (type === 'pose') {
    const name = document.getElementById('sb-pose').value;
    if (!name) return alert('Select a pose');
    seqSteps.push({
      type: 'pose',
      name,
      vel:  parseInt(document.getElementById('sb-vel').value),
      mode: document.getElementById('sb-mode').value,
    });
  } else if (type === 'move') {
    const axis = parseInt(document.getElementById('sb-axis').value);
    const dist = parseFloat(document.getElementById('sb-dist').value);
    const vel  = parseInt(document.getElementById('sb-vel').value);
    seqSteps.push({ type: 'move', axis, dist, vel });
  } else if (type === 'gripper') {
    seqSteps.push({
      type: 'gripper',
      pos:   parseInt(document.getElementById('sb-grip-pos').value),
      vel:   parseInt(document.getElementById('grip-vel').value),
      force: parseInt(document.getElementById('sb-grip-force').value),
    });
  } else {
    seqSteps.push({
      type: 'wait',
      sec: parseFloat(document.getElementById('sb-sec').value),
    });
  }
  renderBuilderSteps();
}

function sbRemove(i) {
  seqSteps.splice(i, 1);
  renderBuilderSteps();
}

function sbMoveUp(i) {
  if (i <= 0) return;
  [seqSteps[i - 1], seqSteps[i]] = [seqSteps[i], seqSteps[i - 1]];
  renderBuilderSteps();
}

function sbMoveDown(i) {
  if (i >= seqSteps.length - 1) return;
  [seqSteps[i], seqSteps[i + 1]] = [seqSteps[i + 1], seqSteps[i]];
  renderBuilderSteps();
}

function sbEdit(i, field, value) {
  const s = seqSteps[i];
  if (field === 'vel' || field === 'axis' || field === 'pos' || field === 'force') s[field] = parseInt(value);
  else if (field === 'dist' || field === 'sec') s[field] = parseFloat(value);
  else if (field === 'mode') s[field] = value;
}

function sbClear() {
  seqSteps = [];
  renderBuilderSteps();
}

function renderBuilderSteps() {
  const el = document.getElementById('sb-steps');
  if (!seqSteps.length) { el.innerHTML = ''; return; }
  el.innerHTML = seqSteps.map((s, i) => {
    let desc, edits = '';
    if (s.type === 'pose') {
      desc = `-> ${s.name}`;
      edits = `<select class="step-edit" onchange="sbEdit(${i},'mode',this.value)">
        <option value="movej"${s.mode==='movej'?' selected':''}>MoveJ</option>
        <option value="movel"${s.mode==='movel'?' selected':''}>MoveL</option>
      </select>
      <input class="step-edit num" type="number" value="${s.vel}" min="1" max="100"
        onchange="sbEdit(${i},'vel',this.value)"><span class="step-unit">%</span>`;
    } else if (s.type === 'move') {
      const unit = s.axis < 3 ? 'mm' : 'deg';
      desc = '';
      edits = `<select class="step-edit" onchange="sbEdit(${i},'axis',this.value);renderBuilderSteps()">
        ${AXIS_NAMES.map((a,ai) => `<option value="${ai}"${ai===s.axis?' selected':''}>${a}</option>`).join('')}
      </select>
      <input class="step-edit num" type="number" value="${s.dist}" step="1"
        onchange="sbEdit(${i},'dist',this.value)"><span class="step-unit">${unit}</span>
      <input class="step-edit num" type="number" value="${s.vel}" min="1" max="100"
        onchange="sbEdit(${i},'vel',this.value)"><span class="step-unit">%</span>`;
    } else if (s.type === 'gripper') {
      desc = 'Gripper';
      edits = `<span class="step-unit">pos:</span><input class="step-edit num" type="number" value="${s.pos}" min="0" max="100" step="5"
        onchange="sbEdit(${i},'pos',this.value)"><span class="step-unit">%</span>
      <span class="step-unit">force:</span><input class="step-edit num" type="number" value="${s.force}" min="0" max="100" step="10"
        onchange="sbEdit(${i},'force',this.value)"><span class="step-unit">%</span>
      <span class="step-unit">vel:</span><input class="step-edit num" type="number" value="${s.vel}" min="0" max="100" step="10"
        onchange="sbEdit(${i},'vel',this.value)"><span class="step-unit">%</span>`;
    } else {
      desc = 'Wait';
      edits = `<input class="step-edit num" type="number" value="${s.sec}" min="0.1" max="30" step="0.1"
        onchange="sbEdit(${i},'sec',this.value)"><span class="step-unit">s</span>`;
    }
    const upDis = i === 0 ? ' disabled' : '';
    const dnDis = i === seqSteps.length - 1 ? ' disabled' : '';
    return `<div class="step-item">
      <span class="idx">${i + 1}.</span>
      <span class="desc">${desc}</span>
      <span class="step-edits">${edits}</span>
      <span class="step-actions">
        <button class="btn-icon" onclick="sbMoveUp(${i})"${upDis}>▲</button>
        <button class="btn-icon" onclick="sbMoveDown(${i})"${dnDis}>▼</button>
        <button class="btn-icon del" onclick="sbRemove(${i})">✕</button>
      </span>
    </div>`;
  }).join('');
}

function seqSave() {
  const name = document.getElementById('seq-name').value.trim();
  if (!name) return alert('Enter a sequence name');
  if (!seqSteps.length) return alert('Add steps first');
  send({ action: 'seq_save', name, steps: JSON.parse(JSON.stringify(seqSteps)) });
  document.getElementById('seq-name').value = '';
}

function seqLoad(name) {
  const seq = _cachedSequences[name];
  if (!seq) return;
  seqSteps = JSON.parse(JSON.stringify(seq.steps || []));
  document.getElementById('seq-name').value = name;
  renderBuilderSteps();
  // 빌더 영역으로 스크롤
  document.getElementById('sb-steps').scrollIntoView({ behavior: 'smooth', block: 'nearest' });
}

// ── Sequence List ────────────────────────────────────────────
let _cachedSequences = {};
let _cachedPoses = {};

function seqRun(name, target) {
  send({
    action: 'seq_run',
    name,
    target,
    vel: parseInt(document.getElementById('seq-vel').value),
    ovl: parseInt(document.getElementById('seq-ovl').value),
  });
}

function seqDelete(name) {
  if (confirm(`Delete sequence "${name}"?`)) {
    send({ action: 'seq_delete', name });
  }
}

function seqPreview3D(name) {
  const seq = _cachedSequences[name];
  if (!seq || !seq.steps) return alert('시퀀스를 찾을 수 없습니다');
  const wps = [];
  for (const s of seq.steps) {
    if (s.type === 'pose') {
      const pose = _cachedPoses[s.name];
      if (pose && pose.joints) {
        wps.push({ joints: pose.joints, memo: s.name });
      }
    }
  }
  if (!wps.length) return alert('조인트값이 있는 포즈 스텝이 없습니다');
  if (!window.viewer3d) return;
  if (!viewer3dInitialized) { viewer3d.init(); viewer3dInitialized = true; }
  viewer3d.seqLoadWaypoints(wps);
  viewer3d.seqPlay();
  // 3D viewer 영역으로 스크롤
  document.getElementById('viewer3d-canvas').scrollIntoView({ behavior: 'smooth', block: 'center' });
}

function renderSeqList(sequences) {
  _cachedSequences = sequences || {};
  const el = document.getElementById('seq-list');
  const names = Object.keys(_cachedSequences);
  if (!names.length) { el.innerHTML = '<div style="color:#666;padding:10px">No saved sequences</div>'; return; }
  el.innerHTML = names.map(n => {
    const steps = _cachedSequences[n].steps || [];
    // 시퀀스 모드 판별 (MoveJ/MoveL 표시)
    const modes = new Set(steps.filter(s => s.type === 'pose').map(s => (s.mode || 'movej').toUpperCase()));
    const modeTag = modes.size === 1 ? [...modes][0] : 'MIXED';
    const modeColor = modeTag === 'MOVEJ' ? '#42a5f5' : modeTag === 'MOVEL' ? '#ef5350' : '#e67e22';
    const desc = steps.length <= 6
      ? steps.map(s => {
          if (s.type === 'pose') return s.name;
          if (s.type === 'move') return `${AXIS_NAMES[s.axis]}${s.dist>0?'+':''}${s.dist}`;
          if (s.type === 'gripper') return `grip(${s.pos}%)`;
          return `wait ${s.sec}s`;
        }).join(' -> ')
      : `${steps.length} steps`;
    return `<div class="seq-item">
      <span class="name">${n}</span>
      <span style="color:${modeColor}; font-weight:700; font-size:11px; margin:0 4px">${modeTag}</span>
      <span class="info">${desc}</span>
      <button class="btn blue sm" onclick="seqLoad('${n}')">Edit</button>
      <button class="btn warn sm" onclick="seqPreview3D('${n}')">3D</button>
      <button class="btn sm seq-sim-btn" onclick="seqRun('${n}','sim')">SIM</button>
      <button class="btn danger sm seq-real-btn" onclick="seqRun('${n}','real')">REAL</button>
      <button class="btn sm" onclick="seqDelete('${n}')">Del</button>
    </div>`;
  }).join('');
}

// ── Command Log ──────────────────────────────────────────────
let _lastLogLen = 0;

function renderLogs(logs) {
  if (logs.length === _lastLogLen) return;
  _lastLogLen = logs.length;
  const html = logs.map(line => {
    // 함수명 하이라이트
    return line
      .replace(/^(\[[^\]]+\])/, '<span class="log-ts">$1</span>')
      .replace(/(MoveJ|MoveL|MoveGripper|SingularAvoidStart|SingularAvoidEnd|ImmStopJOG|StopMotion|GetActualTCPPose|GetActualJointPosDegree)/g,
        '<span class="log-fn">$1</span>');
  }).join('\n');
  for (const id of ['log-jog', 'log-pose', 'log-seq']) {
    const el = document.getElementById(id);
    if (el) {
      el.innerHTML = html;
      el.scrollTop = el.scrollHeight;
    }
  }
}

// ── Trace (time-series charts) ───────────────────────────────
const TRACE_WINDOW = 30; // 최근 30초만 표시
let traceData = [];      // [{t, tcp:[x,y,z,rx,ry,rz]}]
let traceT0 = performance.now();

function traceAddPoint(tcp) {
  const t = (performance.now() - traceT0) / 1000;
  traceData.push({ t, tcp: [tcp[0], tcp[1], tcp[2], tcp[3], tcp[4], tcp[5]] });
  while (traceData.length > 0 && traceData[0].t < t - TRACE_WINDOW) {
    traceData.shift();
  }
}

function traceSaveCSV() {
  if (!traceData.length) return alert('No data');
  let csv = 'time,X,Y,Z,Rx,Ry,Rz\n';
  for (const d of traceData) {
    csv += `${d.t.toFixed(3)},${d.tcp.map(v => v.toFixed(3)).join(',')}\n`;
  }
  const blob = new Blob([csv], { type: 'text/csv' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `tcp_trace_${new Date().toISOString().slice(0,19).replace(/:/g,'')}.csv`;
  a.click();
}

const CHART_COLORS = ['#ef5350', '#66bb6a', '#42a5f5', '#ff7043', '#ab47bc', '#26c6da'];
const CHART_LABELS_POS = ['X', 'Y', 'Z'];
const CHART_LABELS_ROT = ['Rx', 'Ry', 'Rz'];

function drawChart(canvasId, indices, labels, unit) {
  const cvs = document.getElementById(canvasId);
  if (!cvs) return;
  const ctx = cvs.getContext('2d');
  const W = cvs.width, H = cvs.height;
  ctx.clearRect(0, 0, W, H);

  const pad = { l: 55, r: 14, t: 14, b: 28 };
  const cw = W - pad.l - pad.r;
  const ch = H - pad.t - pad.b;

  // 빈 상태
  if (traceData.length < 2) {
    ctx.fillStyle = '#555'; ctx.font = '13px monospace'; ctx.textAlign = 'center';
    ctx.fillText('Waiting for data...', W/2, H/2);
    return;
  }

  // 시간 범위
  const tMin = traceData[0].t;
  const tMax = traceData[traceData.length - 1].t;
  const tSpan = Math.max(tMax - tMin, 0.1);

  // 값 범위
  let vMin = Infinity, vMax = -Infinity;
  for (const d of traceData) {
    for (const idx of indices) {
      vMin = Math.min(vMin, d.tcp[idx]);
      vMax = Math.max(vMax, d.tcp[idx]);
    }
  }
  const vMargin = Math.max((vMax - vMin) * 0.1, 0.5);
  vMin -= vMargin; vMax += vMargin;
  const vSpan = vMax - vMin;

  // 그리드
  ctx.strokeStyle = '#222'; ctx.lineWidth = 0.5;
  for (let i = 0; i <= 4; i++) {
    const y = pad.t + ch * i / 4;
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + cw, y); ctx.stroke();
  }
  for (let i = 0; i <= 5; i++) {
    const x = pad.l + cw * i / 5;
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ch); ctx.stroke();
  }

  // Y축 라벨
  ctx.fillStyle = '#666'; ctx.font = '10px monospace'; ctx.textAlign = 'right';
  for (let i = 0; i <= 4; i++) {
    const v = vMax - vSpan * i / 4;
    const y = pad.t + ch * i / 4;
    ctx.fillText(v.toFixed(1), pad.l - 4, y + 3);
  }

  // X축 라벨 (시간)
  ctx.textAlign = 'center';
  for (let i = 0; i <= 5; i++) {
    const t = tMin + tSpan * i / 5;
    const x = pad.l + cw * i / 5;
    ctx.fillText(t.toFixed(1) + 's', x, H - 6);
  }

  // 데이터 라인
  for (let li = 0; li < indices.length; li++) {
    const idx = indices[li];
    ctx.beginPath();
    for (let i = 0; i < traceData.length; i++) {
      const x = pad.l + ((traceData[i].t - tMin) / tSpan) * cw;
      const y = pad.t + ((vMax - traceData[i].tcp[idx]) / vSpan) * ch;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = CHART_COLORS[idx];
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }

  // 범례
  ctx.font = '11px monospace';
  for (let li = 0; li < labels.length; li++) {
    const idx = indices[li];
    const x = pad.l + 8 + li * 52;
    ctx.fillStyle = CHART_COLORS[idx];
    ctx.fillRect(x, pad.t + 4, 12, 3);
    ctx.fillText(labels[li], x + 16, pad.t + 10);
  }

  // 현재값 (오른쪽)
  ctx.textAlign = 'right';
  const last = traceData[traceData.length - 1];
  for (let li = 0; li < indices.length; li++) {
    const idx = indices[li];
    const v = last.tcp[idx];
    const y = pad.t + ((vMax - v) / vSpan) * ch;
    ctx.fillStyle = CHART_COLORS[idx];
    ctx.font = '10px monospace';
    ctx.fillText(v.toFixed(1), pad.l + cw + pad.r - 2, Math.max(pad.t + 10, Math.min(y + 3, pad.t + ch - 2)));
  }
}

function traceRender() {
  drawChart('chart-pos', [0, 1, 2], CHART_LABELS_POS, 'mm');
  drawChart('chart-rot', [3, 4, 5], CHART_LABELS_ROT, 'deg');
}

// ── CSV Import (dual: MoveJ + MoveL) ────────────────────────
function csvImport() {
  const fileInput = document.getElementById('csv-file');
  const file = fileInput.files[0];
  if (!file) return alert('CSV 파일을 선택하세요');
  const vel = parseInt(document.getElementById('csv-vel').value);
  const baseName = file.name.replace('.csv', '');

  const reader = new FileReader();
  reader.onload = (e) => {
    const csvText = e.target.result;
    const lines = csvText.split('\n').filter(l => l.trim());
    if (lines.length < 2) return alert('CSV 데이터 없음');

    const header = lines[0].split(',').map(h => h.trim().toLowerCase());
    const rows = lines.slice(1).map(l => {
      const vals = l.split(',');
      const obj = {};
      header.forEach((h, i) => obj[h] = vals[i] ? vals[i].trim() : '');
      return obj;
    });

    // 각 웨이포인트에 대해 pose 저장 + 두 시퀀스 스텝 생성
    const stepsJ = [];
    const stepsL = [];
    rows.forEach((r, i) => {
      const memo = r.memo || r.label || '';
      const joints = [parseFloat(r.j1)||0, parseFloat(r.j2)||0, parseFloat(r.j3)||0,
                      parseFloat(r.j4)||0, parseFloat(r.j5)||0, parseFloat(r.j6)||0];
      const tcp = [parseFloat(r.x_mm)||0, parseFloat(r.y_mm)||0, parseFloat(r.z_mm)||0,
                   parseFloat(r.rx)||0, parseFloat(r.ry)||0, parseFloat(r.rz)||0];
      const poseName = 'csv_' + (r.idx || r.wp || i) + '_' + memo.replace(/\s/g, '_');
      send({ action: 'pose_save_direct', name: poseName, joints, tcp });
      stepsJ.push({ type: 'pose', name: poseName, vel, mode: 'movej' });
      stepsL.push({ type: 'pose', name: poseName, vel, mode: 'movel' });
    });

    // 두 시퀀스를 서버에 자동 저장
    const nameJ = baseName + '_J';
    const nameL = baseName + '_L';
    send({ action: 'seq_save', name: nameJ, steps: stepsJ });
    send({ action: 'seq_save', name: nameL, steps: stepsL });

    // 미리보기
    const preview = document.getElementById('csv-preview');
    preview.innerHTML = `<b>${rows.length}개 웨이포인트 → 시퀀스 2개 자동 생성</b><br>` +
      `<span style="color:#42a5f5">${nameJ}</span> — MoveJ (조인트값 j1~j6)<br>` +
      `<span style="color:#ef5350">${nameL}</span> — MoveL (TCP x,y,z,rx,ry,rz)<br><br>` +
      rows.map((r, i) => {
        const memo = r.memo || r.label || '';
        return `${i+1}. [${memo}] J=(${r.j1},${r.j2},${r.j3},${r.j4},${r.j5},${r.j6})  TCP=(${r.x_mm},${r.y_mm},${r.z_mm})`;
      }).join('<br>');

    // 빌더에는 MoveJ 버전 로드 (편집용)
    seqSteps = JSON.parse(JSON.stringify(stepsJ));
    renderBuilderSteps();
    document.getElementById('seq-name').value = nameJ;

    // 3D viewer에도 자동 로드
    if (window.viewer3d) {
      if (!viewer3dInitialized) { viewer3d.init(); viewer3dInitialized = true; }
      viewer3d.seqLoadCSV(csvText);
    }
  };
  reader.readAsText(file);
}

// ── 3D Canvas Resize ────────────────────────────────────────
(function() {
  const handle = document.getElementById('v3d-resize');
  const canvas = document.getElementById('viewer3d-canvas');
  if (!handle || !canvas) return;
  let dragging = false, startY = 0, startH = 0;
  handle.addEventListener('mousedown', (e) => {
    dragging = true;
    startY = e.clientY;
    startH = canvas.offsetHeight;
    e.preventDefault();
  });
  document.addEventListener('mousemove', (e) => {
    if (!dragging) return;
    const h = Math.max(300, startH + (e.clientY - startY));
    canvas.style.height = h + 'px';
  });
  document.addEventListener('mouseup', () => { dragging = false; });
})();

// ── Init ─────────────────────────────────────────────────────
connect();
