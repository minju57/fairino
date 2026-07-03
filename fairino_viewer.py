"""
FAIRINO HDF5 Joint Viewer

Usage:
    python fairino_viewer.py                        # ~/fairino_records/ 의 모든 에피소드
    python fairino_viewer.py --dir /path/to/dir
    python fairino_viewer.py 0 1 3                  # 특정 에피소드 번호
"""

import argparse
import http.server
import json
import os
import socketserver
import sys
import threading

import h5py
import numpy as np

DEFAULT_DIR = os.path.expanduser("/home/kimminju/git/FAIRINO/data")
HTTP_PORT   = 8082

JOINT_NAMES   = ["J1", "J2", "J3", "J4", "J5", "J6"]
TCP_NAMES     = ["X", "Y", "Z", "Rx", "Ry", "Rz"]
TCP_XYZ_NAMES = ["X", "Y", "Z"]
COLORS = [
    "#1f77b4", "#ff7f0e", "#2ca02c", "#d62728",
    "#9467bd", "#8c564b", "#e377c2", "#17becf",
    "#bcbd22", "#aec7e8", "#ffbb78", "#98df8a",
]


def load_episode(path):
    with h5py.File(path, "r") as f:
        ts       = f["timestamp"][:].tolist()
        q_pos    = f["q_pos"][:].astype(np.float32)
        tcp_pose = f["tcp_pose"][:].astype(np.float32)
        q_vel    = f["q_vel"][:].astype(np.float32)
        hz       = float(f.attrs.get("hz", 20))
        n        = int(f.attrs.get("n_steps", len(ts)))

    T = q_pos.shape[0]

    def stats(arr):
        return {
            "mean": float(np.mean(arr)),
            "std":  float(np.std(arr)),
            "min":  float(np.min(arr)),
            "max":  float(np.max(arr)),
            "pp":   float(np.max(arr) - np.min(arr)),
        }

    dur       = ts[-1] if ts else 0.0
    actual_hz = round(T / dur, 1) if dur > 0 else hz

    # TCP XYZ: 시작점 기준 상대 위치 (ΔX, ΔY, ΔZ)
    tcp_xyz = tcp_pose[:, :3]                          # (T, 3) mm
    tcp_rel = tcp_xyz - tcp_xyz[0:1, :]               # (T, 3) mm, 시작점=0

    # TCP XYZ 속도: 실제 타임스탬프로 미분 (mm/s)
    ts_arr  = np.array(ts, dtype=np.float64)
    tcp_vel_xyz = np.zeros((T, 3), dtype=np.float32)
    if T > 1:
        dt = np.diff(ts_arr)                           # (T-1,)
        dt = np.where(dt < 1e-6, 1e-6, dt)            # 0 나누기 방지
        tcp_vel_xyz[1:] = np.diff(tcp_xyz, axis=0) / dt[:, None]
    # 끝점 노이즈 억제: 첫 샘플 = 두 번째와 동일
    if T > 1:
        tcp_vel_xyz[0] = tcp_vel_xyz[1]

    return {
        "name":        os.path.basename(path).replace(".hdf5", ""),
        "hz":          hz,
        "actual_hz":   actual_hz,
        "n_steps":     n,
        "duration":    round(dur, 2),
        "t":           ts,
        "q_pos":       [q_pos[:, j].tolist()      for j in range(6)],
        "q_vel":       [q_vel[:, j].tolist()       for j in range(6)],
        "tcp_pose":    [tcp_pose[:, j].tolist()    for j in range(6)],
        "tcp_rel":     [tcp_rel[:, j].tolist()     for j in range(3)],  # ΔX ΔY ΔZ (mm)
        "tcp_vel_xyz": [tcp_vel_xyz[:, j].tolist() for j in range(3)],  # vX vY vZ (mm/s)
        "joint_stats": [stats(q_pos[:, j])         for j in range(6)],
        "vel_stats":   [stats(q_vel[:, j])          for j in range(6)],
        "tcp_stats":   [stats(tcp_pose[:, j])       for j in range(6)],
        "tcp_rel_stats":     [stats(tcp_rel[:, j])      for j in range(3)],
        "tcp_vel_stats":     [stats(tcp_vel_xyz[:, j])  for j in range(3)],
    }


def build_html(episodes):
    ep_json      = json.dumps(episodes)
    colors_json  = json.dumps(COLORS)
    jnames_json  = json.dumps(JOINT_NAMES)
    tnames_json  = json.dumps(TCP_NAMES)
    txyznames_json = json.dumps(TCP_XYZ_NAMES)

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>FAIRINO Joint Viewer</title>
<script src="https://cdn.plot.ly/plotly-2.27.0.min.js"></script>
<style>
* {{ box-sizing: border-box; margin: 0; padding: 0; }}
body {{ font-family: monospace; display: flex; height: 100vh; overflow: hidden;
       background: #131720; color: #c8cdd5; }}

#sidebar {{
  width: 270px; min-width: 270px; overflow-y: auto;
  background: #1a1f2e; border-right: 1px solid #2a3040;
  padding: 12px 10px; display: flex; flex-direction: column; gap: 6px;
}}
#sidebar h2 {{ font-size: 11px; letter-spacing: 0.18em; color: #5b8fbf;
  text-transform: uppercase; padding-bottom: 6px; border-bottom: 1px solid #2a3040; }}

.sb-top {{ display: flex; gap: 4px; }}
.sb-top button {{ flex: 1; padding: 4px 0; font-size: 10px;
  background: #222a3a; border: 1px solid #2a3040; color: #8a9ab5;
  border-radius: 3px; cursor: pointer; }}
.sb-top button:hover {{ background: #2d3750; color: #c8cdd5; }}

.ep-card {{
  border: 1px solid #2a3040; border-left-width: 3px; border-radius: 4px;
  padding: 8px; display: flex; align-items: flex-start; gap: 7px;
  transition: background 0.1s;
}}
.ep-card:hover {{ background: #202535; }}
.ep-card > input {{ margin-top: 3px; cursor: pointer; flex-shrink: 0; }}
.ep-body {{ flex: 1; display: flex; flex-direction: column; gap: 3px; min-width: 0; }}
.ep-name {{ font-size: 12px; font-weight: bold; }}
.ep-meta {{ font-size: 10px; color: #6a7a90; }}
.ep-vstd {{ font-size: 10px; }}

#plot-area {{ flex: 1; overflow-y: auto; display: flex; flex-direction: column; background: #131720; }}

.ctrl-bar {{
  padding: 7px 14px; border-bottom: 1px solid #2a3040;
  display: flex; gap: 8px; align-items: center; flex-wrap: wrap; flex-shrink: 0;
  background: #1a1f2e;
}}
.ctrl-bar label {{ font-size: 11px; color: #8a9ab5; }}
.ctrl-bar select {{
  background: #222a3a; color: #c8cdd5; border: 1px solid #3a4555;
  padding: 3px 6px; border-radius: 3px; font-size: 11px; font-family: monospace;
}}
.sig-group {{ display: flex; border: 1px solid #3a4555; border-radius: 3px; overflow: hidden; }}
.sig-group button {{
  border-radius: 0; border: none; border-right: 1px solid #3a4555;
  padding: 4px 10px; background: #222a3a; font-size: 11px; color: #8a9ab5; cursor: pointer;
}}
.sig-group button:last-child {{ border-right: none; }}
.sig-group button.active {{ background: rgba(91,169,247,.2); color: #5BA9F7; }}
.divider {{ width: 1px; height: 16px; background: #2a3040; flex-shrink: 0; }}
.ctrl-btn {{
  background: #222a3a; color: #8a9ab5; border: 1px solid #2a3040;
  padding: 4px 11px; border-radius: 3px; cursor: pointer; font-size: 11px;
}}
.ctrl-btn:hover {{ background: #2d3750; color: #c8cdd5; }}

#stats-panel {{ flex-shrink: 0; overflow-x: auto; border-bottom: 1px solid #2a3040; background: #161b28; }}
#stats-panel.hidden {{ display: none; }}
#stats-table {{ width: 100%; border-collapse: collapse; font-size: 10px; font-family: monospace; white-space: nowrap; }}
#stats-table th {{ background: #1a1f2e; color: #5b8fbf; font-weight: 600;
  padding: 5px 10px; text-align: left; border-bottom: 1px solid #2a3040; position: sticky; top: 0; }}
#stats-table td {{ padding: 4px 10px; border-bottom: 1px solid #1e2535; color: #c8cdd5; }}
#stats-table tr:hover td {{ background: #1e2535; }}
.color-dot {{ display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 5px; }}
</style>
</head>
<body>

<div id="sidebar">
  <h2>FAIRINO Viewer</h2>
  <div class="sb-top">
    <button onclick="selectAll(true)">All</button>
    <button onclick="selectAll(false)">None</button>
  </div>
  <div id="ep-list"></div>
</div>

<div id="plot-area">
  <div id="stats-panel" class="hidden">
    <table id="stats-table">
      <thead><tr>
        <th></th><th>Episode</th><th>Duration</th><th>Hz</th>
        <th>Vel std mean (°/s)</th><th>Vel max (°/s)</th>
        <th>TCP X pp (mm)</th><th>TCP Y pp (mm)</th><th>TCP Z pp (mm)</th>
      </tr></thead>
      <tbody id="stats-body"></tbody>
    </table>
  </div>

  <div class="ctrl-bar">
    <label>Signal:</label>
    <div class="sig-group">
      <button id="sig-pos"     class="active" onclick="setSignal('pos')">Joint POS (°)</button>
      <button id="sig-vel"                    onclick="setSignal('vel')">Joint VEL (°/s)</button>
      <button id="sig-tcp_rel"                onclick="setSignal('tcp_rel')">TCP Δ POS (mm)</button>
      <button id="sig-tcp_vel"                onclick="setSignal('tcp_vel')">TCP VEL (mm/s)</button>
      <button id="sig-tcp"                    onclick="setSignal('tcp')">TCP Abs</button>
    </div>
    <div class="divider"></div>
    <label>Channel:</label>
    <select id="ch-select" onchange="render()">
      <option value="all">All</option>
    </select>
    <div class="divider"></div>
    <button class="ctrl-btn" id="btn-stats" onclick="toggleStats()">Stats ▾</button>
  </div>

  <div id="chart"></div>
</div>

<script>
const EPISODES  = {ep_json};
const COLORS    = {colors_json};
const JNAMES    = {jnames_json};
const TNAMES    = {tnames_json};
const XYZNAMES  = {txyznames_json};

let checked      = new Array(EPISODES.length).fill(true);
let signal       = 'pos';
let statsVisible = false;

// signal → 채널 이름 매핑
function chNames() {{
  if (signal === 'pos' || signal === 'vel') return JNAMES;
  if (signal === 'tcp') return TNAMES;
  return XYZNAMES;  // tcp_rel, tcp_vel
}}

// ── channel select ────────────────────────────────────────────────────────────
function initChannelSelect() {{
  const sel  = document.getElementById('ch-select');
  const prev = sel.value;
  sel.innerHTML = '<option value="all">All</option>';
  chNames().forEach((n, i) => {{
    const o = document.createElement('option');
    o.value = i; o.textContent = n;
    sel.appendChild(o);
  }});
  if (prev !== 'all' && parseInt(prev) < chNames().length) sel.value = prev;
  else sel.value = 'all';
}}

// ── sidebar ───────────────────────────────────────────────────────────────────
function buildSidebar() {{
  const list = document.getElementById('ep-list');
  list.innerHTML = '';
  EPISODES.forEach((ep, i) => {{
    const color = COLORS[i % COLORS.length];
    // mean vel std across joints
    const vstd = (ep.vel_stats.reduce((s, vs) => s + vs.std, 0) / ep.vel_stats.length).toFixed(3);
    const vstdColor = parseFloat(vstd) > 5 ? '#e07070' : parseFloat(vstd) > 1 ? '#e0a060' : '#6abf6a';
    const card = document.createElement('div');
    card.className = 'ep-card';
    card.style.borderLeftColor = color;
    card.innerHTML = `
      <input type="checkbox" id="cb${{i}}" ${{checked[i]?'checked':''}}
        style="accent-color:${{color}}" onchange="toggle(${{i}},this.checked)">
      <div class="ep-body">
        <span class="ep-name" style="color:${{color}}">${{ep.name}}</span>
        <span class="ep-meta">${{ep.duration.toFixed(1)}}s &nbsp;·&nbsp; ${{ep.actual_hz}} Hz &nbsp;·&nbsp; ${{ep.n_steps}} steps</span>
        <span class="ep-vstd" style="color:${{vstdColor}}">vel std ${{vstd}} °/s</span>
      </div>`;
    list.appendChild(card);
  }});
}}

function toggle(i, v) {{ checked[i] = v; render(); if (statsVisible) buildStats(); }}
function selectAll(v) {{
  checked = new Array(EPISODES.length).fill(v);
  document.querySelectorAll('#ep-list input[type=checkbox]').forEach(cb => cb.checked = v);
  render(); if (statsVisible) buildStats();
}}

// ── signal ────────────────────────────────────────────────────────────────────
function setSignal(s) {{
  signal = s;
  ['pos','vel','tcp_rel','tcp_vel','tcp'].forEach(k => {{
    const el = document.getElementById('sig-' + k);
    if (el) el.classList.toggle('active', k === s);
  }});
  initChannelSelect();
  render();
}}

// ── stats ─────────────────────────────────────────────────────────────────────
function toggleStats() {{
  statsVisible = !statsVisible;
  document.getElementById('stats-panel').classList.toggle('hidden', !statsVisible);
  document.getElementById('btn-stats').textContent = statsVisible ? 'Stats ▴' : 'Stats ▾';
  if (statsVisible) buildStats();
}}

function buildStats() {{
  const tbody = document.getElementById('stats-body');
  tbody.innerHTML = '';
  EPISODES.forEach((ep, i) => {{
    if (!checked[i]) return;
    const color   = COLORS[i % COLORS.length];
    const vstdMean = (ep.vel_stats.reduce((s, vs) => s + vs.std, 0) / ep.vel_stats.length).toFixed(3);
    const vmaxAll  = Math.max(...ep.vel_stats.map(s => Math.max(Math.abs(s.min), s.max))).toFixed(2);
    const tr = document.createElement('tr');
    tr.innerHTML = `
      <td><span class="color-dot" style="background:${{color}}"></span></td>
      <td style="color:${{color}};font-weight:bold">${{ep.name}}</td>
      <td>${{ep.duration.toFixed(1)}}s</td>
      <td>${{ep.actual_hz}}</td>
      <td>${{vstdMean}}</td>
      <td>${{vmaxAll}}</td>
      <td>${{ep.tcp_stats[0].pp.toFixed(3)}}</td>
      <td>${{ep.tcp_stats[1].pp.toFixed(3)}}</td>
      <td>${{ep.tcp_stats[2].pp.toFixed(3)}}</td>`;
    tbody.appendChild(tr);
  }});
}}

// ── render ────────────────────────────────────────────────────────────────────
const SIG_CFG = {{
  pos:     {{ names: JNAMES,    unit: ch => '°',       key: (ep,ch) => ep.q_pos[ch] }},
  vel:     {{ names: JNAMES,    unit: ch => '°/s',     key: (ep,ch) => ep.q_vel[ch] }},
  tcp_rel: {{ names: XYZNAMES,  unit: ch => 'mm',      key: (ep,ch) => ep.tcp_rel[ch] }},
  tcp_vel: {{ names: XYZNAMES,  unit: ch => 'mm/s',    key: (ep,ch) => ep.tcp_vel_xyz[ch] }},
  tcp:     {{ names: TNAMES,    unit: ch => ch < 3 ? 'mm' : '°', key: (ep,ch) => ep.tcp_pose[ch] }},
}};

function render() {{
  const cfg    = SIG_CFG[signal] || SIG_CFG.pos;
  const chVal  = document.getElementById('ch-select').value;
  const chList = chVal === 'all' ? [...Array(cfg.names.length).keys()] : [parseInt(chVal)];

  const traces = [];
  const layout = {{
    paper_bgcolor: '#131720', plot_bgcolor: '#1a1f2e',
    font:   {{ color: '#c8cdd5', size: 11 }},
    margin: {{ l: 80, r: 20, t: 15, b: 45 }},
    height: Math.max(300, chList.length * 200),
    showlegend: true,
    legend: {{ bgcolor: '#1a1f2e', bordercolor: '#2a3040', borderwidth: 1, font: {{ size: 10 }} }},
    grid: {{ rows: chList.length, columns: 1, pattern: 'independent' }},
  }};

  chList.forEach((ch, ri) => {{
    const ax = ri === 0 ? '' : String(ri + 1);
    layout[`xaxis${{ax}}`] = {{ gridcolor:'#2a3040', zeroline:false,
      title: ri === chList.length - 1 ? 'Time [s]' : '' }};
    layout[`yaxis${{ax}}`] = {{ gridcolor:'#2a3040', zeroline: signal === 'tcp_rel',
      title: `${{cfg.names[ch]}} [${{cfg.unit(ch)}}]` }};

    EPISODES.forEach((ep, i) => {{
      if (!checked[i]) return;
      traces.push({{
        x: ep.t, y: cfg.key(ep, ch),
        type: 'scattergl', mode: 'lines',
        name: ep.name,
        line: {{ color: COLORS[i % COLORS.length], width: 1.5 }},
        xaxis: ri === 0 ? 'x' : `x${{ri+1}}`,
        yaxis: ri === 0 ? 'y' : `y${{ri+1}}`,
        legendgroup: String(i), showlegend: ri === 0,
      }});
    }});
  }});

  Plotly.react('chart', traces, layout, {{ responsive: true }});
}}

initChannelSelect();
buildSidebar();
render();
</script>
</body>
</html>"""


def serve(html_path):
    serve_dir = os.path.dirname(os.path.abspath(html_path))
    filename  = os.path.basename(html_path)
    url       = f"http://localhost:{HTTP_PORT}/{filename}"

    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=serve_dir, **kw)
        def log_message(self, *a):
            pass

    try:
        srv = socketserver.TCPServer(("", HTTP_PORT), Handler)
    except OSError:
        print(f"Port {HTTP_PORT} already in use. Open manually:\n  {html_path}")
        return

    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"\nViewer: {url}")
    print("  Ctrl+C to stop\n")
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        srv.shutdown()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("episodes", nargs="*", help="Episode numbers (default: all)")
    parser.add_argument("--dir", default=DEFAULT_DIR)
    args = parser.parse_args()

    d = args.dir
    if not os.path.isdir(d):
        print(f"Directory not found: {d}")
        sys.exit(1)

    all_files = sorted(
        [f for f in os.listdir(d) if f.startswith("episode_") and f.endswith(".hdf5")],
        key=lambda f: int(f.split("_")[1].split(".")[0])
    )

    if args.episodes:
        paths = [os.path.join(d, f"episode_{n}.hdf5") for n in args.episodes]
    else:
        paths = [os.path.join(d, f) for f in all_files]

    if not paths:
        print(f"No episodes found in {d}")
        sys.exit(1)

    print(f"Loading {len(paths)} episode(s)...")
    episodes = []
    for p in paths:
        if not os.path.exists(p):
            print(f"  [SKIP] {p} not found")
            continue
        try:
            ep = load_episode(p)
            episodes.append(ep)
            print(f"  {ep['name']:20s}  {ep['n_steps']} steps  {ep['duration']:.1f}s  {ep['actual_hz']} Hz")
        except Exception as e:
            print(f"  [SKIP] {p}: {e}")

    if not episodes:
        print("No valid episodes.")
        sys.exit(1)

    out_html = os.path.join(d, "viewer.html")
    with open(out_html, "w") as f:
        f.write(build_html(episodes))
    print(f"\nBuilt: {out_html}")
    serve(out_html)


if __name__ == "__main__":
    main()
