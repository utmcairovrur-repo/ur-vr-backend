#!/usr/bin/env python3
"""Parse debug log → self-contained Three.js HTML visualization."""

import re, sys, json
import numpy as np

LOG = sys.argv[1] if len(sys.argv) > 1 else "debug_2026-06-10T16-07-27.log"
OUT = LOG.replace(".log", "_viz.html")

RE_SAMPLE  = re.compile(r"(\d{2}:\d{2}:\d{2}).*__main__: sample: pos=\[([^\]]+)\]")
RE_SERVO   = re.compile(r"(\d{2}:\d{2}:\d{2}).*servo_tool: xyz=\[([^\]]+)\]")
RE_GETPOSE = re.compile(r"(\d{2}:\d{2}:\d{2}).*get_tool_pose: xyz=\[([^\]]+)\]")

def ts(s):
    h, m, sec = s.split(":"); return int(h)*3600 + int(m)*60 + float(sec)

def floats(s):
    return [float(v.strip()) for v in s.split(",")]

ctrl, robot, pose = [], [], []
with open(LOG) as f:
    for line in f:
        m = RE_SAMPLE.search(line)
        if m: ctrl.append([ts(m.group(1))] + floats(m.group(2))); continue
        m = RE_SERVO.search(line)
        if m: robot.append([ts(m.group(1))] + floats(m.group(2))); continue
        m = RE_GETPOSE.search(line)
        if m: pose.append([ts(m.group(1))] + floats(m.group(2)))

ctrl  = np.array(ctrl)   if ctrl  else np.empty((0,4))
robot = np.array(robot)  if robot else np.empty((0,4))

# normalize timestamps to 0
t0 = min(ctrl[0,0] if len(ctrl) else 1e9,
         robot[0,0] if len(robot) else 1e9)
if len(ctrl):  ctrl[:,0]  -= t0
if len(robot): robot[:,0] -= t0

# downsample to max 3000 pts each (keep shape)
def ds(arr, n=3000):
    if len(arr) <= n: return arr
    idx = np.round(np.linspace(0, len(arr)-1, n)).astype(int)
    return arr[idx]

ctrl_ds  = ds(ctrl)
robot_ds = ds(robot)

def to_js_array(arr):
    return json.dumps(arr[:,1:4].tolist())   # xyz only

def to_js_times(arr):
    return json.dumps(arr[:,0].tolist())

ctrl_pts  = to_js_array(ctrl_ds)
robot_pts = to_js_array(robot_ds)
ctrl_ts   = to_js_times(ctrl_ds)
robot_ts  = to_js_times(robot_ds)
t_max     = float(max(ctrl_ds[-1,0] if len(ctrl_ds) else 0,
                      robot_ds[-1,0] if len(robot_ds) else 0))

stats = {
    "log": LOG,
    "ctrl_samples":  int(len(ctrl)),
    "robot_samples": int(len(robot)),
    "duration_s":    round(t_max, 2),
}

HTML = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"/>
<title>UR Robot Teleop — Trajectory Viz</title>
<style>
* {{ margin:0; padding:0; box-sizing:border-box; }}
body {{ background:#0d1117; color:#e6edf3; font-family:monospace; overflow:hidden; }}
#canvas {{ display:block; }}
#ui {{
  position:fixed; top:12px; left:12px; width:260px;
  background:rgba(22,27,34,0.92); border:1px solid #30363d;
  border-radius:8px; padding:14px; font-size:12px;
  pointer-events:auto; z-index:10;
}}
#ui h2 {{ font-size:13px; color:#58a6ff; margin-bottom:10px; }}
.row {{ display:flex; justify-content:space-between; margin:3px 0; }}
.key {{ color:#8b949e; }}
.val {{ color:#e6edf3; }}
#legend {{ margin:10px 0; }}
.dot {{ display:inline-block; width:10px; height:10px; border-radius:50%; margin-right:6px; vertical-align:middle; }}
#scrubber-wrap {{ margin-top:12px; }}
#scrubber {{ width:100%; accent-color:#58a6ff; cursor:pointer; }}
#time-label {{ text-align:center; color:#58a6ff; margin-top:4px; }}
#anim-btn {{
  width:100%; margin-top:8px; padding:5px; background:#21262d;
  border:1px solid #30363d; border-radius:4px; color:#58a6ff;
  cursor:pointer; font-family:monospace; font-size:12px;
}}
#anim-btn:hover {{ background:#30363d; }}
#toggle-wrap {{ margin-top:10px; display:flex; gap:8px; }}
.tog {{
  flex:1; padding:4px; background:#21262d; border:1px solid #30363d;
  border-radius:4px; color:#8b949e; cursor:pointer; font-size:11px;
  font-family:monospace; text-align:center;
}}
.tog.active {{ border-color:#58a6ff; color:#58a6ff; }}
#help {{ position:fixed; bottom:12px; left:12px; font-size:10px; color:#484f58; }}
</style>
</head>
<body>
<canvas id="canvas"></canvas>

<div id="ui">
  <h2>&#9679; Teleop Trajectory</h2>
  <div class="row"><span class="key">Log</span><span class="val">{stats['log']}</span></div>
  <div class="row"><span class="key">Duration</span><span class="val">{stats['duration_s']} s</span></div>
  <div class="row"><span class="key">Controller pts</span><span class="val">{stats['ctrl_samples']:,}</span></div>
  <div class="row"><span class="key">Robot TCP pts</span><span class="val">{stats['robot_samples']:,}</span></div>
  <div id="legend">
    <div><span class="dot" style="background:#4da6ff"></span>Controller (VR)</div>
    <div style="margin-top:4px"><span class="dot" style="background:#ff6b6b"></span>Robot TCP</div>
  </div>
  <div id="toggle-wrap">
    <button class="tog active" id="tog-ctrl" onclick="toggleCtrl()">Controller</button>
    <button class="tog active" id="tog-robot" onclick="toggleRobot()">Robot TCP</button>
  </div>
  <div id="scrubber-wrap">
    <input type="range" id="scrubber" min="0" max="1000" value="1000"
           oninput="onScrub(this.value)"/>
    <div id="time-label">t = {stats['duration_s']} s (all)</div>
  </div>
  <button id="anim-btn" onclick="toggleAnim()">&#9654; Animate</button>
</div>

<div id="help">Left-drag: rotate &nbsp;|&nbsp; Scroll: zoom &nbsp;|&nbsp; Right-drag: pan</div>

<script type="importmap">
{{
  "imports": {{
    "three": "https://cdn.jsdelivr.net/npm/three@0.165.0/build/three.module.js",
    "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.165.0/examples/jsm/"
  }}
}}
</script>
<script type="module">
import * as THREE from 'three';
import {{ OrbitControls }} from 'three/addons/controls/OrbitControls.js';

// ── data ──────────────────────────────────────────────────────────────────────
const CTRL_PTS   = {ctrl_pts};
const ROBOT_PTS  = {robot_pts};
const CTRL_TS    = {ctrl_ts};
const ROBOT_TS   = {robot_ts};
const T_MAX      = {t_max};

// ── scene ─────────────────────────────────────────────────────────────────────
const renderer = new THREE.WebGLRenderer({{ canvas: document.getElementById('canvas'), antialias: true }});
renderer.setPixelRatio(devicePixelRatio);
renderer.setClearColor(0x0d1117);

const scene  = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(50, 1, 0.001, 100);
camera.position.set(0.5, 0.5, 1.2);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;

// ── axes helper ───────────────────────────────────────────────────────────────
scene.add(new THREE.AxesHelper(0.3));

// ── grid ──────────────────────────────────────────────────────────────────────
const grid = new THREE.GridHelper(2, 20, 0x21262d, 0x21262d);
grid.position.y = -0.3;
scene.add(grid);

// ── helpers ───────────────────────────────────────────────────────────────────
function makeLine(pts, color) {{
  if (!pts.length) return null;
  const geo = new THREE.BufferGeometry();
  const buf = new Float32Array(pts.flat());
  geo.setAttribute('position', new THREE.BufferAttribute(buf, 3));
  const mat = new THREE.LineBasicMaterial({{ color, linewidth: 1.5 }});
  return new THREE.Line(geo, mat);
}}

function makeSphere(pt, color, r=0.006) {{
  const mesh = new THREE.Mesh(
    new THREE.SphereGeometry(r, 8, 8),
    new THREE.MeshBasicMaterial({{ color }})
  );
  mesh.position.set(...pt);
  return mesh;
}}

function ptsUpTo(allPts, allTs, tCut) {{
  let i = allTs.findIndex(t => t > tCut);
  return i === -1 ? allPts : allPts.slice(0, i);
}}

// ── full lines ────────────────────────────────────────────────────────────────
let ctrlLine  = makeLine(CTRL_PTS,  0x4da6ff);
let robotLine = makeLine(ROBOT_PTS, 0xff6b6b);

if (ctrlLine)  scene.add(ctrlLine);
if (robotLine) scene.add(robotLine);

// start/end markers
if (CTRL_PTS.length)  scene.add(makeSphere(CTRL_PTS[0],  0x4da6ff));
if (CTRL_PTS.length)  scene.add(makeSphere(CTRL_PTS[CTRL_PTS.length-1],  0x99ccff, 0.008));
if (ROBOT_PTS.length) scene.add(makeSphere(ROBOT_PTS[0], 0xff6b6b));
if (ROBOT_PTS.length) scene.add(makeSphere(ROBOT_PTS[ROBOT_PTS.length-1], 0xffaaaa, 0.008));

// moving cursor spheres
const ctrlCursor  = makeSphere([0,0,0], 0xffffff, 0.009);
const robotCursor = makeSphere([0,0,0], 0xffff00, 0.009);
scene.add(ctrlCursor); scene.add(robotCursor);
ctrlCursor.visible = robotCursor.visible = false;

// ── animation ─────────────────────────────────────────────────────────────────
let animating   = false;
let animStart   = 0;
let animT       = T_MAX;        // current virtual time
let ctrlVis     = true;
let robotVis    = true;

window.toggleCtrl  = () => {{ ctrlVis  = !ctrlVis;  if(ctrlLine)  ctrlLine.visible  = ctrlVis;  document.getElementById('tog-ctrl').classList.toggle('active', ctrlVis); }};
window.toggleRobot = () => {{ robotVis = !robotVis; if(robotLine) robotLine.visible = robotVis; document.getElementById('tog-robot').classList.toggle('active', robotVis); }};

window.toggleAnim = () => {{
  animating = !animating;
  document.getElementById('anim-btn').textContent = animating ? '⏹ Stop' : '▶ Animate';
  if (animating) {{
    animStart = performance.now() / 1000 - (animT >= T_MAX ? 0 : animT);
    ctrlCursor.visible = robotCursor.visible = true;
  }} else {{
    ctrlCursor.visible = robotCursor.visible = false;
  }}
}};

window.onScrub = (v) => {{
  animT = (v / 1000) * T_MAX;
  rebuildLines(animT);
  document.getElementById('time-label').textContent =
    't = ' + animT.toFixed(2) + ' s';
}};

function lerp3(pts, ts, t) {{
  if (!pts.length) return [0,0,0];
  let i = ts.findIndex(x => x > t);
  if (i <= 0) return pts[0];
  if (i >= pts.length) return pts[pts.length-1];
  const a = ts[i-1], b = ts[i], f = (t-a)/(b-a);
  return pts[i-1].map((v,k) => v + (pts[i][k]-v)*f);
}}

function rebuildLines(tCut) {{
  if (ctrlLine)  {{ scene.remove(ctrlLine);  ctrlLine.geometry.dispose(); }}
  if (robotLine) {{ scene.remove(robotLine); robotLine.geometry.dispose(); }}
  const cPts = ptsUpTo(CTRL_PTS,  CTRL_TS,  tCut);
  const rPts = ptsUpTo(ROBOT_PTS, ROBOT_TS, tCut);
  ctrlLine  = makeLine(cPts, 0x4da6ff);
  robotLine = makeLine(rPts, 0xff6b6b);
  if (ctrlLine)  {{ ctrlLine.visible  = ctrlVis;  scene.add(ctrlLine);  }}
  if (robotLine) {{ robotLine.visible = robotVis; scene.add(robotLine); }}
}}

// ── resize ────────────────────────────────────────────────────────────────────
function resize() {{
  const w = window.innerWidth, h = window.innerHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}}
window.addEventListener('resize', resize);
resize();

// ── loop ──────────────────────────────────────────────────────────────────────
let lastRebuild = -1;

renderer.setAnimationLoop(() => {{
  controls.update();

  if (animating) {{
    const now = performance.now() / 1000;
    animT = (now - animStart) % T_MAX;
    const frac = Math.round((animT / T_MAX) * 1000);
    document.getElementById('scrubber').value = frac;
    document.getElementById('time-label').textContent = 't = ' + animT.toFixed(2) + ' s';

    // rebuild every ~0.1 s virtual time to keep smooth
    if (Math.abs(animT - lastRebuild) > 0.08) {{
      rebuildLines(animT);
      lastRebuild = animT;
    }}

    // move cursors
    const cp = lerp3(CTRL_PTS,  CTRL_TS,  animT);
    const rp = lerp3(ROBOT_PTS, ROBOT_TS, animT);
    ctrlCursor.position.set(...cp);
    robotCursor.position.set(...rp);
  }}

  renderer.render(scene, camera);
}});
</script>
</body>
</html>"""

with open(OUT, "w") as f:
    f.write(HTML)

print(f"Written: {OUT}")
print(f"  ctrl  pts  : {len(ctrl)}")
print(f"  robot pts  : {len(robot)}")
print(f"  duration   : {t_max:.1f} s")
