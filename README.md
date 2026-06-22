
---

# Codebase Onboarding Guide

> A beginner-to-advanced walkthrough of this codebase for robotics software engineers.

---

## Phase 1: High-Level Architecture

### What this system does

A human wearing an **Oculus Quest VR headset** moves their hand. That motion gets sent over **WiFi** to a **PC**. The PC translates that motion into robot commands and sends them over **Ethernet** to a **UR robot arm**, which mirrors the hand movement in real-time. A **Robotiq 2F Hand-E gripper** on the robot's wrist opens/closes based on controller button presses.

This is called **teleoperation** — operating a robot from a distance.

### System Map

```
┌────────────────────────────────────────────────────────────────────────┐
│                         OCULUS QUEST (VR Headset)                      │
│                                                                        │
│   Right Controller ──► QuestControllerWebSocketStreamer.cs             │
│   Left  Controller ──┘   (Unity / C# component)                        │
│                          │                                             │
│                          │  Reads: position, rotation, buttons         │
│                          │  Builds: CSV string message                 │
│                          │  Sends: over WiFi / WebSocket               │
└──────────────────────────┼─────────────────────────────────────────────┘
                           │ ws://192.168.0.246:8765
                           │ Messages:
                           │   {"vr_connected":true}
                           │   "x,y,z,qx,qy,qz,qw,b1,b2,home\n"
                           │
┌──────────────────────────┼─────────────────────────────────────────────┐
│                         DESKTOP APP                                    │
│                                                                        │
│                          Sends admin JSON over the same WebSocket      │
│                          Start/Stop: {"settings": {...}}               │
│                          Home:       {"home":"true"}                   │
└──────────────────────────┼─────────────────────────────────────────────┘
                           ▼
┌────────────────────────────────────────────────────────────────────────────┐
│                            PC (Linux)                                      │
│                                                                            │
│  ┌──────────────────────────────────────────────────────────────┐          │
│  │                    vr_teleop.py  (entry point)               │          │
│  │                                                              │          │
│  │   serve_teleop()                                             │          │
│  │      │                                                       │          │
│  │      ├──► handle_websocket()  ◄── VR/Desktop clients connect │          │
│  │      │        │                                              │          │
│  │      │        ├──► handle_controller_sample()                │          │
│  │      │        ├──► handle_json_message()                     │          │
│  │      │        │         │                                    │          │
│  │      │        │         ├──► teleop.track()                  │          │
│  │      │        │         ├──► teleop.pause()                  │          │
│  │      │        │         ├──► teleop.resume()                 │          │
│  │      │        │         ├──► teleop.trigger_gripper()        │          │
│  │      │        │         └──► move_home()                     │          │
│  │      │        │                                              │          │
│  │      │        └──► send_status()                             │          │
│  │      │                (pushes JSON back to clients)          │          │
│  │      │                                                       │          │
│  └──────┼───────────────────────────────────────────────────────┘          │
│         │                                                                  │
│  ┌──────▼────────────────────┐   ┌──────────────────────────────────────┐  │
│  │    VRTracker              │   │    Robotiq2FGripper                  │  │
│  │    (vr_tracker.py)        │   │    (robotiq2f_gripper.py)            │  │
│  │                           │   │                                      │  │
│  │  - anchor tracking        │   │  - sendCustomScriptFunction via RTDE │  │
│  │  - coord transform        │   │  - URScript injected into UR program │  │
│  │  - smoothing (SLERP)      │   │  - URCap socket 127.0.0.1:63352      │  │
│  │  - calls rtde             │   │    (UR controller localhost)         │  │
│  │                           │   │  - no separate network connection    │  │
│  └──────────┬────────────────┘   └──────────────────┬───────────────────┘  │
│             │                                       │                      │
│  ┌──────────▼───────────────────────────────────────▼──────────────────┐   │
│  │    RTDE class  (rtde/rtde.py)                                       │   │
│  └──────────┬──────────────────────────────────────────────────────────┘   │
└─────────────┼──────────────────────────────────────────────────────────────┘
              │ RTDE (TCP 30004)
              ▼
┌──────────────────────────────────────────────┐
│   UR Robot Arm  192.168.0.222                │
│                                              │
│   UR Controller                              │
│   runs URScript  servoL() loop               │
│                                              │
│   URCap socket server  127.0.0.1:63352       │
│   ← Robotiq2FGripper URScript commands       │
│     injected via sendCustomScriptFunction    │
│                                              │
│   ┌──────────────────────────────────────┐   │
│   │  Robotiq 2F Hand-E Gripper           │   │
│   │  (connected to tool flange)          │   │
│   └──────────────────────────────────────┘   │
└──────────────────────────────────────────────┘
```

### Key Insight: Three Separate Network Connections

| Connection | Protocol | Host | Port | Purpose |
|---|---|---|---|---|
| VR Headset → PC                    | WebSocket               | PC listens on 0.0.0.0 | 8765 | VR handshake + pose/button data |
| Desktop App → PC                   | WebSocket               | PC listens on 0.0.0.0 | 8765 | Start/Stop/Home admin JSON |
| PC → UR Robot                      | RTDE (TCP)              | 192.168.0.222 | 30004 | Motion commands + gripper URScript injection |
| PC → UR Robot                      | Primary Interface (TCP) | 192.168.0.222 | 30001 | Read-only robot log/error stream (IK failures, safety, popups) |
| UR Controller (internal) → Gripper | URCap socket            | 127.0.0.1 | 63352 | Gripper commands via URScript (no direct PC→gripper connection) |

---

## Configuration & Tuning Reference

Every knob that changes how the robot behaves, where it lives, and what it does. Default values are the current source values.

### Motion / Teleop Feel — `vr_teleop.py` (VRTracker construction, ~line 533)

| Variable | Default | File | Effect of changing |
|---|---|---|---|
| `smooth_step` | `0.04` | `vr_teleop.py` | **Main speed/lag knob.** Per-cycle fraction the target moves toward the commanded pose (first-order low-pass). Lower = slower, smoother, more lag. Higher = faster, snappier, risk of jerk. `1.0` ≈ teleport (dangerous), `0.01` ≈ unusable. |
| `pos_mapping` | `(0.4, -0.4, 0.4)` | `vr_teleop.py` | Scales hand travel → robot travel per axis, and sets axis sign. Lower magnitude = less robot motion per hand motion (slower + finer, smaller workspace). Sign flip remaps direction. |
| `rate` | `0.008` | `vr_teleop.py` | Servo loop period (s) = `servoL` `time` arg → 125 Hz. Must keep calling faster than this or robot times out. Also sets safety-read cadence (`1/rate` cycles ≈ 1 Hz). |
| `track_rotation` | `False` | `vr_teleop.py` | `True` = wrist orientation follows hand (per-cycle SLERP). `False` = tool holds anchor orientation. Toggle-able at runtime via `{"track_rotation":true}`. |

### servoL Servo Tuning — `UR_RTDE/rtde/rtde.py` (`servo_tool`, ~line 231)

| Variable | Default | Effect of changing |
|---|---|---|
| `lookahead_time` | `0.15` | Projects setpoint forward to smooth/prevent overshoot. Higher = smoother but more latency. Lower (~0.03) = more responsive, can overshoot. |
| `gain` | `200` | P-term of internal servo PID. Higher = faster reaction, risk of oscillation. Lower = sluggish. |
| `time` | `0.008` | Time to reach setpoint; passed from `rate`. Keep matched to loop period. |

### Home Move — `vr_teleop.py`

| Variable | Default | Effect of changing |
|---|---|---|
| `HOME_JOINTS` | `[0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]` | Joint target (rad) for the A-button home pose. |
| `move_joint(... speed, acceleration)` | `speed=0.5`, `acceleration=0.5` (~line 94) | `moveJ` joint speed/accel (rad/s, rad/s²) for the home move. Higher = faster home. |

### Gripper — `robotiq2f_gripper.py` (`Robotiq2FGripper.__init__`)

| Variable | Default | Effect of changing |
|---|---|---|
| `speed` | `255` | Gripper close/open speed, 0–255. Lower = gentler, slower grip. |
| `force` | `255` | Gripper grip force, 0–255. Lower = softer grip (delicate objects). |
| `set_gripper_position` debounce | `< 3` counts (`vr_tracker.py` ~line 265) | Min position change before a new command is sent. Higher = fewer commands, coarser analog control. |

### Network / Identity

| Variable | Default | File | Purpose |
|---|---|---|---|
| `UR_ROBOT_HOST` | `192.168.0.222` | `vr_teleop.py` | Robot IP (RTDE 30004 + Primary 30001). |
| `ADMIN_KEY` | `120384492` | `vr_teleop.py` | Key required for desktop Start/Stop. |
| WebSocket `host`/`port` | `0.0.0.0` / `8765` | `vr_teleop.py` (`serve_teleop`) | VR + desktop listen address. |
| `PRIMARY_PORT` | `30001` | `primary_monitor.py` | Read-only robot error/log stream. |
| `_GRIPPER_SOCKET_PORT` | `63352` | `robotiq2f_gripper.py` | URCap socket on UR controller. |

### Loop Timing

| Variable | Default | File | Purpose |
|---|---|---|---|
| `send_status` `interval` | `0.1` (10 Hz) | `vr_teleop.py` | Status push rate to clients. |
| `servo_error_watch` `interval` | `0.1` | `vr_teleop.py` | Fault/servo-error poll rate. |
| `_LOG_TRACK_EVERY` | (see `vr_tracker.py`) | `vr_tracker.py` | Debug-log every Nth servo cycle. |

> **To slow the robot:** lower `smooth_step` first (pure speed/lag, mapping unchanged). For finer control lower `pos_mapping` magnitude. If motion is jerky-fast, also lower `gain`.

---

## Phase 2: WebSocket Server/Client Architecture

### What is a WebSocket?

HTTP (normal web requests) is **request/response** — client asks, server answers, connection closes. WebSocket is **persistent bidirectional** — connection stays open, both sides can send at any time. Perfect for real-time streaming.

```
HTTP (request/response):
  Client ─── GET /data ──► Server
  Client ◄── 200 OK ────── Server
  [connection closes]

WebSocket (persistent stream):
  Client ─── CONNECT ──► Server
  Client ◄──────────────── Server  (server pushes status 10x/sec)
  Client ───────────────►  Server  (VR handshake or desktop control JSON)
  Client ───────────────►  Server  (client pushes poses 100x/sec)
  Client ───────────────►  Server  (client pushes poses 100x/sec)
  ... continues until disconnect
```

### The Server Side — `vr_teleop.py`

```python
async def serve_teleop(teleop, host="0.0.0.0", port=8765):
    async def client_handler(websocket, path=None):
        _ = path
        await handle_websocket(websocket, teleop)

    async with websockets.serve(client_handler, host, port):
        print(f"WebSocket teleop server listening on ws://{host}:{port}")
        await asyncio.Future()
```

**Line by line:**

- `async def serve_teleop(...)` — `async` means this function is a **coroutine**: it can pause and yield control back to the event loop while waiting for I/O, instead of blocking the thread.
- `host="0.0.0.0"` — listen on **all network interfaces**, not just localhost. Required so the VR headset (different device) can connect.
- `async def client_handler(websocket, path=None)` — a **closure** defined inside another function that captures the outer `teleop` variable. Every WebSocket client gets this handler called with a fresh `websocket` object.
- `_ = path` — `_` is Python convention for "intentionally ignoring this variable." Newer versions of the `websockets` library no longer pass `path`, so it's accepted but discarded.
- `async with websockets.serve(...)` — starts the TCP server, binds port 8765. The `async with` block ensures the server cleans up properly.
- `await asyncio.Future()` — a **forever-wait**. An `asyncio.Future` that never completes means "keep the server running until the process is killed."

**Why asyncio?** The server must handle: incoming poses from VR (100/sec), sending robot commands (100/sec), and sending status back to VR (10/sec) — all at the same time. `asyncio` runs everything in **one thread** using cooperative multitasking. When one coroutine `await`s I/O, others run.

### The Connection Handler

```python
async def handle_websocket(websocket, teleop):
    peer = getattr(websocket, "remote_address", None)
    print(f"Connected to websocket client: {peer}")

    status_task = asyncio.create_task(send_status(websocket, teleop))

    try:
        async for message in websocket:
            if isinstance(message, bytes):
                message = message.decode("utf-8")
            for sample in message.strip().split("\n"):
                if not sample:
                    continue
                try:
                    if sample.lstrip().startswith("{"):
                        await handle_json_message(websocket, teleop, sample)
                    else:
                        await handle_controller_sample(teleop, sample)
                except ValueError as error:
                    print(f"Ignoring malformed controller sample: {error}")
    finally:
        status_task.cancel()
        teleop.pause()
        print(f"Disconnected from websocket client: {peer}")
```

- `asyncio.create_task(send_status(...))` — launches `send_status` as an independent concurrent task. The status loop runs in the background while the main loop reads incoming messages.
- `async for message in websocket` — the WebSocket acts as an **async iterator**. Each iteration `await`s the next incoming message. When the connection closes, this loop exits.
- `message.strip().split("\n")` — the VR client sometimes sends multiple pose samples in one WebSocket frame (batched). Splitting on `\n` processes each one.
- `sample.lstrip().startswith("{")` — JSON frames are routed to `handle_json_message()` for VR handshake and desktop app commands. CSV frames are routed to `handle_controller_sample()` for live tracking.
- `finally: status_task.cancel()` — always cancel the background task when the client disconnects.
- `teleop.pause()` — safety measure: when a WebSocket client disconnects, stop the robot immediately.

### JSON Control Messages

The WebSocket accepts both normal JSON with double quotes and Python-dict style strings with single quotes. Normal JSON is preferred:

```json
{"settings":{"admin_key":"120384492","enable":"true"}}
{"home":"true"}
{"settings":{"admin_key":"120384492","enable":"false"}}
```

The same messages shown as Python literals are also accepted:

```python
{'settings': {'admin_key': '120384492', 'enable': 'true'}}
{'home': 'true'}
{'settings': {'admin_key': '120384492', 'enable': 'false'}}
```

- Start sets `teleop_enabled=True`. VR pose/button frames are then allowed through.
- Stop sets `teleop_enabled=False`, pauses teleop, and calls `servo_stop()`.
- Home runs `move_home()`, pauses teleop, stops active servo mode, and moves the robot to `HOME_JOINTS`.
- Start does not directly call `teleop.resume()` because the desktop app does not provide a VR pose anchor. After Start, press the VR tracking trigger to anchor/resume safely.
- The admin key must match `ADMIN_KEY = "120384492"` in `vr_teleop.py`.

### Orientation Tracking Toggle

The desktop app can turn the robot's wrist-orientation tracking on/off at runtime without restarting:

```json
{"track_rotation": true}
{"track_rotation": false}
```

The server applies it via `teleop.set_track_rotation()` and acks with `{"track_rotation":"on"}` / `{"track_rotation":"off"}`. Accepts bool or string forms (`true`/`"1"`/`"on"`, etc.). The toggle is not admin-gated (matches `home` / `recentered`).

When tracking switches **off→on**, `set_track_rotation()` re-anchors orientation under the tracker lock: the hand may have rotated freely while tracking was off, so the new orientation anchor is set to the current hand-vs-tool pose. Without this the tool would snap to the accumulated relative rotation. When `track_rotation=False`, per-cycle orientation slerp is skipped and the tool holds the anchor orientation.

### VR Handshake

When Quest connects, `QuestControllerWebSocketStreamer.cs` sends:

```json
{"vr_connected":true}
```

If the WebSocket server is running and the RTDE robot object exists, `vr_teleop.py` replies:

```json
{"vr":"on","robot":"on","robot_safety":"NORMAL","robot_ok":true}
```

Unity stores this reply in `VrOnline` and `RobotOnline`. `robot_safety` is the safety-mode name (e.g. `NORMAL`, `PROTECTIVE_STOP`); `robot_ok` is `false` whenever the robot is in protective stop, e-stop, or a fault.

**Connection detection is flag-based, not probed on demand.** `robot_is_connected()` and the safety read run on the asyncio event loop, but `ur_rtde` interfaces are **not thread-safe** and the servo loop hammers them at 125 Hz from its own thread. Probing `rtde_c.isConnected()` / `get_safety_status()` directly from the event loop races the servo thread and returns spurious `False` — the robot would flicker "offline" with no real fault. Instead the **servo thread** owns the state: every cycle it updates `teleop.connected`, and ~1 Hz it refreshes `teleop.safety` (`{safety_mode_name, ok}`). The event loop only reads those cached flags, so no RTDE call ever crosses the thread boundary.

### The Status Sender

```python
async def send_status(websocket, teleop, interval=0.1):
    try:
        while True:
            status = json.dumps({
                "type": "status",
                "paused": bool(teleop.paused),
                "enabled": bool(teleop_enabled),
                "gripper_open": bool(teleop.gripper_open),
                "home": bool(home_in_progress),
            })
            await websocket.send(status)
            await asyncio.sleep(interval)
    except (asyncio.CancelledError, websockets.ConnectionClosed):
        return
```

- Runs at **10 Hz** (0.1s interval) — slower than poses (100 Hz) because status changes rarely.
- `json.dumps(...)` — serializes Python dict to JSON string. WebSocket clients can parse this as status.
- `enabled` reports whether desktop Start/Stop currently allows VR teleop frames to control the robot.
- `except (asyncio.CancelledError, websockets.ConnectionClosed)` — two expected exit conditions handled silently: task cancelled (normal disconnect) or socket closed (network drop).

### The Client Side — Unity C# (`QuestControllerWebSocketStreamer.cs`)

**Message format built in `BuildPoseMessage()`:**

After the socket opens, Quest first sends the handshake:

```csharp
await SendOpenText(JsonUtility.ToJson(new VrConnectedMessage { vr_connected = true }));
```

Then it streams controller pose/button samples:

```csharp
return string.Join(",",
    FormatFloat(position.x),   // x position (meters)
    FormatFloat(position.y),   // y position (meters)
    FormatFloat(position.z),   // z position (meters)
    FormatFloat(rotation.x),   // quaternion x
    FormatFloat(rotation.y),   // quaternion y
    FormatFloat(rotation.z),   // quaternion z
    FormatFloat(rotation.w),   // quaternion w
    button1 ? "1" : "0",      // right trigger (track/resume)
    button2 ? "1" : "0",      // left trigger (gripper)
    button3 ? "1" : "0") + "\n"; // A button (home)
```

**Example message:** `0.123,-0.456,0.789,0.000,0.707,0.000,0.707,0,0,0\n`

**Coordinate remapping:**

```csharp
position = new Vector3(position.z, -position.x, position.y);
rotation = new Quaternion(rotation.z, -rotation.x, rotation.y, -rotation.w);
```

Unity uses left-handed Y-up coordinates. The robot uses a different convention. Without this transform, moving your hand left would move the robot forward. The mapping swaps and negates axes to align the two coordinate frames.

**Button behavior:**
- `trackingButtonTriggered` — consumed once per press (edge detection). Right trigger **toggles** tracking on/off.
- `gripperButtonTriggered` — same edge detection. Left trigger **toggles** gripper.
- `homeButtonTriggered` — A button sends robot home.

---

## Phase 3: Robot Arm Control

### What is RTDE?

**RTDE = Real-Time Data Exchange**. It's Universal Robots' proprietary protocol for high-frequency robot control over TCP port **30004**.

The `ur_rtde` Python library wraps this protocol with two interfaces:
- `RTDEControlInterface` — **sends commands** to robot
- `RTDEReceiveInterface` — **reads state** from robot

### Motion Command Types — Safety Critical

| Method | URScript command | Behavior | Use case |
|---|---|---|---|
| `move_joint()` | `moveJ` | Plan + execute full trajectory to joint target | Moving to known safe poses (like HOME) |
| `move_tool()` | `moveL` | Plan + execute straight-line TCP path | Precise Cartesian tasks |
| `servo_tool()` | `servoL` | **Real-time streaming control** — robot follows setpoints at 125Hz | Teleoperation |
| `servo_stop()` | `servoStop` | Stops active servoL/servoJ | Transitioning out of servo mode |

**`servoL` is the heart of teleoperation.** Instead of planning a full motion, you stream target poses at high frequency (every 8-10ms) and the robot continuously adjusts.

```python
def servo_tool(
    self,
    pose: List[float],     # [x, y, z, rx, ry, rz] target TCP pose
    speed: float = 0,
    acceleration: float = 0,
    time: float = 0.008,   # Time to reach setpoint (seconds)
    lookahead_time: float = 0.1,  # How far ahead to project (seconds)
    gain: int = 300,       # P-gain (stiffness)
):
    self.rtde_c.servoL(pose, speed, acceleration, time, lookahead_time, gain)
```

- **`lookahead_time`**: Large value (0.1s) smooths motion but adds latency. Small value (0.03s) is more responsive but can overshoot.
- **`gain=300`**: Proportional gain of the internal servo loop. Too high → oscillation. Too low → sluggish.
- **`time=0.008`**: Matches the control rate. You must call `servoL` at least this frequently or the robot stops (timeout safety).

### The Robot Coordinate System

```
      Z (up)
      │
      │
      └────── X (forward)
     /
    /
   Y (left)

TCP pose: [x, y, z, rx, ry, rz]
  - x, y, z: meters from robot base origin
  - rx, ry, rz: rotation vector (axis-angle)
    - direction = rotation axis
    - magnitude = rotation angle in radians
```

---

## Phase 4: VRTracker — The Math Engine

`vr_tracker.py` solves the core problem: **how do you map hand movement to robot movement safely?**

### The Anchor System

You can't directly map hand position to robot position because they exist in different coordinate spaces. The solution is **relative motion with anchors**.

When the trigger is pressed to start tracking:
1. Record hand's current position/rotation as `input_anchor`
2. Record robot's current TCP pose as `tool_anchor`
3. Each frame: compute `delta = current_hand - input_anchor` and add `delta * scale` to `tool_anchor`

```python
def resume(self, input_anchor):
    self.input_anchor = np.array(input_anchor)       # freeze hand position at trigger-press
    tool_anchor = self.rtde.get_tool_pose()          # read robot's current TCP pose
    self.tool_anchor = np.zeros(7)
    self.tool_anchor[:3] = tool_anchor[:3]           # xyz in meters
    self.tool_anchor[3:] = rotvec_to_quat(tool_anchor[3:])  # convert rotvec→quat for math

    self.target = np.copy(self.tool_anchor)
    self.paused = False
```

**Why convert rotvec → quaternion?** Rotation vectors can't be interpolated correctly. Quaternions enable smooth, shortest-path rotation interpolation (SLERP).

### The Track Function — Frame-by-Frame Update

```python
def track(self, user_input):
    if self.paused:
        return

    # Step 1: Compute relative translation
    rel_translation = user_input[:3] - self.input_anchor[:3]

    # Step 2: Scale it
    rel_translation = rel_translation * self.pos_mapping  # e.g. (0.5, -0.5, 0.5)

    # Step 3: Add to robot anchor
    global_translation = self.tool_anchor[:3] + rel_translation

    # Step 4: Compute relative rotation (if enabled)
    if self.track_rotation:
        rel_quat = quat_multiply(user_input[3:], quat_conjugate(self.input_anchor[3:]))
        global_quat = quat_multiply(rel_quat, self.tool_anchor[3:])
    else:
        global_quat = self.tool_anchor[3:]  # keep fixed orientation

    # Step 5: Smooth toward target (exponential moving average)
    self.target[:3] += self.smooth_step * (global_translation - self.target[:3])
    self.target[3:] = interpolate_quat(self.target[3:], global_quat, self.smooth_step)

    # Step 6: Convert back and send
    target = np.zeros(6)
    target[:3] = self.target[:3]
    target[3:] = quat_to_rotvec(self.target[3:])
    self.rtde.servo_tool(target, time=self.rate)
```

**`pos_mapping=(0.5, -0.5, 0.5)`**: Scales hand motion to robot motion AND handles axis sign flips. The `-0.5` on Y means moving your hand forward (positive Y in VR) moves the robot in the negative Y direction.

**Smoothing formula:** `target = target + step * (desired - target)`

`smooth_step=0.05` means the target moves 5% of the way toward desired each frame. This is a **first-order low-pass filter** that prevents robot jerks from noisy VR tracking. Cost: the robot lags behind your hand by a few frames.

**Physical safety implication:** `smooth_step=1.0` = robot instantly teleports to hand position (dangerous). `smooth_step=0.01` = robot barely moves (unusable). `0.05` is a practical balance.

---

## Phase 5: Gripper Implementation

The gripper is a **Robotiq 2F Hand-E** controlled via `Robotiq2FGripper` (`robotiq2f_gripper.py`). It does **not** use a separate network connection — commands are injected into the UR controller's running URScript program using `sendCustomScriptFunction`.

### Communication Chain

```
VRTracker.trigger_gripper()
    → Robotiq2FGripper.close_gripper()   [or open_gripper()]
        → Robotiq2FGripper._send(pos=255)
            → rtde_c.sendCustomScriptFunction("rq_move_2f", script_body)
                → RTDE (TCP 30004) to 192.168.0.222
                    → UR controller executes URScript inline
                        → socket_open("127.0.0.1", 63352)  ← URCap server
                            → Robotiq 2F Hand-E moves
```

**Key difference from 3F:** No direct PC→gripper network connection. The PC talks only to the UR controller via RTDE; the UR controller talks to the gripper via a local URCap socket (port 63352) running on the controller itself.

### Activation at Startup

On `__init__`, the gripper sends an activation script once and waits 5 seconds for the gripper to fully initialize:

```python
body = "\n".join([
    f'  socket_open("127.0.0.1", {_GRIPPER_SOCKET_PORT}, "rq_act")',
    '  socket_set_var("ACT", 1, "rq_act")',
    '  ack = socket_read_byte_list(3, "rq_act")',
    '  socket_close("rq_act")',
])
self.rtde_c.sendCustomScriptFunction("rq_activate_2f", body)
time.sleep(5.0)  # wait for activation to complete
```

Without activation the gripper ignores all move commands.

### Move Script Structure

Each `open_gripper()` / `close_gripper()` / `go_to(pos)` call injects this URScript fragment:

```python
socket_open("127.0.0.1", 63352, "rq")
socket_set_var("GTO", 0, "rq")       # disable go-to first (required sequence)
ack = socket_read_byte_list(3, "rq")
socket_set_var("SPE", <speed>, "rq") # speed 0–255
ack = socket_read_byte_list(3, "rq")
socket_set_var("FOR", <force>, "rq") # force 0–255
ack = socket_read_byte_list(3, "rq")
socket_set_var("POS", <pos>, "rq")   # position: 0=open, 255=closed
ack = socket_read_byte_list(3, "rq")
socket_set_var("GTO", 1, "rq")       # re-enable go-to to execute move
ack = socket_read_byte_list(3, "rq")
socket_close("rq")
```

**`GTO=0` then `GTO=1`** is required — setting position while GTO=1 does not re-trigger movement. Toggling GTO causes the gripper to execute the new setpoint.

**Position encoding:** `0` = fully open, `255` = fully closed. Linear between those values.

### `set_gripper_position` — Analog Control

`VRTracker` exposes `set_gripper_position(position: int)` for future analog trigger support. It skips sends where the new position is within 3 counts of the last sent position (debounce) to avoid flooding the RTDE channel:

```python
if abs(position - self.last_gripper_position) < 3:
    return  # skip — no meaningful change
```

### Threading Model

`Robotiq2FGripper` is fully synchronous — no background thread. `sendCustomScriptFunction` is a fire-and-forget call that returns immediately. The UR controller executes the injected script asynchronously. The asyncio event loop is never blocked.

---

## Phase 6: Home Move — Error Handling & Recovery

### State Machine

```
   ┌─────────────────────────────────────────────────────────────┐
   │                       NORMAL TRACKING                       │
   │  paused=False, home_in_progress=False, home_lock=unlocked   │
   └─────────────────────────────┬───────────────────────────────┘
                                 │ A button pressed
                                 ▼
   ┌─────────────────────────────────────────────────────────────┐
   │                        HOME MOVING                          │
   │  home_in_progress=True, home_lock=locked                    │
   │                                                             │
   │  1. teleop.pause()      — stop servo commands               │
   │  2. servo_stop()        — stop robot's servo mode           │
   │  3. reuploadScript()    — restart URScript if needed        │
   │  4. moveJ(HOME_JOINTS)  — blocking move to home pose        │
   └─────────────────────────────┬───────────────────────────────┘
                                 │ moveJ completes
                                 ▼
   ┌─────────────────────────────────────────────────────────────┐
   │                    HOME COMPLETE (PAUSED)                   │
   │  home_in_progress=False, home_lock=unlocked, paused=True    │
   │  User must press trigger again to re-anchor and resume      │
   └─────────────────────────────────────────────────────────────┘
```

### `asyncio.to_thread` — Critical Pattern

```python
await asyncio.to_thread(move_home, teleop)
```

`moveJ()` **blocks** — it waits for the robot to arrive. Calling blocking code directly in asyncio **freezes the entire event loop**, stopping status updates and message processing.

`asyncio.to_thread` runs the blocking function in a thread pool. The event loop stays free while `moveJ` blocks in the background.

```
asyncio event loop thread:
  ├─ send_status() — keeps running, sends 10 JSON updates/sec
  ├─ handle_websocket() — keeps reading incoming messages
  └─ [awaits to_thread result]

thread pool thread:
  └─ move_home() → servo_stop() → moveJ() [BLOCKS 2-5 seconds]
```

### Why `servo_stop()` Before `moveJ()`

The UR controller runs an internal URScript program that handles `servoL`. If `servoL` is still active when `moveJ` is called, the two controllers conflict and the move may fail.

**Sequence:**
1. `teleop.pause()` — stop Python from sending more `servoL` setpoints
2. `servo_stop()` — tell URScript to exit servo mode (hardware deceleration)
3. `time.sleep(0.1)` — 100ms for deceleration to complete
4. `isProgramRunning()` — check if URScript is still alive
5. `reuploadScript()` — if crashed or stopped, restart before issuing moves
6. `moveJ(HOME_JOINTS)` — safe to issue joint-space motion

`HOME_JOINTS = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]` — joint angles in radians. `-1.5708 = -π/2 = -90°`. This is the standard "upright, elbow-bent" safe home pose.

---

## Phase 6.5: Robot Error Monitoring & Broadcasting

The robot can reject motion or fault for reasons the RTDE control interface does not surface as a Python exception — the most common being **`inv_kin_convergence:speedl:`**, where the streamed `servoL` setpoint has no inverse-kinematics solution and the robot cannot reach the requested pose. These are reported on the **Primary Interface (TCP 30001)** as robot log messages, and shown on the teach pendant.

The system watches for these and notifies every connected WebSocket client so the operator knows to check the pendant.

### Two Error Sources

| Source | Detected by | Trigger |
|---|---|---|
| Servo command rejected | `servo_error_watch()` in `vr_teleop.py` | `servo_tool()` returns `False` (no IK solution); tracker pauses itself |
| Robot-side log/error | `PrimaryMonitor` in `primary_monitor.py` | Any error-class message on port 30001 (runtime exception, safety, error code, popup, text) |
| Safety-mode fault | `servo_error_watch()` reading cached `teleop.safety` | Protective stop / e-stop / fault raised on the teach pendant (`safety["ok"]` goes `False`) |

### `PrimaryMonitor` — `primary_monitor.py`

A background **daemon thread** opens a read-only socket to port 30001 and parses length-prefixed Primary Interface packets (decoding ported from `test_catch_error.py`). It forwards only error-class robot messages:

```python
ERROR_MESSAGE_TYPES = {0, 2, 5, 6, 10}
# 0=text  2=popup  5=safety  6=error code  10=runtime exception
```

For each error it invokes a thread-safe `on_error(error_dict)` callback. The thread auto-reconnects if the connection drops and is stopped cleanly via an event on shutdown. The full decoded message (e.g. `runtime exception ... line=2 column=3: inv_kin_convergence:speedl:`) is written to the **server log** for debugging.

### Crossing the Thread → Event-Loop Boundary

`PrimaryMonitor` runs in a blocking socket thread; broadcasting happens in the asyncio event loop. The two are bridged with a thread-safe queue put:

```python
loop = asyncio.get_running_loop()
error_queue = asyncio.Queue()
asyncio.create_task(robot_error_broadcast_loop(teleop, error_queue))
monitor = PrimaryMonitor(
    UR_ROBOT_HOST,
    on_error=lambda err: loop.call_soon_threadsafe(error_queue.put_nowait, err),
)
monitor.start()
```

`robot_error_broadcast_loop()` drains the queue, force-disables teleop, then calls `broadcast_robot_error()`.

### Fault Auto-Disable

A robot fault originating on the teach pendant force-disables teleop so the robot stops accepting VR commands until an operator clears the fault and re-enables via the desktop Start command. `disable_teleop()` sets the global `teleop_enabled=False` and calls `teleop.pause()` — pause issues `servo_stop()` under the tracker lock, so no RTDE call is made from the event-loop thread. It is idempotent: safe to call every poll while a fault persists, and only the enabled→disabled transition is logged. The 10 Hz `send_status` loop pushes the new `enabled:false` state to clients automatically.

Three triggers call `disable_teleop()`:

1. **Primary Interface error** — `robot_error_broadcast_loop()` disables on any decoded error from port 30001.
2. **Safety-mode fault** — `servo_error_watch()` polls cached `teleop.safety` every 0.1 s; if `ok` is `False` while the robot is connected (protective stop, e-stop, fault), it disables.
3. **Servo command rejected** — `servo_error_watch()` disables on the `servo_error` flag.

### Client Payload

Both error paths broadcast the same simple message to every connected client — the detail stays in the server log, the client just gets a prompt to check the pendant:

```json
{"robot_error": "An error occurred on the robot. Please check the teach pendant."}
```

- `broadcast_fault()` — fired by `servo_error_watch()` on a rejected servo command.
- `broadcast_robot_error()` — fired by `robot_error_broadcast_loop()` for Primary Interface errors.

In every case teleop is force-disabled (see Fault Auto-Disable above) before/with the broadcast, so the client receives both the error prompt and an `enabled:false` status.

---

## Phase 7: Math Utilities — Rotation Representations

`utils.py` implements rotation math fundamental to robotics.

### Three Ways to Represent Rotation

| Representation | Format | Pros | Cons |
|---|---|---|---|
| Euler angles | roll, pitch, yaw | Human-readable | Gimbal lock, multiple solutions |
| Rotation vector | [rx, ry, rz] | Compact (3 numbers) | Can't interpolate directly |
| Quaternion | [x, y, z, w] | No gimbal lock, SLERP | Unintuitive, double cover |

UR robots use **rotation vectors** for their API. Internal math uses **quaternions**.

### Quaternion Multiplication

```python
def quat_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2
    ])
```

Composes two rotations: "apply q1, then apply q2." Not commutative — `q1*q2 ≠ q2*q1`, just like 3D rotations.

### SLERP

```python
def interpolate_quat(quat1, quat2, u):
    rotations = R.from_quat([quat1, quat2])
    slerp = Slerp([0, 1], rotations)
    interpolated_quat = slerp([u])[0].as_quat()
    return interpolated_quat
```

`u=0.05` means "5% of the way from quat1 to quat2." SLERP travels at constant angular velocity along the shortest arc — this is why robot rotation looks smooth rather than jerky.

---

## Phase 8: Full Data Flow — End to End

### Sequence Diagram: Start + Normal Tracking

```
Desktop App          Quest VR                vr_teleop.py        VRTracker           RTDE              Robot
    │                    │                         │                   │                  │                   │
    │── {"settings":     │                         │                   │                  │                   │
    │   {"enable":"true"}} ───────────────────────►│                   │                  │                   │
    │                    │                         │ teleop_enabled=True                  │                   │
    │◄─ {"settings":"accepted","teleop":"on"} ──── │                   │                  │                   │
    │                    │                         │                   │                  │                   │
    │                    │                         │                   │                  │                   │
    │                    │──── WS connect ───────► │                   │                  │                   │
    │                    │── {"vr_connected":true}►│                   │                  │                   │
    │                    │◄── {"vr":"on",          │                   │                  │                   │
    │                    │    "robot":"on"} ───────│                   │                  │                   │
    │                    │                         │ (status task sends JSON every 100ms) │                   │
    │                    │                         │                   │                  │                   │
    │                    │── "0.1,0.2,0.3,..." ───►│                   │                  │                   │
    │                    │  (pose, buttons=0)      │── track() ───────►│                  │                   │
    │                    │                         │                   │── servo_tool() ─►│                   │
    │                    │                         │                   │                  │── servoL() ──────►│
    │                    │                         │                   │                  │                   │─ moves
    │                    │                         │                   │                  │                   │
    │                    │  (right trigger)        │                   │                  │                   │
    │                    │── "...,1,0,0\n" ───────►│                   │                  │                   │
    │                    │                         │── resume() ──────►│                  │                   │
    │                    │                         │                   │─ anchors stored  │                   │
    │                    │◄── {"paused":false,     │                   │  paused=False    │                   │
    │                    │    "enabled":true} ─────│                   │                  │                   │
```

### Sequence Diagram: Stop

```
Desktop App          vr_teleop.py              RTDE              Robot
    │                     │                       │                   │
    │── {"settings":      │                       │                   │
    │   {"enable":"false"}} ─────────────────────►│                   │
    │                     │─ teleop.pause()       │                   │
    │                     │─ servo_stop() ───────►│                   │
    │                     │                       │─ servoStop() ────►│
    │◄─ {"settings":"accepted",                   │                   │
    │   "teleop":"off"} ──│                       │                   │
```

### Sequence Diagram: Gripper Close

```
Quest VR       vr_teleop.py   VRTracker   Robotiq2FGripper    RTDE        UR Controller    Gripper
    │               │               │               │            │               │              │
    │── "...,0,1,0"►│               │               │            │               │              │
    │  (left trigger)               │               │            │               │              │
    │               │─trigger_      │               │            │               │              │
    │               │  gripper() ──►│               │            │               │              │
    │               │               │─close_        │            │               │              │
    │               │               │  gripper() ──►│            │               │              │
    │               │               │               │─sendCustom►│               │              │
    │               │               │               │  ScriptFn  │               │              │
    │               │               │               │   (RTDE    │──URScript────►│              │
    │               │               │               │    TCP     │  injected     │              │
    │               │               │               │   30004)   │               │─socket_open──►
    │               │               │               │            │               │  127.0.0.1   │
    │               │               │               │            │               │  :63352      │
    │               │               │               │            │               │─POS=255──────►
    │               │               │               │            │               │─GTO=1────────►
    │               │               │               │            │               │          CLOSES
    │◄─ {"gripper_open":false} ─────│               │            │               │              │
```

### Sequence Diagram: Home Move

```
Quest VR          vr_teleop.py              move_home()         RTDE          Robot
    │                   │                          │                 │                 │
    │── "...,0,0,1" ──► │                          │                 │                 │
    │  (A button)       │                          │                 │                 │
    │                   │─ asyncio.to_thread() ───►│                 │                 │
    │                   │  [event loop free]       │                 │                 │
    │                   │                          │─ servo_stop() ► │                 │
    │                   │                          │                 │─ servoStop() ──►│
    │                   │                          │─ sleep(0.1)     │                 │
    │                   │                          │─ moveJ() ──────►│                 │
    │                   │                          │                 │─ moveJ() ──────►│
    │                   │                          │                 │             [moves to home]
    │◄── {"home":true} ─│                          │                 │                 │
    │                   │◄─ [thread returns] ──────│                 │                 │
    │◄── {"home":false,"paused":true} ─────────────│                 │                 │
```

---
