import asyncio
import ast
import json
import logging
import time

import websockets

from UR_RTDE.rtde.rtde import RTDE
from robotiq2f_gripper import Robotiq2FGripper
from vr_tracker import VRTracker
from primary_monitor import PrimaryMonitor


logger = logging.getLogger(__name__)

DEBUG_LOGGING = False  # Set True for per-sample debug logs (adds latency in hot path)

HOME_JOINTS = [0.0, -1.5708, -1.5708, -1.5708, 1.5708, 0.0]
UR_ROBOT_HOST = "192.168.0.222"
ADMIN_KEY = "120384492"
home_lock = asyncio.Lock()
home_in_progress = False
teleop_enabled = False
_prev_button1 = False
_prev_button2 = False
_prev_home = False
vr_connected = False
_vr_websocket = None        # tracks which socket belongs to the VR client
connected_clients: set = set()
_status_changed = asyncio.Event()  # set to trigger an immediate connection-status broadcast

CONNECTION_STATUS_INTERVAL = 15  # seconds between periodic broadcasts


def robot_is_connected(teleop):
    # Read the flag the servo thread maintains. Do NOT probe rtde_c/rtde_r
    # here: this runs on the asyncio event loop while the servo thread is
    # calling RTDE at a fixed rate, and ur_rtde is not thread-safe — a probe
    # from this thread races and returns spurious False (robot flickers
    # "offline" with no real fault).
    return bool(getattr(teleop, "connected", False))


def parse_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return bool(value)


def parse_control_payload(message):
    try:
        return json.loads(message)
    except json.JSONDecodeError:
        return ast.literal_eval(message)


async def run_home_command(teleop, source):
    global home_in_progress

    if home_lock.locked():
        logger.warning("Home command ignored; home move already running.")
        return

    logger.info("%s home command: starting home move", source)
    async with home_lock:
        home_in_progress = True
        try:
            await asyncio.to_thread(move_home, teleop)
        finally:
            teleop.pause()
            home_in_progress = False
            logger.info("Home move complete. Press tracking trigger again to re-anchor.")


def move_home(teleop):
    logger.info("move_home: pausing teleop and stopping servo")
    teleop.pause()
    try:
        teleop.rtde.servo_stop()
        time.sleep(0.1)
    except Exception as error:
        logger.warning("servo_stop before home failed: %s", error)
    script_running = teleop.rtde.rtde_c.isProgramRunning()
    logger.debug("move_home: isProgramRunning=%s", script_running)
    if not script_running:
        logger.info("move_home: script not running, reuploading")
        teleop.rtde.rtde_c.reuploadScript()
    logger.info(
        "move_home: moveJ to HOME_JOINTS=%s speed=0.5 acc=0.5", HOME_JOINTS
    )
    teleop.rtde.move_joint(HOME_JOINTS, speed=0.5, acceleration=0.5)
    logger.info("move_home: moveJ complete")


async def disable_teleop(teleop, reason):
    """Force teleop off (e.g. robot fault from the teach pendant).

    Sets the global enable flag false and pauses the tracker; pause() issues
    servo_stop under the tracker lock, so no RTDE call is made from this thread.
    Idempotent — safe to call every poll while a fault persists; only the
    enabled→disabled transition is logged. The 0.1s send_status loop pushes the
    new enabled=false state to clients automatically.
    """
    global teleop_enabled
    if teleop_enabled:
        logger.warning("disable_teleop: disabling teleop — reason=%s", reason)
    teleop_enabled = False
    teleop.pause()


async def handle_controller_sample(teleop, sample):
    global home_in_progress, _prev_button1, _prev_button2, _prev_home

    if not teleop_enabled:
        if not teleop.paused:
            teleop.pause()
        logger.debug("handle_controller_sample: skipped — teleop disabled")
        return

    # Parse data: x, y, z, qx, qy, qz, qw, button1, button2, home
    data = sample.strip().split(",")
    if len(data) < 9:
        logger.warning("handle_controller_sample: short frame len=%d raw=%r", len(data), sample)
        return

    values = list(map(float, data[:10]))
    position = values[:3]
    rotation = values[3:7]
    button1 = bool(values[7])
    button2 = bool(values[8])
    home_button = len(values) > 9 and bool(values[9])

    logger.debug(
        "sample: pos=[%.3f, %.3f, %.3f] quat=[%.3f, %.3f, %.3f, %.3f] "
        "b1=%d b2=%d home=%d",
        position[0], position[1], position[2],
        rotation[0], rotation[1], rotation[2], rotation[3],
        button1, button2, home_button,
    )

    # Quest sends button held-state every frame; rising edge fires home once
    # per physical press instead of re-triggering while the button is held.
    home_rising = home_button and not _prev_home
    _prev_home = home_button
    if home_rising:
        await run_home_command(teleop, "VR")
        return
    if home_button:
        return

    if home_in_progress:
        logger.debug("handle_controller_sample: skipped — home move in progress")
        return

    # Rising-edge detection: only act on button press, not hold
    b1_rising = button1 and not _prev_button1
    b2_rising = button2 and not _prev_button2
    _prev_button1 = button1
    _prev_button2 = button2

    # Toggle pause/resume with button1
    if b1_rising:
        if teleop.paused:
            logger.info(
                "button1: resuming teleop — anchor pos=[%.3f, %.3f, %.3f]",
                position[0], position[1], position[2],
            )
            teleop.resume(position + rotation)
        else:
            logger.info("button1: pausing teleop")
            teleop.pause()

    if b2_rising:
        action = "close" if teleop.gripper_open else "open"
        logger.info("button2: triggering gripper action=%s", action)
        teleop.trigger_gripper()

    # Hand the newest pose to the fixed-rate servo loop; robot commands are
    # sent from there at a steady period, not per WebSocket sample.
    teleop.update_input(position + rotation)


def build_connection_status(teleop):
    connected = robot_is_connected(teleop)
    payload = {
        "vr": "on" if vr_connected else "off",
        "robot": "on" if connected else "off",
    }
    if connected:
        # Use the safety snapshot cached by the servo thread; reading rtde_r
        # here would race the servo thread (see robot_is_connected).
        safety = getattr(teleop, "safety", None)
        if safety is not None:
            payload["robot_safety"] = safety["safety_mode_name"]
            payload["robot_ok"] = safety["ok"]
        else:
            payload["robot_safety"] = "UNKNOWN"
            payload["robot_ok"] = False
    return json.dumps(payload)


async def broadcast_connection_status(teleop):
    """Send current connection status to every connected client."""
    if not connected_clients:
        logger.debug("broadcast_connection_status: no clients connected, skip")
        return
    payload = build_connection_status(teleop)
    logger.info(
        "broadcast_connection_status: %s → %d client(s)",
        payload, len(connected_clients),
    )
    dead = set()
    for ws in list(connected_clients):
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            dead.add(ws)
    if dead:
        connected_clients.difference_update(dead)
        logger.debug("broadcast_connection_status: removed %d dead client(s)", len(dead))


async def connection_status_loop(teleop):
    """Broadcast connection status every CONNECTION_STATUS_INTERVAL seconds.
    If vr or robot status goes off, broadcast immediately instead of waiting.
    """
    last_vr = vr_connected
    last_robot = robot_is_connected(teleop)

    while True:
        # Wait up to CONNECTION_STATUS_INTERVAL seconds OR until a status-change
        # event fires (e.g. VR disconnects).
        try:
            await asyncio.wait_for(
                _status_changed.wait(),
                timeout=CONNECTION_STATUS_INTERVAL,
            )
            _status_changed.clear()
            logger.info("connection_status_loop: status change detected — broadcasting immediately")
        except asyncio.TimeoutError:
            logger.debug("connection_status_loop: periodic %ds broadcast", CONNECTION_STATUS_INTERVAL)

        cur_vr = vr_connected
        cur_robot = robot_is_connected(teleop)

        if cur_vr != last_vr or cur_robot != last_robot:
            logger.info(
                "connection_status_loop: vr %s→%s  robot %s→%s",
                "on" if last_vr else "off", "on" if cur_vr else "off",
                "on" if last_robot else "off", "on" if cur_robot else "off",
            )

        await broadcast_connection_status(teleop)
        last_vr = cur_vr
        last_robot = cur_robot


async def broadcast_fault(reason):
    """Push a fault message in JSON to every connected WebSocket client."""
    payload = json.dumps(
        {"robot_error": "An error occurred on the robot. Please check the teach pendant."}
    )
    logger.error(
        "broadcast_fault: reason=%s %s → %d client(s)",
        reason, payload, len(connected_clients),
    )
    dead = set()
    for ws in list(connected_clients):
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            dead.add(ws)
    if dead:
        connected_clients.difference_update(dead)


async def broadcast_robot_error(error):
    """Push a decoded Primary Interface error to every connected client."""
    payload = json.dumps(
        {"robot_error": "An error occurred on the robot. Please check the teach pendant."}
    )
    logger.error(
        "broadcast_robot_error: %s → %d client(s)", payload, len(connected_clients)
    )
    dead = set()
    for ws in list(connected_clients):
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            dead.add(ws)
    if dead:
        connected_clients.difference_update(dead)


async def robot_error_broadcast_loop(teleop, queue):
    """Drain the Primary Interface error queue and broadcast each error.

    A teach-pendant error also force-disables teleop so the robot stops taking
    VR commands until an operator clears the fault and re-enables.
    """
    while True:
        error = await queue.get()
        await disable_teleop(teleop, "robot_error:teach_pendant")
        await broadcast_robot_error(error)


async def servo_error_watch(teleop, interval=0.1):
    """Watch the servo thread's servo_error flag. On a rising edge (a servo
    command was rejected, e.g. no IK solution), the tracker has already paused
    itself; here we broadcast the fault to all clients. The flag is cleared
    after broadcasting so a later error fires again."""
    while True:
        if getattr(teleop, "servo_error", False):
            teleop.servo_error = False
            await disable_teleop(teleop, "servo_command_rejected")
            await broadcast_fault("servo_command_rejected")
        # Safety-mode faults raised on the teach pendant (protective stop,
        # e-stop, fault) surface via the cached safety snapshot, not always as
        # a Primary Interface error — disable teleop on those too.
        safety = getattr(teleop, "safety", None)
        if (
            safety is not None
            and not safety["ok"]
            and robot_is_connected(teleop)
        ):
            await disable_teleop(
                teleop, "robot_not_ok:%s" % safety["safety_mode_name"]
            )
        await asyncio.sleep(interval)


async def handle_json_message(websocket, teleop, message):
    global teleop_enabled, vr_connected, _vr_websocket

    try:
        payload = parse_control_payload(message)
    except (json.JSONDecodeError, SyntaxError, ValueError) as error:
        logger.warning("Malformed JSON/control message: %s — raw=%r", error, message)
        return

    if not isinstance(payload, dict):
        logger.warning("Ignoring JSON/control message that is not an object: %r", payload)
        return

    if payload.get("vr_connected"):
        vr_connected = True
        _vr_websocket = websocket
        response = build_connection_status(teleop)
        logger.info("vr_connected handshake: vr_connected=True sending %s", response)
        await websocket.send(response)
        return

    settings = payload.get("settings")
    if isinstance(settings, dict):
        if str(settings.get("admin_key", "")) != ADMIN_KEY:
            logger.warning("settings command rejected: invalid admin_key")
            await websocket.send(json.dumps({"settings": "rejected"}))
            return

        teleop_enabled = parse_bool(settings.get("enable"))
        if not teleop_enabled:
            teleop.pause()
            try:
                teleop.rtde.servo_stop()
            except Exception as error:
                logger.warning("servo_stop after teleop disable failed: %s", error)

        response = json.dumps(
            {
                "settings": "accepted",
                "teleop": "on" if teleop_enabled else "off",
            }
        )
        logger.info("settings command applied: teleop_enabled=%s", teleop_enabled)
        await websocket.send(response)
        return

    if parse_bool(payload.get("recentered", False)):
        logger.info("VR tracking space recentered — pausing teleop, re-anchor required")
        teleop.pause()
        return

    if "track_rotation" in payload:
        enabled = parse_bool(payload.get("track_rotation"))
        teleop.set_track_rotation(enabled)
        logger.info("Desktop track_rotation command: %s", enabled)
        await websocket.send(
            json.dumps({"track_rotation": "on" if enabled else "off"})
        )
        return

    if parse_bool(payload.get("home", False)):
        await run_home_command(teleop, "Desktop")
        await websocket.send(json.dumps({"home": "done"}))
        return

    logger.debug("Ignoring JSON/control message: %r", payload)


async def send_status(websocket, teleop, interval=0.1):
    """Push teleop/gripper/home status to the VR client at a fixed rate."""
    try:
        while True:
            status = json.dumps(
                {
                    "type": "status",
                    "paused": bool(teleop.paused),
                    "enabled": bool(teleop_enabled),
                    "gripper_open": bool(teleop.gripper_open),
                    "home": bool(home_in_progress),
                }
            )
            logger.debug(
                "send_status: paused=%s enabled=%s gripper_open=%s home=%s",
                teleop.paused, teleop_enabled, teleop.gripper_open, home_in_progress,
            )
            await websocket.send(status)
            await asyncio.sleep(interval)
    except (asyncio.CancelledError, websockets.ConnectionClosed):
        logger.debug("send_status: task stopped")
        return


async def handle_websocket(websocket, teleop):
    global vr_connected, _vr_websocket

    peer = getattr(websocket, "remote_address", None)
    logger.info("WebSocket client connected: peer=%s total=%d", peer, len(connected_clients) + 1)
    connected_clients.add(websocket)

    # Push current connection status immediately so every client
    # (desktop app, VR, etc.) knows the system state without needing a handshake.
    initial_status = build_connection_status(teleop)
    logger.info("handle_websocket: sending initial connection status %s to peer=%s", initial_status, peer)
    try:
        await websocket.send(initial_status)
    except websockets.ConnectionClosed:
        logger.warning("handle_websocket: peer=%s closed before initial status could be sent", peer)
        connected_clients.discard(websocket)
        return

    status_task = asyncio.create_task(send_status(websocket, teleop))

    try:
        async for message in websocket:
            if isinstance(message, bytes):
                logger.debug("handle_websocket: received bytes frame len=%d", len(message))
                message = message.decode("utf-8")

            samples = [s for s in message.strip().split("\n") if s]
            if len(samples) > 1:
                logger.debug("handle_websocket: batched frame sample_count=%d", len(samples))

            for sample in samples:
                try:
                    if sample.lstrip().startswith("{"):
                        await handle_json_message(websocket, teleop, sample)
                        continue
                    await handle_controller_sample(teleop, sample)
                except ValueError as error:
                    logger.warning("Malformed controller sample: %s — raw=%r", error, sample)
    finally:
        status_task.cancel()
        teleop.pause()
        connected_clients.discard(websocket)
        if websocket is _vr_websocket:
            vr_connected = False
            _vr_websocket = None
            _status_changed.set()  # trigger immediate broadcast to remaining clients
            logger.info("VR client disconnected: vr_connected=False peer=%s remaining=%d", peer, len(connected_clients))
        else:
            logger.info("WebSocket client disconnected: peer=%s remaining=%d", peer, len(connected_clients))


async def serve_teleop(teleop, host="0.0.0.0", port=8765):
    async def client_handler(websocket, path=None):
        _ = path
        await handle_websocket(websocket, teleop)

    async with websockets.serve(client_handler, host, port):
        logger.info("WebSocket teleop server listening on ws://%s:%d", host, port)
        logger.info(
            "connection_status_loop: broadcasting every %ds or immediately on status change",
            CONNECTION_STATUS_INTERVAL,
        )
        asyncio.create_task(connection_status_loop(teleop))
        asyncio.create_task(servo_error_watch(teleop))

        # Stream UR Primary Interface (30001) errors to all clients. The
        # monitor runs in a blocking socket thread; it hands each decoded
        # error back to the event loop via a thread-safe queue put.
        loop = asyncio.get_running_loop()
        error_queue = asyncio.Queue()
        asyncio.create_task(robot_error_broadcast_loop(teleop, error_queue))
        monitor = PrimaryMonitor(
            UR_ROBOT_HOST,
            on_error=lambda err: loop.call_soon_threadsafe(
                error_queue.put_nowait, err
            ),
        )
        monitor.start()
        try:
            await asyncio.Future()
        finally:
            monitor.stop()


def main():
    log_level = logging.DEBUG if DEBUG_LOGGING else logging.INFO
    log_format = "%(asctime)s [%(levelname)-8s] %(name)s: %(message)s"
    log_datefmt = "%H:%M:%S"

    handlers = [logging.StreamHandler()]
    if DEBUG_LOGGING:
        import datetime
        log_filename = datetime.datetime.now().strftime("debug_%Y-%m-%dT%H-%M-%S.log")
        handlers.append(logging.FileHandler(log_filename, encoding="utf-8"))

    logging.basicConfig(level=log_level, format=log_format, datefmt=log_datefmt, handlers=handlers)
    logger.info("Initialising teleop system")

    logger.info("Connecting to UR robot at %s", UR_ROBOT_HOST)
    rtde = RTDE(UR_ROBOT_HOST)
    logger.info("Connecting to Robotiq 2F gripper via RTDE sendCustomScriptFunction")
    gripper = Robotiq2FGripper(rtde.rtde_c)

    logger.info(
        "VRTracker config: rate=0.008 smooth_step=0.05 pos_mapping=(0.4,-0.4,0.4) track_rotation=False"
    )
    teleop = VRTracker(
        rtde,
        gripper,
        rate=0.008,
        smooth_step=0.04,
        pos_mapping=(0.4, -0.4, 0.4),
        track_rotation=False,
    )
    teleop.start_servo_loop()

    try:
        asyncio.run(serve_teleop(teleop))
    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt — shutting down")
    finally:
        teleop.stop_servo_loop()
        teleop.pause()
        gripper.close()
        rtde.stop_script()
        logger.info("Shutdown complete")


if __name__ == "__main__":
    main()
