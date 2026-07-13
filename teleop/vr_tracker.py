import logging
import threading
import time
import numpy as np
from collections import deque

from utils import rotvec_to_quat, quat_to_rotvec
from utils import interpolate_quat, quat_multiply, quat_conjugate


logger = logging.getLogger(__name__)

_LOG_TRACK_EVERY = 100  # log track() output once per this many calls (~1 Hz at 100 Hz)


class VRTracker:
    def __init__(
        self,
        rtde,
        gripper,
        rate=0.008,
        smooth_step=0.1,
        pos_mapping=(1, 1, 1),
        track_rotation=True,
    ):
        self.rtde = rtde
        self.gripper = gripper
        self.rate = rate
        self.paused = True
        self.servo_error = False  # set True when a servo command is rejected (no IK)
        self.gripper_open = True
        self.last_gripper_position = None

        self.input_anchor = None  # [x, y, z, *quat]
        self.tool_anchor = None   # [x, y, z, *quat]
        self.target = None        # [x, y, z, *quat]
        self.smooth_step = smooth_step

        self.pos_mapping = np.array(pos_mapping)
        self.track_rotation = track_rotation

        self._track_call_count = 0

        # Latest VR pose, written by the WebSocket handler and consumed by the
        # fixed-rate servo loop. Decouples robot command timing from network
        # packet arrival so servoL is called at a steady period.
        self.latest_input = None
        self._lock = threading.Lock()
        self._servo_thread = None
        self._servo_stop_event = threading.Event()

        # Connection + safety state, owned by the servo thread. The asyncio
        # status loop reads these flags instead of probing rtde_c/rtde_r
        # directly — ur_rtde interfaces are not thread-safe, so a cross-thread
        # isConnected() probe races the servo thread and returns spurious False
        # (robot reported "offline" with no real fault). Updated every cycle
        # from the one thread that owns RTDE access.
        self.connected = False
        self.safety = None  # cached {"safety_mode_name": str, "ok": bool}

        logger.debug(
            "VRTracker init: rate=%.4f smooth_step=%.3f pos_mapping=%s track_rotation=%s",
            rate, smooth_step, pos_mapping, track_rotation,
        )

    def start_servo_loop(self):
        """Start the fixed-rate servo thread that streams servoL commands."""
        if self._servo_thread is not None and self._servo_thread.is_alive():
            return
        self._servo_stop_event.clear()
        self._servo_thread = threading.Thread(
            target=self._servo_loop, name="servo-loop", daemon=True
        )
        self._servo_thread.start()
        logger.info("start_servo_loop: servo thread started (period=%.4fs)", self.rate)

    def stop_servo_loop(self):
        self._servo_stop_event.set()
        if self._servo_thread is not None:
            self._servo_thread.join(timeout=2.0)
            self._servo_thread = None
        logger.info("stop_servo_loop: servo thread stopped")

    def update_input(self, user_input):
        """Store the newest VR pose; the servo loop consumes it at a fixed rate."""
        self.latest_input = np.array(user_input)

    def set_track_rotation(self, enabled):
        """Toggle orientation tracking at runtime (desktop control).

        Re-anchors orientation on the rising edge: while tracking was off the
        hand may have rotated freely, so turning it back on without re-anchoring
        would snap the tool to that accumulated relative rotation. Held under
        _lock so it serialises with the servo thread's _track_step.
        """
        enabled = bool(enabled)
        with self._lock:
            if (
                enabled
                and not self.track_rotation
                and self.input_anchor is not None
                and self.tool_anchor is not None
                and self.target is not None
                and self.latest_input is not None
            ):
                # New orientation anchor = current hand vs current tool, so the
                # relative rotation starts at identity (no jump).
                self.input_anchor[3:] = np.array(self.latest_input)[3:]
                self.tool_anchor[3:] = self.target[3:]
            self.track_rotation = enabled
        logger.info("set_track_rotation: track_rotation=%s", enabled)

    def _servo_loop(self):
        # Refresh cached safety roughly once per second, not every cycle —
        # get_safety_status() does several blocking RTDE round-trips.
        safety_period = max(1, int(round(1.0 / self.rate)))
        cycle = 0
        while not self._servo_stop_event.is_set():
            t_start = self.rtde.rtde_c.initPeriod()
            try:
                with self._lock:
                    self.connected = bool(
                        self.rtde.rtde_c.isConnected()
                        and self.rtde.rtde_r.isConnected()
                    )
                    if self.connected and cycle % safety_period == 0:
                        try:
                            s = self.rtde.get_safety_status()
                            self.safety = {
                                "safety_mode_name": s["safety_mode_name"],
                                "ok": s["ok"],
                            }
                        except Exception as exc:
                            logger.warning("servo loop: safety read failed: %s", exc)
                            self.safety = {"safety_mode_name": "UNKNOWN", "ok": False}
                    if not self.paused and self.latest_input is not None:
                        self._track_step(self.latest_input)
            except Exception as exc:
                logger.warning("servo loop: track step failed: %s", exc)
                self.connected = False
            self.rtde.rtde_c.waitPeriod(t_start)
            cycle += 1

    def resume(self, input_anchor):
        # rtde_c/rtde_r are not thread-safe (see class docstring above) — the
        # servo thread touches them every cycle under self._lock, so this
        # reconnect-and-read sequence must hold the same lock for its
        # duration or it races the servo thread's isConnected() probes,
        # which corrupts the interface's internal state and leaves
        # self.connected stuck False even after a successful reconnect.
        with self._lock:
            # The receive interface can die silently (EOF) while rtde_c stays
            # up; getActualTCPPose() then returns stale cached values and we
            # would anchor the robot to an old pose. Verify/reconnect first.
            if not self.rtde.rtde_r.isConnected():
                logger.warning("resume: RTDE receive interface disconnected — reconnecting")
                try:
                    self.rtde.rtde_r.reconnect()
                except Exception as exc:
                    logger.error("resume: rtde_r reconnect raised: %s", exc)
                if not self.rtde.rtde_r.isConnected():
                    logger.error("resume: rtde_r reconnect failed — staying paused")
                    return

            if not self.rtde.rtde_c.isProgramRunning():
                logger.info("resume: RTDE script not running — reuploading")
                self.rtde.rtde_c.reuploadScript()

            self.input_anchor = np.array(input_anchor)
            tool_anchor_raw = self.rtde.get_tool_pose()
            self.tool_anchor = np.zeros(7)
            self.tool_anchor[:3] = tool_anchor_raw[:3]
            self.tool_anchor[3:] = rotvec_to_quat(tool_anchor_raw[3:])

            self.target = np.copy(self.tool_anchor)
            self.latest_input = np.array(input_anchor)
            self.paused = False

        logger.info(
            "resume: input_anchor=[%.3f, %.3f, %.3f] tool_anchor=[%.3f, %.3f, %.3f]",
            self.input_anchor[0], self.input_anchor[1], self.input_anchor[2],
            self.tool_anchor[0], self.tool_anchor[1], self.tool_anchor[2],
        )
        logger.debug(
            "resume: tool_anchor_rotvec=[%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
            *tool_anchor_raw,
        )

    def pause(self):
        with self._lock:
            was_paused = self.paused
            self.paused = True
            if not was_paused:
                logger.info("pause: teleop paused")
                try:
                    self.rtde.servo_stop()
                except Exception as exc:
                    logger.warning("pause: servo_stop failed: %s", exc)

    def track(self, user_input):
        """Compatibility entry point: store input for the servo loop.

        Robot commands are sent by the fixed-rate servo thread, not here.
        """
        self.update_input(user_input)

    def _track_step(self, user_input):
        """One servo cycle: smooth toward the latest VR pose and send servoL.

        Called only from the servo thread with self._lock held.
        """
        rel_translation = user_input[:3] - self.input_anchor[:3]
        rel_translation = rel_translation * self.pos_mapping
        global_translation = self.tool_anchor[:3] + rel_translation

        self.target[:3] += self.smooth_step * (global_translation - self.target[:3])

        if self.track_rotation:
            rel_quat = quat_multiply(
                user_input[3:], quat_conjugate(self.input_anchor[3:])
            )
            global_quat = quat_multiply(rel_quat, self.tool_anchor[3:])
            self.target[3:] = interpolate_quat(
                self.target[3:], global_quat, self.smooth_step
            )
        # else: target quat stays at tool_anchor orientation set in resume();
        # skipping the per-cycle slerp avoids needless scipy work in the hot loop.

        target = np.zeros(6)
        target[:3] = self.target[:3]
        target[3:] = quat_to_rotvec(self.target[3:])

        self._track_call_count += 1
        if self._track_call_count % _LOG_TRACK_EVERY == 0:
            logger.debug(
                "track #%d: rel_trans=[%.4f, %.4f, %.4f] "
                "target=[%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
                self._track_call_count,
                rel_translation[0], rel_translation[1], rel_translation[2],
                target[0], target[1], target[2], target[3], target[4], target[5],
            )

        ok = self.rtde.servo_tool(target, time=self.rate)
        if not ok:
            logger.error(
                "track #%d: servo command REJECTED — target unreachable / no IK "
                "solution. Pausing teleop.", self._track_call_count,
            )
            self.paused = True        # stop driving the robot immediately
            self.servo_error = True   # rising edge picked up by the broadcast watcher
        return target

    def trigger_gripper(self):
        # Lock serialises the gripper's script injection with the servo
        # thread's servoL calls — rtde_c is not thread-safe.
        with self._lock:
            if self.gripper_open:
                logger.info("trigger_gripper: closing (position=255)")
                self.gripper.close_gripper()
                self.last_gripper_position = 255
            else:
                logger.info("trigger_gripper: opening (position=0)")
                self.gripper.open_gripper()
                self.last_gripper_position = 0
            self.gripper_open = not self.gripper_open
        logger.debug("trigger_gripper: gripper_open is now %s", self.gripper_open)

    def set_gripper_position(self, position):
        position = max(0, min(255, int(position)))
        if self.last_gripper_position is not None:
            if abs(position - self.last_gripper_position) < 3:
                logger.debug(
                    "set_gripper_position: skip position=%d (delta < 3 from last=%d)",
                    position, self.last_gripper_position,
                )
                return

        logger.info(
            "set_gripper_position: position=%d last=%s",
            position, self.last_gripper_position,
        )

        with self._lock:
            if hasattr(self.gripper, "go_to"):
                self.gripper.go_to(position)
            elif position >= 128:
                self.gripper.close_gripper()
            else:
                self.gripper.open_gripper()

        self.last_gripper_position = position
        self.gripper_open = position < 128
