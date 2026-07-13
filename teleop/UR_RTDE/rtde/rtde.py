import logging

import rtde_control
import rtde_receive

from typing import List


logger = logging.getLogger(__name__)


class RTDE:
    def __init__(
        self,
        robot_ip: str = "192.168.1.102",
        frequency: float = 125.0,
    ):
        logger.info(
            "RTDE: connecting to robot at %s frequency=%.1f Hz",
            robot_ip,
            frequency,
        )
        self.rtde_c = rtde_control.RTDEControlInterface(robot_ip, frequency)
        self.rtde_r = rtde_receive.RTDEReceiveInterface(robot_ip, frequency)
        logger.info("RTDE: connected (control + receive interfaces ready)")

    SAFETY_MODE_NAMES = {
        1: "NORMAL",
        2: "REDUCED",
        3: "PROTECTIVE_STOP",
        4: "RECOVERY",
        5: "SAFEGUARD_STOP",
        6: "SYSTEM_EMERGENCY_STOP",
        7: "ROBOT_EMERGENCY_STOP",
        8: "VIOLATION",
        9: "FAULT",
    }

    RUNTIME_STATE_NAMES = {
        0: "STOPPING",
        1: "STOPPED",
        2: "PLAYING",
        3: "PAUSING",
        4: "PAUSED",
        5: "RESUMING",
    }

    def get_safety_status(self) -> dict:
        """Read robot safety + control-script state.

        Covers two distinct failure channels:
        - safety state: protective/e-stop/fault from teach pendant
          (getSafetyMode)
        - controller runtime error: e.g. speedL/servoL IK failure
          ("unable to find inverse kinematics solution"). These do NOT
          change safety mode; the RTDE control script faults/halts, so
          detect via isProgramRunning() + getRuntimeState().
        """
        mode = self.rtde_r.getSafetyMode()
        try:
            program_running = self.rtde_c.isProgramRunning()
        except Exception as exc:
            logger.warning("get_safety_status: isProgramRunning failed: %s", exc)
            program_running = False
        runtime_state = self.rtde_r.getRuntimeState()
        status = {
            "safety_mode": mode,
            "safety_mode_name": self.SAFETY_MODE_NAMES.get(mode, "UNKNOWN"),
            "protective_stop": self.rtde_r.isProtectiveStopped(),
            "emergency_stop": self.rtde_r.isEmergencyStopped(),
            "program_running": program_running,
            "runtime_state": runtime_state,
            "runtime_state_name": self.RUNTIME_STATE_NAMES.get(
                runtime_state, "UNKNOWN"
            ),
            # NOTE: program_running/runtime_state are informational only.
            # They go STOPPED on idle (no active motion command) too, so they
            # CANNOT distinguish an IK/command error from normal idle. Detect
            # command errors at the call site via the bool return of
            # speedL/servoL/moveL instead. ok reflects safety state only.
            "ok": mode == 1
            and not self.rtde_r.isProtectiveStopped()
            and not self.rtde_r.isEmergencyStopped(),
        }
        if not status["ok"]:
            logger.warning("get_safety_status: robot not normal: %s", status)
        return status

    def get_joint_values(self) -> List[float]:
        """Get the joint positions in radians."""
        values = self.rtde_r.getActualQ()
        logger.debug("get_joint_values: %s", [f"{v:.4f}" for v in values])
        return values

    def get_joint_speed(self) -> List[float]:
        """Get the joint speed in radians per second."""
        speeds = self.rtde_r.getActualQd()
        logger.debug("get_joint_speed: %s", [f"{v:.4f}" for v in speeds])
        return speeds

    def get_tool_pose(self) -> List[float]:
        """Get the pose of the Tool Center Point (TCP) in Cartesian space.

        Return [x, y, z, rx, ry, rz] position + rotation vector
        """
        pose = self.rtde_r.getActualTCPPose()
        logger.debug(
            "get_tool_pose: xyz=[%.4f, %.4f, %.4f] rotvec=[%.4f, %.4f, %.4f]",
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
        )
        return pose

    def get_tool_speed(self) -> List[float]:
        """Get the speed of the Tool Center Point (TCP) in Cartesian space.

        Return [vx, vy, vz, wx, wy, wz]
        """
        speed = self.rtde_r.getActualTCPSpeed()
        logger.debug(
            "get_tool_speed: linear=[%.4f, %.4f, %.4f] angular=[%.4f, %.4f, %.4f]",
            speed[0], speed[1], speed[2], speed[3], speed[4], speed[5],
        )
        return speed

    def set_tool_pose(self, tcp: List[float]):
        """Set the Tool Center Point (TCP) in Cartesian space.

        The pose is defined as [x, y, z, rx, ry, rz] position + rotation vector
        """
        logger.debug(
            "set_tool_pose: xyz=[%.4f, %.4f, %.4f] rotvec=[%.4f, %.4f, %.4f]",
            tcp[0], tcp[1], tcp[2], tcp[3], tcp[4], tcp[5],
        )
        self.rtde_c.setTcp(tcp)

    def move_joint(
        self,
        joint_values: List[float],
        speed: float = 1.05,
        acceleration: float = 1.4,
        asynchronous: bool = False,
    ):
        """Move the robot to the target joint positions."""
        logger.info(
            "move_joint: joints=%s speed=%.3f acc=%.3f async=%s",
            [f"{v:.4f}" for v in joint_values], speed, acceleration, asynchronous,
        )
        self.rtde_c.moveJ(joint_values, speed, acceleration, asynchronous)
        logger.debug("move_joint: command issued")

    def move_joint_trajectory(
        self,
        path: List[List[float]],
        asynchronous: bool = False,
    ):
        """Move the robot along a joint-space trajectory.

        Each waypoint: [q1, q2, q3, q4, q5, q6, speed, acceleration, blend]
        """
        logger.info("move_joint_trajectory: waypoints=%d async=%s", len(path), asynchronous)
        self.rtde_c.moveJ(path, asynchronous)

    def speed_joint(
        self,
        speeds: List[float],
        acceleration: float = 0.5,
        time: float = 0.0,
    ):
        """Accelerate linearly and continue with constant joint speed."""
        logger.debug(
            "speed_joint: speeds=%s acc=%.3f time=%.3f",
            [f"{v:.4f}" for v in speeds], acceleration, time,
        )
        self.rtde_c.speedJ(speeds, acceleration, time)

    def move_tool(
        self,
        pose: List[float],
        speed: float = 0.25,
        acceleration: float = 1.2,
        asynchronous: bool = False,
    ):
        """Move the robot TCP in a straight line to the target pose."""
        logger.info(
            "move_tool: xyz=[%.4f, %.4f, %.4f] rotvec=[%.4f, %.4f, %.4f] "
            "speed=%.3f acc=%.3f async=%s",
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
            speed, acceleration, asynchronous,
        )
        self.rtde_c.moveL(pose, speed, acceleration, asynchronous)

    def move_tool_trajectory(
        self,
        path: List[List[float]],
        asynchronous: bool = False,
    ):
        """Move the robot along a Cartesian tool path.

        Each waypoint: [x, y, z, rx, ry, rz, speed, acceleration, blend]
        """
        logger.info("move_tool_trajectory: waypoints=%d async=%s", len(path), asynchronous)
        self.rtde_c.moveL(path, asynchronous)

    def speed_tool(
        self,
        speeds: List[float],
        acceleration: float = 0.25,
        time: float = 0.0,
    ):
        """Accelerate linearly and continue with constant TCP speed."""
        logger.debug(
            "speed_tool: linear=[%.4f, %.4f, %.4f] angular=[%.4f, %.4f, %.4f] "
            "acc=%.3f time=%.3f",
            speeds[0], speeds[1], speeds[2], speeds[3], speeds[4], speeds[5],
            acceleration, time,
        )
        self.rtde_c.speedL(speeds, acceleration, time)

    def servo_joint(
        self,
        joint_values: List[float],
        speed: float = 0,
        acceleration: float = 0,
        time: float = 0.008,
        lookahead_time: float = 0.1,
        gain: int = 300,
    ):
        """Online realtime joint control via servoJ.

        gain: P-term of internal PID — higher = faster reaction, risk of oscillation.
        lookahead_time: projects position forward to prevent overshoot.
        """
        logger.debug(
            "servo_joint: joints=%s time=%.4f lookahead=%.3f gain=%d",
            [f"{v:.4f}" for v in joint_values], time, lookahead_time, gain,
        )
        self.rtde_c.servoJ(joint_values, speed, acceleration, time, lookahead_time, gain)

    def servo_tool(
        self,
        pose: List[float],
        speed: float = 0,
        acceleration: float = 0,
        time: float = 0.008,
        lookahead_time: float = 0.15,
        gain: int = 200,
    ):
        """Online realtime TCP control via servoL.

        gain: P-term of internal PID — higher = faster reaction, risk of oscillation.
        lookahead_time: projects position forward to prevent overshoot.
        """
        logger.debug(
            "servo_tool: xyz=[%.4f, %.4f, %.4f] rotvec=[%.4f, %.4f, %.4f] "
            "time=%.4f lookahead=%.3f gain=%d",
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
            time, lookahead_time, gain,
        )
        # servoL returns False when the controller rejects the command, e.g.
        # the target pose has no inverse-kinematics solution / is unreachable.
        ok = self.rtde_c.servoL(pose, speed, acceleration, time, lookahead_time, gain)
        if not ok:
            logger.error(
                "servo_tool: servoL REJECTED (unreachable pose / no IK solution): "
                "pose=[%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
                pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
            )
        return ok

    def stop(
        self,
        a: float = 2.0,
        asynchronous: bool = False,
    ):
        """Stop the robot with joint deceleration."""
        logger.info("stop: deceleration=%.2f async=%s", a, asynchronous)
        self.rtde_c.stopJ(a, asynchronous)

    def servo_stop(self, a: float = 2.0):
        """Stop active servoJ/servoL control."""
        logger.info("servo_stop: deceleration=%.2f", a)
        self.rtde_c.servoStop(a)
        logger.debug("servo_stop: command sent")

    def stop_script(self):
        """Terminate the URScript program on the controller."""
        logger.info("stop_script: sending stopScript to controller")
        self.rtde_c.stopScript()
        logger.debug("stop_script: done")
