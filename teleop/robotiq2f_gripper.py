import logging
import time

logger = logging.getLogger(__name__)

_GRIPPER_SOCKET_PORT = 63352  # Robotiq URCap server on UR controller
_ACTIVATION_WAIT_S = 5.0      # seconds to wait for gripper activation to complete


class Robotiq2FGripper:
    """Controls a Robotiq 2F gripper via sendCustomScriptFunction on the RTDE control interface.

    Commands are injected into the running RTDE program context using
    rtde_c.sendCustomScriptFunction(), which does NOT replace the RTDE script.
    The gripper is activated once at init; move scripts do not re-activate.
    """

    def __init__(self, rtde_c, speed=255, force=255):
        self.rtde_c = rtde_c
        self.speed = max(0, min(255, int(speed)))
        self.force = max(0, min(255, int(force)))
        logger.info("Robotiq2FGripper: speed=%d force=%d — activating gripper", self.speed, self.force)
        self._activate()

    def _activate(self) -> None:
        body = "\n".join([
            f'  socket_open("127.0.0.1", {_GRIPPER_SOCKET_PORT}, "rq_act")',
            '  socket_set_var("ACT", 1, "rq_act")',
            '  ack = socket_read_byte_list(3, "rq_act")',
            '  socket_close("rq_act")',
        ])
        try:
            self.rtde_c.sendCustomScriptFunction("rq_activate_2f", body)
            logger.info(
                "Robotiq2FGripper: activation sent — waiting %.1fs for completion",
                _ACTIVATION_WAIT_S,
            )
            time.sleep(_ACTIVATION_WAIT_S)
            logger.info("Robotiq2FGripper: activation wait done")
        except Exception as error:
            logger.error("Robotiq2FGripper: activation failed: %s", error)

    def _build_script_body(self, pos: int) -> str:
        pos = max(0, min(255, int(pos)))
        lines = [
            f'  socket_open("127.0.0.1", {_GRIPPER_SOCKET_PORT}, "rq")',
            '  socket_set_var("GTO", 0, "rq")',
            '  ack = socket_read_byte_list(3, "rq")',
            f'  socket_set_var("SPE", {self.speed}, "rq")',
            '  ack = socket_read_byte_list(3, "rq")',
            f'  socket_set_var("FOR", {self.force}, "rq")',
            '  ack = socket_read_byte_list(3, "rq")',
            f'  socket_set_var("POS", {pos}, "rq")',
            '  ack = socket_read_byte_list(3, "rq")',
            '  socket_set_var("GTO", 1, "rq")',
            '  ack = socket_read_byte_list(3, "rq")',
            '  socket_close("rq")',
        ]
        return "\n".join(lines)

    def _send(self, pos: int) -> None:
        try:
            self.rtde_c.sendCustomScriptFunction(
                "rq_move_2f",
                self._build_script_body(pos),
            )
            logger.debug("Robotiq2FGripper: sendCustomScriptFunction pos=%d OK", pos)
        except Exception as error:
            logger.error("Robotiq2FGripper: sendCustomScriptFunction failed: %s", error)

    def open_gripper(self) -> None:
        logger.info("Robotiq2FGripper: open_gripper (pos=0)")
        self._send(0)

    def close_gripper(self) -> None:
        logger.info("Robotiq2FGripper: close_gripper (pos=255)")
        self._send(255)

    def go_to(self, position: int) -> None:
        position = max(0, min(255, int(position)))
        logger.info("Robotiq2FGripper: go_to pos=%d", position)
        self._send(position)

    def close(self) -> None:
        logger.info("Robotiq2FGripper: close (no persistent connection to release)")
