import logging
import sys
from pathlib import Path


logger = logging.getLogger(__name__)

ROBOTIQ3F_PATH = Path(__file__).resolve().parents[1] / "robotiq3f_py-main"
if str(ROBOTIQ3F_PATH) not in sys.path:
    sys.path.append(str(ROBOTIQ3F_PATH))

from robotiqcontrol.GripperController import GripperController


class Robotiq3FGripper:
    def __init__(
        self,
        host,
        port=502,
        unit_id=9,
        speed=250,
        force=250,
        mode="Basic",
        individual_control=False,
        auto_activate=True,
    ):
        self.host = host
        self.speed = speed
        self.force = force
        self.mode = mode
        self.individual_control = individual_control

        logger.info(
            "Robotiq3FGripper: connecting to %s:%d unit_id=%d mode=%s speed=%d force=%d",
            host, port, unit_id, mode, speed, force,
        )
        self.gripper = GripperController(host, port=port, unit_id=unit_id)

        if auto_activate:
            logger.info("Robotiq3FGripper: activating")
            self.gripper.activate()
            logger.info("Robotiq3FGripper: activation complete")

    def open_gripper(self):
        logger.debug("open_gripper: go_to(0)")
        self.go_to(0)

    def close_gripper(self):
        logger.debug("close_gripper: go_to(255)")
        self.go_to(255)

    def go_to(self, position):
        position = self._clamp_byte(position)
        positions = [position, position, position]
        speeds = [self.speed, self.speed, self.speed]
        forces = [self.force, self.force, self.force]
        logger.info(
            "go_to: position=%d speed=%d force=%d mode=%s individual=%s",
            position, self.speed, self.force, self.mode, self.individual_control,
        )
        self.gripper.command_gripper(
            rPRA=positions,
            rSP=speeds,
            rFR=forces,
            rMOD=self.mode,
            rICF=self.individual_control,
        )
        logger.debug("go_to: command sent")

    @staticmethod
    def _clamp_byte(value):
        return max(0, min(255, int(value)))

    def close(self):
        logger.info("Robotiq3FGripper: closing connection to %s", self.host)
        self.gripper.close()
        logger.debug("Robotiq3FGripper: connection closed")
