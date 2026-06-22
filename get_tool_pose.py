import sys
import logging

sys.path.insert(0, "teleop/UR_RTDE/rtde")
from rtde import RTDE

logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")

ROBOT_IP = "192.168.0.222"

if __name__ == "__main__":
    rtde = RTDE(ROBOT_IP)
    pose = rtde.get_tool_pose()
    print(f"x={pose[0]:.4f}  y={pose[1]:.4f}  z={pose[2]:.4f}  "
          f"rx={pose[3]:.4f}  ry={pose[4]:.4f}  rz={pose[5]:.4f}")
